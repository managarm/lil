#include <lil/imports.h>
#include <lil/intel.h>
#include <utility>

#include "src/connector.hpp"
#include "src/crtc.hpp"
#include "src/gpu.hpp"
#include "src/gtt.hpp"
#include "src/panther_lake/gt.hpp"
#include "src/panther_lake/ptl.hpp"
#include "src/vbt/blocks.hpp"

namespace {

// The graphics GTT memory size in GGC, as 1 MiB << value; 0 means no GTT. Linux:
// xe/xe_ggtt.c, probe_gsm_size()
constexpr uint16_t pci_ggc = 0x50;

size_t gtt_size(Gpu *gpu) {
	auto ggms = (gpu->pci_read<uint16_t>(pci_ggc) >> 6) & 0b11;
	return ggms ? size_t{1} << (20 + ggms) : 0;
}

// The entries hold the address in bits 45:12. Linux: xe/regs/xe_gtt_defs.h,
// GEN12_GGTT_PTE_ADDR_MASK
constexpr unsigned gtt_address_bits = 46;

// The entries hold the PAT index in bits 53:52. Linux: xe/regs/xe_gtt_defs.h, XELPG_GGTT_PTE_PAT0
// and XELPG_GGTT_PTE_PAT1
constexpr unsigned gtt_pat_shift = 52;
constexpr uint8_t gtt_max_pat_index = 3;

// Compares the firmware's state with the configuration of the EDID mode that it runs, if any.
template <Generation G>
    requires GenIn<G, regs::PTL>
void verify_boot_state(GpuImpl<G> *gpu) {
	const auto &state = gpu->boot_state;
	if (!state.transcoder || !state.transcoder_enabled) {
		lil_log(INFO, "ptl: the firmware left the eDP panel off\n");
		return;
	}

	const auto &modes = gpu->edp_modes;
	for (size_t i = 0; i < gpu->num_edp_modes; i++) {
		auto config = ptl::compute_config(gpu, state.port, modes[i]);
		if (!config) {
			lil_log(
			    WARNING,
			    "ptl: lil cannot drive EDID mode %dx%d at %u kHz\n",
			    modes[i].hactive,
			    modes[i].vactive,
			    modes[i].clock
			);
			continue;
		}
		if (config->timings != state.timings)
			continue;
		lil_log(
		    INFO,
		    "ptl: the firmware runs EDID mode %dx%d at %u kHz\n",
		    modes[i].hactive,
		    modes[i].vactive,
		    modes[i].clock
		);
		ptl::ActiveConfigs active{};
		active[std::to_underlying(config->transcoder)] = &*config;
		bool same = ptl::verify(*config, state);
		if (ptl::verify_display(
		        ptl::compute_display_config(gpu->boot_display, active), gpu->boot_display
		    )
		    && same)
			lil_log(INFO, "ptl: the firmware's state matches the computed configuration\n");
		return;
	}
	lil_log(WARNING, "ptl: the firmware's timings are not those of an EDID mode\n");
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void add_hdmi_connector(GpuImpl<G> *gpu, const ptl::HdmiPort &port) {
	if (auto missing = ptl::missing_power(gpu->boot_display.power, regs::Port::Tc1)) {
		lil_log(WARNING, "ptl: the firmware left HDMI without %s; it is not supported\n", missing);
		return;
	}

	auto boot = ptl::read_hw_state(gpu, regs::Port::Tc1);
	ptl::log_hw_state(boot);
	// The first disable() turns off what the firmware lit, and gives back the PHY that it took from
	// the Type-C subsystem, which it also does without lighting HDMI.
	auto boot_transcoder = boot.transcoder.value_or(ptl::port_transcoder(boot.port));
	gpu->port_state(regs::Port::Tc1) = {
	    .typec_connected = boot.typec->owned || boot.typec->power_requested,
	    .pll_enabled = boot.pll.pll_requests != 0,
	    .buffer_enabled = boot.buffer.enabled,
	    .transcoder = boot_transcoder,
	    .transcoder_enabled = boot.transcoder.has_value(),
	};
	if (boot.transcoder)
		gpu->pipes[std::to_underlying(boot_transcoder)].plane_enabled = boot.plane.enabled;
	gpu->hdmi = port;
	// Linux: intel_ddi.c, intel_ddi_init()
	gpu->hdmi.lane_reversal |= boot.buffer.reversal;

	auto &con = gpu->connectors[gpu->num_connectors];
	con.id = gpu->num_connectors++;
	con.type = HDMI;
	// The index that Linux gives TC1, too: intel_display_limits.h, PORT_TC1
	con.ddi_id = DDI_D;
	con.encoder = static_cast<LilEncoder *>(lil_malloc(sizeof(LilEncoder)));
	memset(con.encoder, 0, sizeof(*con.encoder));
	con.encoder->hdmi.ddc_pin = port.ddc_pin;
	auto transcoder = ptl::port_transcoder(regs::Port::Tc1);
	con.crtc = Crtc<G>::create(
	    &con, std::to_underlying(transcoder), static_cast<LilTranscoder>(transcoder), false
	);
	lil_log(
	    INFO,
	    "ptl: HDMI connector on port TC1, GMBUS pin pair %u, lanes %sreversed\n",
	    port.ddc_pin,
	    gpu->hdmi.lane_reversal ? "" : "not "
	);
}

} // namespace

template <Generation G>
    requires GenIn<G, regs::PTL>
void GpuOps<G>::gtt_clear() {
	gtt::clear64(this);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void GpuOps<G>::gtt_map(uint64_t host, GpuAddr gpu_addr, uint8_t pat_index) {
	lil_assert(pat_index <= gtt_max_pat_index);
	// What the other entries do is only known once lil has programmed them.
	uint64_t pat = gt.pat_programmed ? pat_index : 0;
	gtt::map64(this, host, gpu_addr, gtt_address_bits, pat << gtt_pat_shift);
}

template struct GpuOps<Generation::PantherLake>;

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
bool init_gpu(GpuImpl<G> *gpu) {
	uintptr_t base = 0;
	uintptr_t len = 0;
	lil_get_bar(gpu->dev, 0, &base, &len);
	gpu->mmio_start = base;

	// The registers take the lower half of BAR 0 and the GTT the upper half.
	gpu->gtt_address = base + len / 2;
	gpu->gtt_size = gtt_size(gpu);
	if (!gpu->gtt_size || gpu->gtt_size > len / 2) {
		lil_log(
		    ERROR, "ptl: %zu bytes of GTT do not fit into the %zu byte BAR 0\n", gpu->gtt_size, len
		);
		return false;
	}

	// BAR 2 exposes stolen memory rather than a GTT aperture. Linux: i915/gt/intel_ggtt.c,
	// gen8_gmch_probe()
	gpu->vram = 0;

	if (!gpu->bdb) {
		lil_log(ERROR, "ptl: no usable VBT\n");
		return false;
	}

	// Display C-states and PSR may power parts of the display down, so they are turned off before
	// anything else touches it, but not before init can no longer fail.
	quiesce(gpu);

	auto [edp, hdmi] = vbt_ports(*gpu->bdb);
	gpu->connectors = Connector<G>::allocate(regs::all<regs::Port, G>.size());
	if (edp) {
		gpu->edp = *edp;

		auto &con = gpu->connectors[gpu->num_connectors];
		con.id = gpu->num_connectors++;
		con.type = EDP;
		con.ddi_id = DDI_A;
		con.aux_ch = AUX_CH_A;
		con.crtc = Crtc<G>::create(&con, 0, TRANSCODER_A, false);

		power_up_edp_aux(gpu);
		if (auto caps = read_sink_caps(gpu)) {
			gpu->edp_sink = *caps;
			// Panels before eDP 1.4 may only work with the fastest link. Linux: intel_dp.c,
			// intel_edp_init_dpcd()
			gpu->use_fastest_link = caps->edp_rev < edp_rev_14;
			log_sink_caps(*caps);
		} else {
			lil_log(WARNING, "ptl: the eDP panel's DPCD cannot be read\n");
		}
		uint8_t pnp_id[vbt::LfpPanelData::pnp_id_size];
		gpu->num_edp_modes =
		    read_edid_modes(gpu, gpu->edp_modes.data(), gpu->edp_modes.size(), pnp_id);
		gpu->panel = vbt::resolve_panel_type(*gpu->bdb, gpu->num_edp_modes ? pnp_id : nullptr);

		// The lower one of the port's and the panel's limit. Linux: intel_dp.c, vbt_max_link_rate()
		if (auto rate = vbt_panel_max_rate(*gpu->bdb, gpu->panel);
		    rate && (!gpu->edp.max_rate || rate < gpu->edp.max_rate))
			gpu->edp.max_rate = rate;
		lil_log(
		    INFO,
		    "ptl: VBT link limits: up to %u kHz over %u lanes, rejected rates %#x, SSC %s, lanes "
		    "%sreversed\n",
		    gpu->edp.max_rate,
		    gpu->edp.max_lanes.value_or(0),
		    gpu->edp.rejected_rates,
		    gpu->edp.ssc ? "allowed" : "not allowed",
		    gpu->edp.lane_reversal ? "" : "not "
		);

		gpu->backlight = vbt_backlight(*gpu->bdb, gpu->panel, active_panel_controller(gpu->mmio()));
		const auto &b = gpu->backlight;
		lil_log(
		    INFO,
		    "ptl: VBT backlight of type %u, control method %u, controller %u, %u Hz%s, level %u "
		    "(at least %u)\n",
		    b.type,
		    b.control_method,
		    static_cast<unsigned>(std::to_underlying(b.controller)),
		    b.pwm_hz,
		    b.active_low ? ", active low" : "",
		    b.level,
		    b.min_level
		);
		if (!b.display_pwm())
			lil_log(WARNING, "ptl: the backlight is not driven by the display engine's PWM\n");
	} else {
		lil_log(WARNING, "ptl: the VBT has no eDP panel on port A\n");
	}

	gpu->boot_display = read_display_state(gpu);
	gpu->pm_demand = gpu->boot_display.pm_demand;
	gpu->boot_state = read_hw_state(gpu, regs::Port::A);
	// Linux: intel_ddi.c, intel_ddi_init()
	gpu->edp.lane_reversal |= gpu->boot_state.buffer.reversal;
	log_display_state(gpu->boot_display);
	log_hw_state(gpu->boot_state);
	if (edp) {
		auto vbt = vbt_panel_delays(*gpu->bdb, gpu->panel);
		gpu->panel_delays = compute_panel_delays(gpu->boot_state.edp->panel_power.delays, vbt);
		const auto &d = gpu->panel_delays;
		lil_log(
		    INFO,
		    "ptl: VBT panel delays: up %u us, backlight on %u us, backlight off %u us, down %u "
		    "us, cycle %u us; using %u/%u/%u/%u/%u us\n",
		    vbt.power_up * 100,
		    vbt.backlight_on * 100,
		    vbt.backlight_off * 100,
		    vbt.power_down * 100,
		    vbt.power_cycle * 100,
		    d.power_up * 100,
		    d.backlight_on * 100,
		    d.backlight_off * 100,
		    d.power_down * 100,
		    d.power_cycle * 100
		);
	}
	if (edp && gpu->boot_state.transcoder) {
		log_sink_link(gpu);
		if (auto tx = read_phy_tx(gpu, regs::Port::A))
			log_phy_tx(*tx);
	}
	if (edp)
		verify_boot_state(gpu);

	// The sequencer's delays also apply to powering down the panel that the firmware powered up.
	if (edp)
		write_panel_delays(gpu, compute_panel_power(gpu->backlight.controller, gpu->panel_delays));

	// The first disable() turns off the firmware's backlight, plane, pipe, port, panel power and
	// PLL.
	const auto &boot = gpu->boot_state;
	if (edp) {
		const auto &panel_power = boot.edp->panel_power;
		gpu->panel_powered = panel_power.on || panel_power.target_on || panel_power.force_vdd;
		gpu->backlight_enabled =
		    panel_power.backlight
		    || (gpu->backlight.display_pwm() && boot.edp->backlight.pwm_enabled);
		auto transcoder = boot.transcoder.value_or(port_transcoder(boot.port));
		gpu->port_state(boot.port) = {
		    .pll_enabled = boot.pll.pll_requests != 0,
		    .buffer_enabled = boot.buffer.enabled,
		    .transcoder = transcoder,
		    .transcoder_enabled = boot.transcoder.has_value(),
		};
		gpu->pipes[std::to_underlying(transcoder)].plane_enabled = boot.plane.enabled;
	}

	if (hdmi)
		add_hdmi_connector(gpu, *hdmi);

	gpu->scanout_needs_flush = true;

	if (!gt::init(gpu))
		lil_log(WARNING, "gt: the GPU can only be used for the display\n");

	return true;
}

template bool init_gpu(GpuImpl<Generation::PantherLake> *);

} // namespace ptl
