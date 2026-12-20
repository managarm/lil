#include <lil/imports.h>
#include <lil/intel.h>

#include "src/connector.hpp"
#include "src/crtc.hpp"
#include "src/dpcd.hpp"
#include "src/gpu.hpp"
#include "src/gtt.hpp"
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
		auto config = ptl::compute_config(gpu, modes[i]);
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
		if (ptl::verify(*config, state))
			lil_log(INFO, "ptl: the firmware's state matches the computed configuration\n");
		return;
	}
	lil_log(WARNING, "ptl: the firmware's timings are not those of an EDID mode\n");
}

// Logs the link that the eDP panel was trained for, as the panel sees it, and warns if it is not
// the one that port A runs.
template <Generation G>
    requires GenIn<G, regs::PTL>
void check_sink_link(GpuImpl<G> *gpu) {
	auto aux = ptl::edp_aux<G>();
	uint8_t link[2] = {};
	uint8_t rate_set = 0;
	uint8_t rates[16] = {};
	if (dp_aux::native_read(gpu, aux, LINK_BW_SET, link, sizeof(link)) != LIL_SUCCESS
	    || dp_aux::native_read(gpu, aux, LINK_RATE_SET, &rate_set, 1) != LIL_SUCCESS
	    || dp_aux::native_read(gpu, aux, SUPPORTED_LINK_RATES, rates, sizeof(rates))
	           != LIL_SUCCESS) {
		lil_log(WARNING, "ptl: reading the eDP panel's link configuration failed\n");
		return;
	}

	// A link rate in LINK_BW_SET counts in 0.27 Gbps, one in SUPPORTED_LINK_RATES in 200 kHz;
	// the symbol clock is a tenth of the bit rate.
	uint32_t rate;
	if (link[0]) {
		rate = link[0] * 27'000;
	} else {
		size_t index = rate_set & 7;
		rate = (rates[2 * index] | rates[2 * index + 1] << 8) * 20;
	}
	unsigned lanes = link[1] & MAX_LANE_COUNT_MASK;
	lil_log(
	    INFO,
	    "ptl: the eDP panel's link: LINK_BW_SET %#x, LINK_RATE_SET %u, %u kHz over %u lanes\n",
	    link[0],
	    rate_set,
	    rate,
	    lanes
	);

	const auto &state = gpu->boot_state;
	if (rate != state.link_rate || lanes != state.lanes)
		lil_log(
		    WARNING,
		    "ptl: port A runs %u kHz over %u lanes, which the eDP panel does not\n",
		    state.link_rate,
		    state.lanes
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
void GpuOps<G>::gtt_map(uint64_t host, GpuAddr gpu_addr) {
	gtt::map64(this, host, gpu_addr, gtt_address_bits);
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

	auto edp = vbt_edp_port(*gpu->bdb);
	gpu->num_connectors = edp ? 1 : 0;
	gpu->connectors = Connector<G>::allocate(gpu->num_connectors);
	if (edp) {
		gpu->edp = *edp;

		auto &con = gpu->connectors[0];
		con.id = 0;
		con.type = EDP;
		con.ddi_id = DDI_A;
		con.aux_ch = AUX_CH_A;
		con.crtc = Crtc<G>::create(&con, 0, TRANSCODER_A, false);

		power_up_edp_aux(gpu);
		uint8_t pnp_id[vbt::LfpPanelData::pnp_id_size];
		gpu->num_edp_modes =
		    read_edid_modes(gpu, gpu->edp_modes.data(), gpu->edp_modes.size(), pnp_id);
		gpu->panel = vbt::resolve_panel_type(*gpu->bdb, gpu->num_edp_modes ? pnp_id : nullptr);

		gpu->backlight = vbt_backlight(*gpu->bdb, gpu->panel);
		const auto &b = gpu->backlight;
		lil_log(
		    INFO,
		    "ptl: VBT backlight of type %u, control method %u, controller %u, %u Hz%s, level %u "
		    "(at least %u), T9 %u us\n",
		    b.type,
		    b.control_method,
		    static_cast<unsigned>(std::to_underlying(b.controller)),
		    b.pwm_hz,
		    b.active_low ? ", active low" : "",
		    b.level,
		    b.min_level,
		    b.off_delay_us
		);
		if (!b.display_pwm())
			lil_log(WARNING, "ptl: the backlight is not driven by the display engine's PWM\n");
	} else {
		lil_log(WARNING, "ptl: the VBT has no eDP panel on port A; no outputs are supported\n");
	}

	gpu->boot_state = read_hw_state(gpu);
	log_hw_state(gpu->boot_state);
	if (edp && gpu->boot_state.transcoder) {
		check_sink_link(gpu);
		if (auto tx = read_phy_tx(gpu))
			log_phy_tx(*tx);
	}
	if (edp)
		verify_boot_state(gpu);

	// The first disable() turns off the firmware's backlight, plane and pipe.
	if (gpu->boot_state.transcoder) {
		auto &pipe = gpu->pipes[std::to_underlying(*gpu->boot_state.transcoder)];
		pipe.transcoder_enabled = true;
		pipe.plane_enabled = gpu->boot_state.plane.enabled;
	}
	gpu->backlight_enabled =
	    gpu->backlight.display_pwm()
	    && (gpu->boot_state.backlight.pwm_enabled || gpu->boot_state.backlight.enabled);

	gpu->scanout_needs_flush = true;

	return true;
}

template bool init_gpu(GpuImpl<Generation::PantherLake> *);

} // namespace ptl
