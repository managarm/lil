#include <algorithm>
#include <bit>
#include <lil/imports.h>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "regs/pica.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;
using namespace regs::pch;
using regs::get;
using regs::Port;
using regs::Transcoder;
using regs::pica::PORT_BUF_CTL1;

namespace {

// The bits per color of TRANSCODER_DDI_FUNC_CTL and PIPE_MISC; 0 for reserved values.
uint8_t trans_ddi_bpc(TRANSCODER_DDI_FUNC_CTL::BitsPerColor bpc) {
	switch (bpc) {
		case TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Six:
			return 6;
		case TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Eight:
			return 8;
		case TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Ten:
			return 10;
		case TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Twelve:
			return 12;
	}
	return 0;
}

uint8_t pipe_misc_bpc(PIPE_MISC::BitsPerColor bpc) {
	switch (bpc) {
		case PIPE_MISC::BitsPerColor::Six:
			return 6;
		case PIPE_MISC::BitsPerColor::Eight:
			return 8;
		case PIPE_MISC::BitsPerColor::Ten:
			return 10;
		case PIPE_MISC::BitsPerColor::Twelve:
			return 12;
	}
	return 0;
}

// lil's sync polarity of a positive pulse; 1 is negative, 0 unspecified.
constexpr int sync_positive = 2;

// Linux: intel_cdclk.c, intel_read_rawclk()
constexpr uint32_t rawclk_hz = 38'400'000;

// The backlight's PWM frequency if the VBT has none. Linux: intel_backlight.c, get_vbt_pwm_freq()
constexpr uint32_t default_pwm_hz = 200;

// The set context latency that Linux uses without PSR; on display 30 at least 1 line, so that
// registers have a window in which they are latched (intel_display.c,
// intel_crtc_set_context_latency()).
constexpr uint16_t set_context_latency = 1;

// Linux: intel_display.c, DATA_LINK_M_N_MASK, compute_m_n() and intel_reduce_m_n_ratio()
constexpr uint32_t m_n_max = 0xFF'FFFF;

void compute_m_n(uint32_t &ret_m, uint32_t &ret_n, uint32_t m, uint32_t n, uint32_t constant_n) {
	ret_n = constant_n;
	ret_m = static_cast<uint32_t>(uint64_t{m} * ret_n / n);
	while (ret_m > m_n_max || ret_n > m_n_max) {
		ret_m >>= 1;
		ret_n >>= 1;
	}
}

// The M/N values of an 8b/10b SST link of rate kHz (the symbol clock) over lanes, at bpp bits per
// pixel. Like Windows and the firmware, Linux uses fixed N values. Linux: intel_display.c,
// intel_link_compute_m_n()
ptl::LinkMN link_m_n(uint32_t bpp, uint32_t lanes, uint32_t pixel_clock, uint32_t rate) {
	// The pixel data and the link's capacity in kB/s: 8b/10b carries a byte per symbol and lane.
	auto data_m = static_cast<uint32_t>((uint64_t{pixel_clock} * bpp + 7) / 8);
	uint32_t data_n = rate * lanes;

	ptl::LinkMN m_n{.tu = 64};
	compute_m_n(m_n.data_m, m_n.data_n, data_m, data_n, 0x800'0000);
	compute_m_n(m_n.link_m, m_n.link_n, pixel_clock, rate, 0x8'0000);
	return m_n;
}

uint8_t ddi_buf_lanes(DDI_BUF_CTL::Width width) {
	switch (width) {
		case DDI_BUF_CTL::Width::X1:
			return 1;
		case DDI_BUF_CTL::Width::X2:
			return 2;
		case DDI_BUF_CTL::Width::X4:
			return 4;
	}
	return 0;
}

uint8_t port_buf_lanes(PORT_BUF_CTL1::Width width) {
	switch (width) {
		case PORT_BUF_CTL1::Width::X1:
			return 1;
		case PORT_BUF_CTL1::Width::X2:
			return 2;
		case PORT_BUF_CTL1::Width::X4:
			return 4;
	}
	return 0;
}

// Linux: intel_cdclk.c, bxt_get_cdclk(), bxt_de_pll_readout() and icl_readout_refclk()
template <Generation G>
uint32_t read_cdclk(regs::Mmio<G> mmio) {
	uint32_t ref = 24'000;
	switch (get<SKL_DSSM::CdclkPllRefClock>(regs::read<SKL_DSSM>(mmio))) {
		case SKL_DSSM::RefClock::Mhz19_2:
			ref = 19'200;
			break;
		case SKL_DSSM::RefClock::Mhz38_4:
			ref = 38'400;
			break;
		default:
			break;
	}

	auto pll = regs::read<BXT_DE_PLL_ENABLE>(mmio);
	if (!get<BXT_DE_PLL_ENABLE::Enable>(pll) || !get<BXT_DE_PLL_ENABLE::Lock>(pll))
		return ref / 2;
	uint32_t vco = get<BXT_DE_PLL_ENABLE::Ratio>(pll) * ref;

	// Twice the CD2X divider.
	uint32_t div = 2;
	switch (get<CDCLK_CONTROL::Cd2xDividerSelect>(regs::read<CDCLK_CONTROL>(mmio))) {
		case CDCLK_CONTROL::Cd2xDivider::One:
			div = 2;
			break;
		case CDCLK_CONTROL::Cd2xDivider::OneAndHalf:
			div = 3;
			break;
		case CDCLK_CONTROL::Cd2xDivider::Two:
			div = 4;
			break;
		case CDCLK_CONTROL::Cd2xDivider::Four:
			div = 8;
			break;
	}

	auto squash = regs::read<CDCLK_SQUASH_CTL>(mmio);
	if (!get<CDCLK_SQUASH_CTL::Enable>(squash))
		return (vco + div / 2) / div;
	uint32_t size = get<CDCLK_SQUASH_CTL::WindowSize>(squash) + 1;
	uint32_t waveform = get<CDCLK_SQUASH_CTL::Waveform>(squash) >> (16 - size);
	uint32_t num = std::popcount(waveform) * vco;
	return (num + size * div / 2) / (size * div);
}

// Whether a transcoder drives the port, on port A in DisplayPort SST mode.
template <Generation G>
bool drives_port(regs::Value<TRANSCODER_DDI_FUNC_CTL, G> ctl, Port port) {
	return get<TRANSCODER_DDI_FUNC_CTL::Enable>(ctl)
	       && get<TRANSCODER_DDI_FUNC_CTL::Port>(ctl) == ptl::trans_ddi_port(port)
	       && (port != Port::A
	           || get<TRANSCODER_DDI_FUNC_CTL::ModeSelect>(ctl)
	                  == TRANSCODER_DDI_FUNC_CTL::Mode::DpSst);
}

// The part of port A's state that only the eDP panel has, with transcoder driving the port.
template <Generation G>
ptl::EdpState read_edp_state(GpuImpl<G> *gpu, Transcoder transcoder) {
	auto mmio = gpu->mmio();
	ptl::EdpState state;

	auto controller = gpu->backlight.controller;
	state.panel_power = ptl::read_panel_power(mmio, controller);
	auto pwm_ctl = regs::read<BXT_BLC_PWM_CTL>(mmio, controller);
	state.backlight = {
	    .controller = controller,
	    .pwm_enabled = get<BXT_BLC_PWM_CTL::Enable>(pwm_ctl),
	    .polarity = get<BXT_BLC_PWM_CTL::Polarity>(pwm_ctl),
	    .period = get<BXT_BLC_PWM_FREQ::Period>(regs::read<BXT_BLC_PWM_FREQ>(mmio, controller)),
	};
	state.backlight_duty =
	    get<BXT_BLC_PWM_DUTY::DutyCycle>(regs::read<BXT_BLC_PWM_DUTY>(mmio, controller));

	auto tp = regs::read<DP_TP_CTL>(mmio, transcoder);
	state.transport = {
	    .enabled = get<DP_TP_CTL::Enable>(tp),
	    .mst = get<DP_TP_CTL::ModeMst>(tp),
	    .enhanced_framing = get<DP_TP_CTL::EnhancedFraming>(tp),
	    .training = get<DP_TP_CTL::LinkTraining>(tp),
	};
	if (get<DP_TP_CTL::FecEnable>(tp))
		lil_log(WARNING, "ptl: port A uses features that lil does not\n");

	auto data_m = regs::read<TRANSCODER_DATA_M1>(mmio, transcoder);
	state.m_n = {
	    .tu = static_cast<uint8_t>(get<PIPE_DATA_M1::TuSize>(data_m) + 1),
	    .data_m = get<PIPE_DATA_M1::DataM>(data_m),
	    .data_n = get<PIPE_DATA_N1::DataN>(regs::read<TRANSCODER_DATA_N1>(mmio, transcoder)),
	    .link_m = get<PIPE_LINK_M1::LinkM>(regs::read<TRANSCODER_LINK_M1>(mmio, transcoder)),
	    .link_n = get<PIPE_LINK_N1::LinkN>(regs::read<TRANSCODER_LINK_N1>(mmio, transcoder)),
	};
	return state;
}

// Computes the link of the eDP panel for config's pixel clock, and what else only the panel has.
template <Generation G>
LilError compute_edp_config(GpuImpl<G> *gpu, const LilModeInfo &mode, ptl::ModeConfig &config) {
	const auto &boot = gpu->boot_state;
	const auto &sink = gpu->edp_sink;
	if (!boot.transcoder || !sink.dpcd_rev)
		return LIL_UNSUPPORTED;
	// The firmware powered the pipe that it lit the panel from, which may be another one.
	if (*boot.transcoder != config.transcoder
	    && ptl::missing_power(gpu->boot_display.power, Port::A))
		return LIL_UNSUPPORTED;

	uint32_t max_bpc = mode.bpc > 0 ? static_cast<uint32_t>(std::clamp(mode.bpc, 6, 12)) & ~1u : 8;
	auto link = ptl::select_link(
	    gpu->edp, sink, config.pixel_clock, static_cast<uint8_t>(max_bpc), gpu->use_fastest_link
	);
	if (!link)
		return LIL_UNSUPPORTED;
	config.bpc = link->bpc;
	config.lanes = link->lanes;
	config.port_clock = link->rate;
	bool ssc = gpu->edp.ssc && sink.ssc;
	config.pll = ptl::compute_edp_pll(link->rate, link->lanes, gpu->edp.lane_reversal, ssc);

	ptl::EdpConfig edp;
	// eDP 1.4 sinks that list their rates take the rate's index. Linux: intel_dp.c,
	// intel_dp_compute_rate()
	if (sink.num_rates) {
		size_t index = 0;
		while (sink.rates[index] != config.port_clock)
			index++;
		edp.rate_select = static_cast<uint8_t>(index);
	} else {
		edp.link_bw = static_cast<uint8_t>(config.port_clock / ptl::link_bw_unit);
	}
	edp.m_n = link_m_n(config.bpc * 3, config.lanes, config.pixel_clock, config.port_clock);
	// Linux: intel_ddi.c, mtl_ddi_prepare_link_retrain()
	edp.transport = {
	    .enabled = true,
	    .mst = false,
	    .enhanced_framing = sink.enhanced_framing,
	    .training = DP_TP_CTL::Training::Normal,
	};
	edp.panel_power = ptl::compute_panel_power(gpu->backlight.controller, gpu->panel_delays);

	// Keep the PWM's period and polarity as the firmware programmed them. Without a period, take
	// both from the VBT; Linux keeps the polarity even then. Linux: intel_backlight.c,
	// cnp_setup_backlight()
	const auto &vbt = gpu->backlight;
	if (vbt.display_pwm()) {
		const auto &boot = gpu->boot_state.edp->backlight;
		uint32_t period = boot.period;
		bool polarity = boot.polarity;
		if (!period) {
			uint32_t pwm_hz = vbt.pwm_hz ? vbt.pwm_hz : default_pwm_hz;
			period = (rawclk_hz + pwm_hz / 2) / pwm_hz;
			polarity = vbt.active_low;
		}
		edp.backlight = ptl::BacklightConfig{
		    .controller = vbt.controller,
		    .pwm_enabled = true,
		    .polarity = polarity,
		    .period = period,
		};
	}
	config.edp = edp;
	return LIL_SUCCESS;
}

void log_edp_panel(const ptl::EdpState &state) {
	const auto &b = state.backlight;
	const auto &pp = state.panel_power;
	lil_log(
	    INFO,
	    "ptl: panel power %s (target %s%s%s), delays: up %u us, backlight on %u us, backlight off "
	    "%u us, down %u us, cycle %u us\n",
	    pp.on ? "on" : "off",
	    pp.target_on ? "on" : "off",
	    pp.force_vdd ? ", VDD forced" : "",
	    pp.power_down_on_reset ? ", down on reset" : "",
	    pp.delays.power_up * 100,
	    pp.delays.backlight_on * 100,
	    pp.delays.backlight_off * 100,
	    pp.delays.power_down * 100,
	    pp.delays.power_cycle * 100
	);
	lil_log(
	    INFO,
	    "ptl: backlight controller %u: PWM %s%s, duty %u of %u, backlight %s\n",
	    static_cast<unsigned>(std::to_underlying(b.controller)),
	    b.pwm_enabled ? "enabled" : "disabled",
	    b.polarity ? " (inverted)" : "",
	    state.backlight_duty,
	    b.period,
	    pp.backlight ? "enabled" : "disabled"
	);
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
DisplayState read_display_state(GpuImpl<G> *gpu) {
	auto mmio = gpu->mmio();
	DisplayState state;

	state.power = read_power(mmio);
	state.cdclk = read_cdclk(mmio);
	auto lp0_lp1 = regs::read<MTL_LATENCY_LP0_LP1>(mmio);
	auto lp2_lp3 = regs::read<MTL_LATENCY_LP2_LP3>(mmio);
	auto lp4_lp5 = regs::read<MTL_LATENCY_LP4_LP5>(mmio);
	state.wm_latency = {
	    get<MTL_LATENCY_LP0_LP1::Even>(lp0_lp1),
	    get<MTL_LATENCY_LP0_LP1::Odd>(lp0_lp1),
	    get<MTL_LATENCY_LP0_LP1::Even>(lp2_lp3),
	    get<MTL_LATENCY_LP0_LP1::Odd>(lp2_lp3),
	    get<MTL_LATENCY_LP0_LP1::Even>(lp4_lp5),
	    get<MTL_LATENCY_LP0_LP1::Odd>(lp4_lp5),
	};
	state.sagv_block_time = get<MTL_LATENCY_SAGV::QclkSagv>(regs::read<MTL_LATENCY_SAGV>(mmio));
	state.ipc_enabled = get<DISP_ARB_CTL2::IpcEnable>(regs::read<DISP_ARB_CTL2>(mmio));
	state.pkgc_latency = get<LNL_PKG_C_LATENCY::Latency>(regs::read<LNL_PKG_C_LATENCY>(mmio));
	read_pm_demand(mmio, state);
	// Like read_hw_state(), only counts the first transcoder on port A as the panel's.
	bool found_edp = false;
	for (auto transcoder : regs::all<Transcoder, G>) {
		if (!found_edp
		    && drives_port(regs::read<TRANSCODER_DDI_FUNC_CTL>(mmio, transcoder), Port::A)) {
			found_edp = true;
			continue;
		}
		if (get<TRANSCODER_CONF::Enable>(regs::read<TRANSCODER_CONF>(mmio, transcoder)))
			state.other_transcoders |= 1 << std::to_underlying(transcoder);
	}
	return state;
}

template DisplayState read_display_state(GpuImpl<Generation::PantherLake> *);

template <Generation G>
    requires GenIn<G, regs::PTL>
HwState read_hw_state(GpuImpl<G> *gpu, Port port) {
	auto mmio = gpu->mmio();
	HwState state;
	state.port = port;

	for (auto transcoder : regs::all<Transcoder, G>) {
		auto ctl = regs::read<TRANSCODER_DDI_FUNC_CTL>(mmio, transcoder);
		if (!drives_port(ctl, port))
			continue;
		if (state.transcoder) {
			lil_log(
			    WARNING,
			    "ptl: transcoders %s and %s both drive port %s\n",
			    regs::IndexValues<Transcoder>::values[std::to_underlying(*state.transcoder)].name,
			    regs::IndexValues<Transcoder>::values[std::to_underlying(transcoder)].name,
			    port_name(port)
			);
			continue;
		}

		state.transcoder = transcoder;
		state.bpc = trans_ddi_bpc(get<TRANSCODER_DDI_FUNC_CTL::Bpc>(ctl));
		state.hsync_high = get<TRANSCODER_DDI_FUNC_CTL::HsyncHigh>(ctl);
		state.vsync_high = get<TRANSCODER_DDI_FUNC_CTL::VsyncHigh>(ctl);
		state.lanes = get<TRANSCODER_DDI_FUNC_CTL::PortWidth>(ctl) + 1;
	}
	state.port_clock = get<DDI_CLK_VALFREQ::Frequency>(regs::read<DDI_CLK_VALFREQ>(mmio, port));

	state.pll = read_pll(gpu, port);

	auto buf = regs::read<DDI_BUF_CTL>(mmio, port);
	auto phy_buf = regs::read<PORT_BUF_CTL1>(mmio, port);
	state.buffer = {
	    .enabled = get<DDI_BUF_CTL::Enable>(buf),
	    .d2d = get<DDI_BUF_CTL::D2dLinkEnable>(buf),
	    .lanes = ddi_buf_lanes(get<DDI_BUF_CTL::PortWidth>(buf)),
	    .reversal = get<DDI_BUF_CTL::PortReversal>(buf),
	    .data_width = get<DDI_BUF_CTL::DataWidth>(buf),
	    .phy_lanes = port_buf_lanes(get<PORT_BUF_CTL1::PortWidth>(phy_buf)),
	    .phy_reversal = get<PORT_BUF_CTL1::PortReversal>(phy_buf),
	    .phy_data_width = get<PORT_BUF_CTL1::DataWidth>(phy_buf),
	    .tbt_io = get<PORT_BUF_CTL1::IoSelectTbt>(phy_buf),
	};
	if (get<DDI_BUF_CTL::TransSelect>(buf))
		lil_log(WARNING, "ptl: port %s uses features that lil does not\n", port_name(port));

	// Without a transcoder on the port, this describes the one that lil would use.
	auto clock_transcoder = state.transcoder.value_or(port_transcoder(port));
	state.clock_phy =
	    get<TRANSCODER_CLK_SEL::Phy>(regs::read<TRANSCODER_CLK_SEL>(mmio, clock_transcoder));
	if (port == Port::A)
		state.edp = read_edp_state(gpu, clock_transcoder);
	if (port == Port::Tc1)
		state.typec = read_typec(mmio);

	if (!state.transcoder)
		return state;

	auto transcoder = *state.transcoder;
	auto pipe = static_cast<regs::Pipe>(std::to_underlying(transcoder));
	if (port == Port::Tc1)
		state.hdmi = read_hdmi(mmio, transcoder);

	state.transcoder_enabled =
	    get<TRANSCODER_CONF::Enable>(regs::read<TRANSCODER_CONF>(mmio, transcoder));

	auto htotal = regs::read<TRANSCODER_HTOTAL>(mmio, transcoder);
	auto hblank = regs::read<TRANSCODER_HBLANK>(mmio, transcoder);
	auto hsync = regs::read<TRANSCODER_HSYNC>(mmio, transcoder);
	auto vtotal = regs::read<TRANSCODER_VTOTAL>(mmio, transcoder);
	auto vblank = regs::read<TRANSCODER_VBLANK>(mmio, transcoder);
	auto vsync = regs::read<TRANSCODER_VSYNC>(mmio, transcoder);
	state.timings = {
	    .htotal = static_cast<uint16_t>(get<TRANSCODER_HTOTAL::Total>(htotal) + 1),
	    .hactive = static_cast<uint16_t>(get<TRANSCODER_HTOTAL::Active>(htotal) + 1),
	    .hblank_start = static_cast<uint16_t>(get<TRANSCODER_HBLANK::Start>(hblank) + 1),
	    .hblank_end = static_cast<uint16_t>(get<TRANSCODER_HBLANK::End>(hblank) + 1),
	    .hsync_start = static_cast<uint16_t>(get<TRANSCODER_HSYNC::Start>(hsync) + 1),
	    .hsync_end = static_cast<uint16_t>(get<TRANSCODER_HSYNC::End>(hsync) + 1),
	    .vtotal = static_cast<uint16_t>(get<TRANSCODER_VTOTAL::Total>(vtotal) + 1),
	    .vactive = static_cast<uint16_t>(get<TRANSCODER_VTOTAL::Active>(vtotal) + 1),
	    .vblank_end = static_cast<uint16_t>(get<TRANSCODER_VBLANK::End>(vblank) + 1),
	    .vsync_start = static_cast<uint16_t>(get<TRANSCODER_VSYNC::Start>(vsync) + 1),
	    .vsync_end = static_cast<uint16_t>(get<TRANSCODER_VSYNC::End>(vsync) + 1),
	};

	auto srcsz = regs::read<SRCSZ>(mmio, pipe);
	state.pipe_width = get<SRCSZ::Width>(srcsz) + 1;
	state.pipe_height = get<SRCSZ::Height>(srcsz) + 1;
	auto misc = regs::read<PIPE_MISC>(mmio, pipe);
	state.pipe_bpc = pipe_misc_bpc(get<PIPE_MISC::Bpc>(misc));

	auto &p = state.pipe;
	p.set_context_latency = get<TRANSCODER_SET_CONTEXT_LATENCY::Lines>(
	    regs::read<TRANSCODER_SET_CONTEXT_LATENCY>(mmio, transcoder)
	);
	p.frame_start_delay =
	    get<TRANSCODER_CHICKEN::FrameStartDelay>(regs::read<TRANSCODER_CHICKEN>(mmio, transcoder))
	    + 1;
	p.pixel_multiplier =
	    get<TRANSCODER_MULT::Multiplier>(regs::read<TRANSCODER_MULT>(mmio, transcoder)) + 1;
	p.min_hblank =
	    get<DP_MIN_HBLANK_CTL::SymbolCycles>(regs::read<DP_MIN_HBLANK_CTL>(mmio, transcoder));

	auto vrr_ctl = regs::read<TRANSCODER_VRR_CTL>(mmio, transcoder);
	auto push = regs::read<TRANSCODER_PUSH>(mmio, transcoder);
	auto vrr_vsync = regs::read<TRANSCODER_VRR_VSYNC>(mmio, transcoder);
	p.vrr = {
	    .enabled = get<TRANSCODER_VRR_CTL::Enable>(vrr_ctl),
	    .flipline_enabled = get<TRANSCODER_VRR_CTL::FlipLineEnable>(vrr_ctl),
	    .guardband = get<TRANSCODER_VRR_CTL::Guardband>(vrr_ctl),
	    .vmin = uint32_t{get<TRANSCODER_VRR_VMIN::Lines>(
	                regs::read<TRANSCODER_VRR_VMIN>(mmio, transcoder)
	            )}
	            + 1,
	    .vmax =
	        get<TRANSCODER_VRR_VMAX::Lines>(regs::read<TRANSCODER_VRR_VMAX>(mmio, transcoder)) + 1,
	    .flipline =
	        get<TRANSCODER_VRR_VMAX::Lines>(regs::read<TRANSCODER_VRR_FLIPLINE>(mmio, transcoder))
	        + 1,
	    .push_enabled = get<TRANSCODER_PUSH::Enable>(push),
	    .push_psr_enabled = get<TRANSCODER_PUSH::PsrPanelReplayEnable>(push),
	    .vsync_start = get<TRANSCODER_VRR_VSYNC::Start>(vrr_vsync),
	    .vsync_end = get<TRANSCODER_VRR_VSYNC::End>(vrr_vsync),
	    .sdp_line =
	        get<EMP_AS_SDP_TL::TransmissionLine>(regs::read<EMP_AS_SDP_TL>(mmio, transcoder)),
	};
	if (get<TRANSCODER_VRR_CTL::IgnoreMaxShift>(vrr_ctl)
	    || get<TRANSCODER_VRR_CTL::DcBalanceAdjustEnable>(vrr_ctl)
	    || get<TRANSCODER_VRR_CTL::CmrrEnable>(vrr_ctl))
		lil_log(WARNING, "ptl: the VRR timing generator uses features that lil does not\n");

	p.dithering = get<PIPE_MISC::DitheringEnable>(misc);
	p.dithering_type = get<PIPE_MISC::DitheringType>(misc);
	p.output_yuv = get<PIPE_MISC::OutputColorspaceYuv>(misc);
	p.hdr_precision = get<PIPE_MISC::HdrModePrecision>(misc);
	p.pixel_rounding_truncate = get<PIPE_MISC::PixelRoundingTruncate>(misc);
	auto chicken = regs::read<PIPE_CHICKEN>(mmio, pipe);
	p.fb_passthrough = get<PIPE_CHICKEN::PixelRoundingTruncateFbPassthrough>(chicken);
	p.alpha_bypass = get<PIPE_CHICKEN::PerPixelAlphaBypass>(chicken);
	auto gamma = regs::read<GAMMA_MODE>(mmio, pipe);
	p.pre_csc_gamma = get<GAMMA_MODE::PreCscGammaEnable>(gamma);
	p.post_csc_gamma = get<GAMMA_MODE::PostCscGammaEnable>(gamma);
	p.gamma_mode = get<GAMMA_MODE::Mode>(gamma);
	auto csc = regs::read<PIPE_CSC_MODE>(mmio, pipe);
	p.csc = get<PIPE_CSC_MODE::CscEnable>(csc);
	p.output_csc = get<PIPE_CSC_MODE::OutputCscEnable>(csc);

	auto mbus = regs::read<PIPE_MBUS_DBOX_CTL>(mmio, pipe);
	state.mbus = {
	    .a = get<PIPE_MBUS_DBOX_CTL::ACredit>(mbus),
	    .b = get<PIPE_MBUS_DBOX_CTL::BCredit>(mbus),
	    .i = get<PIPE_MBUS_DBOX_CTL::ICredit>(mbus),
	    .regulate_b2b = get<PIPE_MBUS_DBOX_CTL::RegulateB2bTransactions>(mbus),
	    .b2b_max = get<PIPE_MBUS_DBOX_CTL::B2bTransactionsMax>(mbus),
	    .b2b_delay = get<PIPE_MBUS_DBOX_CTL::B2bTransactionsDelay>(mbus),
	};

	state.wm.linetime = get<WM_LINETIME::Linetime>(regs::read<WM_LINETIME>(mmio, pipe));
	read_watermarks(mmio, pipe, state);

	auto ctl = regs::read<PLANE_CTL>(mmio, pipe);
	auto pos = regs::read<PLANE_POS>(mmio, pipe);
	auto size = regs::read<PLANE_SIZE>(mmio, pipe);
	auto offset = regs::read<PRI_TILEOFF>(mmio, pipe);
	state.plane = {
	    .enabled = get<PLANE_CTL::Enable>(ctl),
	    .arb_slots = get<PLANE_CTL::ArbSlots>(ctl),
	    .format = get<PLANE_CTL::Format>(ctl),
	    .rgbx_order = get<PLANE_CTL::RgbxOrder>(ctl),
	    .tiling = get<PLANE_CTL::TiledSurface>(ctl),
	    .rotation = get<PLANE_CTL::Rotation>(ctl),
	    .width = static_cast<uint16_t>(get<PLANE_SIZE::Width>(size) + 1),
	    .height = static_cast<uint16_t>(get<PLANE_SIZE::Height>(size) + 1),
	    .x = get<PLANE_POS::X>(pos),
	    .y = get<PLANE_POS::Y>(pos),
	    .offset_x = get<PRI_TILEOFF::StartX>(offset),
	    .offset_y = get<PRI_TILEOFF::StartY>(offset),
	};
	state.plane_gamma_disabled =
	    get<PLANE_COLOR_CTL::PlaneGammaDisable>(regs::read<PLANE_COLOR_CTL>(mmio, pipe));
	// Linear surfaces count the stride in 64 bytes.
	state.plane_stride =
	    uint32_t{get<PRI_STRIDE::StrideUnits>(regs::read<PRI_STRIDE>(mmio, pipe))} * 64;
	state.plane_surface = get<PRI_SURF::BaseAddress>(regs::read<PRI_SURF>(mmio, pipe));

	return state;
}

template HwState read_hw_state(GpuImpl<Generation::PantherLake> *, Port);

void log_display_state(const DisplayState &state) {
	log_power(state.power);
	lil_log(INFO, "ptl: CDCLK %u kHz\n", state.cdclk);
	lil_log(
	    INFO,
	    "ptl: memory latencies %u/%u/%u/%u/%u/%u us, SAGV %u us, IPC %s, package C-state latency "
	    "%u us\n",
	    state.wm_latency[0],
	    state.wm_latency[1],
	    state.wm_latency[2],
	    state.wm_latency[3],
	    state.wm_latency[4],
	    state.wm_latency[5],
	    state.sagv_block_time,
	    state.ipc_enabled ? "enabled" : "disabled",
	    state.pkgc_latency
	);

	const auto &pm = state.pm_demand;
	lil_log(
	    INFO,
	    "ptl: PM demand: voltage index %u, %u pipes, %u PHYs, %u PLLs, CDCLK %u MHz, DDI clock %u "
	    "MHz, QGV bandwidth %u, index %u\n",
	    pm.voltage_index,
	    pm.pipes,
	    pm.phys,
	    pm.plls,
	    pm.cdclk,
	    pm.ddi_clock,
	    state.qgv_bandwidth,
	    state.qgv_index
	);
}

void log_hw_state(const HwState &state) {
	const auto *name = port_name(state.port);
	if (state.edp)
		log_edp_panel(*state.edp);
	if (state.typec)
		log_typec(*state.typec);
	log_pll(state.port, state.pll);

	const auto &buf = state.buffer;
	auto transport = state.edp ? state.edp->transport : TransportConfig{};
	lil_log(
	    INFO,
	    "ptl: port %s %s, D2D %s, %u lanes%s, data width %u; PHY %u lanes%s, data width %u%s; "
	    "transport %s%s%s, training %u; clock of PHY %u\n",
	    name,
	    buf.enabled ? "enabled" : "disabled",
	    buf.d2d ? "enabled" : "disabled",
	    buf.lanes,
	    buf.reversal ? " reversed" : "",
	    buf.data_width,
	    buf.phy_lanes,
	    buf.phy_reversal ? " reversed" : "",
	    buf.phy_data_width,
	    buf.tbt_io ? ", Thunderbolt" : "",
	    transport.enabled ? "enabled" : "disabled",
	    transport.mst ? ", MST" : "",
	    transport.enhanced_framing ? ", enhanced framing" : "",
	    std::to_underlying(transport.training),
	    state.clock_phy
	);

	if (!state.transcoder) {
		lil_log(INFO, "ptl: no transcoder drives port %s\n", name);
		return;
	}

	const auto &t = state.timings;
	lil_log(
	    INFO,
	    "ptl: transcoder %s (%s) drives port %s over %u lanes at %u bpc (pipe %u bpc), "
	    "%s hsync, %s vsync\n",
	    regs::IndexValues<Transcoder>::values[std::to_underlying(*state.transcoder)].name,
	    state.transcoder_enabled ? "enabled" : "disabled",
	    name,
	    state.lanes,
	    state.bpc,
	    state.pipe_bpc,
	    state.hsync_high ? "positive" : "negative",
	    state.vsync_high ? "positive" : "negative"
	);
	lil_log(
	    INFO,
	    "ptl: horizontal %u active, %u total, blank %u-%u, sync %u-%u\n",
	    t.hactive,
	    t.htotal,
	    t.hblank_start,
	    t.hblank_end,
	    t.hsync_start,
	    t.hsync_end
	);
	lil_log(
	    INFO,
	    "ptl: vertical %u active, %u total, blank until %u, sync %u-%u\n",
	    t.vactive,
	    t.vtotal,
	    t.vblank_end,
	    t.vsync_start,
	    t.vsync_end
	);
	lil_log(INFO, "ptl: pipe source %ux%u\n", state.pipe_width, state.pipe_height);

	if (state.edp) {
		const auto &m_n = state.edp->m_n;
		lil_log(
		    INFO,
		    "ptl: link rate %u kHz, data M/N %u/%u, link M/N %u/%u, TU %u\n",
		    state.port_clock,
		    m_n.data_m,
		    m_n.data_n,
		    m_n.link_m,
		    m_n.link_n,
		    m_n.tu
		);
	}
	if (state.hdmi) {
		lil_log(INFO, "ptl: TMDS clock %u kHz\n", state.port_clock);
		log_hdmi(*state.hdmi);
	}

	const auto &pc = state.pipe;
	lil_log(
	    INFO,
	    "ptl: set context latency %u, frame start delay %u, pixel multiplier %u, min hblank %u\n",
	    pc.set_context_latency,
	    pc.frame_start_delay,
	    pc.pixel_multiplier,
	    pc.min_hblank
	);
	const auto &v = pc.vrr;
	lil_log(
	    INFO,
	    "ptl: VRR timing generator %s, flip line %s, guardband %u, vmin %u, vmax %u, flip line %u, "
	    "push %s%s, vsync %u-%u before vtotal, SDP line %u\n",
	    v.enabled ? "enabled" : "disabled",
	    v.flipline_enabled ? "enabled" : "disabled",
	    v.guardband,
	    v.vmin,
	    v.vmax,
	    v.flipline,
	    v.push_enabled ? "enabled" : "disabled",
	    v.push_psr_enabled ? " (also for PSR)" : "",
	    v.vsync_start,
	    v.vsync_end,
	    v.sdp_line
	);
	lil_log(
	    INFO,
	    "ptl: pipe dithering %s (type %u)%s%s%s%s, gamma %s%s mode %u, CSC %s, output CSC %s\n",
	    pc.dithering ? "enabled" : "disabled",
	    pc.dithering_type,
	    pc.output_yuv ? ", YUV output" : "",
	    pc.pixel_rounding_truncate ? ", rounding truncated" : "",
	    pc.fb_passthrough ? ", framebuffer pass-through" : "",
	    pc.alpha_bypass ? ", alpha bypass" : "",
	    pc.pre_csc_gamma ? "pre-CSC" : "",
	    pc.post_csc_gamma ? " post-CSC" : "",
	    pc.gamma_mode,
	    pc.csc ? "enabled" : "disabled",
	    pc.output_csc ? "enabled" : "disabled"
	);
	log_watermarks(state);

	const auto &p = state.plane;
	lil_log(
	    INFO,
	    "ptl: plane 1 %s, %u arbitration slots, format %#x%s, tiling %u, rotation %u, %ux%u at "
	    "%u,%u, offset %u,%u, plane gamma %s\n",
	    p.enabled ? "enabled" : "disabled",
	    p.arb_slots,
	    std::to_underlying(p.format),
	    p.rgbx_order ? " (RGBX order)" : "",
	    std::to_underlying(p.tiling),
	    p.rotation,
	    p.width,
	    p.height,
	    p.x,
	    p.y,
	    p.offset_x,
	    p.offset_y,
	    state.plane_gamma_disabled ? "disabled" : "enabled"
	);
	lil_log(
	    INFO,
	    "ptl: plane 1 surface at %#x, stride %u bytes\n",
	    state.plane_surface,
	    state.plane_stride
	);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
std::expected<ModeConfig, LilError>
compute_config(GpuImpl<G> *gpu, Port port, const LilModeInfo &mode) {
	auto fits = [](int value) { return value > 0 && value <= UINT16_MAX; };
	if (!fits(mode.hactive) || !fits(mode.htotal) || !fits(mode.hsyncStart) || !fits(mode.hsyncEnd)
	    || !fits(mode.vactive) || !fits(mode.vtotal) || !fits(mode.vsyncStart)
	    || !fits(mode.vsyncEnd))
		return std::unexpected(LIL_UNSUPPORTED);

	if (!mode.clock)
		return std::unexpected(LIL_UNSUPPORTED);
	auto pixel_clock = static_cast<uint32_t>(mode.clock);

	// Like Linux, reject what the firmware's CDCLK cannot carry at 2 pixels per clock. Linux:
	// intel_cdclk.c, _intel_pixel_rate_to_cdclk()
	const auto &display = gpu->boot_display;
	if ((pixel_clock + 1) / 2 > display.cdclk)
		return std::unexpected(LIL_UNSUPPORTED);

	// The sync pulses lie within the blanking intervals, which the VRR timing generator's lines
	// before vtotal rely on.
	if (mode.hactive > mode.hsyncStart || mode.hsyncStart > mode.hsyncEnd
	    || mode.hsyncEnd > mode.htotal || mode.vactive > mode.vsyncStart
	    || mode.vsyncStart > mode.vsyncEnd || mode.vsyncEnd > mode.vtotal)
		return std::unexpected(LIL_UNSUPPORTED);

	// The VRR timing generator's vertical blank starts the set context latency after the active
	// area, which needs at least one more line of blank. Linux: intel_display.c,
	// intel_crtc_compute_set_context_latency()
	if (mode.vtotal - mode.vactive - 1 < set_context_latency)
		return std::unexpected(LIL_UNSUPPORTED);

	auto u16 = [](int value) { return static_cast<uint16_t>(value); };
	ModeConfig config;
	config.port = port;
	config.transcoder = port_transcoder(port);
	// lil does not turn off what the firmware lit on another port. Pipe C shares the DBUF slices of
	// pipe B, all of whose blocks lil uses. Linux: skl_watermark.c, adlp_allowed_dbufs
	unsigned needed = 1 << std::to_underlying(config.transcoder);
	if (config.transcoder == Transcoder::B)
		needed |= 1 << std::to_underlying(Transcoder::C);
	const auto &port_state = gpu->port_state(port);
	if (port_state.transcoder_enabled)
		needed &= ~(1 << std::to_underlying(port_state.transcoder));
	if (display.other_transcoders & needed)
		return std::unexpected(LIL_UNSUPPORTED);
	config.clock_phy = trans_clock_phy(port);
	// No borders: blanking spans everything past the active area.
	config.timings = {
	    .htotal = u16(mode.htotal),
	    .hactive = u16(mode.hactive),
	    .hblank_start = u16(mode.hactive),
	    .hblank_end = u16(mode.htotal),
	    .hsync_start = u16(mode.hsyncStart),
	    .hsync_end = u16(mode.hsyncEnd),
	    .vtotal = u16(mode.vtotal),
	    .vactive = u16(mode.vactive),
	    .vblank_end = u16(mode.vtotal),
	    .vsync_start = u16(mode.vsyncStart),
	    .vsync_end = u16(mode.vsyncEnd),
	};
	config.pipe_width = u16(mode.hactive);
	config.pipe_height = u16(mode.vactive);
	config.hsync_high = mode.hsyncPolarity == sync_positive;
	config.vsync_high = mode.vsyncPolarity == sync_positive;
	config.pixel_clock = pixel_clock;

	bool reversal = false;
	DdbRange pipe_ddb;
	switch (port) {
		case Port::A:
			if (auto err = compute_edp_config(gpu, mode, config); err != LIL_SUCCESS)
				return std::unexpected(err);
			reversal = gpu->edp.lane_reversal;
			// The DBUF blocks are those of the pipe that the firmware lit the panel from. With
			// a split MBUS, they count from the start of the pipe's half of the DBUF, so another
			// pipe can have the same ones, if its slices are on.
			pipe_ddb = gpu->boot_state.pipe_ddb;
			break;
		case Port::Tc1:
			reversal = gpu->hdmi.lane_reversal;
			if (auto err = compute_hdmi_config(
			        config, mode, gpu->hdmi_sink ? gpu->hdmi_sink->cta : edid::CtaInfo{}, reversal
			    );
			    err != LIL_SUCCESS)
				return std::unexpected(err);
			// Pipe B's half of the DBUF, which the firmware did not allocate. Linux:
			// skl_watermark.c, mbus_ddb_offset()
			pipe_ddb = {.start = 0, .end = 2048};
			break;
	}

	// Linux: intel_ddi.c, intel_ddi_init_dp_buf_reg() and mtl_port_buf_ctl_program(), for HDMI
	// intel_ddi_enable_hdmi()
	config.buffer = {
	    .enabled = true,
	    .d2d = true,
	    .lanes = config.lanes,
	    .reversal = reversal,
	    .data_width = 0,
	    .phy_lanes = config.lanes,
	    .phy_reversal = reversal,
	    .phy_data_width = 0,
	    .tbt_io = false,
	};

	// Linux: intel_display.c, hsw_configure_cpu_transcoder(), bdw_set_pipe_misc() and
	// icl_set_pipe_chicken(); intel_color.c, icl_gamma_mode() and icl_csc_mode()
	auto &p = config.pipe;
	p.set_context_latency = set_context_latency;
	p.frame_start_delay = 1;
	p.pixel_multiplier = 1;
	p.dithering = config.bpc == 6;
	// Plane 1 is the only plane that lil uses.
	p.hdr_precision = true;
	p.pixel_rounding_truncate = true;
	p.fb_passthrough = true;
	p.alpha_bypass = true;

	// Linux: skl_watermark.c, pipe_mbus_dbox_ctl()
	config.mbus = {
	    .a = static_cast<uint8_t>(display.power.mbus_joined ? 12 : 8),
	    .b = 10,
	    .i = 2,
	    .regulate_b2b = true,
	    .b2b_max = 16,
	    .b2b_delay = 1,
	};

	// A fixed refresh rate: every frame is vtotal lines. The guardband reaches back to the start
	// of vertical blank, as Linux's guardband for HDMI does; for DisplayPort Linux uses a shorter
	// one that it derives from the prefill. Linux: intel_vrr.c, intel_vrr_compute_config(),
	// intel_vrr_compute_guardband() and intel_vrr_set_transcoder_timings()
	auto vtotal = static_cast<uint32_t>(mode.vtotal);
	p.vrr = {
	    .enabled = true,
	    .flipline_enabled = true,
	    .guardband = u16(mode.vtotal - mode.vactive - set_context_latency),
	    .vmin = vtotal,
	    .vmax = vtotal,
	    .flipline = vtotal,
	    .push_enabled = true,
	    .push_psr_enabled = true,
	    .vsync_start = u16(mode.vtotal - mode.vsyncStart),
	    .vsync_end = u16(mode.vtotal - mode.vsyncEnd),
	    .sdp_line = u16(mode.vtotal - mode.vsyncStart),
	};
	config.plane = {
	    .enabled = true,
	    .arb_slots = 0,
	    .format = PLANE_CTL::PixelFormat::Xrgb8888,
	    .rgbx_order = false,
	    .tiling = PLANE_CTL::Tiling::Linear,
	    .rotation = 0,
	    .width = u16(mode.hactive),
	    .height = u16(mode.vactive),
	};

	auto wm = compute_watermarks(config, display, pipe_ddb);
	if (!wm)
		return std::unexpected(LIL_UNSUPPORTED);
	config.wm = *wm;
	return config;
}

template std::expected<ModeConfig, LilError>
compute_config(GpuImpl<Generation::PantherLake> *, Port, const LilModeInfo &);

template <Generation G>
    requires GenIn<G, regs::PTL>
ActiveConfigs active_configs(const GpuImpl<G> *gpu) {
	ActiveConfigs active{};
	for (size_t i = 0; i < gpu->pipes.size(); i++) {
		if (gpu->pipes[i].config)
			active[i] = &*gpu->pipes[i].config;
	}
	return active;
}

template ActiveConfigs active_configs(const GpuImpl<Generation::PantherLake> *);

DisplayConfig compute_display_config(const DisplayState &boot, const ActiveConfigs &active) {
	// The longest line time counts, to a multiple of which the latency is rounded up. Linux:
	// skl_watermark.c, intel_program_dpkgc_latency()
	uint16_t linetime = 0;
	for (const auto *config : active) {
		if (config)
			linetime = std::max(linetime, config->wm.linetime);
	}
	uint16_t pkgc_latency = compute_pkgc_latency(boot, linetime);
	// The firmware's limit also covers the transcoders that it left running.
	if (boot.other_transcoders)
		pkgc_latency = std::min(pkgc_latency, boot.pkgc_latency);
	return {
	    .pm_demand = compute_pm_demand(boot, active),
	    .pkgc_latency = pkgc_latency,
	};
}

bool verify(const ModeConfig &config, const HwState &state) {
	if (!state.transcoder) {
		lil_log(WARNING, "ptl: verify: no transcoder drives port %s\n", port_name(state.port));
		return false;
	}

	bool same = true;
	auto check = [&](const char *name, unsigned computed, unsigned actual) {
		if (computed == actual)
			return;
		lil_log(WARNING, "ptl: verify: %s is %u instead of %u\n", name, actual, computed);
		same = false;
	};

	check(
	    "transcoder", std::to_underlying(config.transcoder), std::to_underlying(*state.transcoder)
	);
	check("transcoder enable", true, state.transcoder_enabled);

	const auto &c = config.timings;
	const auto &t = state.timings;
	check("htotal", c.htotal, t.htotal);
	check("hactive", c.hactive, t.hactive);
	check("hblank start", c.hblank_start, t.hblank_start);
	check("hblank end", c.hblank_end, t.hblank_end);
	check("hsync start", c.hsync_start, t.hsync_start);
	check("hsync end", c.hsync_end, t.hsync_end);
	check("vtotal", c.vtotal, t.vtotal);
	check("vactive", c.vactive, t.vactive);
	check("vblank end", c.vblank_end, t.vblank_end);
	check("vsync start", c.vsync_start, t.vsync_start);
	check("vsync end", c.vsync_end, t.vsync_end);
	check("pipe width", config.pipe_width, state.pipe_width);
	check("pipe height", config.pipe_height, state.pipe_height);
	check("hsync high", config.hsync_high, state.hsync_high);
	check("vsync high", config.vsync_high, state.vsync_high);
	const auto &cbuf = config.buffer;
	const auto &sbuf = state.buffer;
	check("port enable", cbuf.enabled, sbuf.enabled);
	check("D2D link enable", cbuf.d2d, sbuf.d2d);
	check("port width", cbuf.lanes, sbuf.lanes);
	check("port reversal", cbuf.reversal, sbuf.reversal);
	check("port data width", cbuf.data_width, sbuf.data_width);
	check("PHY width", cbuf.phy_lanes, sbuf.phy_lanes);
	check("PHY reversal", cbuf.phy_reversal, sbuf.phy_reversal);
	check("PHY data width", cbuf.phy_data_width, sbuf.phy_data_width);
	check("Thunderbolt IO", cbuf.tbt_io, sbuf.tbt_io);
	check("transcoder clock", config.clock_phy, state.clock_phy);
	check("lanes", config.lanes, state.lanes);
	check("port clock", config.port_clock, state.port_clock);
	if (state.typec && !verify_typec(*state.typec))
		same = false;
	if (!verify_pll(config.pll, state.pll))
		same = false;
	if (config.hdmi && state.hdmi && !verify_hdmi(*config.hdmi, *state.hdmi))
		same = false;
	check("port bpc", config.bpc, state.bpc);
	check("pipe bpc", config.bpc, state.pipe_bpc);

	const auto &cfg = config.pipe;
	const auto &hw = state.pipe;
	check("set context latency", cfg.set_context_latency, hw.set_context_latency);
	check("frame start delay", cfg.frame_start_delay, hw.frame_start_delay);
	check("pixel multiplier", cfg.pixel_multiplier, hw.pixel_multiplier);
	check("min hblank", cfg.min_hblank, hw.min_hblank);
	check("VRR enable", cfg.vrr.enabled, hw.vrr.enabled);
	check("VRR flip line enable", cfg.vrr.flipline_enabled, hw.vrr.flipline_enabled);
	check("VRR guardband", cfg.vrr.guardband, hw.vrr.guardband);
	check("VRR vmin", cfg.vrr.vmin, hw.vrr.vmin);
	check("VRR vmax", cfg.vrr.vmax, hw.vrr.vmax);
	check("VRR flip line", cfg.vrr.flipline, hw.vrr.flipline);
	check("push enable", cfg.vrr.push_enabled, hw.vrr.push_enabled);
	check("push PSR enable", cfg.vrr.push_psr_enabled, hw.vrr.push_psr_enabled);
	check("VRR vsync start", cfg.vrr.vsync_start, hw.vrr.vsync_start);
	check("VRR vsync end", cfg.vrr.vsync_end, hw.vrr.vsync_end);
	check("SDP line", cfg.vrr.sdp_line, hw.vrr.sdp_line);
	check("dithering", cfg.dithering, hw.dithering);
	check("dithering type", cfg.dithering_type, hw.dithering_type);
	check("YUV output", cfg.output_yuv, hw.output_yuv);
	check("HDR mode precision", cfg.hdr_precision, hw.hdr_precision);
	check("pixel rounding truncate", cfg.pixel_rounding_truncate, hw.pixel_rounding_truncate);
	check("framebuffer pass-through", cfg.fb_passthrough, hw.fb_passthrough);
	check("alpha bypass", cfg.alpha_bypass, hw.alpha_bypass);
	check("pre-CSC gamma", cfg.pre_csc_gamma, hw.pre_csc_gamma);
	check("post-CSC gamma", cfg.post_csc_gamma, hw.post_csc_gamma);
	check("gamma mode", cfg.gamma_mode, hw.gamma_mode);
	check("CSC", cfg.csc, hw.csc);
	check("output CSC", cfg.output_csc, hw.output_csc);
	check("MBUS A credits", config.mbus.a, state.mbus.a);
	check("MBUS B credits", config.mbus.b, state.mbus.b);
	check("MBUS I credits", config.mbus.i, state.mbus.i);
	check("MBUS transaction regulation", config.mbus.regulate_b2b, state.mbus.regulate_b2b);
	check("MBUS transaction maximum", config.mbus.b2b_max, state.mbus.b2b_max);
	check("MBUS transaction delay", config.mbus.b2b_delay, state.mbus.b2b_delay);
	if (!verify_watermarks(config.wm, state.wm))
		same = false;

	const auto &cp = config.plane;
	const auto &sp = state.plane;
	check("plane enable", cp.enabled, sp.enabled);
	check("plane arbitration slots", cp.arb_slots, sp.arb_slots);
	check("plane format", std::to_underlying(cp.format), std::to_underlying(sp.format));
	check("plane RGBX order", cp.rgbx_order, sp.rgbx_order);
	check("plane tiling", std::to_underlying(cp.tiling), std::to_underlying(sp.tiling));
	check("plane rotation", cp.rotation, sp.rotation);
	check("plane width", cp.width, sp.width);
	check("plane height", cp.height, sp.height);
	check("plane x", cp.x, sp.x);
	check("plane y", cp.y, sp.y);
	check("plane offset x", cp.offset_x, sp.offset_x);
	check("plane offset y", cp.offset_y, sp.offset_y);

	if (config.edp && state.edp) {
		const auto &cedp = *config.edp;
		const auto &sedp = *state.edp;
		const auto &ctp = cedp.transport;
		const auto &stp = sedp.transport;
		check("transport enable", ctp.enabled, stp.enabled);
		check("transport MST", ctp.mst, stp.mst);
		check("enhanced framing", ctp.enhanced_framing, stp.enhanced_framing);
		check(
		    "training pattern", std::to_underlying(ctp.training), std::to_underlying(stp.training)
		);
		check("TU size", cedp.m_n.tu, sedp.m_n.tu);
		check("data M", cedp.m_n.data_m, sedp.m_n.data_m);
		check("data N", cedp.m_n.data_n, sedp.m_n.data_n);
		check("link M", cedp.m_n.link_m, sedp.m_n.link_m);
		check("link N", cedp.m_n.link_n, sedp.m_n.link_n);

		const auto &cpp = cedp.panel_power;
		const auto &spp = sedp.panel_power;
		check(
		    "panel power controller",
		    std::to_underlying(cpp.controller),
		    std::to_underlying(spp.controller)
		);
		check("panel power", cpp.on, spp.on);
		check("panel power target", cpp.target_on, spp.target_on);
		check("panel VDD override", cpp.force_vdd, spp.force_vdd);
		check("panel power down on reset", cpp.power_down_on_reset, spp.power_down_on_reset);
		check("backlight enable", cpp.backlight, spp.backlight);
		check("panel power up delay", cpp.delays.power_up, spp.delays.power_up);
		check("panel backlight on delay", cpp.delays.backlight_on, spp.delays.backlight_on);
		check("panel backlight off delay", cpp.delays.backlight_off, spp.delays.backlight_off);
		check("panel power down delay", cpp.delays.power_down, spp.delays.power_down);
		check("panel power cycle delay", cpp.delays.power_cycle, spp.delays.power_cycle);

		if (cedp.backlight) {
			const auto &cb = *cedp.backlight;
			const auto &sb = sedp.backlight;
			check(
			    "backlight controller",
			    std::to_underlying(cb.controller),
			    std::to_underlying(sb.controller)
			);
			check("backlight PWM enable", cb.pwm_enabled, sb.pwm_enabled);
			check("backlight PWM polarity", cb.polarity, sb.polarity);
			check("backlight PWM period", cb.period, sb.period);
		}
	}
	return same;
}

bool verify_display(const DisplayConfig &config, const DisplayState &state) {
	bool same = true;
	auto check = [&](const char *name, unsigned computed, unsigned actual) {
		if (computed == actual)
			return;
		lil_log(WARNING, "ptl: verify: %s is %u instead of %u\n", name, actual, computed);
		same = false;
	};
	const auto &cpm = config.pm_demand;
	const auto &spm = state.pm_demand;
	check("PM demand voltage index", cpm.voltage_index, spm.voltage_index);
	check("PM demand pipes", cpm.pipes, spm.pipes);
	check("PM demand PHYs", cpm.phys, spm.phys);
	check("PM demand PLLs", cpm.plls, spm.plls);
	check("PM demand CDCLK", cpm.cdclk, spm.cdclk);
	check("PM demand DDI clock", cpm.ddi_clock, spm.ddi_clock);
	check("package C-state latency", config.pkgc_latency, state.pkgc_latency);
	return same;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void verify_modeset(GpuImpl<G> *gpu, const ModeConfig &config) {
	verify(config, read_hw_state(gpu, config.port));
	verify_display(
	    compute_display_config(gpu->boot_display, active_configs(gpu)), read_display_state(gpu)
	);
}

template void verify_modeset(GpuImpl<Generation::PantherLake> *, const ModeConfig &);

} // namespace ptl
