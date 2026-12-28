#include <lil/imports.h>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;
using regs::get;
using regs::Transcoder;

namespace {

// Linux: intel_display.c, intel_wait_for_pipe_off(); intel_vrr.c, intel_vrr_tg_disable()
constexpr uint64_t transcoder_off_timeout_us = 100'000;
constexpr uint64_t vrr_off_timeout_us = 1'000'000;

TRANSCODER_DDI_FUNC_CTL::BitsPerColor trans_ddi_bpc(uint8_t bpc) {
	switch (bpc) {
		case 6:
			return TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Six;
		case 10:
			return TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Ten;
		case 12:
			return TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Twelve;
		default:
			return TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Eight;
	}
}

PIPE_MISC::BitsPerColor pipe_misc_bpc(uint8_t bpc) {
	switch (bpc) {
		case 6:
			return PIPE_MISC::BitsPerColor::Six;
		case 10:
			return PIPE_MISC::BitsPerColor::Ten;
		case 12:
			return PIPE_MISC::BitsPerColor::Twelve;
		default:
			return PIPE_MISC::BitsPerColor::Eight;
	}
}

template <Generation G>
void write_m_n(regs::Mmio<G> mmio, Transcoder transcoder, const ptl::LinkMN &m_n) {
	// Linux: intel_display.c, intel_set_m_n()
	regs::write<TRANSCODER_DATA_M1>(
	    mmio,
	    transcoder,
	    PIPE_DATA_M1::TuSize{static_cast<uint8_t>(m_n.tu - 1)},
	    PIPE_DATA_M1::DataM{m_n.data_m}
	);
	regs::write<TRANSCODER_DATA_N1>(mmio, transcoder, PIPE_DATA_N1::DataN{m_n.data_n});
	regs::write<TRANSCODER_LINK_M1>(mmio, transcoder, PIPE_LINK_M1::LinkM{m_n.link_m});
	// Written last, as it arms the other three.
	regs::write<TRANSCODER_LINK_N1>(mmio, transcoder, PIPE_LINK_N1::LinkN{m_n.link_n});
}

template <Generation G>
void write_timings(regs::Mmio<G> mmio, Transcoder transcoder, const ptl::ModeConfig &config) {
	// Linux: intel_display.c, intel_set_transcoder_timings()
	const auto &t = config.timings;
	auto minus1 = [](uint16_t value) { return static_cast<uint16_t>(value - 1); };
	regs::write<TRANSCODER_SET_CONTEXT_LATENCY>(
	    mmio, transcoder, TRANSCODER_SET_CONTEXT_LATENCY::Lines{config.pipe.set_context_latency}
	);
	regs::write<TRANSCODER_VSYNCSHIFT>(mmio, transcoder, TRANSCODER_VSYNCSHIFT::Shift{0});
	regs::write<TRANSCODER_HTOTAL>(
	    mmio,
	    transcoder,
	    TRANSCODER_HTOTAL::Total{minus1(t.htotal)},
	    TRANSCODER_HTOTAL::Active{minus1(t.hactive)}
	);
	regs::write<TRANSCODER_HBLANK>(
	    mmio,
	    transcoder,
	    TRANSCODER_HBLANK::End{minus1(t.hblank_end)},
	    TRANSCODER_HBLANK::Start{minus1(t.hblank_start)}
	);
	regs::write<TRANSCODER_HSYNC>(
	    mmio,
	    transcoder,
	    TRANSCODER_HBLANK::End{minus1(t.hsync_end)},
	    TRANSCODER_HBLANK::Start{minus1(t.hsync_start)}
	);
	// The hardware ignores the start of vertical blank; Linux writes 0 (a start of 1, minus 1).
	regs::write<TRANSCODER_VBLANK>(
	    mmio, transcoder, TRANSCODER_HBLANK::End{minus1(t.vblank_end)}, TRANSCODER_HBLANK::Start{0}
	);
	regs::write<TRANSCODER_VSYNC>(
	    mmio,
	    transcoder,
	    TRANSCODER_HBLANK::End{minus1(t.vsync_end)},
	    TRANSCODER_HBLANK::Start{minus1(t.vsync_start)}
	);
	regs::write<TRANSCODER_VTOTAL>(
	    mmio,
	    transcoder,
	    TRANSCODER_HTOTAL::Total{minus1(t.vtotal)},
	    TRANSCODER_HTOTAL::Active{minus1(t.vactive)}
	);
	regs::write<DP_MIN_HBLANK_CTL>(
	    mmio, transcoder, DP_MIN_HBLANK_CTL::SymbolCycles{config.pipe.min_hblank}
	);
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void write_ddi_func(regs::Mmio<G> mmio, const ModeConfig &config, bool enable) {
	// Linux: intel_ddi.c, intel_ddi_transcoder_func_reg_val_get(). The bits for HDMI's scrambling
	// and high character rate stay 0, which only TMDS clocks above 340 MHz need; Linux also
	// scrambles below if the sink supports it.
	regs::write<TRANSCODER_DDI_FUNC_CTL>(
	    mmio,
	    config.transcoder,
	    TRANSCODER_DDI_FUNC_CTL::Enable{enable},
	    TRANSCODER_DDI_FUNC_CTL::Port{trans_ddi_port(config.port)},
	    TRANSCODER_DDI_FUNC_CTL::ModeSelect{
	        config.hdmi ? config.hdmi->mode : TRANSCODER_DDI_FUNC_CTL::Mode::DpSst
	    },
	    TRANSCODER_DDI_FUNC_CTL::Bpc{trans_ddi_bpc(config.bpc)},
	    TRANSCODER_DDI_FUNC_CTL::VsyncHigh{config.vsync_high},
	    TRANSCODER_DDI_FUNC_CTL::HsyncHigh{config.hsync_high},
	    TRANSCODER_DDI_FUNC_CTL::PortWidth{static_cast<uint8_t>(config.lanes - 1)}
	);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_pipe(GpuImpl<G> *gpu, const ModeConfig &config) {
	auto mmio = gpu->mmio();
	auto transcoder = config.transcoder;
	auto pipe = static_cast<regs::Pipe>(std::to_underlying(transcoder));
	const auto &p = config.pipe;

	// Linux: intel_display.c, hsw_crtc_enable(), with the port and its link as they are.
	regs::write<SRCSZ>(
	    mmio,
	    pipe,
	    SRCSZ::Width{static_cast<uint16_t>(config.pipe_width - 1)},
	    SRCSZ::Height{static_cast<uint16_t>(config.pipe_height - 1)}
	);
	regs::write<PIPE_MISC>(
	    mmio,
	    pipe,
	    PIPE_MISC::HdrModePrecision{p.hdr_precision},
	    PIPE_MISC::OutputColorspaceYuv{p.output_yuv},
	    PIPE_MISC::PixelRoundingTruncate{p.pixel_rounding_truncate},
	    PIPE_MISC::Bpc{pipe_misc_bpc(config.bpc)},
	    PIPE_MISC::DitheringEnable{p.dithering},
	    PIPE_MISC::DitheringType{p.dithering_type}
	);

	// Linux: intel_display.c, hsw_configure_cpu_transcoder()
	if (config.edp)
		write_m_n(mmio, transcoder, config.edp->m_n);
	write_timings(mmio, transcoder, config);
	regs::write<TRANSCODER_MULT>(
	    mmio, transcoder, TRANSCODER_MULT::Multiplier{static_cast<uint8_t>(p.pixel_multiplier - 1)}
	);
	regs::modify<TRANSCODER_CHICKEN>(
	    mmio,
	    transcoder,
	    TRANSCODER_CHICKEN::FrameStartDelay{static_cast<uint8_t>(p.frame_start_delay - 1)}
	);
	regs::write<TRANSCODER_CONF>(mmio, transcoder, regs::Value<TRANSCODER_CONF, G>{});

	// Linux: intel_color.c, icl_color_commit_arm(); intel_display.c, hsw_set_linetime_wm() and
	// icl_set_pipe_chicken()
	regs::write<GAMMA_MODE>(
	    mmio,
	    pipe,
	    GAMMA_MODE::PreCscGammaEnable{p.pre_csc_gamma},
	    GAMMA_MODE::PostCscGammaEnable{p.post_csc_gamma},
	    GAMMA_MODE::Mode{p.gamma_mode}
	);
	regs::write<PIPE_CSC_MODE>(
	    mmio, pipe, PIPE_CSC_MODE::CscEnable{p.csc}, PIPE_CSC_MODE::OutputCscEnable{p.output_csc}
	);
	regs::write<WM_LINETIME>(mmio, pipe, WM_LINETIME::Linetime{config.wm.linetime});
	regs::modify<PIPE_CHICKEN>(
	    mmio,
	    pipe,
	    PIPE_CHICKEN::PixelRoundingTruncateFbPassthrough{p.fb_passthrough},
	    PIPE_CHICKEN::PerPixelAlphaBypass{p.alpha_bypass}
	);
	write_watermarks(mmio, pipe, config.wm);

	// Linux: intel_ddi.c, intel_ddi_enable() and intel_ddi_enable_transcoder_func()
	regs::write<TRANSCODER_DDI_FUNC_CTL2>(
	    mmio, transcoder, regs::Value<TRANSCODER_DDI_FUNC_CTL2, G>{}
	);
	write_ddi_func(mmio, config, true);

	// The VRR timing generator, after TRANSCODER_DDI_FUNC_CTL and before TRANSCODER_CONF. Linux:
	// intel_vrr.c, intel_vrr_transcoder_enable(), intel_vrr_set_transcoder_timings() and
	// intel_vrr_tg_enable()
	const auto &v = p.vrr;
	regs::write<TRANSCODER_VRR_VMIN>(
	    mmio, transcoder, TRANSCODER_VRR_VMIN::Lines{static_cast<uint16_t>(v.vmin - 1)}
	);
	regs::write<TRANSCODER_VRR_VMAX>(mmio, transcoder, TRANSCODER_VRR_VMAX::Lines{v.vmax - 1});
	regs::write<TRANSCODER_VRR_FLIPLINE>(
	    mmio, transcoder, TRANSCODER_VRR_VMAX::Lines{v.flipline - 1}
	);
	regs::write<TRANSCODER_VRR_VSYNC>(
	    mmio,
	    transcoder,
	    TRANSCODER_VRR_VSYNC::End{v.vsync_end},
	    TRANSCODER_VRR_VSYNC::Start{v.vsync_start}
	);
	regs::write<EMP_AS_SDP_TL>(mmio, transcoder, EMP_AS_SDP_TL::TransmissionLine{v.sdp_line});
	regs::write<TRANSCODER_PUSH>(
	    mmio,
	    transcoder,
	    TRANSCODER_PUSH::Enable{v.push_enabled},
	    TRANSCODER_PUSH::PsrPanelReplayEnable{v.push_psr_enabled}
	);
	regs::write<TRANSCODER_VRR_CTL>(
	    mmio,
	    transcoder,
	    TRANSCODER_VRR_CTL::Enable{v.enabled},
	    TRANSCODER_VRR_CTL::FlipLineEnable{v.flipline_enabled},
	    TRANSCODER_VRR_CTL::Guardband{v.guardband}
	);

	// Linux: intel_display.c, intel_enable_transcoder()
	regs::modify<TRANSCODER_CHICKEN>(mmio, transcoder, TRANSCODER_CHICKEN::DscInsertSfAtEol{false});
	regs::modify<TRANSCODER_CONF>(mmio, transcoder, TRANSCODER_CONF::Enable{true});
	if (!ptl::wait_for(transcoder_off_timeout_us, [&] {
		    return get<TRANSCODER_CONF::State>(regs::read<TRANSCODER_CONF>(mmio, transcoder));
	    }))
		lil_log(WARNING, "ptl: transcoder %u does not start\n", std::to_underlying(transcoder));
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_pipe(GpuImpl<G> *gpu, Transcoder transcoder) {
	auto mmio = gpu->mmio();

	// Linux: intel_ddi.c, intel_ddi_post_disable_hdmi_or_sst(), up to the port; intel_display.c,
	// intel_disable_transcoder()
	if (get<TRANSCODER_CONF::Enable>(regs::read<TRANSCODER_CONF>(mmio, transcoder))) {
		regs::modify<TRANSCODER_CONF>(mmio, transcoder, TRANSCODER_CONF::Enable{false});
		regs::modify<TRANSCODER_CHICKEN>(
		    mmio, transcoder, TRANSCODER_CHICKEN::FecStallDisable{false}
		);
		if (!ptl::wait_for(transcoder_off_timeout_us, [&] {
			    return !get<TRANSCODER_CONF::State>(regs::read<TRANSCODER_CONF>(mmio, transcoder));
		    }))
			lil_log(WARNING, "ptl: transcoder %u does not stop\n", std::to_underlying(transcoder));
	}

	// Linux: intel_vrr.c, intel_vrr_transcoder_disable() and intel_vrr_tg_disable()
	if (get<TRANSCODER_VRR_CTL::Enable>(regs::read<TRANSCODER_VRR_CTL>(mmio, transcoder))) {
		regs::modify<TRANSCODER_VRR_CTL>(mmio, transcoder, TRANSCODER_VRR_CTL::Enable{false});
		if (!ptl::wait_for(vrr_off_timeout_us, [&] {
			    return !get<TRANSCODER_VRR_STATUS::EnableLive>(
			        regs::read<TRANSCODER_VRR_STATUS>(mmio, transcoder)
			    );
		    }))
			lil_log(WARNING, "ptl: the VRR timing generator does not stop\n");
		regs::modify<TRANSCODER_PUSH>(mmio, transcoder, TRANSCODER_PUSH::Enable{false});
	}

	// Linux: intel_ddi.c, intel_ddi_disable_transcoder_func(), which also deselects the port
	regs::write<TRANSCODER_DDI_FUNC_CTL2>(
	    mmio, transcoder, regs::Value<TRANSCODER_DDI_FUNC_CTL2, G>{}
	);
	regs::modify<TRANSCODER_DDI_FUNC_CTL>(
	    mmio,
	    transcoder,
	    TRANSCODER_DDI_FUNC_CTL::Enable{false},
	    TRANSCODER_DDI_FUNC_CTL::Port{0},
	    TRANSCODER_DDI_FUNC_CTL::ModeSelect{TRANSCODER_DDI_FUNC_CTL::Mode::Hdmi}
	);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void write_pkgc_latency(GpuImpl<G> *gpu) {
	// Linux: skl_watermark.c, intel_program_dpkgc_latency()
	auto config = compute_display_config(gpu->boot_display, active_configs(gpu));
	regs::write<LNL_PKG_C_LATENCY>(gpu->mmio(), LNL_PKG_C_LATENCY::Latency{config.pkgc_latency});
}

template void write_ddi_func(regs::Mmio<Generation::PantherLake>, const ModeConfig &, bool);
template void enable_pipe(GpuImpl<Generation::PantherLake> *, const ModeConfig &);
template void disable_pipe(GpuImpl<Generation::PantherLake> *, Transcoder);
template void write_pkgc_latency(GpuImpl<Generation::PantherLake> *);

} // namespace ptl
