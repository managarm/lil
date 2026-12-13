#include <array>
#include <lil/imports.h>
#include <optional>
#include <stdbool.h>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/pch_display.hpp"
#include "src/gpu.hpp"
#include "src/ivy_bridge/digital-port.hpp"
#include "src/ivy_bridge/dp.hpp"
#include "src/ivy_bridge/ivb.hpp"

using namespace regs::cpu;
using namespace regs::pch;

typedef struct PllParams {
	int n, m1, m2, p1, p2;
} PllParams;

static int compute_m(PllParams params) { return 5 * (params.m1 + 2) + (params.m2 + 2); }

static int compute_p(PllParams params) { return params.p1 * params.p2; }

// The VCO and dot clocks, rounded to the nearest kHz.
static Hertz<Prefix::Kilo> compute_vco(PllParams params, Hertz<Prefix::Kilo> refclock) {
	auto m = static_cast<uint32_t>(compute_m(params));
	auto n = static_cast<uint32_t>(params.n + 2);
	return Hertz<Prefix::Kilo>{(refclock.kHz() * m + n / 2) / n};
}

static Hertz<Prefix::Kilo> compute_dot(PllParams params, Hertz<Prefix::Kilo> refclock) {
	auto p = static_cast<uint32_t>(compute_p(params));
	return Hertz<Prefix::Kilo>{(compute_vco(params, refclock).kHz() + p / 2) / p};
}

// PllLilLimits counts clocks in kHz.
static Hertz<Prefix::Kilo> limit_clock(int khz) {
	lil_assert(khz >= 0);
	return Hertz<Prefix::Kilo>{static_cast<uint32_t>(khz)};
}

static bool clock_within(Hertz<Prefix::Kilo> clock, LilMinMax limits) {
	return clock >= limit_clock(limits.min) && clock <= limit_clock(limits.max);
}

static bool check_params(PllParams params, Hertz<Prefix::Kilo> refclock, PllLilLimits limits) {
	if (params.n < limits.n.min || params.n > limits.n.max)
		return false;
	if (params.m1 < limits.m1.min || params.m1 > limits.m1.max)
		return false;
	if (params.m2 < limits.m2.min || params.m2 > limits.m2.max)
		return false;
	if (params.p1 < limits.p1.min || params.p1 > limits.p1.max)
		return false;

	if (params.m1 <= params.m2)
		return false;

	int m = compute_m(params);
	int p = compute_p(params);

	if (m < limits.m.min || m > limits.m.max)
		return false;
	if (p < limits.p.min || p > limits.p.max)
		return false;

	return clock_within(compute_dot(params, refclock), limits.dot)
	       && clock_within(compute_vco(params, refclock), limits.vco);
}

// PCH DPLL reference: the 120 MHz SSC output for LVDS panels that use SSC, and the 120 MHz
// non-spread output otherwise (see program_dref()).
static constexpr Hertz<Prefix::Kilo> PCH_DPLL_REFCLK = 120_MHz;

/*
 * Returns the closest set of divisors for the desired target clock with the given
 * refclk, or FALSE.  The returned values represent the clock equation:
 * reflck * (5 * (m1 + 2) + (m2 + 2)) / (n + 2) / p1 / p2.
 * n, m1 and m2 are register encodings; p1 and p2 are the actual dividers.
 */
static bool find_params(const PllLilLimits *limits, const LilModeInfo *mode, PllParams *params) {
	bool found = false;
	Hertz<Prefix::Kilo> target{mode->clock};
	/* approximately equals target * 0.00585 */
	Hertz<Prefix::Kilo> best_err = target / 256 + target / 512 + 1_kHz;
	int p2 = target <= limit_clock(limits->p2.dot_limit) ? limits->p2.slow : limits->p2.fast;

	for (int n = limits->n.min; n <= limits->n.max; ++n) {
		for (int m1 = limits->m1.max; m1 >= limits->m1.min; --m1) {
			for (int m2 = limits->m2.max; m2 >= limits->m2.min; --m2) {
				for (int p1 = limits->p1.max; p1 >= limits->p1.min; --p1) {
					// n, m1, m2, p1, p2;
					PllParams clock = {n, m1, m2, p1, p2};
					if (!check_params(clock, PCH_DPLL_REFCLK, *limits)) {
						continue;
					}
					Hertz<Prefix::Kilo> error =
					    abs_diff(compute_dot(clock, PCH_DPLL_REFCLK), target);
					if (error < best_err) {
						*params = clock;
						best_err = error;
						found = true;
					}
				}
			}
		}
	}
	return found;
}

// The DPLL_FP0 and DPLL_FP1 value of the divisors.
template <Generation G>
uint32_t pch_fp_value(PllParams params) {
	using regs::pch::DPLL_FP0;
	auto value = regs::Value<DPLL_FP0, G>{}.set(
	    DPLL_FP0::N{static_cast<uint8_t>(params.n)},
	    DPLL_FP0::M1{static_cast<uint8_t>(params.m1)},
	    DPLL_FP0::M2{static_cast<uint8_t>(params.m2)}
	);
	// The M/N ratio below which HDMI and single channel LVDS with the 120 MHz reference need CB
	// tuning.
	if (compute_m(params) < 21 * (params.n + 2))
		value.set(DPLL_FP0::CbTuning{DPLL_FP0::CbTune::On});
	return value.raw();
}

// The DPLL_CTL value of the divisors, without the VCO enable bit. LVDS panels may take the SSC
// reference.
template <Generation G>
uint32_t pch_dpll_value(PllParams params, LilConnectorType type, bool ssc = false) {
	using regs::pch::DPLL_CTL;
	auto p1 = static_cast<uint8_t>(1u << (params.p1 - 1));
	auto value = regs::Value<DPLL_CTL, G>{}.set(DPLL_CTL::Fp0P1{p1}, DPLL_CTL::Fp1P1{p1});
	if (type == LVDS) {
		value.set(
		    DPLL_CTL::ModeSelect{DPLL_CTL::Mode::Lvds},
		    DPLL_CTL::P2{
		        params.p2 == 7 ? DPLL_CTL::P2Divider::Div7Or5 : DPLL_CTL::P2Divider::Div14Or10
		    }
		);
		if (ssc)
			value.set(DPLL_CTL::ReferenceInput{DPLL_CTL::Reference::Ssc});
	} else {
		// The reference is DREFCLK and the HDMI multiplier 1x, both 0.
		value.set(
		    DPLL_CTL::HighSpeedIoClock{true},
		    DPLL_CTL::ModeSelect{DPLL_CTL::Mode::NonLvds},
		    DPLL_CTL::P2{
		        params.p2 == 5 ? DPLL_CTL::P2Divider::Div7Or5 : DPLL_CTL::P2Divider::Div14Or10
		    }
		);
	}
	return value.raw();
}

// The PIPECONF and FDI_RX_CTL encoding of the bits per color.
static uint32_t bpc_value(uint32_t bpc) {
	switch (bpc) {
		case 6:
			return 0b010;
		case 8:
			return 0b000;
	}
	lil_panic("ivb: unsupported bpc");
}

// FDI runs at 2.7 GHz per lane, 270 MHz in symbols of 8 bits.
static constexpr Hertz<Prefix::Kilo> fdi_link_clock = 270_MHz;
static constexpr uint32_t fdi_max_lanes = 4;

// The FDI lanes needed for the pixel clock at bpp, with 5% headroom for spread spectrum.
static uint32_t fdi_lanes(Hertz<Prefix::Kilo> pixel_clock, uint32_t bpp) {
	uint64_t bps = pixel_clock.kHz<uint64_t>() * bpp * 21 / 20;
	uint64_t lane_bps = fdi_link_clock.kHz<uint64_t>() * 8;
	return static_cast<uint32_t>((bps + lane_bps - 1) / lane_bps);
}

Hertz<Prefix::Kilo> ivb::max_fdi_pixel_clock(uint32_t bpp) {
	// The inverse of fdi_lanes() at fdi_max_lanes.
	return fdi_link_clock * (8 * fdi_max_lanes * 20) / (bpp * 21);
}

// The data and link M/N values of a link: data M/N is the share of the link's bandwidth that the
// pixel data takes, link M/N the ratio of the pixel clock to the link's symbol clock.
struct LinkMN {
	uint32_t data_m;
	uint32_t data_n;
	uint32_t link_m;
	uint32_t link_n;
};

// M/N for pixels of bpp at pixel_clock over lanes lanes with a symbol clock of link_clock. N is
// fixed, as the hardware needs no reduced fractions.
static LinkMN compute_link_m_n(
    Hertz<Prefix::Kilo> pixel_clock, uint32_t bpp, Hertz<Prefix::Kilo> link_clock, uint32_t lanes
) {
	constexpr uint32_t data_n = 0x800000;
	constexpr uint32_t link_n = 0x100000;
	uint64_t pixel_khz = pixel_clock.kHz<uint64_t>();
	uint64_t link_bits = link_clock.kHz<uint64_t>() * lanes * 8;
	return {
	    .data_m = static_cast<uint32_t>(pixel_khz * bpp * data_n / link_bits),
	    .data_n = data_n,
	    .link_m = static_cast<uint32_t>(pixel_khz * link_n / link_clock.kHz()),
	    .link_n = link_n,
	};
}

// What a mode needs on a connector, which modesets and checks compute alike.
struct ModeConfig {
	// The PCH DPLL's FP0/FP1 and DPLL_CTL values, without the VCO enable bit.
	uint32_t fp;
	uint32_t dpll;
	uint32_t bpc;
	uint32_t bpp;
	// The FDI link from the CPU pipe to the PCH transcoder, whose M/N the CPU pipe takes.
	uint32_t fdi_lanes;
	LinkMN fdi_m_n;
	// The PCH transcoder's M/N and the DisplayPort link, which only DisplayPort has.
	std::optional<LinkMN> transcoder_m_n;
	std::optional<ivb::dp::Link> dp_link;
};

// The PCH DPLL for an LVDS or HDMI connector, which runs at the pixel clock.
template <Generation G>
LilError compute_pixel_dpll(
    const LilConnector *con, const LilModeInfo &mode, ModeConfig *config, bool ssc = false
) {
	PllParams params = {};
	if (!find_params(&con->limits, &mode, &params))
		return LIL_INVALID_PLL;
	config->fp = pch_fp_value<G>(params);
	config->dpll = pch_dpll_value<G>(params, con->type, ssc);
	return LIL_SUCCESS;
}

template <Generation G>
LilError compute_lvds_config(
    const ivb::LvdsPanel &panel,
    const LilConnector *con,
    const LilModeInfo &mode,
    ModeConfig *config
) {
	config->bpc = panel.bpc;
	return compute_pixel_dpll<G>(con, mode, config, panel.ssc);
}

template <Generation G>
LilError compute_hdmi_config(const LilConnector *con, const LilModeInfo &mode, ModeConfig *config) {
	// TODO: use 12 bpc on sinks that support it.
	config->bpc = 8;
	return compute_pixel_dpll<G>(con, mode, config);
}

// For DisplayPort, the PCH DPLL runs at the link's symbol clock, with the divisors that Linux
// uses: 120 MHz * 81 / 3 / 20 = 162 MHz and 120 MHz * 90 / 4 / 10 = 270 MHz.
static constexpr PllParams dp_dpll_162 = {.n = 1, .m1 = 12, .m2 = 9, .p1 = 2, .p2 = 10};
static constexpr PllParams dp_dpll_270 = {.n = 2, .m1 = 14, .m2 = 8, .p1 = 1, .p2 = 10};

// The sink's capabilities come from what the connector last read, so that checks don't talk to
// the sink.
template <Generation G>
LilError
compute_dp_config(Gpu *gpu, const LilConnector *con, const LilModeInfo &mode, ModeConfig *config) {
	ivb::dp::SinkCaps caps;
	if (auto err = ivb::dp::sink_caps(gpu, con, &caps); err != LIL_SUCCESS)
		return err;

	// 8 bpc, or 6 bpc with dithering where the link is too slow for 8.
	Hertz<Prefix::Kilo> clock{mode.clock};
	std::optional<ivb::dp::Link> link;
	for (uint32_t bpc : {8u, 6u}) {
		link = ivb::dp::choose_link(caps, clock, 3 * bpc);
		if (link) {
			config->bpc = bpc;
			break;
		}
	}
	if (!link)
		return LIL_NO_RESOURCES;
	uint32_t bpp = 3 * config->bpc;

	PllParams params = link->link_clock == 162_MHz ? dp_dpll_162 : dp_dpll_270;
	config->fp = pch_fp_value<G>(params);
	config->dpll = pch_dpll_value<G>(params, DISPLAYPORT);
	config->dp_link = *link;
	config->transcoder_m_n = compute_link_m_n(clock, bpp, link->link_clock, link->lanes);
	return LIL_SUCCESS;
}

template <Generation G>
LilError
compute_config(GpuOps<G> *gpu, const LilConnector *con, const LilModeInfo &mode, ModeConfig *out) {
	Hertz<Prefix::Kilo> clock{mode.clock};
	if (clock > ivb::max_pipe_pixel_clock)
		return LIL_NO_RESOURCES;

	ModeConfig config = {};
	LilError err;
	switch (con->type) {
		case LVDS:
			err = compute_lvds_config<G>(gpu->lvds_panel, con, mode, &config);
			break;
		case HDMI:
			err = compute_hdmi_config<G>(con, mode, &config);
			break;
		case DISPLAYPORT:
			err = compute_dp_config<G>(gpu, con, mode, &config);
			break;
		default:
			return LIL_UNSUPPORTED;
	}
	if (err != LIL_SUCCESS)
		return err;

	// Every port is on the PCH, so the pixels cross FDI.
	config.bpp = 3 * config.bpc;
	config.fdi_lanes = fdi_lanes(clock, config.bpp);
	if (config.fdi_lanes > fdi_max_lanes)
		return LIL_NO_RESOURCES;
	config.fdi_m_n = compute_link_m_n(clock, config.bpp, fdi_link_clock, config.fdi_lanes);

	*out = config;
	return LIL_SUCCESS;
}

// PCH_DREF_CONTROL: the integrated 120 MHz non-spread source, which the PCH DPLLs use for
// HDMI/DVI. With an LVDS panel that uses SSC, also the integrated 120 MHz SSC source and its SSC1
// modulator, as the PCH DPLL then takes the SSC input for LVDS.
template <Generation G>
void program_dref(GpuImpl<G> *gpu, bool ssc) {
	using regs::pch::DREF_CONTROL;
	auto mmio = gpu->mmio();
	auto value = regs::Value<DREF_CONTROL, G>{}.set(
	    DREF_CONTROL::NonSpreadSource{DREF_CONTROL::Source::Integrated}
	);
	if (ssc)
		value.set(
		    DREF_CONTROL::SscSource{DREF_CONTROL::Source::Integrated},
		    DREF_CONTROL::Ssc1Enable{true}
		);
	if (regs::read<DREF_CONTROL>(mmio).raw() != value.raw()) {
		regs::write<DREF_CONTROL>(mmio, value);
		regs::posting_read<DREF_CONTROL>(mmio);
		lil_usleep(200);
	}
}

// Writes the M/N values of the pipe's link to the PCH transcoder, with a TU size of 64.
template <Generation G>
void write_pipe_m_n(regs::Mmio<G> mmio, regs::Pipe pipe, const LinkMN &m_n) {
	regs::write<PIPE_DATA_M1>(
	    mmio, pipe, PIPE_DATA_M1::TuSize{63}, PIPE_DATA_M1::DataM{m_n.data_m}
	);
	regs::write<PIPE_DATA_N1>(mmio, pipe, PIPE_DATA_N1::DataN{m_n.data_n});
	regs::write<PIPE_LINK_M1>(mmio, pipe, PIPE_LINK_M1::LinkM{m_n.link_m});
	// Written last, as it arms the others.
	regs::write<PIPE_LINK_N1>(mmio, pipe, PIPE_LINK_N1::LinkN{m_n.link_n});
}

// Writes the M/N values of a PCH transcoder's DisplayPort link, with a TU size of 64.
template <Generation G>
void write_trans_m_n(regs::Mmio<G> mmio, regs::PchTranscoder transcoder, const LinkMN &m_n) {
	regs::write<TRANS_DATA_M1>(
	    mmio, transcoder, TRANS_DATA_M1::TuSize{63}, TRANS_DATA_M1::DataM{m_n.data_m}
	);
	regs::write<TRANS_DATA_N1>(mmio, transcoder, TRANS_DATA_N1::DataN{m_n.data_n});
	regs::write<TRANS_LINK_M1>(mmio, transcoder, TRANS_LINK_M1::LinkM{m_n.link_m});
	// Written last, as it arms the others.
	regs::write<TRANS_LINK_N1>(mmio, transcoder, TRANS_LINK_N1::LinkN{m_n.link_n});
}

namespace {

// How long panel power sequencing may take, including the power cycle delay.
constexpr uint64_t panel_power_timeout_us = 5'000'000;

// The steps below follow the display disable sequence of the PRM.
//
// SNB: IHD-OS-V3 Pt2-05 11, 1.1.2 Display Mode Set Sequence, pp. 9-10

// 1, 2: Disable the backlight, then the panel power through panel power sequencing.
template <Generation G>
void disable_panel(GpuImpl<G> *gpu) {
	auto mmio = gpu->mmio();
	regs::modify<PP_CONTROL>(mmio, PP_CONTROL::WriteProtectKey{PP_CONTROL::unlock_key});
	regs::write<BLC_PWM_CPU_CTL>(mmio, BLC_PWM_CPU_CTL::DutyCycle{0});
	regs::modify<PP_CONTROL>(mmio, PP_CONTROL::PowerStateTarget{false});
	if (!regs::wait(mmio, PP_STATUS::PanelPowerOn{false}, panel_power_timeout_us))
		lil_log(ERROR, "ivb: the panel did not power down\n");
}

template <Generation G>
void disable_vga(GpuImpl<G> *gpu) {
	// Turn the screen off through SR01 first, then disable the VGA plane.
	if (lil_outb && lil_inb) {
		lil_outb(0x3C4, 1);
		lil_outb(0x3C5, lil_inb(0x3C5) | (1 << 5));
		lil_usleep(100);
	}
	regs::modify<VGA_CONTROL>(gpu->mmio(), VGA_CONTROL::VgaDisplayDisable{true});
	regs::posting_read<VGA_CONTROL>(gpu->mmio());
}

// 3 to 8: Disable the planes, the pipe and the panel fitter of a pipe.
template <Generation G>
void disable_pipe(GpuImpl<G> *gpu, uint32_t pipe) {
	auto mmio = gpu->mmio();
	auto cpu_pipe = static_cast<regs::Pipe>(pipe);
	regs::modify<PRI_CTL>(mmio, cpu_pipe, PRI_CTL::PlaneEnable{false});
	regs::modify<CUR_CTL>(mmio, cpu_pipe, CUR_CTL::ModeSelectHigh{false}, CUR_CTL::ModeSelect{0});
	regs::write<CUR_BASE>(mmio, cpu_pipe, regs::read<CUR_BASE>(mmio, cpu_pipe));
	// Writing PRI_SURF arms the plane registers.
	regs::write<PRI_SURF>(mmio, cpu_pipe, regs::read<PRI_SURF>(mmio, cpu_pipe));

	regs::modify<PIPE_CONF>(mmio, cpu_pipe, PIPE_CONF::PipeEnable{false});
	if (!regs::wait<PIPE_CONF>(mmio, cpu_pipe, PIPE_CONF::PipeState{false}, 100'000))
		lil_log(ERROR, "ivb: pipe %c did not stop\n", 'A' + pipe);

	regs::write<PF_WIN_POS>(mmio, cpu_pipe, PF_WIN_POS::X{0}, PF_WIN_POS::Y{0});
	regs::write<PF_CTRL>(mmio, cpu_pipe, PF_CTRL::Enable{false});
	regs::write<PF_WIN_SZ>(mmio, cpu_pipe, PF_WIN_SZ::Width{0}, PF_WIN_SZ::Height{0});
}

// 10a: Disable the CPU FDI transmitter and the PCH FDI receiver of a pipe, clearing the auto
// training bits in the same write as the enable bits.
template <Generation G>
void disable_fdi(GpuImpl<G> *gpu, uint32_t pipe) {
	auto mmio = gpu->mmio();
	auto cpu_pipe = static_cast<regs::Pipe>(pipe);
	auto transcoder = static_cast<regs::PchTranscoder>(pipe);
	regs::modify<FDI_TX_CTL>(
	    mmio, cpu_pipe, FDI_TX_CTL::Enable{false}, FDI_TX_CTL::AutoTrain{false}
	);
	regs::posting_read<FDI_TX_CTL>(mmio, cpu_pipe);
	regs::modify<FDI_RX_CTL>(
	    mmio, transcoder, FDI_RX_CTL::Enable{false}, FDI_RX_CTL::AutoTrain{false}
	);
	regs::posting_read<FDI_RX_CTL>(mmio, transcoder);
}

// 10c to 10e: Disable a PCH transcoder and wait for it to be off.
template <Generation G>
void disable_pch_transcoder(GpuImpl<G> *gpu, regs::PchTranscoder transcoder) {
	auto mmio = gpu->mmio();
	regs::write<TRANS_CONF>(mmio, transcoder, TRANS_CONF::Enable{false});
	if (!regs::wait<TRANS_CONF>(mmio, transcoder, TRANS_CONF::State{false}, 100'000))
		lil_log(
		    ERROR, "ivb: PCH transcoder %c did not stop\n", 'A' + std::to_underlying(transcoder)
		);
	regs::modify<TRANS_CHICKEN2>(mmio, transcoder, TRANS_CHICKEN2::TimingOverride{false});
	// The port select must be None whenever the DisplayPort output is disabled.
	regs::modify<TRANS_DP_CTL>(
	    mmio,
	    transcoder,
	    TRANS_DP_CTL::OutputEnable{false},
	    TRANS_DP_CTL::PortSelect{TRANS_DP_CTL::Port::None}
	);
}

// 10f: Stop clocking a PCH transcoder from a DPLL.
template <Generation G>
void deselect_dpll(GpuImpl<G> *gpu, regs::PchTranscoder transcoder) {
	auto mmio = gpu->mmio();
	regs::modify<DPLL_SEL>(
	    mmio,
	    DPLL_SEL::TransDpllEnable{transcoder, false},
	    DPLL_SEL::TransDpllSelect{transcoder, regs::PchDpll::A}
	);
	regs::posting_read<DPLL_SEL>(mmio);
}

// 10h: Once no PCH transcoder is enabled anymore, switch the FDI receivers back to rawclk and
// disable the FDI PLLs.
template <Generation G>
void disable_fdi_plls(GpuImpl<G> *gpu) {
	auto mmio = gpu->mmio();
	for (auto transcoder : regs::all<regs::PchTranscoder, G>) {
		if (regs::get<TRANS_CONF::Enable>(regs::read<TRANS_CONF>(mmio, transcoder)))
			return;
	}

	for (auto pipe : regs::all<regs::Pipe, G>) {
		auto transcoder = static_cast<regs::PchTranscoder>(pipe);
		regs::modify<FDI_RX_CTL>(mmio, transcoder, FDI_RX_CTL::PcdClk{false});
		regs::posting_read<FDI_RX_CTL>(mmio, transcoder);
		regs::modify<FDI_TX_CTL>(mmio, pipe, FDI_TX_CTL::PllEnable{false});
		regs::posting_read<FDI_TX_CTL>(mmio, pipe);
		regs::modify<FDI_RX_CTL>(mmio, transcoder, FDI_RX_CTL::PllEnable{false});
		regs::posting_read<FDI_RX_CTL>(mmio, transcoder);
	}
}

// TODO: pipe C shares the FDI lanes of pipe B, which needs FDI B/C bifurcation.
constexpr uint32_t usable_pipes = 2;

// The pipe and PCH DPLL that a CRTC holds while its mode is set.
struct Binding {
	uint32_t pipe;
	uint32_t dpll;
	// Whether another CRTC already runs the DPLL, which is then left as it is.
	bool shared_dpll;
};

// Claims a free pipe and a PCH DPLL for the given DPLL values, or nothing if either is in use.
template <Generation G>
std::optional<Binding> claim(GpuImpl<G> *gpu, LilCrtc *crtc, uint32_t fp, uint32_t ctl) {
	static_assert(usable_pipes <= regs::all<regs::Pipe, G>.size());

	uint32_t pipe = 0;
	while (pipe < usable_pipes && gpu->pipes[pipe].crtc)
		pipe++;
	if (pipe == usable_pipes)
		return std::nullopt;

	auto &dplls = gpu->dplls;
	uint32_t dpll = 0;
	while (dpll < dplls.size()
	       && !(dplls[dpll].users && dplls[dpll].fp == fp && dplls[dpll].ctl == ctl))
		dpll++;
	bool shared = dpll < dplls.size();
	if (!shared) {
		dpll = 0;
		while (dpll < dplls.size() && dplls[dpll].users)
			dpll++;
		if (dpll == dplls.size())
			return std::nullopt;
		dplls[dpll].fp = fp;
		dplls[dpll].ctl = ctl;
	}
	dplls[dpll].users++;

	gpu->pipes[pipe] = {.crtc = crtc, .dpll = dpll};
	crtc->pipe_id = pipe;
	crtc->transcoder = static_cast<LilTranscoder>(TRANSCODER_A + pipe);
	for (uint32_t i = 0; i < crtc->num_planes; i++)
		crtc->planes[i].pipe_id = pipe;
	return Binding{.pipe = pipe, .dpll = dpll, .shared_dpll = shared};
}

// 10g: Drops the CRTC's use of its PCH DPLL, which is disabled once no CRTC uses it anymore. The
// transcoder must have stopped using it already.
template <Generation G>
void put_dpll(GpuImpl<G> *gpu, LilCrtc *crtc) {
	auto &dpll = gpu->dplls[gpu->pipes[crtc->pipe_id].dpll];
	lil_assert(dpll.users);
	if (--dpll.users)
		return;
	auto pch_dpll = static_cast<regs::PchDpll>(gpu->pipes[crtc->pipe_id].dpll);
	regs::modify<DPLL_CTL>(gpu->mmio(), pch_dpll, DPLL_CTL::VcoEnable{false});
}

// Sets the main watermarks of the pipe to their defaults, which the PRM gives as safe for every
// mode that the memory configuration supports.
template <Generation G>
void set_default_watermarks(regs::Mmio<G> mmio, regs::Pipe pipe) {
	regs::write<WM0_PIPE>(
	    mmio, pipe, WM0_PIPE::Primary{0x78}, WM0_PIPE::Sprite{0x38}, WM0_PIPE::Cursor{0x18}
	);
}

// The low power watermarks are only used with a single pipe enabled. lil does not compute them
// yet, so it keeps the firmware's, which were computed for the LVDS panel, while the LVDS panel is
// the only display, and disables them otherwise. Returns whether any were disabled.
//
// TODO: compute the low power watermarks from the memory latencies.
template <Generation G>
bool update_lp_watermarks(GpuImpl<G> *gpu) {
	auto mmio = gpu->mmio();
	size_t active = 0;
	LilCrtc *only = nullptr;
	for (auto &slot : gpu->pipes) {
		if (slot.crtc) {
			active++;
			only = slot.crtc;
		}
	}

	// They are enabled from WM1 up and disabled from WM3 down, as WM n+1 must be disabled while
	// WM n is.
	constexpr auto levels = regs::all<regs::LpWatermark, G>;
	if (active == 1 && only->connector->type == LVDS) {
		for (auto level : levels) {
			auto value = gpu->firmware_lp_wm[std::to_underlying(level)];
			regs::write<WM_LP>(mmio, level, regs::Value<WM_LP, G>{value});
		}
		return false;
	}

	bool disabled = false;
	for (size_t i = levels.size(); i-- > 0;) {
		disabled |= regs::get<WM_LP::Enable>(regs::read<WM_LP>(mmio, levels[i]));
		regs::modify<WM_LP>(mmio, levels[i], WM_LP::Enable{false});
	}
	return disabled;
}

// SNB reports pipe FIFO underruns in DEIIR, which only latches them while they are unmasked in
// DEIMR; IVB reports them in ERR_INT.
template <Generation G>
void clear_pipe_underrun(regs::Mmio<G> mmio, regs::Pipe pipe) {
	if constexpr (G == Generation::SandyBridge)
		regs::write<DEIIR>(mmio, DEISR::PipeFifoUnderrun{pipe, true});
	else
		regs::write<ERR_INT>(mmio, ERR_INT::PipeFifoUnderrun{pipe, true});
}

template <Generation G>
bool pipe_underrun(regs::Mmio<G> mmio, regs::Pipe pipe) {
	if constexpr (G == Generation::SandyBridge)
		return regs::get<DEISR::PipeFifoUnderrun>(regs::read<DEIIR>(mmio), pipe);
	else
		return regs::get<ERR_INT::PipeFifoUnderrun>(regs::read<ERR_INT>(mmio), pipe);
}

// Logs FIFO underruns of the pipe or its PCH transcoder in the frames after a modeset, which leave
// the display partly or entirely black.
template <Generation G>
void report_underruns(GpuImpl<G> *gpu, uint32_t pipe) {
	auto mmio = gpu->mmio();
	auto cpu_pipe = static_cast<regs::Pipe>(pipe);
	auto transcoder = static_cast<regs::PchTranscoder>(pipe);
	// Underruns while the pipe comes up are expected, so only the following frames count.
	clear_pipe_underrun(mmio, cpu_pipe);
	regs::write<SERR_INT>(mmio, SERR_INT::TranscoderFifoUnderrun{transcoder, true});
	lil_sleep(50);

	if (pipe_underrun(mmio, cpu_pipe))
		lil_log(WARNING, "ivb: FIFO underrun on pipe %c\n", 'A' + pipe);
	if (regs::get<SERR_INT::TranscoderFifoUnderrun>(regs::read<SERR_INT>(mmio), transcoder))
		lil_log(WARNING, "ivb: FIFO underrun on PCH transcoder %c\n", 'A' + pipe);
}

// Returns the pipe of the CRTC; its DPLL must have been put already.
template <Generation G>
void unbind(GpuImpl<G> *gpu, LilCrtc *crtc) {
	gpu->pipes[crtc->pipe_id] = {};
	crtc->pipe_id = ivb::no_pipe;
	crtc->transcoder = INVALID_TRANSCODER;
	for (uint32_t i = 0; i < crtc->num_planes; i++)
		crtc->planes[i].pipe_id = ivb::no_pipe;
}

} // namespace

namespace ivb {

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void init_display(GpuImpl<G> *gpu) {
	constexpr uint32_t num_pipes = regs::all<regs::Pipe, G>.size();

	// The firmware's low power watermarks are kept for the LVDS panel if they were computed for
	// it, i.e. if the panel was the only display that the firmware lit.
	uint32_t firmware_pipes = 0;
	for (auto pipe : regs::all<regs::Pipe, G>)
		firmware_pipes +=
		    regs::get<PIPE_CONF::PipeEnable>(regs::read<PIPE_CONF>(gpu->mmio(), pipe));
	bool firmware_lvds =
	    regs::get<LVDS_CTL::PortEnable>(regs::read<LVDS_CTL>(gpu->mmio())) && firmware_pipes == 1;
	for (auto level : regs::all<regs::LpWatermark, G>) {
		auto value = firmware_lvds ? regs::read<WM_LP>(gpu->mmio(), level).raw() : 0;
		gpu->firmware_lp_wm[std::to_underlying(level)] = value;
	}

	// Turn off whatever the firmware left enabled, so that each CRTC only needs to disable what
	// it enabled itself.
	disable_panel(gpu);
	disable_vga(gpu);
	for (uint32_t pipe = 0; pipe < num_pipes; pipe++)
		disable_pipe(gpu, pipe);
	for (uint32_t pipe = 0; pipe < num_pipes; pipe++)
		disable_fdi(gpu, pipe);
	lil_sleep(1);
	regs::modify<DAC_CTL>(gpu->mmio(), DAC_CTL::PortEnable{false});
	for (auto port : regs::all<regs::DigitalPort, G>)
		regs::modify<HDMI_CTL>(gpu->mmio(), port, HDMI_CTL::PortEnable{false});
	regs::modify<LVDS_CTL>(gpu->mmio(), LVDS_CTL::PortEnable{false});
	for (auto port : regs::all<regs::DigitalPort, G>)
		regs::modify<DP_CTL>(gpu->mmio(), port, DP_CTL::PortEnable{false});
	lil_sleep(1);
	for (auto transcoder : regs::all<regs::PchTranscoder, G>) {
		disable_pch_transcoder(gpu, transcoder);
		deselect_dpll(gpu, transcoder);
	}
	for (auto dpll : regs::all<regs::PchDpll, G>)
		regs::modify<DPLL_CTL>(gpu->mmio(), dpll, DPLL_CTL::VcoEnable{false});
	disable_fdi_plls(gpu);

	update_lp_watermarks(gpu);

	// SNB only latches pipe FIFO underruns in DEIIR while they are unmasked. They stay disabled in
	// DEIER, so they don't raise interrupts.
	if constexpr (G == Generation::SandyBridge) {
		for (auto pipe : regs::all<regs::Pipe, G>)
			regs::modify<DEIMR>(gpu->mmio(), DEISR::PipeFifoUnderrun{pipe, false});
	}

	// 11, 12 of the disable sequence and 2 of the enable sequence: the PCH reference clocks are
	// set up once, here, as the DPLLs of all pipes run from them.
	bool has_lvds = false;
	for (uint32_t i = 0; i < gpu->num_connectors; i++)
		has_lvds |= gpu->connectors[i].type == LVDS;
	program_dref(gpu, has_lvds && gpu->lvds_panel.ssc);
}

template void init_display(GpuImpl<Generation::SandyBridge> *);
template void init_display(GpuImpl<Generation::IvyBridge> *);

} // namespace ivb

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void CrtcOps<G>::disable(GpuImpl<G> *gpu) {
	auto crtc = this;

	// Without a pipe, nothing is enabled.
	if (crtc->pipe_id == ivb::no_pipe)
		return;
	uint32_t pipe = crtc->pipe_id;

	// TODO: it might be necessary to disable interrupts for the gpu here.
	// or at least underrun reporting since there is apparently an hw bug
	// that raises them during modesetting.

	bool dp = crtc->connector->type == DISPLAYPORT;
	if (crtc->connector->type == LVDS)
		disable_panel(gpu);
	// The sink goes to sleep while it still gets pixels, as Linux does it.
	if (dp)
		ivb::dp::set_sink_power(gpu, crtc->connector, false);

	disable_pipe(gpu, pipe);

	// 10: the FDI link and PCH transcoder of a pipe are the ones with the same index.
	// TODO: 7, 9: disable CPU DisplayPort, which is not supported yet.
	lil_assert(crtc->connector->on_pch);
	disable_fdi(gpu, pipe);
	lil_sleep(1);
	if (dp) {
		ivb::dp::disable_port(gpu, crtc->connector);
	} else {
		crtc->connector->set_state(
		    gpu, crtc->connector, crtc->connector->get_state(gpu, crtc->connector) & ~(1u << 31)
		);
	}
	lil_sleep(1);
	disable_pch_transcoder(gpu, static_cast<regs::PchTranscoder>(pipe));
	deselect_dpll(gpu, static_cast<regs::PchTranscoder>(pipe));
	put_dpll(gpu, crtc);
	disable_fdi_plls(gpu);

	regs::modify<PIPE_CONF>(
	    gpu->mmio(), static_cast<regs::Pipe>(pipe), PIPE_CONF::FrameStartDelay{0}
	);
	regs::modify<TRANS_CHICKEN2>(
	    gpu->mmio(), static_cast<regs::PchTranscoder>(pipe), TRANS_CHICKEN2::FrameStartDelay{0}
	);

	unbind(gpu, crtc);
	update_lp_watermarks(gpu);
	lil_sleep(100);
}

// TODO check what "panel requirements" are
template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
LilError CrtcOps<G>::modeset(GpuImpl<G> *gpu) {
	auto crtc = this;

	bool lvds = crtc->connector->type == LVDS;

	// Start from a CRTC that holds nothing, so that a failed modeset leaves it disabled.
	disable(gpu);

	lil_sleep(10);
	LilModeInfo mode = crtc->current_mode;
	ModeConfig config;
	if (auto err = compute_config<G>(gpu, crtc->connector, mode, &config); err != LIL_SUCCESS) {
		lil_log(
		    ERROR,
		    "ivb: connector %u cannot drive %dx%d at %u kHz (error %d)\n",
		    crtc->connector->id,
		    mode.hactive,
		    mode.vactive,
		    mode.clock,
		    err
		);
		return err;
	}
	uint32_t fp_val = config.fp;
	uint32_t dpll_val = config.dpll;
	uint32_t bpc = config.bpc;
	uint32_t lanes = config.fdi_lanes;

	auto binding = claim(gpu, crtc, fp_val, dpll_val);
	if (!binding) {
		lil_log(ERROR, "ivb: no free pipe or PCH DPLL for connector %u\n", crtc->connector->id);
		return LIL_NO_RESOURCES;
	}
	uint32_t pipe = binding->pipe;
	uint32_t dpll = binding->dpll;
	auto mmio = gpu->mmio();
	auto cpu_pipe = static_cast<regs::Pipe>(pipe);
	auto transcoder = static_cast<regs::PchTranscoder>(pipe);

	// The low power watermarks must be off before a second pipe is enabled, which takes a vblank
	// of the pipe that is already running.
	if (update_lp_watermarks(gpu))
		lil_sleep(20);
	set_default_watermarks(mmio, cpu_pipe);

	// Configure the port, which is enabled once the transcoder is.
	if (lvds) {
		regs::modify<PP_CONTROL>(mmio, PP_CONTROL::WriteProtectKey{PP_CONTROL::unlock_key});

		// LVDS port on the pipe's transcoder, with the pairs of the panel's channels and pixel
		// size powered up. Syncs are active low unless the mode says otherwise.
		const auto &panel = gpu->lvds_panel;
		auto power = [](bool up) { return up ? LVDS_CTL::Power::Up : LVDS_CTL::Power::Down; };
		regs::modify<LVDS_CTL>(
		    mmio,
		    LVDS_CTL::TranscoderSelect{static_cast<LVDS_CTL::Transcoder>(pipe)},
		    // EDID sync polarity: 0 unspecified, 1 negative, 2 positive
		    LVDS_CTL::VsyncPolarity{mode.vsyncPolarity != 2},
		    LVDS_CTL::HsyncPolarity{mode.hsyncPolarity != 2},
		    LVDS_CTL::A0A2ClkAPower{LVDS_CTL::Power::Up},
		    LVDS_CTL::A3Power{power(panel.bpc == 8)},
		    LVDS_CTL::ClkBPower{power(panel.dual_channel)},
		    LVDS_CTL::B0B2Power{power(panel.dual_channel)}
		);
	} else if (crtc->connector->type == HDMI) {
		// DVI, as the HDMI mode only makes sense with infoframes or audio.
		// TODO: HDMI mode with an AVI infoframe for sinks that support it.
		regs::write<HDMI_CTL>(
		    gpu->mmio(),
		    ivb::digital_port(crtc->connector),
		    HDMI_CTL::TranscoderSelect{static_cast<HDMI_CTL::Transcoder>(pipe)},
		    HDMI_CTL::ColorFormat{HDMI_CTL::Bpc::Eight},
		    HDMI_CTL::Encoding{HDMI_CTL::EncodingType::Tmds},
		    HDMI_CTL::HdmiOrDviSelect{HDMI_CTL::Mode::Dvi},
		    // EDID sync polarity: 0 unspecified, 1 negative, 2 positive
		    HDMI_CTL::VsyncActiveHigh{mode.vsyncPolarity == 2},
		    HDMI_CTL::HsyncActiveHigh{mode.hsyncPolarity == 2}
		);
	}

	// 2: The PCH clock reference source and SSC modulator are enabled by ivb::init_display().

	// configure the PCH DPLL; it gets enabled after FDI training. A shared DPLL already runs with
	// the same values.
	auto pch_dpll = static_cast<regs::PchDpll>(dpll);
	if (!binding->shared_dpll) {
		regs::write<DPLL_FP0>(mmio, pch_dpll, regs::Value<DPLL_FP0, G>{fp_val});
		regs::write<DPLL_FP1>(mmio, pch_dpll, regs::Value<DPLL_FP1, G>{fp_val});
		regs::write<DPLL_CTL>(mmio, pch_dpll, regs::Value<DPLL_CTL, G>{dpll_val});
		regs::posting_read<DPLL_CTL>(mmio, pch_dpll);
	}

	// this step is reordered due to the way linux does it
	// 6: Configure CPU pipe timings, M/N/TU, and other pipe settings. The timing registers hold
	// each count minus 1; blank starts with the first pixel or line after the active ones.
	auto minus_one = [](int count) { return static_cast<uint16_t>(count - 1); };
	regs::write<HTOTAL>(
	    mmio,
	    cpu_pipe,
	    HTOTAL::Total{minus_one(mode.htotal)},
	    HTOTAL::Active{minus_one(mode.hactive)}
	);
	regs::write<HBLANK>(
	    mmio, cpu_pipe, HBLANK::End{minus_one(mode.htotal)}, HBLANK::Start{minus_one(mode.hactive)}
	);
	regs::write<HSYNC>(
	    mmio,
	    cpu_pipe,
	    HSYNC::End{minus_one(mode.hsyncEnd)},
	    HSYNC::Start{minus_one(mode.hsyncStart)}
	);
	regs::write<VTOTAL>(
	    mmio,
	    cpu_pipe,
	    VTOTAL::Total{minus_one(mode.vtotal)},
	    VTOTAL::Active{minus_one(mode.vactive)}
	);
	regs::write<VBLANK>(
	    mmio, cpu_pipe, VBLANK::End{minus_one(mode.vtotal)}, VBLANK::Start{minus_one(mode.vactive)}
	);
	regs::write<VSYNC>(
	    mmio,
	    cpu_pipe,
	    VSYNC::End{minus_one(mode.vsyncEnd)},
	    VSYNC::Start{minus_one(mode.vsyncStart)}
	);
	regs::write<SRCSZ>(
	    mmio,
	    cpu_pipe,
	    SRCSZ::Width{minus_one(mode.hactive)},
	    SRCSZ::Height{minus_one(mode.vactive)}
	);

	write_pipe_m_n(mmio, cpu_pipe, config.fdi_m_n);

	// Dither down to 6 bpc where the port sends that; don't inherit anything else (e.g. the gamma
	// mode) from the firmware.
	regs::write<PIPE_CONF>(
	    mmio,
	    cpu_pipe,
	    PIPE_CONF::Bpc{static_cast<PIPE_CONF::BitsPerColor>(bpc_value(bpc))},
	    PIPE_CONF::DitheringEnable{bpc < 8}
	);

	// 4: If enabling port on PCH:
	// a: Enable PCH FDI Receiver PLL, wait for warmup plus DMI latency
	regs::modify<FDI_RX_CTL>(
	    mmio,
	    transcoder,
	    FDI_RX_CTL::PortWidth{static_cast<uint8_t>(lanes - 1)},
	    FDI_RX_CTL::Bpc{static_cast<FDI_RX_CTL::BitsPerColor>(bpc_value(bpc))},
	    FDI_RX_CTL::PllEnable{true}
	);
	regs::posting_read<FDI_RX_CTL>(mmio, transcoder);
	lil_sleep(10);
	// b: Switch from Rawclk to PCDclk in FDI Receiver
	regs::modify<FDI_RX_CTL>(mmio, transcoder, FDI_RX_CTL::PcdClk{true});
	regs::posting_read<FDI_RX_CTL>(mmio, transcoder);
	lil_sleep(10);
	// c: Enable CPU FDI Transmitter PLL, wait for warmup
	regs::modify<FDI_TX_CTL>(mmio, cpu_pipe, FDI_TX_CTL::PllEnable{true});
	regs::posting_read<FDI_TX_CTL>(mmio, cpu_pipe);
	lil_sleep(10);
	// 7: Enable CPU pipe
	regs::modify<PIPE_CONF>(mmio, cpu_pipe, PIPE_CONF::PipeEnable{true});
	regs::posting_read<PIPE_CONF>(mmio, cpu_pipe);
	// 8: Configure and enable CPU planes TODO do this based on planes

	GpuAddr surface = crtc->planes[0].surface_address;
	regs::write<PRI_CTL>(
	    mmio,
	    cpu_pipe,
	    PRI_CTL::PlaneEnable{true},
	    PRI_CTL::SourcePixelFormat{PRI_CTL::PixelFormat::Bgrx8888},
	    PRI_CTL::TrickleFeedDisable{true}
	);
	regs::write<PRI_STRIDE>(
	    mmio, cpu_pipe, PRI_STRIDE::Stride{static_cast<uint16_t>((mode.hactive * 4 + 63) & ~63)}
	);
	regs::write<PRI_LINOFF>(mmio, cpu_pipe, PRI_LINOFF::Offset{surface & 0xFFF});
	// Written last, as it arms the registers above.
	regs::write<PRI_SURF>(mmio, cpu_pipe, PRI_SURF::BaseAddress{surface & ~0xFFFu});

	// Voltage swing and pre-emphasis for FDI training: 400 mV at 0 dB and 6 dB, 600 mV at 3.5 dB
	// and 800 mV at 0 dB.
	constexpr uint8_t snb_b_fdi_train_param[4] = {0x00, 0x3A, 0x39, 0x38};

	// The transmitter and receiver values with the link enabled or disabled. Composite sync is
	// only required with three pipes, which SNB does not have.
	auto fdi_enabled = [&](bool enable) {
		auto tx = regs::read<FDI_TX_CTL>(mmio, cpu_pipe).with(FDI_TX_CTL::Enable{enable});
		auto rx = regs::read<FDI_RX_CTL>(mmio, transcoder).with(FDI_RX_CTL::Enable{enable});
		if constexpr (G == Generation::IvyBridge) {
			if (enable) {
				tx.set(FDI_TX_CTL::CompositeSync{true});
				rx.set(FDI_RX_CTL::CompositeSync{true});
			}
		}
		return std::pair{tx, rx};
	};

	if (!crtc->connector->on_pch) {
	} else {
		int retry = 0;
		int i = 0;

		// 9: If enabling port on PCH
		// a: Program PCH FDI Receiver TU size same as Transmitter TU size for TU error checking
		auto tu_size = regs::get<PIPE_DATA_M1::TuSize>(regs::read<PIPE_DATA_M1>(mmio, cpu_pipe));
		regs::write<FDI_RX_TUSIZE>(mmio, transcoder, FDI_RX_TUSIZE::TuSize{tu_size});
		// b: if Auto Train FDI
		// i: Set pre-emphasis and voltage (iterate if training steps fail)
		// ii: Enable CPU FDI Transmitter and PCH FDI Receiver with auto training enabled
		// iii: Wait for FDI auto training time
		// iv: Read CPU FDI Transmitter register for auto train done
		regs::modify<FDI_RX_IMR>(
		    mmio, transcoder, FDI_RX_IMR::SymbolLock{false}, FDI_RX_IMR::BitLock{false}
		);
		regs::posting_read<FDI_RX_IMR>(mmio, transcoder);

		lil_sleep(100);
		bool trained = false;
		for (i = 0; i < 8 && !trained; i++) {
			// Disable first in case of a retry.
			auto [tx_off, rx_off] = fdi_enabled(false);
			regs::write<FDI_TX_CTL>(
			    mmio,
			    cpu_pipe,
			    tx_off.with(
			        FDI_TX_CTL::AutoTrain{false},
			        FDI_TX_CTL::LinkTraining{FDI_TX_CTL::TrainingPattern::Pattern1}
			    )
			);
			regs::write<FDI_RX_CTL>(
			    mmio,
			    transcoder,
			    rx_off.with(
			        FDI_RX_CTL::AutoTrain{false},
			        FDI_RX_CTL::LinkTraining{FDI_RX_CTL::TrainingPattern::Pattern1}
			    )
			);

			// Enable the CPU FDI transmitter and the PCH FDI receiver with training pattern 1.
			auto [tx_on, rx_on] = fdi_enabled(true);
			regs::write<FDI_TX_CTL>(
			    mmio,
			    cpu_pipe,
			    tx_on.with(
			        FDI_TX_CTL::PortWidth{static_cast<uint8_t>(lanes - 1)},
			        FDI_TX_CTL::VswingPreemphasis{snb_b_fdi_train_param[i / 2]}
			    )
			);

			regs::write<FDI_RX_MISC>(
			    mmio,
			    transcoder,
			    FDI_RX_MISC::Tp1ToTp2Time{FDI_RX_MISC::Tp1ToTp2Clocks::Clocks48},
			    FDI_RX_MISC::FdiDelay{0x90}
			);

			regs::write<FDI_RX_CTL>(mmio, transcoder, rx_on);
			regs::posting_read<FDI_RX_CTL>(mmio, transcoder);
			lil_usleep(1);

			for (retry = 0; retry < 4; retry++) {
				auto iir = regs::read<FDI_RX_IIR>(mmio, transcoder);
				if (regs::get<FDI_RX_IMR::BitLock>(iir)) {
					regs::write<FDI_RX_IIR>(mmio, transcoder, iir);
					break;
				}
				lil_usleep(1);
			}
			if (retry == 4) {
				continue;
			}
			// Training pattern 2
			regs::modify<FDI_TX_CTL>(
			    mmio, cpu_pipe, FDI_TX_CTL::LinkTraining{FDI_TX_CTL::TrainingPattern::Pattern2}
			);
			regs::modify<FDI_RX_CTL>(
			    mmio, transcoder, FDI_RX_CTL::LinkTraining{FDI_RX_CTL::TrainingPattern::Pattern2}
			);
			regs::posting_read<FDI_RX_CTL>(mmio, transcoder);
			lil_usleep(2);

			for (retry = 0; retry < 4; retry++) {
				auto iir = regs::read<FDI_RX_IIR>(mmio, transcoder);
				if (regs::get<FDI_RX_IMR::SymbolLock>(iir)) {
					regs::write<FDI_RX_IIR>(mmio, transcoder, iir);
					trained = true;
					break;
				}
				lil_usleep(1);
			}
		}
		if (!trained) {
			lil_log(ERROR, "ivb: FDI link training failed on pipe %u\n", crtc->pipe_id);
			disable(gpu);
			return LIL_TIMEOUT;
		}

		// steps reordered because of linux
		// d: Configure DPLL_SEL to set the DPLL to transcoder mapping and enable DPLL to the
		// transcoder
		// c: enable the PCH DPLL first and wait for warmup, unless another transcoder already
		// runs it
		if (!binding->shared_dpll) {
			regs::write<DPLL_CTL>(
			    mmio, pch_dpll, regs::Value<DPLL_CTL, G>{dpll_val}.with(DPLL_CTL::VcoEnable{true})
			);
			regs::posting_read<DPLL_CTL>(mmio, pch_dpll);
			lil_usleep(150);
		}
		regs::modify<DPLL_SEL>(
		    mmio,
		    DPLL_SEL::TransDpllEnable{transcoder, true},
		    DPLL_SEL::TransDpllSelect{transcoder, pch_dpll}
		);
		regs::posting_read<DPLL_SEL>(mmio);
		// f: Configure PCH transcoder timings, M/N/TU, and other transcoder settings
		regs::write<TRANS_HTOTAL>(
		    mmio,
		    transcoder,
		    TRANS_HTOTAL::Total{minus_one(mode.htotal)},
		    TRANS_HTOTAL::Active{minus_one(mode.hactive)}
		);
		regs::write<TRANS_HBLANK>(
		    mmio,
		    transcoder,
		    TRANS_HBLANK::End{minus_one(mode.htotal)},
		    TRANS_HBLANK::Start{minus_one(mode.hactive)}
		);
		regs::write<TRANS_HSYNC>(
		    mmio,
		    transcoder,
		    TRANS_HSYNC::End{minus_one(mode.hsyncEnd)},
		    TRANS_HSYNC::Start{minus_one(mode.hsyncStart)}
		);
		regs::write<TRANS_VTOTAL>(
		    mmio,
		    transcoder,
		    TRANS_VTOTAL::Total{minus_one(mode.vtotal)},
		    TRANS_VTOTAL::Active{minus_one(mode.vactive)}
		);
		regs::write<TRANS_VBLANK>(
		    mmio,
		    transcoder,
		    TRANS_VBLANK::End{minus_one(mode.vtotal)},
		    TRANS_VBLANK::Start{minus_one(mode.vactive)}
		);
		regs::write<TRANS_VSYNC>(
		    mmio,
		    transcoder,
		    TRANS_VSYNC::End{minus_one(mode.vsyncEnd)},
		    TRANS_VSYNC::Start{minus_one(mode.vsyncStart)}
		);

		if (config.transcoder_m_n)
			write_trans_m_n(mmio, transcoder, *config.transcoder_m_n);
		// the following procedure is not documented in the intel PRMs
		regs::modify<FDI_TX_CTL>(
		    mmio,
		    cpu_pipe,
		    FDI_TX_CTL::LinkTraining{FDI_TX_CTL::TrainingPattern::Normal},
		    FDI_TX_CTL::EnhancedFraming{true}
		);
		regs::posting_read<FDI_TX_CTL>(mmio, cpu_pipe);
		regs::modify<FDI_RX_CTL>(
		    mmio,
		    transcoder,
		    FDI_RX_CTL::LinkTraining{FDI_RX_CTL::TrainingPattern::Normal},
		    FDI_RX_CTL::EnhancedFraming{true}
		);
		regs::posting_read<FDI_RX_CTL>(mmio, transcoder);
		// wait for the idle pattern before enabling fill start/end error correction
		lil_usleep(1000);
		regs::modify<FDI_RX_CTL>(
		    mmio,
		    transcoder,
		    FDI_RX_CTL::FsErrorCorrection{true},
		    FDI_RX_CTL::FeErrorCorrection{true}
		);
		regs::posting_read<FDI_RX_CTL>(mmio, transcoder);
		lil_sleep(100);

		if (config.dp_link) {
			auto port = std::to_underlying(ivb::digital_port(crtc->connector));
			// EDID sync polarity: 0 unspecified, 1 negative, 2 positive
			regs::write<TRANS_DP_CTL>(
			    mmio,
			    transcoder,
			    TRANS_DP_CTL::OutputEnable{true},
			    TRANS_DP_CTL::PortSelect{static_cast<TRANS_DP_CTL::Port>(port)},
			    TRANS_DP_CTL::EnhancedFraming{config.dp_link->enhanced_framing},
			    TRANS_DP_CTL::Bpc{static_cast<TRANS_DP_CTL::BitsPerColor>(bpc_value(bpc))},
			    TRANS_DP_CTL::VsyncActiveHigh{mode.vsyncPolarity == 2},
			    TRANS_DP_CTL::HsyncActiveHigh{mode.hsyncPolarity == 2}
			);
		}
		// h: Enable PCH transcoder
		regs::modify<TRANS_CHICKEN2>(
		    mmio,
		    transcoder,
		    TRANS_CHICKEN2::TimingOverride{true},
		    TRANS_CHICKEN2::FrameStartDelay{0}
		);
		regs::modify<TRANS_CONF>(mmio, transcoder, TRANS_CONF::Enable{true});
		if (!regs::wait<TRANS_CONF>(mmio, transcoder, TRANS_CONF::State{true}, 100'000))
			lil_log(ERROR, "ivb: PCH transcoder %c did not start\n", 'A' + pipe);
		lil_sleep(100);
	}

	// 10: Enable the port; a DisplayPort port also trains its link.
	if (config.dp_link) {
		if (auto err = ivb::dp::enable_port(gpu, crtc->connector, *config.dp_link);
		    err != LIL_SUCCESS) {
			disable(gpu);
			// Try again on a slower link, as long as one carries the mode. Each retry lowers the
			// link rate at the same lane count or the lane count, so the retries end.
			if (ivb::dp::lower_link_limits(gpu, crtc->connector, *config.dp_link)) {
				lil_log(WARNING, "ivb: retrying on a slower DisplayPort link\n");
				return modeset(gpu);
			}
			return err;
		}
	} else {
		crtc->connector->set_state(
		    gpu, crtc->connector, crtc->connector->get_state(gpu, crtc->connector) | (1u << 31)
		);
		(void)crtc->connector->get_state(gpu, crtc->connector);
	}

	if (lvds) {
		// 11: Enable panel power through panel power sequencing
		regs::modify<PP_CONTROL>(mmio, PP_CONTROL::PowerStateTarget{true});
		// 12: Wait for panel power sequencing to reach enabled steady state
		if (!regs::wait(mmio, PP_STATUS::PanelPowerOn{true}, panel_power_timeout_us))
			lil_log(ERROR, "ivb: the panel did not power up\n");
		// 15: Enable panel backlight
		regs::write<BLC_PWM_CPU_CTL>(mmio, BLC_PWM_CPU_CTL::DutyCycle{0xFFFF});
		regs::modify<PP_CONTROL>(mmio, PP_CONTROL::BacklightEnable{true});
	}

	report_underruns(gpu, pipe);
	return LIL_SUCCESS;
}

template struct CrtcOps<Generation::SandyBridge>;
template struct CrtcOps<Generation::IvyBridge>;

// A modeset fits if every mode can be driven on its connector, there is a pipe for each CRTC, and
// the distinct DPLL values fit into the PCH DPLLs, which is how claim() hands them out.
template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
LilError
GpuOps<G>::check_crtc_modes(size_t count, LilCrtc *const *crtcs, const LilModeInfo *modes) {
	if (count > usable_pipes)
		return LIL_NO_RESOURCES;

	// HDMI and DisplayPort share the pins of a digital port, so only one of its connectors can be
	// enabled.
	//
	// SNB: IHD-OS-V3 Pt3-05 11, 3.8.1 DP_CTL, p. 86
	auto on_digital_port = [](const LilConnector *con) {
		return con->type == HDMI || con->type == DISPLAYPORT;
	};
	for (size_t i = 0; i < count; i++) {
		for (size_t j = i + 1; j < count; j++) {
			auto a = crtcs[i]->connector;
			auto b = crtcs[j]->connector;
			if (on_digital_port(a) && on_digital_port(b)
			    && ivb::digital_port(a) == ivb::digital_port(b))
				return LIL_NO_RESOURCES;
		}
	}

	struct DpllValues {
		uint32_t fp;
		uint32_t ctl;
	};
	std::array<DpllValues, usable_pipes> used{};
	size_t num_used = 0;

	for (size_t i = 0; i < count; i++) {
		ModeConfig config;
		if (auto err = compute_config<G>(this, crtcs[i]->connector, modes[i], &config);
		    err != LIL_SUCCESS)
			return err;

		bool shared = false;
		for (size_t j = 0; j < num_used; j++)
			shared |= used[j].fp == config.fp && used[j].ctl == config.dpll;
		if (shared)
			continue;
		if (num_used == dplls.size())
			return LIL_NO_RESOURCES;
		used[num_used++] = {.fp = config.fp, .ctl = config.dpll};
	}
	return LIL_SUCCESS;
}

template LilError
GpuOps<Generation::SandyBridge>::check_crtc_modes(size_t, LilCrtc *const *, const LilModeInfo *);
template LilError
GpuOps<Generation::IvyBridge>::check_crtc_modes(size_t, LilCrtc *const *, const LilModeInfo *);
