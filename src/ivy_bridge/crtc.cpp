#include <array>
#include <lil/imports.h>
#include <optional>
#include <stdbool.h>

#include "regs/pch_display.hpp"
#include "src/gpu.hpp"
#include "src/ivy_bridge/digital-port.hpp"
#include "src/ivy_bridge/dp.hpp"
#include "src/ivy_bridge/ivb.hpp"

#define BLC_PWM_CTL 0x48250
#define BLM_PWM_ENABLE (1u << 31)
#define SBLC_BLM_CTL1 0xC8250
#define BLM_PCH_PWM_ENABLE (1u << 31)
#define BLC_PWM_CPU_CTL 0x48254
#define CUR_CTL_BASE 0x70080
#define PRI_CTL_BASE 0x70180
#define PRI_LINOFF_BASE 0x70184
#define PRI_STRIDE_BASE 0x70188
#define PRI_SURF_BASE 0x7019C
#define plane_ctl_off 0x1000
#define PIPE_CONF_BASE 0x70008
#define VGA_CONTROL 0x41000
#define PF_CTRL_BASE 0x68080
#define PF_WIN_SZ_BASE 0x68074
#define PF_WIN_POS_BASE 0x68070
#define panel_fitter_reg_off 0x800
#define FDI_TX_CTL_BASE 0x60100
#define FDI_RX_CTL_BASE 0xF000C
#define fdi_reg_off 0x1000
#define FDI_LINK_TRAIN_NONE (3 << 28)
#define FDI_LINK_TRAIN_PATTERN_1 (0 << 28)
#define FDI_LINK_TRAIN_PATTERN_2 (1 << 28)
#define FDI_LINK_TRAIN_PATTERN_IDLE (2 << 28)
#define FDI_LINK_TRAIN_NONE_IVB (3 << 8)
#define FDI_LINK_TRAIN_PATTERN_1_IVB (0 << 8)
#define FDI_LINK_TRAIN_PATTERN_2_IVB (1 << 8)
#define FDI_LINK_TRAIN_PATTERN_MASK_CPT (3 << 8)
#define FDI_LINK_TRAIN_PATTERN_1_CPT (0 << 8)
#define FDI_LINK_TRAIN_PATTERN_2_CPT (1 << 8)
#define PIPECONF_BPC_MASK (0x7 << 5)
#define PP_CONTROL 0xC7204
#define PP_STATUS 0xC7200
#define PP_ON 1 << 0
#define PP_STATUS_ON 1 << 31
#define LVDS_CTL 0xE1180
#define LVDS_PORT_EN (1u << 31)
#define TRANS_CONF_BASE 0xF0008
#define trans_reg_off 0x1000
#define TRANS_ENABLE (1u << 31)
#define TRANS_STATE_ENABLE (1 << 30)
#define TRANS_WORKAROUND_REG_BASE 0xf0064
#define trans_workwaround_off 0x1000
#define TRANS_WORKAROUND_TIMING_OVERRIDE (1u << 31)
#define DPLL_SEL 0xC7000
#define FDI_PCDCLK (1 << 4)
#define FDI_TX_PLL_ENABLE (1 << 14)
#define FDI_RX_PLL_ENABLE (1 << 13)
#define HTOTAL_BASE 0x60000
#define HBLANK_BASE 0x60004
#define HSYNC_BASE 0x60008
#define VTOTAL_BASE 0x6000C
#define VBLANK_BASE 0x60010
#define VSYNC_BASE 0x60014
#define SRCSZ_BASE 0x6001C
#define M_1_VALUE_BASE 0x60030
#define N_1_VALUE_BASE 0x60034
#define LINK_M_1_VALUE_BASE 0x60040
#define LINK_N_1_VALUE_BASE 0x60044
#define PIPE_ENABLE (1u << 31)
#define PLANE_ENABLE (1u << 31)
#define FDI_RX_TU_SIZE_BASE 0xF0030
#define FDI_RX_IMR_BASE 0xf0018
#define FDI_RX_SYMBOL_LOCK (1 << 9)
#define FDI_RX_BIT_LOCK (1 << 8)
#define FDI_COMPOSITE_SYNC (1 << 11)
#define FDI_LINK_TRAIN_VOL_EMP_MASK (0x3f << 22)
#define FDI_DP_PORT_WIDTH_MASK (7 << 19)
#define FDI_LINK_TRAIN_AUTO (1 << 10)
#define FDI_LINK_TRAIN_400MV_0DB_SNB_B (0x0 << 22)
#define FDI_LINK_TRAIN_400MV_6DB_SNB_B (0x3a << 22)
#define FDI_LINK_TRAIN_600MV_3_5DB_SNB_B (0x39 << 22)
#define FDI_LINK_TRAIN_800MV_0DB_SNB_B (0x38 << 22)
#define FDI_ENABLE (1u << 31)
#define FDI_RX_MISC 0xF0010
#define FDI_RX_TP1_TO_TP2_48 (2 << 20)
#define FDI_RX_FDI_DELAY_90 (0x90 << 0)
#define FDI_RX_IIR 0xf0014
#define TRANS_DP_CTL_BASE 0xE0300
#define TRANS_DP_ENABLE (1u << 31)
#define TRANS_DP_PORT_SEL_MASK (3u << 29)
#define TRANS_DP_PORT_SEL_NONE (3u << 29)
#define TRANS_DP_PORT_SEL_SHIFT 29
#define TRANS_DP_ENH_FRAMING (1u << 18)
#define TRANS_DP_BPC_SHIFT 9
#define TRANS_DP_VSYNC_ACTIVE_HIGH (1u << 4)
#define TRANS_DP_HSYNC_ACTIVE_HIGH (1u << 3)
#define DPLL_VCO_ENABLE (1u << 31)
#define DPLLA_CTL 0xC6014
#define DPLLB_CTL 0xC6018
#define WM0_PIPE_BASE 0x45100
#define WM0_PIPE_C 0x45200
#define WM_LP_BASE 0x45108
#define WM_LP_ENABLE (1u << 31)
#define DE_IMR 0x44004
#define DE_IIR 0x44008
#define ERR_INT 0x44040
#define SERR_INT 0xC4040
#define PCH_FP0_BASE 0xC6040
#define PCH_FP1_BASE 0xC6044
#define pch_fp_off 0x8
#define PCH_HTOTAL_BASE 0xE0000
#define PCH_HBLANK_BASE 0xE0004
#define PCH_HSYNC_BASE 0xE0008
#define PCH_VTOTAL_BASE 0xE000C
#define PCH_VBLANK_BASE 0xE0010
#define PCH_VSYNC_BASE 0xE0014
#define PCH_M_1 0xE0030
#define PCH_N_1 0xE0034
#define PCH_LINK_M_1 0xE0040
#define PCH_LINK_N_1 0xE0044
#define FDI_TX_ENHANCE_FRAME_ENABLE (1 << 18)
#define FDI_RX_ENHANCE_FRAME_ENABLE (1 << 6)
#define FDI_LINK_TRAIN_NORMAL_CPT (3 << 8)
#define GMBUS_SELECT 0xC5100
#define GMBUS_COMMAND_STATUS 0xC5104
#define GMBUS_STATUS 0xC5108
#define GMBUS_DATA 0xC510C
#define GMBUS_IRMASK 0xC5110
#define GMBUS_2BYTEINDEX 0xC5120
#define GMBUS_AKSV_SELECT (1 << 11)
#define GMBUS_RATE_100KHZ (0 << 8)
#define GMBUS_RATE_50KHZ (1 << 8)
#define GMBUS_RATE_400KHZ (2 << 8) /* reserved on Pineview */
#define GMBUS_RATE_1MHZ (3 << 8)   /* reserved on Pineview */
#define GMBUS_HOLD_EXT (1 << 7)    /* 300ns hold time, rsvd on Pineview */
#define GMBUS_BYTE_CNT_OVERRIDE (1 << 6)
#define GMBUS_SW_CLR_INT (1u << 31)
#define GMBUS_SW_RDY (1 << 30)
#define GMBUS_ENT (1 << 29) /* enable timeout */
#define GMBUS_CYCLE_NONE (0 << 25)
#define GMBUS_CYCLE_WAIT (1 << 25)
#define GMBUS_CYCLE_INDEX (2 << 25)
#define GMBUS_CYCLE_STOP (4 << 25)
#define GMBUS_BYTE_COUNT_SHIFT 16
#define GMBUS_BYTE_COUNT_MAX 256U
#define GEN9_GMBUS_BYTE_COUNT_MAX 511U
#define GMBUS_SLAVE_INDEX_SHIFT 8
#define GMBUS_SLAVE_ADDR_SHIFT 1
#define GMBUS_SLAVE_READ (1 << 0)
#define GMBUS_SLAVE_WRITE (0 << 0)
#define GMBUS_INUSE (1 << 15)
#define GMBUS_HW_WAIT_PHASE (1 << 14)
#define GMBUS_STALL_TIMEOUT (1 << 13)
#define GMBUS_INT (1 << 12)
#define GMBUS_HW_RDY (1 << 11)
#define GMBUS_SATOER (1 << 10)
#define GMBUS_ACTIVE (1 << 9)
#define GMBUS_SLAVE_TIMEOUT_EN (1 << 4)
#define GMBUS_NAK_EN (1 << 3)
#define GMBUS_IDLE_EN (1 << 2)
#define GMBUS_HW_WAIT_EN (1 << 1)
#define GMBUS_HW_RDY_EN (1 << 0)
#define GMBUS_2BYTE_INDEX_EN (1u << 31)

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

// PCH DPLL reference: the 120 MHz SSC output for LVDS and the 120 MHz non-spread output otherwise
// (see program_dref()).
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

// SNB: IHD-OS-V3 Pt3-05 11, 2.3.2 DPLL_FP0, pp. 37-38
static uint32_t pch_fp_value(PllParams params) {
	uint32_t val = (params.n << 16) | (params.m1 << 8) | params.m2;
	// CB tuning improves the jitter and VCO headroom below an M/N ratio of 21, the ratio for HDMI
	// and single channel LVDS with the 120 MHz reference.
	if (compute_m(params) < 21 * (params.n + 2))
		val |= 3u << 22;
	return val;
}

// SNB: IHD-OS-V3 Pt3-05 11, 2.3.1 DPLL_CTL, pp. 34-36
static uint32_t pch_dpll_value(PllParams params, LilConnectorType type) {
	uint32_t p1 = 1u << (params.p1 - 1);
	uint32_t val = (p1 << 16) | p1; // P1 for FPx0 and FPx1
	if (type == LVDS) {
		val |= 2u << 26;                         // mode: LVDS
		val |= (params.p2 == 7 ? 1u : 0u) << 24; // P2: /14 single channel, /7 dual channel
		val |= 3u << 13;                         // reference: SSC input
	} else {
		val |= 1u << 30;                         // high speed IO clock, required for HDMI
		val |= 1u << 26;                         // mode: non-LVDS
		val |= (params.p2 == 5 ? 1u : 0u) << 24; // P2: /10 up to 225 MHz, /5 above
		// reference: DREFCLK (000b); HDMI multiplier: 1x (000b)
	}
	return val;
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
static LilError
compute_pixel_dpll(const LilConnector *con, const LilModeInfo &mode, ModeConfig *config) {
	PllParams params = {};
	if (!find_params(&con->limits, &mode, &params))
		return LIL_INVALID_PLL;
	config->fp = pch_fp_value(params);
	config->dpll = pch_dpll_value(params, con->type);
	return LIL_SUCCESS;
}

static LilError
compute_lvds_config(const LilConnector *con, const LilModeInfo &mode, ModeConfig *config) {
	// TODO: take the panel's bpc from the VBT.
	config->bpc = 6;
	return compute_pixel_dpll(con, mode, config);
}

static LilError
compute_hdmi_config(const LilConnector *con, const LilModeInfo &mode, ModeConfig *config) {
	// TODO: use 12 bpc on sinks that support it.
	config->bpc = 8;
	return compute_pixel_dpll(con, mode, config);
}

// For DisplayPort, the PCH DPLL runs at the link's symbol clock, with the divisors that Linux
// uses: 120 MHz * 81 / 3 / 20 = 162 MHz and 120 MHz * 90 / 4 / 10 = 270 MHz.
static constexpr PllParams dp_dpll_162 = {.n = 1, .m1 = 12, .m2 = 9, .p1 = 2, .p2 = 10};
static constexpr PllParams dp_dpll_270 = {.n = 2, .m1 = 14, .m2 = 8, .p1 = 1, .p2 = 10};

// The sink's capabilities come from what the connector last read, so that checks don't talk to
// the sink.
static LilError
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
	config->fp = pch_fp_value(params);
	config->dpll = pch_dpll_value(params, DISPLAYPORT);
	config->dp_link = *link;
	config->transcoder_m_n = compute_link_m_n(clock, bpp, link->link_clock, link->lanes);
	return LIL_SUCCESS;
}

static LilError
compute_config(Gpu *gpu, const LilConnector *con, const LilModeInfo &mode, ModeConfig *out) {
	Hertz<Prefix::Kilo> clock{mode.clock};
	if (clock > ivb::max_pipe_pixel_clock)
		return LIL_NO_RESOURCES;

	ModeConfig config = {};
	LilError err;
	switch (con->type) {
		case LVDS:
			err = compute_lvds_config(con, mode, &config);
			break;
		case HDMI:
			err = compute_hdmi_config(con, mode, &config);
			break;
		case DISPLAYPORT:
			err = compute_dp_config(gpu, con, mode, &config);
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
// HDMI/DVI. With an LVDS panel, also the integrated 120 MHz SSC source and its SSC1 modulator, as
// the PCH DPLL uses the SSC input for LVDS.
static void program_dref(Gpu *gpu, bool ssc) {
	volatile uint32_t *dref = (uint32_t *)(gpu->mmio_start + 0xC6200);
	uint32_t val = 2u << 9;
	if (ssc)
		val |= (2u << 11) | (1u << 1);
	if (*dref != val) {
		*dref = val;
		(void)*dref;
		lil_usleep(200);
	}
}

// Writes M/N values to a DATAM register and the DATAN, LINKM and LINKN registers after it, with a
// TU size of 64.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.2 Transcoder M/N Values, pp. 62-64
static void write_link_m_n(volatile uint32_t *data_m, const LinkMN &m_n) {
	data_m[0] = (0b111111 << 25) | m_n.data_m;
	data_m[1] = m_n.data_n;
	data_m[4] = m_n.link_m;
	// Written last, as it arms the others.
	data_m[5] = m_n.link_n;
}

static void set_mask(volatile uint32_t *reg, bool set, uint32_t mask) {
	if (set) {
		*reg = *reg | mask;
	} else {
		*reg = *reg & ~mask;
	}
}

static void wait_mask(volatile uint32_t *reg, bool set, uint32_t mask) {
	if (set) {
		while (!(*reg & mask)) {
		}
	} else {
		while ((*reg & mask)) {
		}
	}
}

namespace {

volatile uint32_t *reg(Gpu *gpu, uint32_t offset) {
	return (volatile uint32_t *)(gpu->mmio_start + offset);
}

// CPT has PCH transcoders A, B and C, also when paired with SNB, which only has two pipes.
constexpr uint32_t num_pch_transcoders = 3;

// The PCH ports, each of which is enabled by bit 31: DAC_CTL, HDMI_CTL B to D, LVDS_CTL and
// DP_CTL B to D.
constexpr uint32_t pch_port_ctl[] = {
    0xE1100, 0xE1140, 0xE1150, 0xE1160, 0xE1180, 0xE4100, 0xE4200, 0xE4300
};

// The steps below follow the display disable sequence of the PRM.
//
// SNB: IHD-OS-V3 Pt2-05 11, 1.1.2 Display Mode Set Sequence, pp. 9-10

// 1, 2: Disable the backlight, then the panel power through panel power sequencing.
void disable_panel(Gpu *gpu) {
	volatile uint32_t *pp_control = reg(gpu, PP_CONTROL);
	*pp_control |= 0xABCD0000; // unlock the panel power sequencer registers
	*reg(gpu, BLC_PWM_CPU_CTL) = 0;
	set_mask(pp_control, 0, PP_ON);
	wait_mask(reg(gpu, PP_STATUS), 0, PP_STATUS_ON);
}

void disable_vga(Gpu *gpu) {
	// Turn the screen off through SR01 first, then disable the VGA plane.
	if (lil_outb && lil_inb) {
		lil_outb(0x3C4, 1);
		lil_outb(0x3C5, lil_inb(0x3C5) | (1 << 5));
		lil_usleep(100);
	}
	volatile uint32_t *vga_control = reg(gpu, VGA_CONTROL);
	set_mask(vga_control, 1, (1u << 31));
	(void)*vga_control;
}

// 3 to 8: Disable the planes, the pipe and the panel fitter of a pipe.
void disable_pipe(Gpu *gpu, uint32_t pipe) {
	volatile uint32_t *pri_surf = reg(gpu, PRI_SURF_BASE + pipe * 0x1000);
	set_mask(reg(gpu, PRI_CTL_BASE + pipe * 0x1000), 0, PLANE_ENABLE);
	set_mask(reg(gpu, CUR_CTL_BASE + pipe * 0x1000), 0, (1u << 31));
	*pri_surf = *pri_surf;

	volatile uint32_t *pipe_config = reg(gpu, PIPE_CONF_BASE + pipe * 0x1000);
	set_mask(pipe_config, 0, PIPE_ENABLE);
	wait_mask(pipe_config, 0, (1 << 30));

	*reg(gpu, PF_WIN_POS_BASE + pipe * panel_fitter_reg_off) = 0;
	*reg(gpu, PF_CTRL_BASE + pipe * panel_fitter_reg_off) = 0;
	*reg(gpu, PF_WIN_SZ_BASE + pipe * panel_fitter_reg_off) = 0;
}

// 10a: Disable the CPU FDI transmitter and the PCH FDI receiver of a pipe, clearing the auto
// training bits in the same write as the enable bits.
void disable_fdi(Gpu *gpu, uint32_t pipe) {
	volatile uint32_t *fdi_tx_ctl = reg(gpu, FDI_TX_CTL_BASE + pipe * fdi_reg_off);
	volatile uint32_t *fdi_rx_ctl = reg(gpu, FDI_RX_CTL_BASE + pipe * fdi_reg_off);
	set_mask(fdi_tx_ctl, 0, FDI_ENABLE | FDI_LINK_TRAIN_AUTO);
	(void)*fdi_tx_ctl;
	set_mask(fdi_rx_ctl, 0, FDI_ENABLE | FDI_LINK_TRAIN_AUTO);
	(void)*fdi_rx_ctl;
}

// 10c to 10e: Disable a PCH transcoder and wait for it to be off.
void disable_pch_transcoder(Gpu *gpu, uint32_t transcoder) {
	volatile uint32_t *trans_conf = reg(gpu, TRANS_CONF_BASE + transcoder * trans_reg_off);
	*trans_conf = 0;
	wait_mask(trans_conf, 0, TRANS_STATE_ENABLE);
	set_mask(
	    reg(gpu, TRANS_WORKAROUND_REG_BASE + transcoder * trans_workwaround_off),
	    0,
	    TRANS_WORKAROUND_TIMING_OVERRIDE
	);
	// The port select must be None whenever the DisplayPort output is disabled.
	//
	// SNB: IHD-OS-V3 Pt3-05 11, 3.4.1 TRANS_DP_CTL, p. 72
	volatile uint32_t *trans_dp_ctl = reg(gpu, TRANS_DP_CTL_BASE + transcoder * trans_reg_off);
	*trans_dp_ctl =
	    (*trans_dp_ctl & ~(TRANS_DP_ENABLE | TRANS_DP_PORT_SEL_MASK)) | TRANS_DP_PORT_SEL_NONE;
}

// DPLL_SEL, per transcoder: enable bit 3/7/11 and DPLL select bit 0/4/8 (0 = DPLL A, 1 = DPLL B).
uint32_t dpll_sel_bits(uint32_t transcoder, uint32_t dpll) {
	return (1u << (3 + 4 * transcoder)) | (dpll << (4 * transcoder));
}

// 10f: Stop clocking a PCH transcoder from a DPLL.
void deselect_dpll(Gpu *gpu, uint32_t transcoder) {
	volatile uint32_t *dpll_sel = reg(gpu, DPLL_SEL);
	*dpll_sel = *dpll_sel & ~dpll_sel_bits(transcoder, 1);
	(void)*dpll_sel;
}

volatile uint32_t *dpll_ctl(Gpu *gpu, uint32_t dpll) {
	return reg(gpu, dpll ? DPLLB_CTL : DPLLA_CTL);
}

// 10h: Once no PCH transcoder is enabled anymore, switch the FDI receivers back to rawclk and
// disable the FDI PLLs.
void disable_fdi_plls(Gpu *gpu, uint32_t num_pipes) {
	for (uint32_t t = 0; t < num_pch_transcoders; t++) {
		if (*reg(gpu, TRANS_CONF_BASE + t * trans_reg_off) & TRANS_ENABLE)
			return;
	}

	for (uint32_t pipe = 0; pipe < num_pipes; pipe++) {
		volatile uint32_t *fdi_tx_ctl = reg(gpu, FDI_TX_CTL_BASE + pipe * fdi_reg_off);
		volatile uint32_t *fdi_rx_ctl = reg(gpu, FDI_RX_CTL_BASE + pipe * fdi_reg_off);
		set_mask(fdi_rx_ctl, 0, FDI_PCDCLK);
		(void)*fdi_rx_ctl;
		set_mask(fdi_tx_ctl, 0, FDI_TX_PLL_ENABLE);
		(void)*fdi_tx_ctl;
		set_mask(fdi_rx_ctl, 0, FDI_RX_PLL_ENABLE);
		(void)*fdi_rx_ctl;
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
	set_mask(dpll_ctl(gpu, gpu->pipes[crtc->pipe_id].dpll), 0, DPLL_VCO_ENABLE);
}

// The default of the main watermarks, which the PRM gives as safe for every mode that the memory
// configuration supports.
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.8 Display Watermark Registers, pp. 50-51
// IVB: IHD-OS-V3 Pt3-05 12, WM_PIPE_A to WM_PIPE_C, pp. 33-34
constexpr uint32_t wm0_default = 0x00783818;

uint32_t wm0_reg(uint32_t pipe) { return pipe == 2 ? WM0_PIPE_C : WM0_PIPE_BASE + 4 * pipe; }

// WM1 to WM3, the low power watermarks.
constexpr uint32_t num_lp_wm = 3;

// The low power watermarks are only used with a single pipe enabled. lil does not compute them
// yet, so it keeps the firmware's, which were computed for the LVDS panel, while the LVDS panel is
// the only display, and disables them otherwise. Returns whether any were disabled.
//
// TODO: compute the low power watermarks from the memory latencies.
// SNB: IHD-OS-V3 Pt2-05 11, 2.8.3 WM1 to 2.8.5 WM3, pp. 52-54
template <Generation G>
bool update_lp_watermarks(GpuImpl<G> *gpu) {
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
	if (active == 1 && only->connector->type == LVDS) {
		for (uint32_t i = 0; i < num_lp_wm; i++)
			*reg(gpu, WM_LP_BASE + 4 * i) = gpu->firmware_lp_wm[i];
		return false;
	}

	bool disabled = false;
	for (uint32_t i = num_lp_wm; i-- > 0;) {
		volatile uint32_t *wm = reg(gpu, WM_LP_BASE + 4 * i);
		disabled |= (*wm & WM_LP_ENABLE) != 0;
		set_mask(wm, 0, WM_LP_ENABLE);
	}
	return disabled;
}

// The FIFO underrun status bits of a CPU pipe and of a PCH transcoder. SNB reports pipe underruns
// in DEIIR, which only latches them while they are unmasked in DEIMR; IVB reports them in ERR_INT.
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.5.1 Display Engine Interrupt Registers Bit Definition, pp. 24-25
// IVB: IHD-OS-V3 Pt3-05 12, 3.4.4 ERR_INT, p. 24; IHD-OS-V3 Pt4-05 12, 2.1.7 SERR_INT, p. 13
template <Generation G>
uint32_t pipe_underrun_reg() {
	return G == Generation::SandyBridge ? DE_IIR : ERR_INT;
}

template <Generation G>
uint32_t pipe_underrun_bit(uint32_t pipe) {
	return G == Generation::SandyBridge ? 1u << (8 * pipe) : 1u << (3 * pipe);
}

uint32_t transcoder_underrun_bit(uint32_t transcoder) { return 1u << (3 * transcoder); }

// Logs FIFO underruns of the pipe or its PCH transcoder in the frames after a modeset, which leave
// the display partly or entirely black.
template <Generation G>
void report_underruns(GpuImpl<G> *gpu, uint32_t pipe) {
	volatile uint32_t *pipe_status = reg(gpu, pipe_underrun_reg<G>());
	volatile uint32_t *pch_status = reg(gpu, SERR_INT);
	// Underruns while the pipe comes up are expected, so only the following frames count.
	*pipe_status = pipe_underrun_bit<G>(pipe);
	*pch_status = transcoder_underrun_bit(pipe);
	lil_sleep(50);

	if (*pipe_status & pipe_underrun_bit<G>(pipe))
		lil_log(WARNING, "ivb: FIFO underrun on pipe %c\n", 'A' + pipe);
	if (*pch_status & transcoder_underrun_bit(pipe))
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
	for (uint32_t pipe = 0; pipe < num_pipes; pipe++)
		firmware_pipes += (*reg(gpu, PIPE_CONF_BASE + pipe * 0x1000) & PIPE_ENABLE) != 0;
	bool firmware_lvds = (*reg(gpu, LVDS_CTL) & LVDS_PORT_EN) && firmware_pipes == 1;
	for (uint32_t i = 0; i < num_lp_wm; i++)
		gpu->firmware_lp_wm[i] = firmware_lvds ? *reg(gpu, WM_LP_BASE + 4 * i) : 0;

	// Turn off whatever the firmware left enabled, so that each CRTC only needs to disable what
	// it enabled itself.
	disable_panel(gpu);
	disable_vga(gpu);
	for (uint32_t pipe = 0; pipe < num_pipes; pipe++)
		disable_pipe(gpu, pipe);
	for (uint32_t pipe = 0; pipe < num_pipes; pipe++)
		disable_fdi(gpu, pipe);
	lil_sleep(1);
	for (uint32_t port : pch_port_ctl)
		set_mask(reg(gpu, port), 0, (1u << 31));
	lil_sleep(1);
	for (uint32_t transcoder = 0; transcoder < num_pch_transcoders; transcoder++) {
		disable_pch_transcoder(gpu, transcoder);
		deselect_dpll(gpu, transcoder);
	}
	for (uint32_t dpll = 0; dpll < gpu->dplls.size(); dpll++)
		set_mask(dpll_ctl(gpu, dpll), 0, DPLL_VCO_ENABLE);
	disable_fdi_plls(gpu, num_pipes);

	update_lp_watermarks(gpu);

	// SNB only latches pipe FIFO underruns in DEIIR while they are unmasked. They stay disabled in
	// DEIER, so they don't raise interrupts.
	if constexpr (G == Generation::SandyBridge) {
		for (uint32_t pipe = 0; pipe < num_pipes; pipe++)
			set_mask(reg(gpu, DE_IMR), 0, pipe_underrun_bit<G>(pipe));
	}

	// 11, 12 of the disable sequence and 2 of the enable sequence: the PCH reference clocks are
	// set up once, here, as the DPLLs of all pipes run from them.
	bool has_lvds = false;
	for (uint32_t i = 0; i < gpu->num_connectors; i++)
		has_lvds |= gpu->connectors[i].type == LVDS;
	program_dref(gpu, has_lvds);
}

template void init_display(GpuImpl<Generation::SandyBridge> *);
template void init_display(GpuImpl<Generation::IvyBridge> *);

} // namespace ivb

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void CrtcOps<G>::disable(GpuImpl<G> *gpu) {
	auto crtc = this;
	constexpr uint32_t num_pipes = regs::all<regs::Pipe, G>.size();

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
	disable_pch_transcoder(gpu, pipe);
	deselect_dpll(gpu, pipe);
	put_dpll(gpu, crtc);
	disable_fdi_plls(gpu, num_pipes);

	*reg(gpu, PIPE_CONF_BASE + pipe * 0x1000) &= ~(3u << 27);
	*reg(gpu, TRANS_WORKAROUND_REG_BASE + pipe * trans_workwaround_off) &= ~(3u << 27);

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
	if (auto err = compute_config(gpu, crtc->connector, mode, &config); err != LIL_SUCCESS) {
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

	// The low power watermarks must be off before a second pipe is enabled, which takes a vblank
	// of the pipe that is already running.
	if (update_lp_watermarks(gpu))
		lil_sleep(20);
	*reg(gpu, wm0_reg(pipe)) = wm0_default;

	volatile uint32_t *pp_control = (uint32_t *)(gpu->mmio_start + PP_CONTROL);
	volatile uint32_t *pp_status = (uint32_t *)(gpu->mmio_start + PP_STATUS);

	// Configure the port, which is enabled once the transcoder is.
	if (lvds) {
		*pp_control |= 0xABCD0000; // unlock the panel power sequencer registers

		// LVDS port on the pipe's transcoder with active-low syncs
		// TODO: take sync polarity, 18/24 bit and channel count from the mode/VBT
		volatile uint32_t *lvds_ctl = (uint32_t *)(gpu->mmio_start + LVDS_CTL);
		*lvds_ctl = (*lvds_ctl & ~(3u << 29)) | (pipe << 29) | (1 << 21) | (1 << 20);
	} else if (crtc->connector->type == HDMI) {
		// DVI, as the HDMI mode only makes sense with infoframes or audio.
		// TODO: HDMI mode with an AVI infoframe for sinks that support it.
		using regs::pch::HDMI_CTL;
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
	volatile uint32_t *pch_dpll_ctl = dpll_ctl(gpu, dpll);
	if (!binding->shared_dpll) {
		*reg(gpu, PCH_FP0_BASE + dpll * pch_fp_off) = fp_val;
		*reg(gpu, PCH_FP1_BASE + dpll * pch_fp_off) = fp_val;
		*pch_dpll_ctl = dpll_val;
		(void)*pch_dpll_ctl;
	}

	// this step is reordered due to the way linux does it
	// 6: Configure CPU pipe timings, M/N/TU, and other pipe settings
	volatile uint32_t *htotal =
	    (uint32_t *)(gpu->mmio_start + HTOTAL_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *hblank =
	    (uint32_t *)(gpu->mmio_start + HBLANK_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *hsync = (uint32_t *)(gpu->mmio_start + HSYNC_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *vtotal =
	    (uint32_t *)(gpu->mmio_start + VTOTAL_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *vblank =
	    (uint32_t *)(gpu->mmio_start + VBLANK_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *vsync = (uint32_t *)(gpu->mmio_start + VSYNC_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *srcsz = (uint32_t *)(gpu->mmio_start + SRCSZ_BASE + 0x1000 * crtc->pipe_id);
	*htotal = ((mode.htotal - 1) << 16) | (mode.hactive - 1);
	*hblank = ((mode.htotal - 1) << 16) | (mode.hactive - 1);
	*hsync = ((mode.hsyncEnd - 1) << 16) | (mode.hsyncStart - 1);
	*vtotal = ((mode.vtotal - 1) << 16) | (mode.vactive - 1);
	*vblank = ((mode.vtotal - 1) << 16) | (mode.vactive - 1);
	*vsync = ((mode.vsyncEnd - 1) << 16) | (mode.vsyncStart - 1);
	*srcsz = ((mode.hactive - 1) << 16) | (mode.vactive - 1);

	volatile uint32_t *pipe_m_1 =
	    (uint32_t *)(gpu->mmio_start + M_1_VALUE_BASE + 0x1000 * crtc->pipe_id);
	write_link_m_n(pipe_m_1, config.fdi_m_n);

	// Dither down to the 6 bpc of LVDS panels; don't inherit anything else (e.g. the gamma mode)
	// from the firmware.
	volatile uint32_t *pipe_config =
	    (uint32_t *)(gpu->mmio_start + PIPE_CONF_BASE + crtc->pipe_id * 0x1000);
	*pipe_config = (bpc_value(bpc) << 5) | (bpc < 8 ? (1u << 4) : 0);

	// 4: If enabling port on PCH:
	// a: Enable PCH FDI Receiver PLL, wait for warmup plus DMI latency
	volatile uint32_t *fdi_rx_ctl =
	    (uint32_t *)(gpu->mmio_start + FDI_RX_CTL_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *fdi_tx_ctl =
	    (uint32_t *)(gpu->mmio_start + FDI_TX_CTL_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *pch_trans_conf =
	    (uint32_t *)(gpu->mmio_start + TRANS_CONF_BASE + 0x1000 * crtc->pipe_id);
	// register used for different kinds of workarounds, the singular bits are unknown
	volatile uint32_t *pch_trans_workaround =
	    (uint32_t *)(gpu->mmio_start + TRANS_WORKAROUND_REG_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *dpll_sel = reg(gpu, DPLL_SEL);
	uint32_t val = *fdi_rx_ctl;
	val &= ~((7 << 19) | (7 << 16));
	val |= (lanes - 1) << 19;
	val |= bpc_value(bpc) << 16;
	*fdi_rx_ctl = val | FDI_RX_PLL_ENABLE;
	(void)*fdi_rx_ctl;
	lil_sleep(10);
	// b: Switch from Rawclk to PCDclk in FDI Receiver
	set_mask(fdi_rx_ctl, 1, FDI_PCDCLK);
	(void)*fdi_rx_ctl;
	lil_sleep(10);
	// c: Enable CPU FDI Transmitter PLL, wait for warmup
	set_mask(fdi_tx_ctl, 1, FDI_TX_PLL_ENABLE);
	(void)*fdi_tx_ctl;
	lil_sleep(10);
	// 7: Enable CPU pipe
	set_mask(pipe_config, 1, PIPE_ENABLE);
	(void)*pipe_config;
	// 8: Configure and enable CPU planes TODO do this based on planes
	volatile uint32_t *pri_surf =
	    (uint32_t *)(gpu->mmio_start + PRI_SURF_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *pri_stride =
	    (uint32_t *)(gpu->mmio_start + PRI_STRIDE_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *pri_linoff =
	    (uint32_t *)(gpu->mmio_start + PRI_LINOFF_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *primary_plane_control =
	    (uint32_t *)(gpu->mmio_start + PRI_CTL_BASE + crtc->pipe_id * 0x1000);

	// XRGB8888, trickle feed disabled
	*primary_plane_control = PLANE_ENABLE | (0b0110 << 26) | (1 << 14);
	*pri_stride = (mode.hactive * 4 + 63) & ~63u;
	*pri_linoff = crtc->planes[0].surface_address & 0xfff;
	*pri_surf = crtc->planes[0].surface_address & ~0xfff;

	volatile uint32_t *fdi_rx_tu_size =
	    (uint32_t *)(gpu->mmio_start + FDI_RX_TU_SIZE_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *fdi_rx_imr =
	    (uint32_t *)(gpu->mmio_start + FDI_RX_IMR_BASE + 0x1000 * crtc->pipe_id);
	volatile uint32_t *fdi_rx_misc =
	    (uint32_t *)(gpu->mmio_start + FDI_RX_MISC + 0x1000 * crtc->pipe_id);
	volatile uint32_t *fdi_rx_iir =
	    (uint32_t *)(gpu->mmio_start + FDI_RX_IIR + 0x1000 * crtc->pipe_id);

	const int snb_b_fdi_train_param[4] = {
	    FDI_LINK_TRAIN_400MV_0DB_SNB_B,
	    FDI_LINK_TRAIN_400MV_6DB_SNB_B,
	    FDI_LINK_TRAIN_600MV_3_5DB_SNB_B,
	    FDI_LINK_TRAIN_800MV_0DB_SNB_B,
	};

	// the CPU FDI transmitter selects the training pattern with bits 29:28 on SNB and 9:8 on IVB
	constexpr bool snb = G == Generation::SandyBridge;
	constexpr uint32_t tx_train_1 = snb ? FDI_LINK_TRAIN_PATTERN_1 : FDI_LINK_TRAIN_PATTERN_1_IVB;
	constexpr uint32_t tx_train_2 = snb ? FDI_LINK_TRAIN_PATTERN_2 : FDI_LINK_TRAIN_PATTERN_2_IVB;
	constexpr uint32_t tx_train_none = snb ? FDI_LINK_TRAIN_NONE : FDI_LINK_TRAIN_NONE_IVB;
	// composite sync is only required with three pipes, which SNB does not have
	constexpr uint32_t composite_sync = snb ? 0 : FDI_COMPOSITE_SYNC;

	if (!crtc->connector->on_pch) {
	} else {
		int retry = 0;
		int i = 0;

		// 9: If enabling port on PCH
		// a: Program PCH FDI Receiver TU size same as Transmitter TU size for TU error checking
		*fdi_rx_tu_size = *pipe_m_1 & (0x3f << 25);
		// b: if Auto Train FDI
		// i: Set pre-emphasis and voltage (iterate if training steps fail)
		// ii: Enable CPU FDI Transmitter and PCH FDI Receiver with auto training enabled
		// iii: Wait for FDI auto training time
		// iv: Read CPU FDI Transmitter register for auto train done
		val = *fdi_rx_imr;
		val &= ~FDI_RX_SYMBOL_LOCK;
		val &= ~FDI_RX_BIT_LOCK;
		*fdi_rx_imr = val;
		*fdi_rx_imr;
		(void)*fdi_rx_imr;

		lil_sleep(100);
		bool trained = false;
		for (i = 0; i < 8 && !trained; i++) {
			/* disable first in case we need to retry */
			uint32_t temp = *fdi_tx_ctl;
			temp &= ~(FDI_LINK_TRAIN_AUTO | tx_train_none);
			temp &= ~FDI_ENABLE;
			*fdi_tx_ctl = temp;

			temp = *fdi_rx_ctl;
			temp &= ~FDI_LINK_TRAIN_AUTO;
			temp &= ~FDI_LINK_TRAIN_PATTERN_MASK_CPT;
			temp &= ~FDI_ENABLE;
			*fdi_rx_ctl = temp;

			/* enable CPU FDI TX and PCH FDI RX */
			temp = *fdi_tx_ctl;
			temp &= ~FDI_DP_PORT_WIDTH_MASK;
			temp |= (lanes - 1) << 19;
			temp |= tx_train_1;
			temp &= ~FDI_LINK_TRAIN_VOL_EMP_MASK;
			temp |= snb_b_fdi_train_param[i / 2];
			temp |= composite_sync;
			*fdi_tx_ctl = temp | FDI_ENABLE;

			*fdi_rx_misc = FDI_RX_TP1_TO_TP2_48 | FDI_RX_FDI_DELAY_90;

			temp = *fdi_rx_ctl;
			temp |= FDI_LINK_TRAIN_PATTERN_1_CPT;
			temp |= composite_sync;
			*fdi_rx_ctl = temp | FDI_ENABLE;
			(void)*fdi_rx_ctl;
			lil_usleep(1);

			for (retry = 0; retry < 4; retry++) {
				temp = *fdi_rx_iir;
				if (temp & FDI_RX_BIT_LOCK) {
					*fdi_rx_iir = temp | FDI_RX_BIT_LOCK;
					break;
				}
				lil_usleep(1);
			}
			if (retry == 4) {
				continue;
			}
			// train 2
			temp = *fdi_tx_ctl;
			temp &= ~tx_train_none;
			temp |= tx_train_2;
			*fdi_tx_ctl = temp;

			temp = *fdi_rx_ctl;
			temp &= ~FDI_LINK_TRAIN_PATTERN_MASK_CPT;
			temp |= FDI_LINK_TRAIN_PATTERN_2_CPT;
			*fdi_rx_ctl = temp;
			(void)*fdi_rx_ctl;
			lil_usleep(2);

			for (retry = 0; retry < 4; retry++) {
				temp = *fdi_rx_iir;
				if (temp & FDI_RX_SYMBOL_LOCK) {
					*fdi_rx_iir = temp | FDI_RX_SYMBOL_LOCK;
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
			*pch_dpll_ctl = dpll_val | DPLL_VCO_ENABLE;
			(void)*pch_dpll_ctl;
			lil_usleep(150);
		}
		val = *dpll_sel;
		val &= ~dpll_sel_bits(pipe, 1);
		val |= dpll_sel_bits(pipe, dpll);
		*dpll_sel = val;
		(void)*dpll_sel;
		// f: Configure PCH transcoder timings, M/N/TU, and other transcoder settings
		volatile uint32_t *pch_htotal =
		    (uint32_t *)(gpu->mmio_start + PCH_HTOTAL_BASE + 0x1000 * crtc->pipe_id);
		volatile uint32_t *pch_hblank =
		    (uint32_t *)(gpu->mmio_start + PCH_HBLANK_BASE + 0x1000 * crtc->pipe_id);
		volatile uint32_t *pch_hsync =
		    (uint32_t *)(gpu->mmio_start + PCH_HSYNC_BASE + 0x1000 * crtc->pipe_id);
		volatile uint32_t *pch_vtotal =
		    (uint32_t *)(gpu->mmio_start + PCH_VTOTAL_BASE + 0x1000 * crtc->pipe_id);
		volatile uint32_t *pch_vblank =
		    (uint32_t *)(gpu->mmio_start + PCH_VBLANK_BASE + 0x1000 * crtc->pipe_id);
		volatile uint32_t *pch_vsync =
		    (uint32_t *)(gpu->mmio_start + PCH_VSYNC_BASE + 0x1000 * crtc->pipe_id);
		*pch_htotal = ((mode.htotal - 1) << 16) | (mode.hactive - 1);
		*pch_hblank = ((mode.htotal - 1) << 16) | (mode.hactive - 1);
		*pch_hsync = ((mode.hsyncEnd - 1) << 16) | (mode.hsyncStart - 1);
		*pch_vtotal = ((mode.vtotal - 1) << 16) | (mode.vactive - 1);
		*pch_vblank = ((mode.vtotal - 1) << 16) | (mode.vactive - 1);
		*pch_vsync = ((mode.vsyncEnd - 1) << 16) | (mode.vsyncStart - 1);

		volatile uint32_t *pch_pipe_m_1 =
		    (uint32_t *)(gpu->mmio_start + PCH_M_1 + 0x1000 * crtc->pipe_id);
		if (config.transcoder_m_n)
			write_link_m_n(pch_pipe_m_1, *config.transcoder_m_n);
		// the following procedure is not documented in the intel PRMs
		uint32_t temp = *fdi_tx_ctl;
		temp &= ~tx_train_none;
		temp |= tx_train_none | FDI_TX_ENHANCE_FRAME_ENABLE;
		*fdi_tx_ctl = temp;
		(void)*fdi_tx_ctl;
		temp = *fdi_rx_ctl;
		temp &= ~FDI_LINK_TRAIN_PATTERN_MASK_CPT;
		temp |= FDI_LINK_TRAIN_NORMAL_CPT;
		*fdi_rx_ctl = temp | FDI_RX_ENHANCE_FRAME_ENABLE;
		(void)*fdi_rx_ctl;
		// wait for the idle pattern before enabling fill start/end error correction
		lil_usleep(1000);
		set_mask(fdi_rx_ctl, 1, (1 << 27) | (1 << 26));
		(void)*fdi_rx_ctl;
		lil_sleep(100);

		if (config.dp_link) {
			uint32_t port = std::to_underlying(ivb::digital_port(crtc->connector));
			uint32_t trans_dp = TRANS_DP_ENABLE | (port << TRANS_DP_PORT_SEL_SHIFT)
			                    | (bpc_value(bpc) << TRANS_DP_BPC_SHIFT);
			if (config.dp_link->enhanced_framing)
				trans_dp |= TRANS_DP_ENH_FRAMING;
			// EDID sync polarity: 0 unspecified, 1 negative, 2 positive
			if (mode.hsyncPolarity == 2)
				trans_dp |= TRANS_DP_HSYNC_ACTIVE_HIGH;
			if (mode.vsyncPolarity == 2)
				trans_dp |= TRANS_DP_VSYNC_ACTIVE_HIGH;
			*reg(gpu, TRANS_DP_CTL_BASE + pipe * trans_reg_off) = trans_dp;
		}
		// h: Enable PCH transcoder
		temp = *pch_trans_workaround;
		temp |= (1u << 31);
		temp &= ~(3 << 27);
		*pch_trans_workaround = temp;
		set_mask(pch_trans_conf, 1, (1u << 31));
		wait_mask(pch_trans_conf, 1, (1 << 30));
		(void)*pch_trans_conf;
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
		set_mask(pp_control, 1, PP_ON);
		// 12: Wait for panel power sequencing to reach enabled steady state
		wait_mask(pp_status, 1, PP_STATUS_ON);
		// 15: Enable panel backlight
		// set_mask(backlight_pwm_data, 1, 0xffff);
		volatile uint32_t *cpu_backlight_ctl = (uint32_t *)(gpu->mmio_start + BLC_PWM_CPU_CTL);
		*cpu_backlight_ctl = 0xffff;
		set_mask(pp_control, 1, (1 << 2));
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
		if (auto err = compute_config(this, crtcs[i]->connector, modes[i], &config);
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
