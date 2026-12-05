#include <stdbool.h>

#include <lil/imports.h>
#include "src/ivy_bridge/crtc.hpp"

#define  BLC_PWM_CTL 0x48250
#define  BLM_PWM_ENABLE (1u << 31)
#define  SBLC_BLM_CTL1 0xC8250
#define  BLM_PCH_PWM_ENABLE (1u << 31)
#define  BLC_PWM_CPU_CTL 0x48254
#define  CUR_CTL_BASE 0x70080
#define  PRI_CTL_BASE 0x70180
#define  PRI_LINOFF_BASE 0x70184
#define  PRI_STRIDE_BASE 0x70188
#define  PRI_SURF_BASE 0x7019C
#define  plane_ctl_off 0x1000
#define  PIPE_CONF_BASE 0x70008
#define  VGA_CONTROL 0x41000
#define  PF_CTRL_BASE 0x68080
#define  PF_WIN_SZ_BASE 0x68074
#define  PF_WIN_POS_BASE 0x68070
#define  panel_fitter_reg_off 0x800
#define  FDI_TX_CTL_BASE 0x60100
#define  FDI_RX_CTL_BASE 0xF000C
#define  fdi_reg_off 0x1000
#define FDI_LINK_TRAIN_NONE (3 << 28)
#define FDI_LINK_TRAIN_PATTERN_1 (0 << 28)
#define FDI_LINK_TRAIN_PATTERN_2 (1 << 28)
#define FDI_LINK_TRAIN_PATTERN_IDLE (2 << 28)
#define  FDI_LINK_TRAIN_NONE_IVB (3 << 8)
#define  FDI_LINK_TRAIN_PATTERN_1_IVB  (0 << 8)
#define  FDI_LINK_TRAIN_PATTERN_2_IVB  (1 << 8)
#define  FDI_LINK_TRAIN_PATTERN_MASK_CPT (3 << 8)
#define  FDI_LINK_TRAIN_PATTERN_1_CPT (0 << 8)
#define  FDI_LINK_TRAIN_PATTERN_2_CPT (1 << 8)
#define  PIPECONF_BPC_MASK (0x7 << 5)
#define  PP_CONTROL 0xC7204
#define  PP_STATUS 0xC7200
#define  PP_ON 1 << 0
#define  PP_STATUS_ON 1 << 31
#define  LVDS_CTL 0xE1180
#define  LVDS_PORT_EN (1u << 31)
#define  TRANS_CONF_BASE 0xF0008
#define  trans_reg_off 0x1000
#define  TRANS_ENABLE (1u << 31)
#define  TRANS_STATE_ENABLE (1 << 30)
#define  TRANS_WORKAROUND_REG_BASE 0xf0064
#define  trans_workwaround_off 0x1000
#define  TRANS_WORKAROUND_TIMING_OVERRIDE (1u << 31)
#define  DPLL_SEL 0xC7000
#define  FDI_PCDCLK (1 << 4)
#define  FDI_TX_PLL_ENABLE (1 << 14)
#define  FDI_RX_PLL_ENABLE (1 << 13)
#define  HTOTAL_BASE 0x60000
#define  HBLANK_BASE 0x60004
#define  HSYNC_BASE 0x60008
#define  VTOTAL_BASE 0x6000C
#define  VBLANK_BASE 0x60010
#define  VSYNC_BASE 0x60014
#define  SRCSZ_BASE 0x6001C
#define  M_1_VALUE_BASE 0x60030
#define  N_1_VALUE_BASE 0x60034
#define  LINK_M_1_VALUE_BASE 0x60040
#define  LINK_N_1_VALUE_BASE 0x60044
#define  PIPE_ENABLE (1u << 31)
#define  PLANE_ENABLE (1u << 31)
#define  FDI_RX_TU_SIZE_BASE 0xF0030
#define  FDI_RX_IMR_BASE 0xf0018
#define  FDI_RX_SYMBOL_LOCK (1 << 9)
#define  FDI_RX_BIT_LOCK (1 << 8)
#define  FDI_COMPOSITE_SYNC (1 << 11)
#define  FDI_LINK_TRAIN_VOL_EMP_MASK (0x3f << 22)
#define  FDI_DP_PORT_WIDTH_MASK (7 << 19)
#define  FDI_LINK_TRAIN_AUTO (1 << 10)
#define  FDI_LINK_TRAIN_400MV_0DB_SNB_B (0x0 << 22)
#define  FDI_LINK_TRAIN_400MV_6DB_SNB_B (0x3a << 22)
#define  FDI_LINK_TRAIN_600MV_3_5DB_SNB_B (0x39 << 22)
#define  FDI_LINK_TRAIN_800MV_0DB_SNB_B (0x38 << 22)
#define  FDI_ENABLE (1u << 31)
#define  FDI_RX_MISC 0xF0010
#define  FDI_RX_TP1_TO_TP2_48 (2 << 20)
#define  FDI_RX_FDI_DELAY_90 (0x90 << 0)
#define  FDI_RX_IIR 0xf0014
#define  DPLLA_CTL 0xC6014
#define  DPLLB_CTL 0xC6018
#define  PCH_HTOTAL_BASE 0xE0000
#define  PCH_HBLANK_BASE 0xE0004
#define  PCH_HSYNC_BASE 0xE0008
#define  PCH_VTOTAL_BASE 0xE000C
#define  PCH_VBLANK_BASE 0xE0010
#define  PCH_VSYNC_BASE 0xE0014
#define  PCH_M_1 0xE0030
#define  PCH_N_1 0xE0034
#define  PCH_LINK_M_1 0xE0040
#define  PCH_LINK_N_1 0xE0044
#define  FDI_TX_ENHANCE_FRAME_ENABLE (1 << 18)
#define  FDI_RX_ENHANCE_FRAME_ENABLE (1 << 6)
#define  FDI_LINK_TRAIN_NORMAL_CPT (3 << 8)
#define  GMBUS_SELECT 0xC5100
#define  GMBUS_COMMAND_STATUS 0xC5104
#define  GMBUS_STATUS 0xC5108
#define  GMBUS_DATA 0xC510C
#define  GMBUS_IRMASK 0xC5110
#define  GMBUS_2BYTEINDEX 0xC5120
#define    GMBUS_AKSV_SELECT =	(1 << 11)
#define    GMBUS_RATE_100KHZ	(0 << 8)
#define    GMBUS_RATE_50KHZ	(1 << 8)
#define    GMBUS_RATE_400KHZ	(2 << 8) /* reserved on Pineview */
#define    GMBUS_RATE_1MHZ	(3 << 8) /* reserved on Pineview */
#define    GMBUS_HOLD_EXT	(1 << 7) /* 300ns hold time, rsvd on Pineview */
#define    GMBUS_BYTE_CNT_OVERRIDE (1 << 6)
#define    GMBUS_SW_CLR_INT	(1u << 31)
#define    GMBUS_SW_RDY		(1 << 30)
#define    GMBUS_ENT		(1 << 29) /* enable timeout */
#define    GMBUS_CYCLE_NONE	(0 << 25)
#define    GMBUS_CYCLE_WAIT	(1 << 25)
#define    GMBUS_CYCLE_INDEX	(2 << 25)
#define    GMBUS_CYCLE_STOP	(4 << 25)
#define    GMBUS_BYTE_COUNT_SHIFT 16
#define    GMBUS_BYTE_COUNT_MAX   256U
#define    GEN9_GMBUS_BYTE_COUNT_MAX 511U
#define    GMBUS_SLAVE_INDEX_SHIFT 8
#define    GMBUS_SLAVE_ADDR_SHIFT 1
#define    GMBUS_SLAVE_READ	(1 << 0)
#define    GMBUS_SLAVE_WRITE	(0 << 0)
#define    GMBUS_INUSE		(1 << 15)
#define    GMBUS_HW_WAIT_PHASE	(1 << 14)
#define    GMBUS_STALL_TIMEOUT	(1 << 13)
#define    GMBUS_INT		(1 << 12)
#define    GMBUS_HW_RDY		(1 << 11)
#define    GMBUS_SATOER		(1 << 10)
#define    GMBUS_ACTIVE		(1 << 9)
#define    GMBUS_SLAVE_TIMEOUT_EN (1 << 4)
#define    GMBUS_NAK_EN		(1 << 3)
#define    GMBUS_IDLE_EN		(1 << 2)
#define    GMBUS_HW_WAIT_EN	(1 << 1)
#define    GMBUS_HW_RDY_EN	(1 << 0)
#define    GMBUS_2BYTE_INDEX_EN	(1u << 31)

typedef struct PllParams {
    int n, m1, m2, p1, p2;
} PllParams;

static int compute_m(PllParams params) {
    return 5 * (params.m1 + 2) + (params.m2 + 2);
}

static int compute_p(PllParams params) {
    return params.p1 * params.p2;
}

static int compute_vco(PllParams params, int refclock) {
    int m = compute_m(params);
    return (refclock * m + (params.n + 2) / 2) / (params.n + 2);
}

static int compute_dot(PllParams params, int refclock) {
    int p = compute_p(params);
    return (compute_vco(params, refclock) + p / 2) / p;
}

static int abs (int i) {
  return i < 0 ? -i : i;
}

static bool check_params(PllParams params, int refclock, PllLilLimits limits) {
    if(params.n < limits.n.min || params.n > limits.n.max)
        return false;
    if(params.m1 < limits.m1.min || params.m1 > limits.m1.max)
        return false;
    if(params.m2 < limits.m2.min || params.m2 > limits.m2.max)
        return false;
    if(params.p1 < limits.p1.min || params.p1 > limits.p1.max)
        return false;

    if(params.m1 <= params.m2)
        return false;

    int m = compute_m(params);
    int p = compute_p(params);

    if(m < limits.m.min || m > limits.m.max)
        return false;
    if(p < limits.p.min || p > limits.p.max)
        return false;

    int dot = compute_dot(params, refclock);
    int vco = compute_vco(params, refclock);

    if(dot < limits.dot.min || dot > limits.dot.max)
        return false;
    if(vco < limits.vco.min || vco > limits.vco.max)
        return false;
    return true;
}

// PCH DPLL reference: 120 MHz SSC output (see program_dref()).
static constexpr int PCH_DPLL_REFCLK = 120000;

/*
 * Returns the closest set of divisors for the desired target clock with the given
 * refclk, or FALSE.  The returned values represent the clock equation:
 * reflck * (5 * (m1 + 2) + (m2 + 2)) / (n + 2) / p1 / p2.
 * n, m1 and m2 are register encodings; p1 and p2 are the actual dividers.
 *
 * Target and reference clocks are specified in kHz.
 */
static bool find_params(PllLilLimits* limits, LilModeInfo* mode, PllParams *params) {
    bool found = false;
    /* approximately equals target * 0.00585 */
    int target = mode->clock;
    int best_err = (target >> 8) + (target >> 9) + 1;
    int p2 = limits->p2.slow;

    for(int n = limits->n.min; n <= limits->n.max; ++n) {
        for(int m1 = limits->m1.max; m1 >= limits->m1.min; --m1) {
            for(int m2 = limits->m2.max; m2 >= limits->m2.min; --m2) {
                for(int p1 = limits->p1.max; p1 >= limits->p1.min; --p1) {
                    //n, m1, m2, p1, p2;
                    PllParams clock = {n, m1, m2, p1, p2};
                    if(!check_params(clock, PCH_DPLL_REFCLK, *limits)) {
                        continue;
                    }
                    int error = abs(compute_dot(clock, PCH_DPLL_REFCLK) - target);
                    if(error < best_err) {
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

static uint32_t pch_fp_value(PllParams params) {
	return (params.n << 16) | (params.m1 << 8) | params.m2;
}

static uint32_t pch_lvds_dpll_value(PllParams params) {
	uint32_t p1 = 1u << (params.p1 - 1);
	uint32_t val = 2u << 26; // mode: LVDS
	val |= (params.p2 == 7 ? 1u : 0u) << 24; // P2: /14 single channel, /7 dual channel
	val |= p1 << 16; // P1 for FPx0
	val |= 3u << 13; // reference: SSC input
	val |= p1; // P1 for FPx1
	return val;
}

// PCH_DREF_CONTROL: SSC source, non-spread source and 120 MHz SSC1 output enabled,
// as the PCH DPLL uses the SSC input for LVDS.
static void program_dref(struct LilGpu* gpu) {
    volatile uint32_t* dref = (uint32_t*)(gpu->mmio_start + 0xC6200);
    uint32_t val = (2u << 11) | (2u << 9) | (1u << 1);
    if (*dref != val) {
        *dref = val;
        (void)*dref;
        lil_usleep(200);
    }
}

// FDI data and link M/N for 6 bpc over one lane at 270 MHz, with a TU size of 64.
static void write_fdi_m_n(volatile uint32_t* data_m, uint32_t pixel_clock) {
    uint64_t clock = pixel_clock;
    data_m[0] = (0b111111 << 25) | (uint32_t)(clock * 18 * 0x800000 / (270000 * 8));
    data_m[1] = 0x800000;
    data_m[4] = (uint32_t)(clock * 0x100000 / 270000);
    data_m[5] = 0x100000;
}

static void set_mask (volatile uint32_t* reg, bool set, uint32_t mask) {
    if (set) {
        *reg = *reg | mask;
    } else {
        *reg = *reg & ~mask;
    }
}

static void wait_mask (volatile uint32_t* reg, bool set, uint32_t mask) {
    if (set) {
        while(!(*reg & mask)) {}
    } else {
        while((*reg & mask)) {}
    }
}

void lil_ivb_shutdown (struct LilGpu* gpu, struct LilCrtc* crtc) {
    //TODO: it might be necessary to disable interrupts for the gpu here.
    //or at least underrun reporting since there is apparently an hw bug
    //that raises them during modesetting.

    //3: Disable panel power through panel power sequencing (this does not seem to be done in linux so for now we don't do it)
    volatile uint32_t* pp_control = (uint32_t*)(gpu->mmio_start + PP_CONTROL);
    volatile uint32_t* pp_status = (uint32_t*)(gpu->mmio_start + PP_STATUS);
    *pp_control |= 0xABCD0000; // unlock the panel power sequencer registers
    set_mask(pp_control, 0, PP_ON);
    wait_mask(pp_status, 0, PP_STATUS_ON);

    //disable the backlight
    volatile uint32_t* cpu_backlight_ctl = (uint32_t*)(gpu->mmio_start + BLC_PWM_CPU_CTL);
    *cpu_backlight_ctl = 0;

    //4: Disable CPU planes (VGA or hires) on all pipes
    for (int i = 0; i < 3; i++) {
        volatile uint32_t* primary_plane_control = (uint32_t*)(gpu->mmio_start + PRI_CTL_BASE + i * 0x1000);
        volatile uint32_t* cursor_plane_control = (uint32_t*)(gpu->mmio_start + CUR_CTL_BASE + i * 0x1000);
        volatile uint32_t* pri_surf = (uint32_t*)(gpu->mmio_start + PRI_SURF_BASE + i * 0x1000);
        set_mask(primary_plane_control, 0, (1u << 31));
        set_mask(cursor_plane_control, 0, (1u << 31));
        *pri_surf = *pri_surf;
    }

    //disable vga: screen off through SR01 first, then disable the VGA plane
    if (lil_outb && lil_inb) {
        lil_outb(0x3C4, 1);
        lil_outb(0x3C5, lil_inb(0x3C5) | (1 << 5));
        lil_usleep(100);
    }
    volatile uint32_t* vga_control = (uint32_t*)(gpu->mmio_start + VGA_CONTROL);
    set_mask(vga_control, 1, (1u << 31));
    (void)*vga_control;

    //5: disable cpu pipe
    volatile uint32_t* pipe_config = (uint32_t*)(gpu->mmio_start + PIPE_CONF_BASE + crtc->pipe_id * 0x1000);
    set_mask(pipe_config, 0, (1u << 31));
    //6: Wait for CPU pipe off status
    wait_mask(pipe_config, 0, (1 << 30));

    //7: Disable CPU panel fitters
    for (int i = 0; i < 3; i++) {
        volatile uint32_t* pf_ctl = (uint32_t*)(gpu->mmio_start + PF_CTRL_BASE + panel_fitter_reg_off * i);
        volatile uint32_t* pf_winsz = (uint32_t*)(gpu->mmio_start + PF_WIN_SZ_BASE + panel_fitter_reg_off * i);
        volatile uint32_t* pf_winpos = (uint32_t*)(gpu->mmio_start + PF_WIN_POS_BASE + panel_fitter_reg_off * i);
        *pf_winpos = 0;
        *pf_ctl = 0;
        *pf_winsz = 0;
    }

    volatile uint32_t* fdi_rx_ctl = (uint32_t*)(gpu->mmio_start + FDI_RX_CTL_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* fdi_tx_ctl = (uint32_t*)(gpu->mmio_start + FDI_TX_CTL_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* pch_trans_conf = (uint32_t*)(gpu->mmio_start + TRANS_CONF_BASE + 0x1000 * crtc->pipe_id);
    //register used for different kinds of workarounds, the singular bits are unknown
    volatile uint32_t* pch_trans_workaround = (uint32_t*)(gpu->mmio_start + TRANS_WORKAROUND_REG_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* dpll_sel = (uint32_t*)(gpu->mmio_start + DPLL_SEL);
    volatile uint32_t* dpll_a_ctl = (uint32_t*)(gpu->mmio_start + DPLLA_CTL);
    volatile uint32_t* dpll_b_ctl = (uint32_t*)(gpu->mmio_start + DPLLB_CTL);

    if (!crtc->connector->on_pch) {
        //8: If disabling DisplayPort on PCH, write the DisplayPort control register bit 31 to 0b.
        //9: If disabling CPU embedded DisplayPort A
        //TODO add displayport support
    } else {
        //10: If disabling any port on PCH:
        //a: disable cpu fdi transmitter and pch fdi receiver, also clear the auto training bits in the same write as the disable bits
        set_mask(fdi_tx_ctl, 0, (1u << 31) | (1 << 10));
        (void)*fdi_tx_ctl;
        *fdi_rx_ctl &= ~((1u << 31) | (1 << 10));
        (void)*fdi_rx_ctl;
        lil_sleep(1);
        //b: disable port
        crtc->connector->set_state(
                gpu, crtc->connector,
                crtc->connector->get_state(gpu, crtc->connector) & ~(1u << 31)
            );
        lil_sleep(1);
        //c: disable pch transcoder
        *pch_trans_conf = 0;
        //d: Wait for PCH transcoder off status (PCH transcoder config register transcoder state)
        wait_mask(pch_trans_conf, 0, TRANS_STATE_ENABLE);
        set_mask(pch_trans_workaround, 0, TRANS_WORKAROUND_TIMING_OVERRIDE);
        //TODO e: Disable Transcoder DisplayPort Control if DisplayPort was used
        //f: Disable Transcoder DPLL Enable bit in DPLL_SEL
        //TODO: shared dpll support here
        //since we only support lvds at this point disable all dplls and enable only 1 later
        set_mask(dpll_sel, 0, (1 << 11) | (1 << 8) | (1 << 7) | (1 << 4) | (1 << 3) | (1 << 0));
        set_mask(dpll_a_ctl, 0, (1u << 31));
        set_mask(dpll_b_ctl, 0, (1u << 31));

        //TODO this should only be done if disabling the last pch transcoder
        set_mask(fdi_rx_ctl, 0, FDI_PCDCLK);
        //clear the auto training bits in the same write as the disable bits
        set_mask(fdi_rx_ctl, 0, FDI_RX_PLL_ENABLE | (1 << 10));
        (void)*fdi_rx_ctl;
        set_mask(fdi_tx_ctl, 0, FDI_TX_PLL_ENABLE | (1 << 10));
        (void)*fdi_tx_ctl;

        *pipe_config &= ~(3u << 27);
        *pch_trans_workaround &= ~(3u << 27);

        lil_sleep(100);
    }
}

//TODO check what "panel requirements" are
void lil_ivb_commit_modeset (struct LilGpu* gpu, struct LilCrtc* crtc) {
    lil_sleep(10);
    PllParams params = {};
    if (!find_params(&crtc->connector->limits, &crtc->current_mode, &params)) {
        lil_log(ERROR, "ivb: no PCH DPLL divisors for %u kHz\n", crtc->current_mode.clock);
        return;
    }
    LilModeInfo mode = crtc->current_mode;

    volatile uint32_t* pp_control = (uint32_t*)(gpu->mmio_start + PP_CONTROL);
    volatile uint32_t* pp_status = (uint32_t*)(gpu->mmio_start + PP_STATUS);
    *pp_control |= 0xABCD0000; // unlock the panel power sequencer registers

    //LVDS port on transcoder A with active-low syncs
    //TODO: take sync polarity, 18/24 bit and channel count from the mode/VBT
    volatile uint32_t* lvds_ctl = (uint32_t*)(gpu->mmio_start + LVDS_CTL);
    *lvds_ctl = (*lvds_ctl & ~(3u << 29)) | (1 << 21) | (1 << 20);

    //2: Enable PCH clock reference source and PCH SSC modulator, wait for warmup
    program_dref(gpu);

    //configure PCH DPLL A; it gets enabled after FDI training
    volatile uint32_t* dpll_a_ctl = (uint32_t*)(gpu->mmio_start + DPLLA_CTL);
    uint32_t dpll_val = pch_lvds_dpll_value(params);
    *(volatile uint32_t*)(gpu->mmio_start + 0xC6040) = pch_fp_value(params);
    *(volatile uint32_t*)(gpu->mmio_start + 0xC6044) = pch_fp_value(params);
    *dpll_a_ctl = dpll_val;
    (void)*dpll_a_ctl;

    //this step is reordered due to the way linux does it
    //6: Configure CPU pipe timings, M/N/TU, and other pipe settings
    volatile uint32_t* htotal = (uint32_t*)(gpu->mmio_start + HTOTAL_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* hblank = (uint32_t*)(gpu->mmio_start + HBLANK_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* hsync = (uint32_t*)(gpu->mmio_start  + HSYNC_BASE  + 0x1000 * crtc->pipe_id);
    volatile uint32_t* vtotal = (uint32_t*)(gpu->mmio_start + VTOTAL_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* vblank = (uint32_t*)(gpu->mmio_start + VBLANK_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* vsync = (uint32_t*)(gpu->mmio_start  + VSYNC_BASE  + 0x1000 * crtc->pipe_id);
    volatile uint32_t* srcsz = (uint32_t*)(gpu->mmio_start  + SRCSZ_BASE  + 0x1000 * crtc->pipe_id);
    *htotal = ((mode.htotal - 1) << 16) | (mode.hactive - 1);
    *hblank = ((mode.htotal - 1) << 16) | (mode.hactive - 1);
    *hsync = ((mode.hsyncEnd - 1) << 16) | (mode.hsyncStart - 1);
    *vtotal = ((mode.vtotal - 1) << 16) | (mode.vactive - 1);
    *vblank = ((mode.vtotal - 1) << 16) | (mode.vactive - 1);
    *vsync = ((mode.vsyncEnd - 1) << 16) | (mode.vsyncStart - 1);
    *srcsz = ((mode.hactive - 1) << 16) | (mode.vactive - 1);

    volatile uint32_t* pipe_m_1      = (uint32_t*)(gpu->mmio_start  + M_1_VALUE_BASE       + 0x1000 * crtc->pipe_id);
    write_fdi_m_n(pipe_m_1, mode.clock);

    //6 bpc with dithering; don't inherit anything else (e.g. the gamma mode) from the firmware
    volatile uint32_t* pipe_config = (uint32_t*)(gpu->mmio_start + PIPE_CONF_BASE + crtc->pipe_id * 0x1000);
    *pipe_config = 0x50;

    //4: If enabling port on PCH:
    //a: Enable PCH FDI Receiver PLL, wait for warmup plus DMI latency
    volatile uint32_t* fdi_rx_ctl = (uint32_t*)(gpu->mmio_start + FDI_RX_CTL_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* fdi_tx_ctl = (uint32_t*)(gpu->mmio_start + FDI_TX_CTL_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* pch_trans_conf = (uint32_t*)(gpu->mmio_start + TRANS_CONF_BASE + 0x1000 * crtc->pipe_id);
    //register used for different kinds of workarounds, the singular bits are unknown
    volatile uint32_t* pch_trans_workaround = (uint32_t*)(gpu->mmio_start + TRANS_WORKAROUND_REG_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* dpll_sel = (uint32_t*)(gpu->mmio_start + DPLL_SEL);
    uint32_t val = *fdi_rx_ctl;
    val &= ~((7 << 19) | (7 << 16));
    val |= 2 << 16; // 6 bpc
    *fdi_rx_ctl = val | FDI_RX_PLL_ENABLE;
    (void)*fdi_rx_ctl;
    lil_sleep(10);
    //b: Switch from Rawclk to PCDclk in FDI Receiver
    set_mask(fdi_rx_ctl, 1, FDI_PCDCLK);
    (void)*fdi_rx_ctl;
    lil_sleep(10);
    //c: Enable CPU FDI Transmitter PLL, wait for warmup
    set_mask(fdi_tx_ctl, 1, FDI_TX_PLL_ENABLE);
    (void)*fdi_tx_ctl;
    lil_sleep(10);
    //7: Enable CPU pipe
    set_mask(pipe_config, 1, PIPE_ENABLE);
    (void)*pipe_config;
    //8: Configure and enable CPU planes TODO do this based on planes
    volatile uint32_t* pri_surf = (uint32_t*)(gpu->mmio_start + PRI_SURF_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* pri_stride = (uint32_t*)(gpu->mmio_start + PRI_STRIDE_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* pri_linoff = (uint32_t*)(gpu->mmio_start + PRI_LINOFF_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* primary_plane_control = (uint32_t*)(gpu->mmio_start + PRI_CTL_BASE + crtc->pipe_id * 0x1000);

    //XRGB8888, trickle feed disabled
    *primary_plane_control = PLANE_ENABLE | (0b0110 << 26) | (1 << 14);
    *pri_stride = (mode.hactive * 4 + 63) & ~63u;
    *pri_linoff  = crtc->planes[0].surface_address & 0xfff;
    *pri_surf  = crtc->planes[0].surface_address & ~0xfff;

    volatile uint32_t* fdi_rx_tu_size = (uint32_t*)(gpu->mmio_start + FDI_RX_TU_SIZE_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* fdi_rx_imr = (uint32_t*)(gpu->mmio_start + FDI_RX_IMR_BASE + 0x1000 * crtc->pipe_id);
    volatile uint32_t* fdi_rx_misc = (uint32_t*)(gpu->mmio_start + FDI_RX_MISC + 0x1000 * crtc->pipe_id);
    volatile uint32_t* fdi_rx_iir = (uint32_t*)(gpu->mmio_start + FDI_RX_IIR + 0x1000 * crtc->pipe_id);

    const int snb_b_fdi_train_param[4] = {
        FDI_LINK_TRAIN_400MV_0DB_SNB_B,
        FDI_LINK_TRAIN_400MV_6DB_SNB_B,
        FDI_LINK_TRAIN_600MV_3_5DB_SNB_B,
        FDI_LINK_TRAIN_800MV_0DB_SNB_B,
    };

    if (!crtc->connector->on_pch) {
    } else {
        int retry = 0;
        int i = 0;

        //9: If enabling port on PCH
        //a: Program PCH FDI Receiver TU size same as Transmitter TU size for TU error checking
        *fdi_rx_tu_size = *pipe_m_1 & (0x3f << 25);
        //b: if Auto Train FDI
        //i: Set pre-emphasis and voltage (iterate if training steps fail)
        //ii: Enable CPU FDI Transmitter and PCH FDI Receiver with auto training enabled
        //iii: Wait for FDI auto training time
        //iv: Read CPU FDI Transmitter register for auto train done
        val = *fdi_rx_imr;
        val &= ~FDI_RX_SYMBOL_LOCK;
        val &= ~FDI_RX_BIT_LOCK;
        *fdi_rx_imr = val;
        *fdi_rx_imr;
        (void)*fdi_rx_imr;

// TODO: enable SNB support
#if 0
        lil_sleep(150);

        uint32_t temp = *fdi_tx_ctl;
        temp &= ~FDI_DP_PORT_WIDTH_MASK;
        temp &= ~FDI_LINK_TRAIN_NONE;
        temp |= FDI_LINK_TRAIN_PATTERN_1;
        temp &= ~FDI_LINK_TRAIN_VOL_EMP_MASK;
        temp |= FDI_LINK_TRAIN_400MV_0DB_SNB_B;
        *fdi_tx_ctl = temp | FDI_ENABLE;

        *fdi_rx_misc = FDI_RX_TP1_TO_TP2_48 | FDI_RX_FDI_DELAY_90;

        temp = *fdi_rx_ctl;
        temp &= ~FDI_LINK_TRAIN_PATTERN_MASK_CPT;
        temp |= FDI_LINK_TRAIN_PATTERN_1_CPT;
        *fdi_rx_ctl = temp | FDI_ENABLE;

        *fdi_rx_ctl;
        (void)*fdi_rx_ctl;

        lil_sleep(150);

        for (i = 0; i < 4; i++) {
            temp = *fdi_tx_ctl;
            temp &= ~FDI_LINK_TRAIN_VOL_EMP_MASK;
            temp |= snb_b_fdi_train_param[i];
            *fdi_tx_ctl = temp;

            *fdi_tx_ctl;
            (void)*fdi_tx_ctl;

            lil_sleep(500);

            for (int retry = 0; retry < 5; retry++) {
                temp = *fdi_rx_iir;

                if (temp & FDI_RX_BIT_LOCK) {
                    *fdi_rx_iir = temp | FDI_RX_BIT_LOCK;
                    break;
                }
                lil_sleep(50);
            }

            if (retry < 5)
                break;
        }

        if (i == 4) {
            lil_panic("FDI train 1 failed!");
        }

        /* Train 2 */
        temp = *fdi_tx_ctl;
        temp &= ~FDI_LINK_TRAIN_NONE;
        temp |= FDI_LINK_TRAIN_PATTERN_2;
        temp &= ~FDI_LINK_TRAIN_VOL_EMP_MASK;
        temp |= FDI_LINK_TRAIN_400MV_0DB_SNB_B;
        *fdi_tx_ctl = temp;

        temp = *fdi_rx_ctl;
        temp &= ~FDI_LINK_TRAIN_PATTERN_MASK_CPT;
        temp |= FDI_LINK_TRAIN_PATTERN_2_CPT;
        *fdi_rx_ctl = temp;

        *fdi_rx_ctl;
        (void)*fdi_rx_ctl;

        lil_sleep(150);

        for (i = 0; i < 4; i++) {
            temp = *fdi_tx_ctl;
            temp &= ~FDI_LINK_TRAIN_VOL_EMP_MASK;
            temp |= snb_b_fdi_train_param[i];
            *fdi_tx_ctl = temp;

            *fdi_tx_ctl;
            (void)*fdi_tx_ctl;

            lil_sleep(500);

            for (retry = 0; retry < 5; retry++) {
                temp = *fdi_rx_iir;

                if (temp & FDI_RX_SYMBOL_LOCK) {
                    *fdi_rx_iir = temp | FDI_RX_SYMBOL_LOCK;
                    break;
                }
                lil_sleep(50);
            }

            if (retry < 5)
                break;
        }

        if (i == 4) {
            lil_panic("FDI train 2 failed!");
        }
#else
        lil_sleep(100);
        bool trained = false;
        for(i = 0; i < 8 && !trained; i++) {
            /* disable first in case we need to retry */
            uint32_t temp = *fdi_tx_ctl;
            temp &= ~(FDI_LINK_TRAIN_AUTO | FDI_LINK_TRAIN_NONE_IVB);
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
            temp |= FDI_LINK_TRAIN_PATTERN_1_IVB;
            temp &= ~FDI_LINK_TRAIN_VOL_EMP_MASK;
            temp |= snb_b_fdi_train_param[i/2];
            temp |= FDI_COMPOSITE_SYNC;
            *fdi_tx_ctl = temp | FDI_ENABLE;

            *fdi_rx_misc = FDI_RX_TP1_TO_TP2_48 | FDI_RX_FDI_DELAY_90;

            temp = *fdi_rx_ctl;
            temp |= FDI_LINK_TRAIN_PATTERN_1_CPT;
            temp |= FDI_COMPOSITE_SYNC;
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
            //train 2
            temp = *fdi_tx_ctl;
            temp &= ~FDI_LINK_TRAIN_NONE_IVB;
            temp |= FDI_LINK_TRAIN_PATTERN_2_IVB;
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
            return;
        }
#endif

	    //steps reordered because of linux
	    //d: Configure DPLL_SEL to set the DPLL to transcoder mapping and enable DPLL to the transcoder
        //TODO set DPLL_SEL based on the actual dpll chosen
        //in general figure out how dpll sharing works
        //c: enable PCH DPLL A first and wait for warmup
        *dpll_a_ctl = dpll_val | (1u << 31);
        (void)*dpll_a_ctl;
        lil_usleep(150);
        //per transcoder: enable bit 3/7/11, DPLL select bit 0/4/8 (0 = DPLL A)
        val = *dpll_sel;
        val &= ~(1u << (4 * crtc->pipe_id));
        val |= 1u << (3 + 4 * crtc->pipe_id);
        *dpll_sel = val;
        (void)*dpll_sel;
	    //f: Configure PCH transcoder timings, M/N/TU, and other transcoder settings
        volatile uint32_t* pch_htotal = (uint32_t*)(gpu->mmio_start + PCH_HTOTAL_BASE + 0x1000 * crtc->pipe_id);
        volatile uint32_t* pch_hblank = (uint32_t*)(gpu->mmio_start + PCH_HBLANK_BASE + 0x1000 * crtc->pipe_id);
        volatile uint32_t* pch_hsync = (uint32_t*)(gpu->mmio_start  + PCH_HSYNC_BASE  + 0x1000 * crtc->pipe_id);
        volatile uint32_t* pch_vtotal = (uint32_t*)(gpu->mmio_start + PCH_VTOTAL_BASE + 0x1000 * crtc->pipe_id);
        volatile uint32_t* pch_vblank = (uint32_t*)(gpu->mmio_start + PCH_VBLANK_BASE + 0x1000 * crtc->pipe_id);
        volatile uint32_t* pch_vsync = (uint32_t*)(gpu->mmio_start  + PCH_VSYNC_BASE  + 0x1000 * crtc->pipe_id);
        *pch_htotal = ((mode.htotal - 1) << 16) | (mode.hactive - 1);
        *pch_hblank = ((mode.htotal - 1) << 16) | (mode.hactive - 1);
        *pch_hsync = ((mode.hsyncEnd - 1) << 16) | (mode.hsyncStart - 1);
        *pch_vtotal = ((mode.vtotal - 1) << 16) | (mode.vactive - 1);
        *pch_vblank = ((mode.vtotal - 1) << 16) | (mode.vactive - 1);
        *pch_vsync = ((mode.vsyncEnd - 1) << 16) | (mode.vsyncStart - 1);

        volatile uint32_t* pch_pipe_m_1      = (uint32_t*)(gpu->mmio_start  + PCH_M_1       + 0x1000 * crtc->pipe_id);
        write_fdi_m_n(pch_pipe_m_1, mode.clock);
        //the following procedure is not documented in the intel PRMs
        uint32_t temp = *fdi_tx_ctl;
        temp &= ~FDI_LINK_TRAIN_NONE_IVB;
        temp |= FDI_LINK_TRAIN_NONE_IVB | FDI_TX_ENHANCE_FRAME_ENABLE;
        *fdi_tx_ctl = temp;
        (void)*fdi_tx_ctl;
        temp = *fdi_rx_ctl;
        temp &= ~FDI_LINK_TRAIN_PATTERN_MASK_CPT;
        temp |= FDI_LINK_TRAIN_NORMAL_CPT;
        *fdi_rx_ctl = temp | FDI_RX_ENHANCE_FRAME_ENABLE;
        (void)*fdi_rx_ctl;
        //wait for the idle pattern before enabling fill start/end error correction
        lil_usleep(1000);
        set_mask(fdi_rx_ctl, 1, (1 << 27) | (1 << 26));
        (void)*fdi_rx_ctl;
        lil_sleep(100);
	    //h: Enable PCH transcoder
        temp = *pch_trans_workaround;
        temp |= (1u << 31);
        temp &= ~(3 << 27);
        *pch_trans_workaround = temp;
        set_mask(pch_trans_conf, 1, (1u << 31));
        wait_mask(pch_trans_conf, 1, (1 << 30));
        (void)*pch_trans_conf;
        lil_sleep(100);
    }

    volatile uint32_t* pch_lvds = (uint32_t*)(gpu->mmio_start + 0xE1180);
    *pch_lvds |= (1 << 31);

    *pch_lvds;
    (void) pch_lvds;

    //11: Enable panel power through panel power sequencing
    set_mask(pp_control, 1, PP_ON);
    //12: Wait for panel power sequencing to reach enabled steady state
    wait_mask(pp_status, 1, PP_STATUS_ON);
    //15: Enable panel backlight
    //set_mask(backlight_pwm_data, 1, 0xffff);
    volatile uint32_t* cpu_backlight_ctl = (uint32_t*)(gpu->mmio_start + BLC_PWM_CPU_CTL);
    *cpu_backlight_ctl = 0xffff;
    set_mask(pp_control, 1, (1 << 2));
}
