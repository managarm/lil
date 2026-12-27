#include <lil/imports.h>
#include <lil/intel.h>

#include "regs/dpio.hpp"
#include "regs/mmio.hpp"
#include "src/base.hpp"
#include "src/kaby_lake/dpio.hpp"
#include "src/regs.hpp"

namespace {

using Mmio = regs::Mmio<regs::Generation::GeminiLake>;
using regs::DpioPhy;

// Which PHY and display power wells a DDI uses on GLK
struct DdiPort {
	DpioPhy phy;
	unsigned ddi_io_pw;
	unsigned aux_pw;
	bool copies_rcomp;
};

DdiPort ddi_port(LilDdiId ddi_id) {
	switch (ddi_id) {
		case DDI_B:
			return {DpioPhy::Phy0, 2, 9, true};
		case DDI_C:
			return {DpioPhy::Phy2, 3, 10, true};
		case DDI_A:
		default:
			return {DpioPhy::Phy1, 1, 8, false};
	}
}

void phy_power(Gpu *gpu, DpioPhy phy, bool on) {
	Mmio mmio{gpu->mmio_start};
	using regs::dpio::P_CR_GT_DISP_PWRON;
	switch (phy) {
		case DpioPhy::Phy0:
			regs::modify<P_CR_GT_DISP_PWRON>(mmio, P_CR_GT_DISP_PWRON::Phy0{on});
			break;
		case DpioPhy::Phy1:
			regs::modify<P_CR_GT_DISP_PWRON>(mmio, P_CR_GT_DISP_PWRON::Phy1{on});
			break;
		case DpioPhy::Phy2:
			regs::modify<P_CR_GT_DISP_PWRON>(mmio, P_CR_GT_DISP_PWRON::Phy2{on});
			break;
	}
}

bool phy_powered(Gpu *gpu, DpioPhy phy) {
	Mmio mmio{gpu->mmio_start};
	using regs::dpio::P_CR_GT_DISP_PWRON;
	auto value = regs::read<P_CR_GT_DISP_PWRON>(mmio);
	switch (phy) {
		case DpioPhy::Phy0:
			return regs::get<P_CR_GT_DISP_PWRON::Phy0>(value);
		case DpioPhy::Phy1:
			return regs::get<P_CR_GT_DISP_PWRON::Phy1>(value);
		case DpioPhy::Phy2:
			return regs::get<P_CR_GT_DISP_PWRON::Phy2>(value);
	}
	return false;
}

bool phy_common_lane_up(Gpu *gpu, DpioPhy phy) {
	Mmio mmio{gpu->mmio_start};
	auto dw0 = regs::read<regs::dpio::PORT_CL1CM_DW0>(mmio, phy);
	return regs::get<regs::dpio::PORT_CL1CM_DW0::PowerGood>(dw0)
	       && !regs::get<regs::dpio::PORT_CL1CM_DW0::Reserved>(dw0);
}

bool phy_is_enabled(Gpu *gpu, DpioPhy phy) {
	if (!phy_powered(gpu, phy))
		return false;
	if (!phy_common_lane_up(gpu, phy))
		return false;

	Mmio mmio{gpu->mmio_start};
	return regs::get<regs::dpio::PHY_CTL_FAMILY::CommonResetDis>(
	    regs::read<regs::dpio::PHY_CTL_FAMILY>(mmio, phy)
	);
}

LilError dpio_phy_init(Gpu *gpu, DpioPhy phy) {
	if (phy_is_enabled(gpu, phy))
		return LilError::LIL_SUCCESS;

	Mmio mmio{gpu->mmio_start};

	phy_power(gpu, phy, true);
	bool ready = false;
	for (unsigned t = 0; t < 10; t++) {
		if (phy_common_lane_up(gpu, phy)) {
			ready = true;
			break;
		}
		lil_usleep(100);
	}
	if (!ready)
		return LIL_TIMEOUT;

	regs::modify<regs::dpio::PORT_CL1CM_DW9>(
	    mmio, phy, regs::dpio::PORT_CL1CM_DW9::Iref0RcOffset{0xE4}
	);
	regs::modify<regs::dpio::PORT_CL1CM_DW10>(
	    mmio, phy, regs::dpio::PORT_CL1CM_DW10::Iref1RcOffset{0xE4}
	);
	regs::modify<regs::dpio::PORT_CL1CM_DW28>(
	    mmio,
	    phy,
	    regs::dpio::PORT_CL1CM_DW28::Ocl1PowerDownEn{true},
	    regs::dpio::PORT_CL1CM_DW28::OldoDynPwrDownEn{true},
	    regs::dpio::PORT_CL1CM_DW28::SusClkConfig{3}
	);

	// PHY1 is the only PHY wired to an RCOMP resistor
	DpioPhy rcomp_ref = ddi_port(DDI_A).phy;
	if (phy != rcomp_ref) {
		(void)regs::wait<regs::dpio::PORT_REF_DW3>(
		    mmio, rcomp_ref, regs::dpio::PORT_REF_DW3::GrcDone{true}, 10000
		);
		uint8_t grc = regs::get<regs::dpio::PORT_REF_DW6::GrcCode>(
		    regs::read<regs::dpio::PORT_REF_DW6>(mmio, rcomp_ref)
		);
		regs::write<regs::dpio::PORT_REF_DW6>(
		    mmio,
		    phy,
		    regs::dpio::PORT_REF_DW6::GrcCodeFast{grc},
		    regs::dpio::PORT_REF_DW6::GrcCodeSlow{grc},
		    regs::dpio::PORT_REF_DW6::GrcCodeNom{grc}
		);
		regs::modify<regs::dpio::PORT_REF_DW8>(
		    mmio,
		    phy,
		    regs::dpio::PORT_REF_DW8::GrcDis{true},
		    regs::dpio::PORT_REF_DW8::GrcRdyOvrd{true}
		);
	}

	lil_usleep(20);
	regs::modify<regs::dpio::PHY_CTL_FAMILY>(
	    mmio, phy, regs::dpio::PHY_CTL_FAMILY::CommonResetDis{true}
	);
	return LilError::LIL_SUCCESS;
}

void dpio_phy_uninit(Gpu *gpu, DpioPhy phy) {
	Mmio mmio{gpu->mmio_start};
	regs::modify<regs::dpio::PHY_CTL_FAMILY>(
	    mmio, phy, regs::dpio::PHY_CTL_FAMILY::CommonResetDis{false}
	);
	phy_power(gpu, phy, false);
}

struct PllCoefficients {
	uint8_t prop, integ, gain;
	uint16_t targ;
};

// Linux: intel_dpll_mgr.c, bxt_ddi_set_dpll_hw_state()
PllCoefficients pll_coefficients(uint32_t vco_khz) {
	if (vco_khz >= 6200000 && vco_khz <= 6700000)
		return {4, 9, 3, 8};
	if ((vco_khz > 5400000 && vco_khz < 6200000) || (vco_khz >= 4800000 && vco_khz < 5400000))
		return {5, 11, 3, 9};
	if (vco_khz == 5400000)
		return {3, 8, 1, 9};
	lil_panic("unsupported DPIO PLL VCO");
}

// The PLL dividers of each DP link rate: n is always 1 and m2 is a 22-bit fraction, so the VCO is
// 100 MHz * m1 * m2 / 2^22.
// Linux: intel_dpll_mgr.c, bxt_dp_clk_val[]
struct DpLinkRate {
	uint32_t clock_khz;
	uint8_t p1, p2, n, m1;
	uint32_t m2;
};

const DpLinkRate dp_link_rates[] = {
    {162000, 4, 2, 1, 2, 0x819999a /* 32.4 */},
    {270000, 4, 1, 1, 2, 0x6c00000 /* 27.0 */},
    {540000, 2, 1, 1, 2, 0x6c00000 /* 27.0 */},
    {216000, 3, 2, 1, 2, 0x819999a /* 32.4 */},
    {243000, 4, 1, 1, 2, 0x6133333 /* 24.3 */},
    {324000, 4, 1, 1, 2, 0x819999a /* 32.4 */},
    {432000, 3, 1, 1, 2, 0x819999a /* 32.4 */},
};

// The lane stagger of a port clock
// Linux: intel_dpll_mgr.c, bxt_ddi_set_dpll_hw_state()
uint8_t lane_stagger(uint32_t clock_khz) {
	if (clock_khz > 270000)
		return 0x18;
	if (clock_khz > 135000)
		return 0x0d;
	if (clock_khz > 67000)
		return 0x07;
	if (clock_khz > 33000)
		return 0x04;
	return 0x02;
}

// Power a port PLL off and wait for its supply to drop
void port_pll_power_off(Gpu *gpu, DpioPhy phy) {
	Mmio mmio{gpu->mmio_start};
	using regs::dpio::PORT_PLL_ENABLE;
	regs::modify<PORT_PLL_ENABLE>(mmio, phy, PORT_PLL_ENABLE::Enable{false});
	regs::posting_read<PORT_PLL_ENABLE>(mmio, phy);
	regs::modify<PORT_PLL_ENABLE>(mmio, phy, PORT_PLL_ENABLE::PowerEnable{false});
	(void)regs::wait<PORT_PLL_ENABLE>(mmio, phy, PORT_PLL_ENABLE::PowerState{false}, 200);
}

// Program one port PLL for the given dividers
void program_port_pll(
    Gpu *gpu,
    DpioPhy phy,
    uint32_t p1,
    uint32_t p2,
    uint32_t n,
    uint32_t m1,
    uint32_t m2,
    uint32_t port_clock_khz
) {
	Mmio mmio{gpu->mmio_start};
	using regs::dpio::PORT_PLL_EBB_0;
	using regs::dpio::PORT_PLL_EBB_4;
	using regs::dpio::PORT_PLL_ENABLE;

	uint32_t vco_khz = static_cast<uint32_t>((100000ull * m1 * m2 + (1u << 21)) >> 22);
	PllCoefficients coeff = pll_coefficients(vco_khz);

	uint32_t m2_int = m2 >> 22;
	uint32_t m2_frac = m2 & 0x3fffff;

	if (regs::get<PORT_PLL_ENABLE::Enable>(regs::read<PORT_PLL_ENABLE>(mmio, phy)))
		port_pll_power_off(gpu, phy);

	regs::modify<PORT_PLL_ENABLE>(mmio, phy, PORT_PLL_ENABLE::RefSel{true});
	regs::modify<PORT_PLL_ENABLE>(mmio, phy, PORT_PLL_ENABLE::PowerEnable{true});
	lil_assert(
	    regs::wait<PORT_PLL_ENABLE>(mmio, phy, PORT_PLL_ENABLE::PowerState{true}, 200).has_value()
	);

	regs::modify<PORT_PLL_EBB_4>(mmio, phy, PORT_PLL_EBB_4::Clk10BitEnable{false});
	regs::modify<PORT_PLL_EBB_0>(
	    mmio,
	    phy,
	    PORT_PLL_EBB_0::P1{static_cast<uint8_t>(p1)},
	    PORT_PLL_EBB_0::P2{static_cast<uint8_t>(p2)}
	);
	regs::modify<regs::dpio::PORT_PLL_0>(
	    mmio, phy, regs::dpio::PORT_PLL_0::M2Int{static_cast<uint8_t>(m2_int)}
	);
	regs::modify<regs::dpio::PORT_PLL_1>(
	    mmio, phy, regs::dpio::PORT_PLL_1::N{static_cast<uint8_t>(n)}
	);
	regs::modify<regs::dpio::PORT_PLL_2>(mmio, phy, regs::dpio::PORT_PLL_2::M2Frac{m2_frac});
	regs::modify<regs::dpio::PORT_PLL_3>(
	    mmio, phy, regs::dpio::PORT_PLL_3::M2FracEnable{m2_frac != 0}
	);
	regs::write<regs::dpio::PORT_PLL_6>(
	    mmio,
	    phy,
	    regs::dpio::PORT_PLL_6::PropCoeff{coeff.prop},
	    regs::dpio::PORT_PLL_6::IntCoeff{coeff.integ},
	    regs::dpio::PORT_PLL_6::GainCtl{coeff.gain}
	);
	regs::modify<regs::dpio::PORT_PLL_8>(mmio, phy, regs::dpio::PORT_PLL_8::TargetCnt{coeff.targ});
	regs::modify<regs::dpio::PORT_PLL_9>(mmio, phy, regs::dpio::PORT_PLL_9::LockThreshold{5});
	regs::modify<regs::dpio::PORT_PLL_10>(
	    mmio, phy, regs::dpio::PORT_PLL_10::DcoAmpOvrEnH{true}, regs::dpio::PORT_PLL_10::DcoAmp{15}
	);

	regs::modify<PORT_PLL_EBB_4>(mmio, phy, PORT_PLL_EBB_4::Recalibrate{true});
	regs::modify<PORT_PLL_EBB_4>(mmio, phy, PORT_PLL_EBB_4::Clk10BitEnable{true});
	regs::modify<PORT_PLL_ENABLE>(mmio, phy, PORT_PLL_ENABLE::Enable{true});
	regs::posting_read<PORT_PLL_ENABLE>(mmio, phy);
	lil_assert(
	    regs::wait<PORT_PLL_ENABLE>(mmio, phy, PORT_PLL_ENABLE::Lock{true}, 200).has_value()
	);

	auto dw5 = regs::read<regs::dpio::PORT_TX_DW5_LN0>(mmio, phy);
	regs::write<regs::dpio::PORT_TX_DW5_GRP>(
	    mmio,
	    phy,
	    regs::Value<regs::dpio::PORT_TX_DW5_GRP, regs::Generation::GeminiLake>{dw5.raw()}.with(
	        regs::dpio::PORT_TX_DW5_GRP::DccDelayRange2{true}
	    )
	);

	auto dw12 = regs::read<regs::dpio::PORT_PCS_DW12_LN01>(mmio, phy);
	regs::write<regs::dpio::PORT_PCS_DW12_GRP>(
	    mmio,
	    phy,
	    regs::Value<regs::dpio::PORT_PCS_DW12_GRP, regs::Generation::GeminiLake>{dw12.raw()}.with(
	        regs::dpio::PORT_PCS_DW12_GRP::LaneStaggerStrapOvrd{true},
	        regs::dpio::PORT_PCS_DW12_GRP::LaneStagger{lane_stagger(port_clock_khz)}
	    )
	);
}

uint64_t div_round_closest(uint64_t n, uint64_t d) { return (n + d / 2) / d; }

constexpr uint32_t pll_n = 1;
constexpr uint32_t pll_m1 = 2;
constexpr unsigned m2_frac_bits = 22;
constexpr uint32_t pll_ref_khz = 100000;
constexpr uint32_t pll_p1_min = 2, pll_p1_max = 4;
constexpr uint32_t pll_p2_min = 1, pll_p2_max = 20;
constexpr uint32_t pll_m2_min = 2, pll_m2_max = 255;
constexpr uint32_t pll_vco_min_khz = 4800000, pll_vco_max_khz = 6700000;
constexpr uint32_t pll_dot_min_khz = 25000, pll_dot_max_khz = 594000;

bool find_hdmi_dpll(uint32_t target_khz, uint32_t *out_p1, uint32_t *out_p2, uint32_t *out_m2) {
	uint32_t best_ppm = 1000000;
	uint32_t best_p = 0;
	bool found = false;

	for (uint32_t p1 = pll_p1_max; p1 >= pll_p1_min; p1--) {
		for (uint32_t p2 = pll_p2_max; p2 >= pll_p2_min; p2 -= (p2 > 10 ? 2 : 1)) {
			uint32_t p = p1 * p2 * 5;
			uint64_t m2 = div_round_closest(
			    (uint64_t)target_khz * p * pll_n << m2_frac_bits, (uint64_t)pll_ref_khz * pll_m1
			);
			if (m2 > 0x7fffffffu / pll_m1)
				continue;

			uint64_t vco_khz = div_round_closest(
			    (uint64_t)pll_ref_khz * pll_m1 * m2, (uint64_t)pll_n << m2_frac_bits
			);
			uint32_t dot_khz = vco_khz / p;

			if (m2 < ((uint64_t)pll_m2_min << m2_frac_bits)
			    || m2 > ((uint64_t)pll_m2_max << m2_frac_bits))
				continue;
			if (vco_khz < pll_vco_min_khz || vco_khz > pll_vco_max_khz)
				continue;
			if (dot_khz < pll_dot_min_khz || dot_khz > pll_dot_max_khz)
				continue;

			uint32_t diff = target_khz > dot_khz ? target_khz - dot_khz : dot_khz - target_khz;
			uint32_t error_ppm = (uint32_t)((uint64_t)1000000 * diff / target_khz);
			bool better;
			if (error_ppm < 100 && p > best_p) {
				error_ppm = 0;
				better = true;
			} else {
				better = error_ppm + 10 < best_ppm;
			}
			if (!better)
				continue;

			*out_p1 = p1;
			*out_p2 = p2;
			*out_m2 = (uint32_t)m2;
			best_ppm = error_ppm;
			best_p = p;
			found = true;
		}
	}

	return found;
}

struct Trans {
	uint8_t margin, scale, enable, deemphasis;
};

// Linux: intel_ddi_buf_trans.c, bxt_trans_dp
const Trans dp_trans[10] = {
    {52, 0x9A, 0, 128},
    {78, 0x9A, 0, 85},
    {104, 0x9A, 0, 64},
    {154, 0x9A, 0, 43},
    {77, 0x9A, 0, 128},
    {116, 0x9A, 0, 85},
    {154, 0x9A, 0, 64},
    {102, 0x9A, 0, 128},
    {154, 0x9A, 0, 85},
    {154, 0x9A, 1, 128},
};

// Linux: intel_ddi_buf_trans.c, bxt_trans_edp
const Trans edp_trans[10] = {
    {26, 0, 0, 128},
    {38, 0, 0, 112},
    {48, 0, 0, 96},
    {54, 0, 0, 69},
    {32, 0, 0, 128},
    {48, 0, 0, 104},
    {54, 0, 0, 85},
    {43, 0, 0, 128},
    {54, 0, 0, 101},
    {48, 0, 0, 128},
};

// Linux: intel_ddi_buf_trans.c, bxt_trans_hdmi
const Trans hdmi_trans[10] = {
    {52, 0x9A, 0, 128},
    {52, 0x9A, 0, 85},
    {52, 0x9A, 0, 64},
    {42, 0x9A, 0, 43},
    {77, 0x9A, 0, 128},
    {77, 0x9A, 0, 85},
    {77, 0x9A, 0, 64},
    {102, 0x9A, 0, 128},
    {102, 0x9A, 0, 85},
    {154, 0x9A, 1, 128},
};

const uint8_t index_to_dp_signal_levels[10] = {
    0x00,
    0x08,
    0x10,
    0x18,
    0x01,
    0x09,
    0x11,
    0x02,
    0x0a,
    0x03,
};

void set_signal_levels(Gpu *gpu, DpioPhy phy, const Trans *table, unsigned level) {
	Mmio mmio{gpu->mmio_start};
	using regs::dpio::PORT_PCS_DW10_GRP;
	using regs::dpio::PORT_PCS_DW10_LN01;

	// Clear and re-arm the swing calibration
	auto dw10 = regs::read<PORT_PCS_DW10_LN01>(mmio, phy);
	regs::write<PORT_PCS_DW10_GRP>(
	    mmio,
	    phy,
	    regs::Value<PORT_PCS_DW10_GRP, regs::Generation::GeminiLake>{dw10.raw()}.with(
	        PORT_PCS_DW10_GRP::Tx2SwingCalcInit{false}, PORT_PCS_DW10_GRP::Tx1SwingCalcInit{false}
	    )
	);

	// The group registers program every lane at once, but only the per-lane registers can be read
	auto dw2 = regs::read<regs::dpio::PORT_TX_DW2_LN0>(mmio, phy);
	regs::write<regs::dpio::PORT_TX_DW2_GRP>(
	    mmio,
	    phy,
	    regs::Value<regs::dpio::PORT_TX_DW2_GRP, regs::Generation::GeminiLake>{dw2.raw()}.with(
	        regs::dpio::PORT_TX_DW2_GRP::Margin000{table[level].margin},
	        regs::dpio::PORT_TX_DW2_GRP::UniqTransScale{table[level].scale}
	    )
	);
	auto dw3 = regs::read<regs::dpio::PORT_TX_DW3_LN0>(mmio, phy);
	regs::write<regs::dpio::PORT_TX_DW3_GRP>(
	    mmio,
	    phy,
	    regs::Value<regs::dpio::PORT_TX_DW3_GRP, regs::Generation::GeminiLake>{dw3.raw()}.with(
	        regs::dpio::PORT_TX_DW3_GRP::ScaleDcompMethod{table[level].enable != 0}
	    )
	);
	auto dw4 = regs::read<regs::dpio::PORT_TX_DW4_LN0>(mmio, phy);
	regs::write<regs::dpio::PORT_TX_DW4_GRP>(
	    mmio,
	    phy,
	    regs::Value<regs::dpio::PORT_TX_DW4_GRP, regs::Generation::GeminiLake>{dw4.raw()}.with(
	        regs::dpio::PORT_TX_DW4_GRP::DeEmphasis{table[level].deemphasis}
	    )
	);

	regs::write<PORT_PCS_DW10_GRP>(
	    mmio,
	    phy,
	    regs::Value<PORT_PCS_DW10_GRP, regs::Generation::GeminiLake>{dw10.raw()}.with(
	        PORT_PCS_DW10_GRP::Tx2SwingCalcInit{true}, PORT_PCS_DW10_GRP::Tx1SwingCalcInit{true}
	    )
	);
}

} // namespace

namespace kbl::dpio {

void port_pll_enable(Gpu *gpu, LilCrtc *crtc, uint32_t port_clock_khz) {
	DpioPhy phy = ddi_port(crtc->connector->ddi_id).phy;

	uint32_t p1, p2, n = 1, m1 = 2, m2 = 0;
	if (crtc->connector->type == HDMI) {
		if (!find_hdmi_dpll(port_clock_khz, &p1, &p2, &m2))
			lil_panic("no GLK HDMI DPLL for the requested pixel clock");
	} else {
		const DpLinkRate *rate = nullptr;
		for (const auto &entry : dp_link_rates)
			if (entry.clock_khz == port_clock_khz)
				rate = &entry;
		if (!rate)
			lil_panic("unsupported GLK port clock");
		p1 = rate->p1;
		p2 = rate->p2;
		n = rate->n;
		m1 = rate->m1;
		m2 = rate->m2;
	}

	program_port_pll(gpu, phy, p1, p2, n, m1, m2, port_clock_khz);
}

void port_pll_disable(Gpu *gpu, LilCrtc *crtc) {
	port_pll_power_off(gpu, ddi_port(crtc->connector->ddi_id).phy);
}

LilError phy_power_enable(Gpu *gpu, LilConnector *con) {
	DdiPort port = ddi_port(con->ddi_id);
	DpioPhy rcomp_ref = ddi_port(DDI_A).phy;
	LilError err;

	// The RCOMP master (PHY1) must be up while its calibration is copied into the other PHYs
	if (port.copies_rcomp) {
		bool ref_on = phy_is_enabled(gpu, rcomp_ref);
		if (!ref_on)
			dpio_phy_init(gpu, rcomp_ref);
		err = dpio_phy_init(gpu, port.phy);
		if (!ref_on)
			dpio_phy_uninit(gpu, rcomp_ref);
	} else {
		err = dpio_phy_init(gpu, port.phy);
	}

	// The DDI IO and AUX wells. The same request bit exists in every requester register; assert it
	// in the BIOS and driver ones.
	for (unsigned idx : {port.ddi_io_pw, port.aux_pw}) {
		uint32_t req = HSW_PWR_WELL_REQ(idx);
		REG(HSW_PWR_WELL_CTL1) |= req;
		REG(HSW_PWR_WELL_CTL2) |= req;
	}
	if (!wait_for_bit_set(
	        REG_PTR(HSW_PWR_WELL_CTL2), HSW_PWR_WELL_STATE(port.ddi_io_pw), 10000, 100
	    ))
		lil_log(
		    WARNING,
		    "glk: DDI_IO power well %u did not come up (CTL1=0x%08x CTL2=0x%08x)\n",
		    port.ddi_io_pw,
		    REG(HSW_PWR_WELL_CTL1),
		    REG(HSW_PWR_WELL_CTL2)
		);
	if (!wait_for_bit_set(REG_PTR(HSW_PWR_WELL_CTL2), HSW_PWR_WELL_STATE(port.aux_pw), 10000, 100))
		lil_log(WARNING, "glk: AUX power well %u did not come up\n", port.aux_pw);

	// The DDI/AUX block is clocked from the port PLL; bring it up for the fixed eDP link rate so
	// the AUX channel runs at the right baud (Linux has the PLL on for the boot display). Only as
	// a default: do not override a rate the modeset has already programmed.
	Mmio mmio{gpu->mmio_start};
	if (!regs::get<regs::dpio::PORT_PLL_ENABLE::Enable>(
	        regs::read<regs::dpio::PORT_PLL_ENABLE>(mmio, port.phy)
	    ))
		port_pll_enable(gpu, con->crtc, 270000);

	return err;
}

void set_dp_signal_levels(Gpu *gpu, LilConnector *con, uint8_t vswing, uint8_t preemph) {
	DpioPhy phy = ddi_port(con->ddi_id).phy;

	uint8_t signal_levels = (vswing & 0x3) | ((preemph & 0x3) << 3);
	unsigned level = 0;

	for (; level < 10; level++) {
		if (index_to_dp_signal_levels[level] == signal_levels)
			break;
	}

	if (level >= 10)
		lil_panic("unsupported DP signal level");

	const Trans *table = dp_trans;
	if (con->type == EDP && con->encoder->edp.edp_vswing_preemph == 0)
		table = edp_trans;

	set_signal_levels(gpu, phy, table, level);
}

void set_hdmi_signal_levels(Gpu *gpu, LilConnector *con) {
	DpioPhy phy = ddi_port(con->ddi_id).phy;

	// The VBT level shift selects a table row, defaulting to the last one
	unsigned level = con->encoder->hdmi.hdmi_level_shift;
	if (level >= 10)
		level = 9;

	set_signal_levels(gpu, phy, hdmi_trans, level);
}

} // namespace kbl::dpio
