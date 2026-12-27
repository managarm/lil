#pragma once

#include <stdint.h>

#include "regs/base.hpp"

namespace regs {

enum class DpioPhy : uint8_t { Phy0, Phy1, Phy2 };

template <>
struct IndexValues<DpioPhy> {
	static constexpr IndexValue values[] = {{"0"}, {"1"}, {"2"}};
};

} // namespace regs

namespace regs::dpio {

constexpr Addresses<DpioPhy, 3> phy_window(uint32_t offset) {
	return per<DpioPhy>({0x6C000 + offset, 0x162000 + offset, 0x163000 + offset});
}

#pragma mark - Port PLL

// Port PLL enable, one per port
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_ENABLE / PORT_PLL_*
struct PORT_PLL_ENABLE : Register<PORT_PLL_ENABLE> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = per<DpioPhy>({0x46078, 0x46074, 0x4607c});

	struct Enable : Field<bool, bit(31)> {};
	struct Lock : RoField<bool, bit(30)> {};
	// Selects the non spread spectrum reference clock
	struct RefSel : Field<bool, bit(27)> {};
	struct PowerEnable : Field<bool, bit(26)> {};
	struct PowerState : RoField<bool, bit(25)> {};

	using fields = FieldList<Enable, Lock, RefSel, PowerEnable, PowerState>;
};

// PLL divider EBB0: the P1 and P2 post dividers
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_EBB_0
struct PORT_PLL_EBB_0 : Register<PORT_PLL_EBB_0> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x034);

	struct P1 : Field<uint8_t, bits(15, 13)> {};
	struct P2 : Field<uint8_t, bits(12, 8)> {};

	using fields = FieldList<P1, P2>;
};

// PLL divider EBB4: recalibration and the 10-bit clock
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_EBB_4
struct PORT_PLL_EBB_4 : Register<PORT_PLL_EBB_4> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x038);

	struct Recalibrate : Field<bool, bit(14)> {};
	struct Clk10BitEnable : Field<bool, bit(13)> {};

	using fields = FieldList<Recalibrate, Clk10BitEnable>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_0
struct PORT_PLL_0 : Register<PORT_PLL_0> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x100);

	// The integral part of M2
	struct M2Int : Field<uint8_t, bits(7, 0)> {};

	using fields = FieldList<M2Int>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_1
struct PORT_PLL_1 : Register<PORT_PLL_1> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x104);

	struct N : Field<uint8_t, bits(11, 8)> {};

	using fields = FieldList<N>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_2
struct PORT_PLL_2 : Register<PORT_PLL_2> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x108);

	// The fractional part of M2
	struct M2Frac : Field<uint32_t, bits(21, 0)> {};

	using fields = FieldList<M2Frac>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_3
struct PORT_PLL_3 : Register<PORT_PLL_3> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x10C);

	struct M2FracEnable : Field<bool, bit(16)> {};

	using fields = FieldList<M2FracEnable>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_6
struct PORT_PLL_6 : Register<PORT_PLL_6> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x118);

	// The proportional, integral and gain loop coefficients
	struct GainCtl : Field<uint8_t, bits(18, 16)> {};
	struct IntCoeff : Field<uint8_t, bits(12, 8)> {};
	struct PropCoeff : Field<uint8_t, bits(3, 0)> {};

	using fields = FieldList<GainCtl, IntCoeff, PropCoeff>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_8
struct PORT_PLL_8 : Register<PORT_PLL_8> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x120);

	struct TargetCnt : Field<uint16_t, bits(9, 0)> {};

	using fields = FieldList<TargetCnt>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_9
struct PORT_PLL_9 : Register<PORT_PLL_9> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x124);

	struct LockThreshold : Field<uint8_t, bits(3, 1)> {};

	using fields = FieldList<LockThreshold>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PLL_10
struct PORT_PLL_10 : Register<PORT_PLL_10> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x128);

	struct DcoAmpOvrEnH : Field<bool, bit(27)> {};
	struct DcoAmp : Field<uint8_t, bits(13, 10)> {};

	using fields = FieldList<DcoAmpOvrEnH, DcoAmp>;
};

static_assert(check<
              PORT_PLL_ENABLE,
              PORT_PLL_EBB_0,
              PORT_PLL_EBB_4,
              PORT_PLL_0,
              PORT_PLL_1,
              PORT_PLL_2,
              PORT_PLL_3,
              PORT_PLL_6,
              PORT_PLL_8,
              PORT_PLL_9,
              PORT_PLL_10>());

#pragma mark - Common lane

// The PHY's power state
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_CL1CM_DW0
struct PORT_CL1CM_DW0 : Register<PORT_CL1CM_DW0> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x000);

	struct PowerGood : RoField<bool, bit(16)> {};
	// Reads 0 once the PHY is up
	struct Reserved : RoField<bool, bit(7)> {};

	using fields = FieldList<PowerGood, Reserved>;
};

// The two IREF RCOMP offsets
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_CL1CM_DW9 / _DW10
struct PORT_CL1CM_DW9 : Register<PORT_CL1CM_DW9> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x024);

	struct Iref0RcOffset : Field<uint8_t, bits(15, 8)> {};

	using fields = FieldList<Iref0RcOffset>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_CL1CM_DW10
struct PORT_CL1CM_DW10 : Register<PORT_CL1CM_DW10> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x028);

	struct Iref1RcOffset : Field<uint8_t, bits(15, 8)> {};

	using fields = FieldList<Iref1RcOffset>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_CL1CM_DW28
struct PORT_CL1CM_DW28 : Register<PORT_CL1CM_DW28> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x070);

	struct Ocl1PowerDownEn : Field<bool, bit(23)> {};
	struct OldoDynPwrDownEn : Field<bool, bit(22)> {};
	struct SusClkConfig : Field<uint8_t, bits(1, 0)> {};

	using fields = FieldList<Ocl1PowerDownEn, OldoDynPwrDownEn, SusClkConfig>;
};

static_assert(check<PORT_CL1CM_DW0, PORT_CL1CM_DW9, PORT_CL1CM_DW10, PORT_CL1CM_DW28>());

#pragma mark - RCOMP

// The RCOMP calibration registers
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_REF_DW3 / _DW6 / _DW8
struct PORT_REF_DW3 : Register<PORT_REF_DW3> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x18C);

	struct GrcDone : RoField<bool, bit(22)> {};

	using fields = FieldList<GrcDone>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_REF_DW6
struct PORT_REF_DW6 : Register<PORT_REF_DW6> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x198);

	struct GrcCode : Field<uint8_t, bits(31, 24)> {};
	struct GrcCodeFast : Field<uint8_t, bits(23, 16)> {};
	struct GrcCodeSlow : Field<uint8_t, bits(15, 8)> {};
	struct GrcCodeNom : Field<uint8_t, bits(7, 0)> {};

	using fields = FieldList<GrcCode, GrcCodeFast, GrcCodeSlow, GrcCodeNom>;
};

// PTL: bxt_dpio_phy_regs.h, BXT_PORT_REF_DW8
struct PORT_REF_DW8 : Register<PORT_REF_DW8> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x1A0);

	struct GrcDis : Field<bool, bit(15)> {};
	struct GrcRdyOvrd : Field<bool, bit(1)> {};

	using fields = FieldList<GrcDis, GrcRdyOvrd>;
};

static_assert(check<PORT_REF_DW3, PORT_REF_DW6, PORT_REF_DW8>());

#pragma mark - PCS / TX lanes

// The TX swing calibration triggers
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PCS_DW10_LN01 / _GRP
struct PORT_PCS_DW10_LN01 : Register<PORT_PCS_DW10_LN01> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x428);

	struct Tx2SwingCalcInit : Field<bool, bit(31)> {};
	struct Tx1SwingCalcInit : Field<bool, bit(30)> {};

	using fields = FieldList<Tx2SwingCalcInit, Tx1SwingCalcInit>;
};

struct PORT_PCS_DW10_GRP : Like<PORT_PCS_DW10_GRP, PORT_PCS_DW10_LN01> {
	static constexpr auto addresses = phy_window(0xC28);
};

// Lane stagger
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_PCS_DW12_LN01 / _GRP
struct PORT_PCS_DW12_LN01 : Register<PORT_PCS_DW12_LN01> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x430);

	struct LaneStaggerStrapOvrd : Field<bool, bit(6)> {};
	struct LaneStagger : Field<uint8_t, bits(4, 0)> {};

	using fields = FieldList<LaneStaggerStrapOvrd, LaneStagger>;
};

struct PORT_PCS_DW12_GRP : Like<PORT_PCS_DW12_GRP, PORT_PCS_DW12_LN01> {
	static constexpr auto addresses = phy_window(0xC30);
};

// The margin and unique transition scale
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_TX_DW2_LN0 / _GRP
struct PORT_TX_DW2_LN0 : Register<PORT_TX_DW2_LN0> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x508);

	struct Margin000 : Field<uint8_t, bits(23, 16)> {};
	struct UniqTransScale : Field<uint8_t, bits(15, 8)> {};

	using fields = FieldList<Margin000, UniqTransScale>;
};

struct PORT_TX_DW2_GRP : Like<PORT_TX_DW2_GRP, PORT_TX_DW2_LN0> {
	static constexpr auto addresses = phy_window(0xD08);
};

// The de-compensation method
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_TX_DW3_LN0 / _GRP
struct PORT_TX_DW3_LN0 : Register<PORT_TX_DW3_LN0> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x50C);

	struct UniqueTrangeEnMethod : Field<bool, bit(27)> {};
	struct ScaleDcompMethod : Field<bool, bit(26)> {};

	using fields = FieldList<UniqueTrangeEnMethod, ScaleDcompMethod>;
};

struct PORT_TX_DW3_GRP : Like<PORT_TX_DW3_GRP, PORT_TX_DW3_LN0> {
	static constexpr auto addresses = phy_window(0xD0C);
};

// The de-emphasis
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_TX_DW4_LN0 / _GRP
struct PORT_TX_DW4_LN0 : Register<PORT_TX_DW4_LN0> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x510);

	struct DeEmphasis : Field<uint8_t, bits(31, 24)> {};

	using fields = FieldList<DeEmphasis>;
};

struct PORT_TX_DW4_GRP : Like<PORT_TX_DW4_GRP, PORT_TX_DW4_LN0> {
	static constexpr auto addresses = phy_window(0xD10);
};

// The DCC delay ranges
//
// PTL: bxt_dpio_phy_regs.h, BXT_PORT_TX_DW5_LN0 / _GRP
struct PORT_TX_DW5_LN0 : Register<PORT_TX_DW5_LN0> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = phy_window(0x514);

	struct DccDelayRange1 : Field<bool, bit(9)> {};
	struct DccDelayRange2 : Field<bool, bit(8)> {};

	using fields = FieldList<DccDelayRange1, DccDelayRange2>;
};

struct PORT_TX_DW5_GRP : Like<PORT_TX_DW5_GRP, PORT_TX_DW5_LN0> {
	static constexpr auto addresses = phy_window(0xD14);
};

static_assert(check<
              PORT_PCS_DW10_LN01,
              PORT_PCS_DW10_GRP,
              PORT_PCS_DW12_LN01,
              PORT_PCS_DW12_GRP,
              PORT_TX_DW2_LN0,
              PORT_TX_DW2_GRP,
              PORT_TX_DW3_LN0,
              PORT_TX_DW3_GRP,
              PORT_TX_DW4_LN0,
              PORT_TX_DW4_GRP,
              PORT_TX_DW5_LN0,
              PORT_TX_DW5_GRP>());

#pragma mark - PHY power

// PHY power-on request
//
// PTL: bxt_dpio_phy_regs.h / intel_dpio_phy.c, BXT_P_CR_GT_DISP_PWRON
struct P_CR_GT_DISP_PWRON : Register<P_CR_GT_DISP_PWRON> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = at(0x138090);

	struct Phy0 : Field<bool, bit(0)> {};
	struct Phy2 : Field<bool, bit(1)> {};
	struct Phy1 : Field<bool, bit(3)> {};

	using fields = FieldList<Phy0, Phy2, Phy1>;
};

// The PHY's family control register, COMMON_RESET_DIS enables the PHY
//
// PTL: intel_display_regs.h, BXT_PHY_CTL_FAMILY
struct PHY_CTL_FAMILY : Register<PHY_CTL_FAMILY> {
	static constexpr Gens gens = GLK;
	static constexpr auto addresses = per<DpioPhy>({0x64C90, 0x64C80, 0x64CA0});

	struct CommonResetDis : Field<bool, bit(31)> {};

	using fields = FieldList<CommonResetDis>;
};

static_assert(check<P_CR_GT_DISP_PWRON, PHY_CTL_FAMILY>());

} // namespace regs::dpio
