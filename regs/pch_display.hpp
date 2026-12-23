#pragma once

// PCH (south) display engine registers.
//
// SNB: IHD-OS-V3 Pt3-05 11, PCH Display Registers
// IVB: IHD-OS-V3 Pt4-05 12, South Display Engine Registers
// PTL: Linux v7.3, drivers/gpu/drm/i915/display/ (cited per register)

#include <stdint.h>

#include "regs/base.hpp"
#include "regs/pica.hpp"

namespace regs {

// The transcoders of the PCH on SNB and IVB. CPT has three, also when paired with SNB, which only
// has pipes A and B.
enum class PchTranscoder : uint8_t { A, B, C };

template <>
struct IndexValues<PchTranscoder> {
	static constexpr IndexValue values[] = {{"A"}, {"B"}, {"C"}};
};

// The DPLLs of the PCH on SNB and IVB, which clock its transcoders.
enum class PchDpll : uint8_t { A, B };

template <>
struct IndexValues<PchDpll> {
	static constexpr IndexValue values[] = {{"A"}, {"B"}};
};

// The digital ports of the PCH on SNB and IVB. Each of them is used either for HDMI/DVI or for
// DisplayPort, as both share the port's pins.
enum class DigitalPort : uint8_t { B, C, D };

template <>
struct IndexValues<DigitalPort> {
	static constexpr IndexValue values[] = {{"B"}, {"C"}, {"D"}};
};

// The panel controllers of PTL, each with a backlight PWM and a panel power sequencer. The VBT's
// backlight entry selects the one of the eDP panel.
//
// PTL: intel_backlight.c, cnp_setup_backlight(); intel_pps.c, pps_init_late()
enum class PanelController : uint8_t { First, Second };

template <>
struct IndexValues<PanelController> {
	static constexpr IndexValue values[] = {{"0", PTL}, {"1", PTL}};
};

} // namespace regs

namespace regs::pch {

#pragma mark - Interrupts

// South error interrupts, set while an error occurs and cleared by writing 1.
//
// IVB: IHD-OS-V3 Pt4-05 12, 2.1.7 SERR_INT, p. 13
struct SERR_INT : Register<SERR_INT> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0xC4040);
	static constexpr Access access = Access::W1C;

	struct TranscoderFifoUnderrun : FieldArray<PchTranscoder, bool, bit(0).stride(3)> {};

	using fields = FieldList<TranscoderFifoUnderrun>;
};

static_assert(check<SERR_INT>());

#pragma mark - Transcoder timings

// Transcoder horizontal total
//
// The timing registers of a PCH transcoder hold each count of pixels or lines minus 1, like those
// of a pipe.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.1.1 HTOTAL, p. 56
// IVB: IHD-OS-V3 Pt4-05 12, 3.1.1 HTOTAL, p. 46
struct TRANS_HTOTAL : Register<TRANS_HTOTAL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xE0000).stride(0x1000);

	// Active and blank pixels together.
	struct Total : Field<uint16_t, bits(28, 16)> {};
	struct Active : Field<uint16_t, bits(11, 0)> {};

	using fields = FieldList<Total, Active>;
};

// Transcoder horizontal blank, from the first blank pixel to the last.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.1.2 HBLANK, p. 57
// IVB: IHD-OS-V3 Pt4-05 12, 3.1.2 HBLANK, p. 47
struct TRANS_HBLANK : Register<TRANS_HBLANK> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xE0004).stride(0x1000);

	struct End : Field<uint16_t, bits(28, 16)> {};
	struct Start : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<End, Start>;
};

// SNB: IHD-OS-V3 Pt3-05 11, 3.1.3 HSYNC, p. 58
// IVB: IHD-OS-V3 Pt4-05 12, 3.1.3 HSYNC, p. 48
struct TRANS_HSYNC : Like<TRANS_HSYNC, TRANS_HBLANK> {
	static constexpr auto addresses = per<PchTranscoder>(0xE0008).stride(0x1000);
};

// SNB: IHD-OS-V3 Pt3-05 11, 3.1.4 VTOTAL, p. 59
// IVB: IHD-OS-V3 Pt4-05 12, 3.1.4 VTOTAL, p. 49
struct TRANS_VTOTAL : Like<TRANS_VTOTAL, TRANS_HTOTAL> {
	static constexpr auto addresses = per<PchTranscoder>(0xE000C).stride(0x1000);
};

// SNB: IHD-OS-V3 Pt3-05 11, 3.1.5 VBLANK, p. 60
// IVB: IHD-OS-V3 Pt4-05 12, 3.1.5 VBLANK, p. 50
struct TRANS_VBLANK : Like<TRANS_VBLANK, TRANS_HBLANK> {
	static constexpr auto addresses = per<PchTranscoder>(0xE0010).stride(0x1000);
};

// SNB: IHD-OS-V3 Pt3-05 11, 3.1.6 VSYNC, p. 61
// IVB: IHD-OS-V3 Pt4-05 12, 3.1.6 VSYNC, p. 51
struct TRANS_VSYNC : Like<TRANS_VSYNC, TRANS_HBLANK> {
	static constexpr auto addresses = per<PchTranscoder>(0xE0014).stride(0x1000);
};

static_assert(
    check<TRANS_HTOTAL, TRANS_HBLANK, TRANS_HSYNC, TRANS_VTOTAL, TRANS_VBLANK, TRANS_VSYNC>()
);

#pragma mark - Transcoder M/N values

// Transcoder data M value 1
//
// Only DisplayPort uses these: data M/N is the share of the link's bandwidth that the pixel data
// takes, link M/N the ratio of the pixel clock to the link's symbol clock. Writing TRANS_LINK_N1
// arms all four.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.2.1 DATAM, p. 63
// IVB: IHD-OS-V3 Pt4-05 12, 3.2.1 DATAM, p. 53
struct TRANS_DATA_M1 : Register<TRANS_DATA_M1> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xE0030).stride(0x1000);

	// The transfer unit size minus 1; 63 for the usual 64.
	struct TuSize : Field<uint8_t, bits(30, 25)> {};
	struct DataM : Field<uint32_t, bits(23, 0)> {};

	using fields = FieldList<TuSize, DataM>;
};

// SNB: IHD-OS-V3 Pt3-05 11, 3.2.2 DATAN, p. 63
// IVB: IHD-OS-V3 Pt4-05 12, 3.2.2 DATAN, p. 54
struct TRANS_DATA_N1 : Register<TRANS_DATA_N1> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xE0034).stride(0x1000);

	struct DataN : Field<uint32_t, bits(23, 0)> {};

	using fields = FieldList<DataN>;
};

// SNB: IHD-OS-V3 Pt3-05 11, 3.2.3 LINKM, p. 64
// IVB: IHD-OS-V3 Pt4-05 12, 3.2.3 LINKM, p. 55
struct TRANS_LINK_M1 : Register<TRANS_LINK_M1> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xE0040).stride(0x1000);

	struct LinkM : Field<uint32_t, bits(23, 0)> {};

	using fields = FieldList<LinkM>;
};

// SNB: IHD-OS-V3 Pt3-05 11, 3.2.4 LINKN, p. 64
// IVB: IHD-OS-V3 Pt4-05 12, 3.2.4 LINKN, p. 56
struct TRANS_LINK_N1 : Register<TRANS_LINK_N1> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xE0044).stride(0x1000);

	struct LinkN : Field<uint32_t, bits(23, 0)> {};

	using fields = FieldList<LinkN>;
};

static_assert(check<TRANS_DATA_M1, TRANS_DATA_N1, TRANS_LINK_M1, TRANS_LINK_N1>());

#pragma mark - Transcoders

// Transcoder configuration
//
// SNB: IHD-OS-V3 Pt3-05 11, 5.1.1 TRANS_CONF, p. 111
// IVB: IHD-OS-V3 Pt4-05 12, 5.1.1 TRANS_CONF, p. 99
struct TRANS_CONF : Register<TRANS_CONF> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xF0008).stride(0x1000);

	struct Enable : Field<bool, bit(31)> {};
	// Whether the transcoder actually runs, which lags Enable until it has stopped.
	struct State : RoField<bool, bit(30)> {};

	using fields = FieldList<Enable, State>;
};

// Transcoder chicken bits 2
//
// Workaround bits that the PRMs do not describe; the fields are as Linux has them.
struct TRANS_CHICKEN2 : Register<TRANS_CHICKEN2> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xF0064).stride(0x1000);

	// Set while the transcoder is enabled, which CPT requires.
	struct TimingOverride : Field<bool, bit(31)> {};
	// Kept at 0.
	struct FrameStartDelay : Field<uint8_t, bits(28, 27)> {};

	using fields = FieldList<TimingOverride, FrameStartDelay>;
};

// Transcoder DisplayPort control
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.4.1 TRANS_DP_CTL, p. 72
// IVB: IHD-OS-V3 Pt4-05 12, 3.4.1 TRANS_DP_CTL, p. 63
struct TRANS_DP_CTL : Register<TRANS_DP_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xE0300).stride(0x1000);

	enum class Port : uint8_t {
		B = 0b00,
		C = 0b01,
		D = 0b10,
		None = 0b11,
	};

	// The encoding of PIPE_CONF.
	enum class BitsPerColor : uint8_t {
		Eight = 0b000,
		Ten = 0b001,
		Six = 0b010,
		Twelve = 0b011,
	};

	// The port select must be None whenever this is 0.
	struct OutputEnable : Field<bool, bit(31)> {};
	// The DisplayPort port that the transcoder drives, from the next vertical blank on.
	struct PortSelect : Field<Port, bits(30, 29)> {};
	struct EnhancedFraming : Field<bool, bit(18)> {};
	struct Bpc : Field<BitsPerColor, bits(11, 9)> {};
	// The sync polarities sent in the main stream attributes.
	struct VsyncActiveHigh : Field<bool, bit(4)> {};
	struct HsyncActiveHigh : Field<bool, bit(3)> {};

	using fields =
	    FieldList<OutputEnable, PortSelect, EnhancedFraming, Bpc, VsyncActiveHigh, HsyncActiveHigh>;
};

static_assert(check<TRANS_CONF, TRANS_CHICKEN2, TRANS_DP_CTL>());

#pragma mark - FDI

// FDI receiver control
//
// The PCH side of the FDI link from a pipe to its PCH transcoder.
//
// SNB: IHD-OS-V3 Pt3-05 11, 5.2.1 FDI_RX_CTL, p. 113
// IVB: IHD-OS-V3 Pt4-05 12, 5.2.1 FDI_RX_CTL, p. 100
struct FDI_RX_CTL : Register<FDI_RX_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xF000C).stride(0x1000);

	enum class TrainingPattern : uint8_t {
		Pattern1 = 0b00,
		Pattern2 = 0b01,
		Idle = 0b10,
		// The link is not in training and carries pixels.
		Normal = 0b11,
	};

	// The encoding of PIPE_CONF; it must match the pipe's.
	enum class BitsPerColor : uint8_t {
		Eight = 0b000,
		Ten = 0b001,
		Six = 0b010,
		Twelve = 0b011,
	};

	struct Enable : Field<bool, bit(31)> {};
	// Correct missing fill start and fill end codes.
	struct FsErrorCorrection : Field<bool, bit(27)> {};
	struct FeErrorCorrection : Field<bool, bit(26)> {};
	// The number of lanes minus 1.
	struct PortWidth : Field<uint8_t, bits(21, 19)> {};
	struct Bpc : Field<BitsPerColor, bits(18, 16)> {};
	struct PllEnable : Field<bool, bit(13)> {};
	struct CompositeSync : Field<bool, bit(11)> {};
	struct AutoTrain : Field<bool, bit(10)> {};
	struct LinkTraining : Field<TrainingPattern, bits(9, 8)> {};
	struct EnhancedFraming : Field<bool, bit(6)> {};
	// Clocks the receiver from PCDclk instead of rawclk.
	struct PcdClk : Field<bool, bit(4)> {};

	using fields = FieldList<
	    Enable,
	    FsErrorCorrection,
	    FeErrorCorrection,
	    PortWidth,
	    Bpc,
	    PllEnable,
	    CompositeSync,
	    AutoTrain,
	    LinkTraining,
	    EnhancedFraming,
	    PcdClk>;
};

// FDI receiver miscellaneous
//
// SNB: IHD-OS-V3 Pt3-05 11, 5.2.2 FDI_RX_MISC, p. 118
// IVB: IHD-OS-V3 Pt4-05 12, 5.2.2 FDI_RX_MISC, p. 104
struct FDI_RX_MISC : Register<FDI_RX_MISC> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xF0010).stride(0x1000);

	enum class Tp1ToTp2Clocks : uint8_t {
		// Required.
		Clocks48 = 0b10,
		Clocks64 = 0b11,
	};

	// The link clocks to count before moving from training pattern 1 to 2.
	struct Tp1ToTp2Time : Field<Tp1ToTp2Clocks, bits(21, 20)> {};
	// The latency relative to the dot clock.
	struct FdiDelay : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<Tp1ToTp2Time, FdiDelay>;
};

// FDI receiver interrupt mask; FDI_RX_IIR shares its bit layout.
//
// SNB: IHD-OS-V3 Pt3-05 11, 5.2.3 FDI_RX_IMR, p. 119
// IVB: IHD-OS-V3 Pt4-05 12, 5.2.3 FDI_RX_IMR, p. 105
struct FDI_RX_IMR : Register<FDI_RX_IMR> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xF0018).stride(0x1000);

	// Training pattern 2 was received on all lanes.
	struct SymbolLock : Field<bool, bit(9)> {};
	// Training pattern 1 was received on all lanes.
	struct BitLock : Field<bool, bit(8)> {};

	using fields = FieldList<SymbolLock, BitLock>;
};

// FDI receiver interrupt identity
//
// SNB: IHD-OS-V3 Pt3-05 11, 5.2.4 FDI_RX_IIR, p. 121
// IVB: IHD-OS-V3 Pt4-05 12, 5.2.4 FDI_RX_IIR, p. 107
struct FDI_RX_IIR : Like<FDI_RX_IIR, FDI_RX_IMR> {
	static constexpr auto addresses = per<PchTranscoder>(0xF0014).stride(0x1000);
	static constexpr Access access = Access::W1C;
};

// FDI receiver transfer unit size, for checking the transmitter's.
//
// SNB: IHD-OS-V3 Pt3-05 11, 5.2.5 FDI_RX_TUSIZE, p. 121
// IVB: IHD-OS-V3 Pt4-05 12, 5.2.5 FDI_RX_TUSIZE, p. 108
struct FDI_RX_TUSIZE : Register<FDI_RX_TUSIZE> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchTranscoder>(0xF0030).stride(0x1000);

	// The transfer unit size minus 1.
	struct TuSize : Field<uint8_t, bits(30, 25)> {};

	using fields = FieldList<TuSize>;
};

static_assert(check<FDI_RX_CTL, FDI_RX_MISC, FDI_RX_IMR, FDI_RX_IIR, FDI_RX_TUSIZE>());

#pragma mark - Clocks

// DPLL control
//
// The VCO runs at 120 MHz * M / N, and the DPLL outputs it divided by P1 and P2; DPLL_FP0 and
// DPLL_FP1 hold M and N. Writes of the P1 fields take effect immediately while the DPLL is
// disabled.
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.3.1 DPLL_CTL, pp. 34-36
// IVB: IHD-OS-V3 Pt4-05 12, 2.3.1 DPLL_CTL, p. 27
struct DPLL_CTL : Register<DPLL_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchDpll>(0xC6014).stride(4);

	enum class Mode : uint8_t {
		// DAC, HDMI and DisplayPort
		NonLvds = 0b01,
		Lvds = 0b10,
	};

	enum class P2Divider : uint8_t {
		// /14 for single channel LVDS; /10 for DisplayPort, and for DAC and HDMI up to 225 MHz.
		Div14Or10 = 0b00,
		// /7 for dual channel LVDS; /5 for DAC and HDMI above 225 MHz.
		Div7Or5 = 0b01,
	};

	enum class Reference : uint8_t {
		// 120 MHz, for DAC, HDMI and DisplayPort
		DrefClk = 0b000,
		SuperSsc = 0b001,
		// Spread spectrum, for LVDS and DisplayPort
		Ssc = 0b011,
	};

	struct VcoEnable : Field<bool, bit(31)> {};
	// Required for HDMI and DisplayPort.
	struct HighSpeedIoClock : Field<bool, bit(30)> {};
	struct ModeSelect : Field<Mode, bits(27, 26)> {};
	struct P2 : Field<P2Divider, bits(25, 24)> {};
	// P1 for DPLL_FP0 and DPLL_FP1, as one-hot divisors: bit n - 1 divides by n.
	struct Fp0P1 : Field<uint8_t, bits(23, 16)> {};
	struct ReferenceInput : Field<Reference, bits(15, 13)> {};
	// The multiplication factor minus 1.
	struct HdmiMultiplier : Field<uint8_t, bits(11, 9)> {};
	struct Fp1P1 : Field<uint8_t, bits(7, 0)> {};

	using fields = FieldList<
	    VcoEnable,
	    HighSpeedIoClock,
	    ModeSelect,
	    P2,
	    Fp0P1,
	    ReferenceInput,
	    HdmiMultiplier,
	    Fp1P1>;
};

// DPLL divisor 0
//
// N, M1 and M2 hold the divisors minus 2; M = 5 * (M1 + 2) + (M2 + 2).
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.3.2 DPLL_FP0, pp. 37-38
// IVB: IHD-OS-V3 Pt4-05 12, 2.3.2 DPLL_FP0, p. 30
struct DPLL_FP0 : Register<DPLL_FP0> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<PchDpll>(0xC6040).stride(8);

	enum class CbTune : uint8_t {
		Off = 0b000,
		// Improves jitter and VCO headroom; needed below an M/N ratio of 21 for HDMI and single
		// channel LVDS from 120 MHz, and of 25 otherwise.
		On = 0b011,
	};

	struct CbTuning : Field<CbTune, bits(24, 22)> {};
	struct N : Field<uint8_t, bits(21, 16)> {};
	struct M1 : Field<uint8_t, bits(13, 8)> {};
	struct M2 : Field<uint8_t, bits(5, 0)> {};

	using fields = FieldList<CbTuning, N, M1, M2>;
};

// DPLL divisor 1
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.3.3 DPLL_FP1, p. 39
// IVB: IHD-OS-V3 Pt4-05 12, 2.3.3 DPLL_FP1, p. 31
struct DPLL_FP1 : Like<DPLL_FP1, DPLL_FP0> {
	static constexpr auto addresses = per<PchDpll>(0xC6044).stride(8);
};

// Display reference clock control
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.3.4 DREF_CONTROL, p. 40
// IVB: IHD-OS-V3 Pt4-05 12, 2.3.4 DREF_CTL, p. 32
struct DREF_CONTROL : Register<DREF_CONTROL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0xC6200);

	enum class Source : uint8_t {
		Disabled = 0b00,
		Integrated = 0b10,
	};

	// The 120 MHz spread spectrum source, with the SSC1 modulator.
	struct SscSource : Field<Source, bits(12, 11)> {};
	// The 120 MHz source without spread spectrum.
	struct NonSpreadSource : Field<Source, bits(10, 9)> {};
	struct Ssc1Enable : Field<bool, bit(1)> {};

	using fields = FieldList<SscSource, NonSpreadSource, Ssc1Enable>;
};

// DPLL select: which DPLL clocks each transcoder.
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.3.7 DPLL_SEL, p. 45
// IVB: IHD-OS-V3 Pt4-05 12, 2.3.7 DPLL_SEL, p. 37
struct DPLL_SEL : Register<DPLL_SEL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0xC7000);

	struct TransDpllSelect : FieldArray<PchTranscoder, PchDpll, bit(0).stride(4)> {};
	struct TransDpllEnable : FieldArray<PchTranscoder, bool, bit(3).stride(4)> {};

	using fields = FieldList<TransDpllSelect, TransDpllEnable>;
};

static_assert(check<DPLL_CTL, DPLL_FP0, DPLL_FP1, DREF_CONTROL, DPLL_SEL>());

// Rawclk frequency
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.3.5 RAWCLK_FREQ, p. 43
// IVB: IHD-OS-V3 Pt4-05 12, 2.3.5 RAWCLK_FREQ, p. 35
struct RAWCLK_FREQ : Register<RAWCLK_FREQ> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0xC6204);

	struct Frequency : Field<Hertz<Prefix::Mega, uint16_t>, bits(9, 0)> {};

	using fields = FieldList<Frequency>;
};

static_assert(check<RAWCLK_FREQ>());

#pragma mark - Panel power sequencing

// Panel power status
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.4.1 PP_STATUS, p. 47
// IVB: IHD-OS-V3 Pt4-05 12, 2.4.1 PP_STATUS, p. 38
struct PP_STATUS : Register<PP_STATUS> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0xC7200);
	static constexpr Access access = Access::RO;

	struct PanelPowerOn : Field<bool, bit(31)> {};

	using fields = FieldList<PanelPowerOn>;
};

// Panel power control
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.4.2 PP_CONTROL, p. 49
// IVB: IHD-OS-V3 Pt4-05 12, 2.4.2 PP_CONTROL, p. 39
struct PP_CONTROL : Register<PP_CONTROL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0xC7204);

	// The panel power sequencing registers are write protected unless this holds unlock_key.
	struct WriteProtectKey : Field<uint16_t, bits(31, 16)> {};
	struct BacklightEnable : Field<bool, bit(2)> {};
	// Powers the panel up through the panel power sequence, or down.
	struct PowerStateTarget : Field<bool, bit(0)> {};

	using fields = FieldList<WriteProtectKey, BacklightEnable, PowerStateTarget>;

	static constexpr uint16_t unlock_key = 0xABCD;
};

static_assert(check<PP_STATUS, PP_CONTROL>());

// Panel power sequencer status
//
// PTL: intel_pps_regs.h, PP_STATUS
struct PPS_STATUS : Register<PPS_STATUS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PanelController>(0xC7200).stride(0x100);
	static constexpr Access access = Access::RO;

	enum class Sequence : uint8_t {
		None = 0b00,
		PowerUp = 0b01,
		PowerDown = 0b10,
	};

	struct PanelPowerOn : Field<bool, bit(31)> {};
	struct SequenceProgress : Field<Sequence, bits(29, 28)> {};
	struct PowerCycleDelayActive : Field<bool, bit(27)> {};
	// The state of the sequencer's state machine, of which only the idle ones matter.
	struct SequenceState : Field<uint8_t, bits(3, 0)> {};

	using fields = FieldList<PanelPowerOn, SequenceProgress, PowerCycleDelayActive, SequenceState>;

	static constexpr uint8_t state_off_idle = 0x0;
	static constexpr uint8_t state_on_idle = 0x8;
};

// Panel power sequencer control
//
// PTL: intel_pps_regs.h, PP_CONTROL
struct PPS_CONTROL : Register<PPS_CONTROL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PanelController>(0xC7204).stride(0x100);

	// In units of 100 ms, plus 1.
	struct PowerCycleDelay : Field<uint8_t, bits(8, 4)> {};
	// Powers the panel's logic for AUX transactions without the panel power sequence.
	struct ForceVdd : Field<bool, bit(3)> {};
	struct BacklightEnable : Field<bool, bit(2)> {};
	struct PowerDownOnReset : Field<bool, bit(1)> {};
	// Powers the panel up through the panel power sequence, or down.
	struct PowerStateTarget : Field<bool, bit(0)> {};

	using fields =
	    FieldList<PowerCycleDelay, ForceVdd, BacklightEnable, PowerDownOnReset, PowerStateTarget>;
};

// Panel power sequencer delays of powering the panel up, in units of 100 us
//
// PTL: intel_pps_regs.h, PP_ON_DELAYS
struct PPS_ON_DELAYS : Register<PPS_ON_DELAYS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PanelController>(0xC7208).stride(0x100);

	// eDP's T1 + T3
	struct PowerUp : Field<uint16_t, bits(28, 16)> {};
	// eDP's T8
	struct BacklightOn : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<PowerUp, BacklightOn>;
};

// Panel power sequencer delays of powering the panel down, in units of 100 us
//
// PTL: intel_pps_regs.h, PP_OFF_DELAYS
struct PPS_OFF_DELAYS : Register<PPS_OFF_DELAYS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PanelController>(0xC720C).stride(0x100);

	// eDP's T10
	struct PowerDown : Field<uint16_t, bits(28, 16)> {};
	// eDP's T9
	struct BacklightOff : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<PowerDown, BacklightOff>;
};

static_assert(check<PPS_STATUS, PPS_CONTROL, PPS_ON_DELAYS, PPS_OFF_DELAYS>());

#pragma mark - Backlight

// Backlight PWM control
//
// PTL: intel_backlight_regs.h, BXT_BLC_PWM_CTL
struct BXT_BLC_PWM_CTL : Register<BXT_BLC_PWM_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PanelController>(0xC8250).stride(0x100);

	struct Enable : Field<bool, bit(31)> {};
	// Inverts the PWM signal, for panels whose backlight input is active low.
	struct Polarity : Field<bool, bit(29)> {};

	using fields = FieldList<Enable, Polarity>;
};

// Backlight PWM period, in raw clock cycles (38.4 MHz on PTL).
//
// PTL: intel_backlight_regs.h, BXT_BLC_PWM_FREQ; intel_backlight.c, cnp_hz_to_pwm()
struct BXT_BLC_PWM_FREQ : Register<BXT_BLC_PWM_FREQ> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PanelController>(0xC8254).stride(0x100);

	struct Period : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Period>;
};

// Backlight PWM duty cycle, in raw clock cycles of the period.
//
// PTL: intel_backlight_regs.h, BXT_BLC_PWM_DUTY
struct BXT_BLC_PWM_DUTY : Register<BXT_BLC_PWM_DUTY> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PanelController>(0xC8258).stride(0x100);

	struct DutyCycle : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<DutyCycle>;
};

static_assert(check<BXT_BLC_PWM_CTL, BXT_BLC_PWM_FREQ, BXT_BLC_PWM_DUTY>());

#pragma mark - Analog port

// CRT DAC control
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.5.1 DAC_CTL, p. 74
// IVB: IHD-OS-V3 Pt4-05 12, 3.5.1 DAC_CTL, p. 65
struct DAC_CTL : Register<DAC_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0xE1100);

	struct PortEnable : Field<bool, bit(31)> {};

	using fields = FieldList<PortEnable>;
};

static_assert(check<DAC_CTL>());

#pragma mark - LVDS port

// LVDS port control
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.7.1 LVDS, p. 81
// IVB: IHD-OS-V3 Pt4-05 12, 3.7.1 LVDS_CTL, p. 72
struct LVDS_CTL : Register<LVDS_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0xE1180);

	enum class Transcoder : uint8_t {
		A = 0b00,
		B = 0b01,
		C = 0b10,
	};

	enum class Power : uint8_t {
		Down = 0b00,
		Up = 0b11,
	};

	struct PortEnable : Field<bool, bit(31)> {};
	// The PCH transcoder the port takes its data from.
	struct TranscoderSelect : Field<Transcoder, bits(30, 29)> {};
	// Inverts the sync signals sent to the panel, making them active low.
	struct VsyncPolarity : Field<bool, bit(21)> {};
	struct HsyncPolarity : Field<bool, bit(20)> {};
	// The A0-A2 data pairs and the clock A pair, which carry 18-bit pixels on the first channel.
	struct A0A2ClkAPower : Field<Power, bits(9, 8)> {};
	// The A3 data pair, which carries the remaining bits of 24-bit pixels.
	struct A3Power : Field<Power, bits(7, 6)> {};
	// The clock B pair of the second channel, powered up together with the B0-B3 pairs.
	struct ClkBPower : Field<Power, bits(5, 4)> {};
	// The B0-B2 data pairs of the second channel; B3 is only used with A3.
	struct B0B2Power : Field<Power, bits(3, 2)> {};
	// Whether an LVDS panel was detected at boot.
	struct PortDetected : RoField<bool, bit(1)> {};

	using fields = FieldList<
	    PortEnable,
	    TranscoderSelect,
	    VsyncPolarity,
	    HsyncPolarity,
	    A0A2ClkAPower,
	    A3Power,
	    ClkBPower,
	    B0B2Power,
	    PortDetected>;
};

static_assert(check<LVDS_CTL>());

#pragma mark - HDMI ports

// HDMI port control
//
// HDMI/DVI output on a digital port. DisplayPort uses the same pins as HDMI/DVI on each port, so
// the two cannot be enabled on one port at the same time.
//
// Enabling the port, the transcoder select and the color format take effect at the next vertical
// blank.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.6.1 HDMI_CTL, p. 77
// IVB: IHD-OS-V3 Pt4-05 12, 3.6.1 HDMI_CTL, p. 67
struct HDMI_CTL : Register<HDMI_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<DigitalPort>(0xE1140).stride(0x10);

	enum class Transcoder : uint8_t {
		A = 0b00,
		B = 0b01,
		C = 0b10,
	};

	enum class Bpc : uint8_t {
		Eight = 0b000,
		Twelve = 0b011,
	};

	enum class EncodingType : uint8_t {
		// TMDS, as used by HDMI and DVI. Hotplug is signalled through the port's HPD pin.
		Tmds = 0b10,
	};

	enum class Mode : uint8_t {
		// Used if no data island packets are enabled and no audio is present.
		Dvi = 0,
		// Sends null packets with preambles and guard bands while vsync is asserted.
		Hdmi = 1,
	};

	// The port is in its lowest power state while disabled. Audio is only sent if this and
	// AudioOutputEnable are set.
	struct PortEnable : Field<bool, bit(31)> {};
	// The PCH transcoder the port takes its data from.
	struct TranscoderSelect : Field<Transcoder, bits(30, 29)> {};
	// Bits per color sent to the sink; it determines the pixel clock, so it is changed as part of
	// a mode set. The pipe should dither if this differs from the framebuffer's depth.
	struct ColorFormat : Field<Bpc, bits(28, 26)> {};
	// Reverses the order of the port's 4 lanes. Takes effect when the port is enabled.
	struct PortLaneReversal : Field<bool, bit(15)> {};
	struct Encoding : Field<EncodingType, bits(11, 10)> {};
	struct HdmiOrDviSelect : Field<Mode, bit(9)> {};
	struct AudioOutputEnable : Field<bool, bit(6)> {};
	struct VsyncActiveHigh : Field<bool, bit(4)> {};
	struct HsyncActiveHigh : Field<bool, bit(3)> {};
	// Whether a digital display was detected at boot, from the level of the data line of the
	// port's DDC pins. Valid whether or not the port is enabled.
	struct PortDetected : RoField<bool, bit(2)> {};

	using fields = FieldList<
	    PortEnable,
	    TranscoderSelect,
	    ColorFormat,
	    PortLaneReversal,
	    Encoding,
	    HdmiOrDviSelect,
	    AudioOutputEnable,
	    VsyncActiveHigh,
	    HsyncActiveHigh,
	    PortDetected>;
};

static_assert(check<HDMI_CTL>());

#pragma mark - DisplayPort ports

// DisplayPort port control
//
// DisplayPort output on a digital port, which shares its pins with HDMI/DVI, so the two cannot be
// enabled on one port at the same time. On CPT, TRANS_DP_CTL selects the transcoder that drives
// the port.
//
// Enabling the port takes effect at the next vertical blank. The lane count and lane reversal are
// locked while the port is enabled.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.8.1 DP_CTL, pp. 86-88
struct DP_CTL : Register<DP_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<DigitalPort>(0xE4100).stride(0x100);

	// Vdiff_pp of the training patterns.
	enum class VoltageSwing : uint8_t {
		mV400 = 0b000,
		mV600 = 0b001,
		mV800 = 0b010,
		mV1200 = 0b011,
	};

	enum class PreEmphasis : uint8_t {
		dB0 = 0b000,
		dB3_5 = 0b001,
		dB6 = 0b010,
		dB9_5 = 0b011,
	};

	enum class Width : uint8_t {
		X1 = 0b000,
		X2 = 0b001,
		X4 = 0b011,
	};

	enum class TrainingPattern : uint8_t {
		Pattern1 = 0b000,
		Pattern2 = 0b001,
		Idle = 0b010,
		// The link is not in training and sends pixels.
		Normal = 0b011,
	};

	// The port is enabled with training pattern 1; retraining disables and re-enables it.
	struct PortEnable : Field<bool, bit(31)> {};
	struct VoltageSwingLevel : Field<VoltageSwing, bits(27, 25)> {};
	struct PreEmphasisLevel : Field<PreEmphasis, bits(24, 22)> {};
	struct PortWidth : Field<Width, bits(21, 19)> {};
	struct PortReversal : Field<bool, bit(15)> {};
	struct LinkTraining : Field<TrainingPattern, bits(10, 8)> {};
	// Only changed once link training is complete.
	struct AudioOutputEnable : Field<bool, bit(6)> {};
	// Whether a digital display was detected at boot, from the level of the port's detect pin,
	// which is the same as for HDMI_CTL.
	struct PortDetected : RoField<bool, bit(2)> {};

	using fields = FieldList<
	    PortEnable,
	    VoltageSwingLevel,
	    PreEmphasisLevel,
	    PortWidth,
	    PortReversal,
	    LinkTraining,
	    AudioOutputEnable,
	    PortDetected>;
};

static_assert(check<DP_CTL>());

// DisplayPort AUX channel control
//
// The five DP_AUX_DATA registers of the channel follow it, with up to 20 bytes in big-endian
// order.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.8.2 DP_AUX_CTL, pp. 89-90
// IVB: IHD-OS-V3 Pt4-05 12, 3.8.2 DP_AUX_CTL, p. 78
struct DP_AUX_CTL : Register<DP_AUX_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<DigitalPort>(0xE4110).stride(0x100);

	enum class Timeout : uint8_t {
		Us400 = 0b00,
		Us600 = 0b01,
		Us800 = 0b10,
		Us1600 = 0b11,
	};

	// Starts a transaction, and reads 1 until it has completed or timed out.
	struct SendBusy : Field<bool, bit(31)> {};
	struct Done : Field<bool, bit(30)> {};
	struct TimeoutError : Field<bool, bit(28)> {};
	// How long to wait for the sink's reply.
	struct TimeoutTimer : Field<Timeout, bits(27, 26)> {};
	struct ReceiveError : Field<bool, bit(25)> {};
	// The bytes sent, including the header, and those received once Done.
	struct MessageSize : Field<uint8_t, bits(24, 20)> {};
	// The precharge time in 2 us units; 5 is the default.
	struct PrechargeTime : Field<uint8_t, bits(19, 16)> {};
	// Divides rawclk down to the 2 MHz that the channel runs at.
	struct BitClockDivider : Field<uint16_t, bits(10, 0)> {};

	using fields = FieldList<
	    SendBusy,
	    Done,
	    TimeoutError,
	    TimeoutTimer,
	    ReceiveError,
	    MessageSize,
	    PrechargeTime,
	    BitClockDivider>;
};

static_assert(check<DP_AUX_CTL>());

#pragma mark - Hotplug detection

// South display interrupt status: the live state of the ports' hotplug pins.
//
// PTL: intel_display_regs.h, SDEISR, SDE_TC_HOTPLUG_ICP and SDE_DDI_HOTPLUG_ICP
struct PCH_HPD_ISR : Register<PCH_HPD_ISR> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = at(0xC4000);

	struct TcHotplug : FieldArray<TcPort, bool, bit(24).stride(1)> {};
	struct DdiAHotplug : Field<bool, bit(16)> {};

	using fields = FieldList<TcHotplug, DdiAHotplug>;
};

// Hotplug detection of the Type-C ports' pins
//
// PTL: intel_display_regs.h, SHOTPLUG_CTL_TC
struct SHOTPLUG_CTL_TC : Register<SHOTPLUG_CTL_TC> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0xC4034);

	struct Enable : FieldArray<TcPort, bool, bit(3).stride(4)> {};

	using fields = FieldList<Enable>;
};

static_assert(check<PCH_HPD_ISR, SHOTPLUG_CTL_TC>());

} // namespace regs::pch
