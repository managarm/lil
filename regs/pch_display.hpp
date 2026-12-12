#pragma once

// PCH (south) display engine registers.
//
// SNB: IHD-OS-V3 Pt3-05 11, PCH Display Registers
// IVB: IHD-OS-V3 Pt4-05 12, South Display Engine Registers

#include <stdint.h>

#include "regs/base.hpp"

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

#pragma mark - Clocks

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

} // namespace regs::pch
