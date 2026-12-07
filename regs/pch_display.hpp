#pragma once

// PCH (south) display engine registers.
//
// SNB: IHD-OS-V3 Pt3-05 11, PCH Display Registers
// IVB: IHD-OS-V3 Pt4-05 12, South Display Engine Registers

#include <stdint.h>

#include "regs/base.hpp"

namespace regs::pch {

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

} // namespace regs::pch
