#include <lil/imports.h>

#include "src/edid.hpp"
#include "src/gmbus.hpp"
#include "src/ivy_bridge/digital-port.hpp"
#include "src/ivy_bridge/hdmi.hpp"

namespace ivb::hdmi {

namespace {

// 7-bit I2C address of the EDID on the DDC pins.
constexpr uint8_t edid_address = 0x50;

constexpr uint8_t edid_header[] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};

// The modes reported per connector, as many as managarm looks at.
constexpr size_t max_modes = 4;

// The PCH DPLL drives HDMI at 25 to 225 MHz, which allows 1920x1200 at 60 Hz with reduced
// blanking but not 2560x1440 at 60 Hz. 12 bpc would lower the limit to 150 MHz.
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.3 Display Clock Control Registers, pp. 32-33
constexpr Hertz<Prefix::Kilo> min_dot_clock = 25_MHz;
constexpr Hertz<Prefix::Kilo> max_dot_clock = 225_MHz;

} // namespace

LilEncoder *create_encoder(regs::DigitalPort port) {
	auto encoder = static_cast<LilEncoder *>(lil_malloc(sizeof(LilEncoder)));
	memset(encoder, 0, sizeof(*encoder));
	encoder->hdmi.ddc_pin = ivb::ddc_pin(port);
	return encoder;
}

// A sink is connected if it answers with an EDID on the port's DDC pins.
bool is_connected(Gpu *gpu, LilConnector *connector) {
	uint8_t header[sizeof(edid_header)] = {};
	if (!gmbus::read(gpu, connector, edid_address, 0, sizeof(header), header))
		return false;
	return !memcmp(header, edid_header, sizeof(header));
}

// The modes of the sink's EDID that the port can drive. Sinks above 1080p often only describe
// their native mode in a detailed timing, so the CTA-861 extension and the standard and established
// timings provide the smaller modes.
LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector) {
	auto modes = static_cast<LilModeInfo *>(lil_malloc(sizeof(LilModeInfo) * max_modes));
	memset(modes, 0, sizeof(LilModeInfo) * max_modes);

	// gmbus::read() ORs the data into the buffer.
	DisplayData edid = {};
	if (!gmbus::read(
	        gpu, connector, edid_address, 0, sizeof(edid), reinterpret_cast<uint8_t *>(&edid)
	    ))
		return {.num_modes = 0, .modes = modes};

	uint8_t extension[edid::block_size] = {};
	const uint8_t *cta = nullptr;
	if (edid.numExtensions
	    && gmbus::read(gpu, connector, edid_address, edid::block_size, sizeof(extension), extension)
	    && extension[0] == edid::cta_extension_tag)
		cta = extension;

	size_t count = edid::collect_modes(&edid, cta, min_dot_clock, max_dot_clock, modes, max_modes);
	if (!count)
		lil_log(WARNING, "hdmi: the sink has no mode up to %u kHz\n", max_dot_clock.kHz());
	return {.num_modes = static_cast<uint32_t>(count), .modes = modes};
}

} // namespace ivb::hdmi
