#include <lil/imports.h>
#include <utility>

#include "src/gmbus.hpp"
#include "src/ivy_bridge/hdmi.hpp"

namespace ivb::hdmi {

namespace {

// 7-bit I2C address of the EDID on the DDC pins.
constexpr uint8_t edid_address = 0x50;

constexpr uint8_t edid_header[] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};

// gmbus::get_mode_info() returns at most one mode per detailed timing descriptor of the EDID.
constexpr size_t max_modes = 4;

// The GMBUS pin pair of the port's DDC pins.
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.2.3 GMBUS0, p. 23
// IVB: IHD-OS-V3 Pt4-05 12, 2.2.4 GMBUS0, p. 19
uint8_t ddc_pin(regs::DigitalPort port) {
	switch (port) {
		case regs::DigitalPort::B:
			return 0b101;
		case regs::DigitalPort::C:
			return 0b100;
		case regs::DigitalPort::D:
			return 0b110;
	}
	lil_panic("hdmi: invalid digital port");
}

} // namespace

regs::DigitalPort port(const LilConnector *connector) {
	lil_assert(connector->ddi_id >= DDI_B && connector->ddi_id <= DDI_D);
	return static_cast<regs::DigitalPort>(connector->ddi_id - DDI_B);
}

LilDdiId ddi_id(regs::DigitalPort port) {
	return static_cast<LilDdiId>(DDI_B + std::to_underlying(port));
}

LilEncoder *create_encoder(regs::DigitalPort port) {
	auto encoder = static_cast<LilEncoder *>(lil_malloc(sizeof(LilEncoder)));
	memset(encoder, 0, sizeof(*encoder));
	encoder->hdmi.ddc_pin = ddc_pin(port);
	return encoder;
}

// A sink is connected if it answers with an EDID on the port's DDC pins.
bool is_connected(Gpu *gpu, LilConnector *connector) {
	uint8_t header[sizeof(edid_header)] = {};
	if (!gmbus::read(gpu, connector, edid_address, 0, sizeof(header), header))
		return false;
	return !memcmp(header, edid_header, sizeof(header));
}

LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector) {
	auto modes = static_cast<LilModeInfo *>(lil_malloc(sizeof(LilModeInfo) * max_modes));
	memset(modes, 0, sizeof(LilModeInfo) * max_modes);
	return {.num_modes = gmbus::get_mode_info(gpu, connector, modes), .modes = modes};
}

} // namespace ivb::hdmi
