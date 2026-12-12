#pragma once

#include <lil/imports.h>
#include <lil/intel.h>
#include <utility>

#include "regs/pch_display.hpp"

// The digital ports B to D of the PCH, each of which drives either HDMI/DVI or DisplayPort. The
// ddi_id of a connector on one names the port, from DDI_B to DDI_D.
namespace ivb {

inline regs::DigitalPort digital_port(const LilConnector *connector) {
	lil_assert(connector->ddi_id >= DDI_B && connector->ddi_id <= DDI_D);
	return static_cast<regs::DigitalPort>(connector->ddi_id - DDI_B);
}

inline LilDdiId ddi_id(regs::DigitalPort port) {
	return static_cast<LilDdiId>(DDI_B + std::to_underlying(port));
}

// The GMBUS pin pair of the port's DDC pins.
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.2.3 GMBUS0, p. 23
// IVB: IHD-OS-V3 Pt4-05 12, 2.2.4 GMBUS0, p. 19
inline uint8_t ddc_pin(regs::DigitalPort port) {
	switch (port) {
		case regs::DigitalPort::B:
			return 0b101;
		case regs::DigitalPort::C:
			return 0b100;
		case regs::DigitalPort::D:
			return 0b110;
	}
	lil_panic("ivb: invalid digital port");
}

} // namespace ivb
