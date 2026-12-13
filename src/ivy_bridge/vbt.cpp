#include <lil/imports.h>
#include <utility>

#include "regs/pch_display.hpp"
#include "src/ivy_bridge/ivb.hpp"
#include "src/vbt/bdb.hpp"
#include "src/vbt/blocks.hpp"

using vbt::ChildDevice;

namespace {

// The digital port of a child device's DVO port: 1 to 3 for HDMI, 7 to 9 for DisplayPort.
std::optional<regs::DigitalPort> dvo_digital_port(uint8_t dvo_port) {
	switch (dvo_port) {
		case 1:
		case 7:
			return regs::DigitalPort::B;
		case 2:
		case 8:
			return regs::DigitalPort::C;
		case 3:
		case 9:
			return regs::DigitalPort::D;
		default:
			return std::nullopt;
	}
}

} // namespace

namespace ivb {

std::optional<VbtOutputs> vbt_outputs(const vbt::Bdb &bdb) {
	auto defs = bdb.block<vbt::GeneralDefinitions>();
	if (!defs)
		return std::nullopt;

	std::optional<VbtOutputs> outputs;
	for (auto child : vbt::child_devices(*defs)) {
		uint16_t type = child.get<ChildDevice::DeviceType>();
		if (!type)
			continue;
		if (!outputs)
			outputs.emplace();

		if (type == ChildDevice::TypeLfp || type == ChildDevice::TypeIntLfp) {
			outputs->lvds = true;
			continue;
		}

		auto port = dvo_digital_port(child.get<ChildDevice::DvoPort>());
		if (!port)
			continue;

		// Several child devices may describe one port; it carries what any of them does.
		auto &signals = outputs->ports[std::to_underlying(*port)];
		if (!signals)
			signals.emplace();

		if ((type & ChildDevice::TypeDisplayPortOutput)
		    && (type & ChildDevice::TypeInternalConnector)) {
			lil_log(
			    WARNING,
			    "ivb: the VBT has eDP on port %c, which lil does not support\n",
			    'B' + std::to_underlying(*port)
			);
			continue;
		}

		signals->dvi |= (type & ChildDevice::TypeTmdsDviSignaling) != 0;
		signals->dp |= (type & ChildDevice::TypeDisplayPortOutput) != 0;
	}

	return outputs;
}

} // namespace ivb
