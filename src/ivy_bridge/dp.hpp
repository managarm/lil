#pragma once

#include <lil/intel.h>

#include "regs/base.hpp"
#include "src/dp-aux.hpp"

struct Gpu;

// DisplayPort on the digital ports B to D of the PCH.
namespace ivb::dp {

// Allocates the encoder of a DisplayPort connector on the port.
LilEncoder *create_encoder(regs::DigitalPort port);

// The AUX channel of the connector's port.
dp_aux::Channel aux_channel(Gpu *gpu, const LilConnector *connector);

// What the sink supports, from the start of its DPCD.
struct SinkCaps {
	uint8_t dpcd_rev;
	// The highest link rate as the symbol clock in kHz, limited to what the port supports.
	uint32_t link_clock;
	// The most lanes, limited to what the port supports.
	uint32_t lanes;
	bool enhanced_framing;
};

LilError read_sink_caps(Gpu *gpu, const LilConnector *connector, SinkCaps *caps);

bool is_connected(Gpu *gpu, LilConnector *connector);
LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector);

} // namespace ivb::dp
