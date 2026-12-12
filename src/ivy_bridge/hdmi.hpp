#pragma once

#include <lil/intel.h>

#include "regs/pch_display.hpp"

struct Gpu;

namespace ivb::hdmi {

// Allocates the encoder of an HDMI connector on the port.
LilEncoder *create_encoder(regs::DigitalPort port);

bool is_connected(Gpu *gpu, LilConnector *connector);
LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector);

} // namespace ivb::hdmi
