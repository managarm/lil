#pragma once

#include <lil/intel.h>

#include "regs/base.hpp"

struct Gpu;

namespace ivb::hdmi {

// The digital port of an HDMI connector; its ddi_id names the port, from DDI_B to DDI_D.
regs::DigitalPort port(const LilConnector *connector);
LilDdiId ddi_id(regs::DigitalPort port);

// Allocates the encoder of an HDMI connector on the port.
LilEncoder *create_encoder(regs::DigitalPort port);

bool is_connected(Gpu *gpu, LilConnector *connector);
LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector);

} // namespace ivb::hdmi
