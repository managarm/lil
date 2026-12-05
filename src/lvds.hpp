#pragma once

#include <lil/intel.h>

namespace lvds {

bool is_connected(LilGpu *gpu, LilConnector *connector);
LilConnectorInfo get_connector_info(LilGpu *gpu, LilConnector *connector);
void set_state(LilGpu *gpu, LilConnector *connector, uint32_t state);
uint32_t get_state(LilGpu *gpu, LilConnector *connector);

} // namespace lvds
