#pragma once

#include <lil/intel.h>

struct Gpu;

namespace lvds {

bool is_connected(Gpu *gpu, LilConnector *connector);
LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector);
void set_state(Gpu *gpu, LilConnector *connector, uint32_t state);
uint32_t get_state(Gpu *gpu, LilConnector *connector);

} // namespace lvds
