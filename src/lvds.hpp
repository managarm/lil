#pragma once

#include <lil/intel.h>
#include <optional>

struct Gpu;

namespace lvds {

bool is_connected(Gpu *gpu, LilConnector *connector);
// The modes of the panel's EDID, or vbt_mode for panels without one.
LilConnectorInfo
get_connector_info(Gpu *gpu, LilConnector *connector, const std::optional<LilModeInfo> &vbt_mode);
void set_state(Gpu *gpu, LilConnector *connector, uint32_t state);
uint32_t get_state(Gpu *gpu, LilConnector *connector);

} // namespace lvds
