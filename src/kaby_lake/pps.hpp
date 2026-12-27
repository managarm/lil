#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::pps {

// Program the panel power delays
void init(Gpu *gpu, LilConnector *con);

// Power the panel so that it answers AUX
void power_on(Gpu *gpu, LilConnector *con);

} // namespace kbl::pps
