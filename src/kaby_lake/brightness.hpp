#pragma once

#include <lil/intel.h>

#include <stdint.h>

struct Gpu;

namespace kbl::brightness {

uint16_t get(Gpu *gpu, LilConnector *con);
void set(Gpu *gpu, LilConnector *con, uint16_t level);

} // namespace kbl::brightness
