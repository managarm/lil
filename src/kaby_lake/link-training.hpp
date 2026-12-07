#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::link_training {

bool edp(Gpu *gpu, LilCrtc *crtc, uint32_t max_link_rate, uint8_t lane_count);

}
