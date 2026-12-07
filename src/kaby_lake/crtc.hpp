#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::crtc {

void pll_find(Gpu *gpu, LilCrtc *crtc);

}
