#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::hpd {

void enable(Gpu *gpu, LilCrtc *crtc);

}
