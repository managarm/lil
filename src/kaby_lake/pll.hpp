#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::pll {

LilError disable(Gpu *gpu, LilConnector *con);
void dpll_clock_set(Gpu *gpu, LilCrtc *crtc);
void dpll_ctrl_enable(Gpu *gpu, LilCrtc *crtc, uint32_t link_rate);

} // namespace kbl::pll
