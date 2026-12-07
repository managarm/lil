#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::pipe {

void src_size_set(Gpu *gpu, LilCrtc *crtc);
void dithering_enable(Gpu *gpu, LilCrtc *crtc, uint8_t bpp);
void scaler_disable(Gpu *gpu, LilCrtc *crtc);

} // namespace kbl::pipe
