#pragma once

#include <lil/intel.h>

namespace kbl::plane {

void page_flip(LilGpu *gpu, LilCrtc *crtc);
void enable(LilGpu *gpu, LilCrtc *crtc, bool vblank_wait);
void disable(LilGpu *gpu, LilCrtc *crtc);
void size_set(LilGpu *gpu, LilCrtc *crtc);

} // namespace kbl::plane
