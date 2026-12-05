#pragma once

#include <lil/intel.h>

namespace ivb::crtc {

void shutdown(LilGpu *gpu, LilCrtc *crtc);
void commit_modeset(LilGpu *gpu, LilCrtc *crtc);

} // namespace ivb::crtc
