#pragma once

#include <lil/intel.h>

namespace ivb::plane {

bool
update_primary_surface(LilGpu *gpu, LilPlane *plane, GpuAddr surface_address, GpuAddr line_stride);

} // namespace ivb::plane
