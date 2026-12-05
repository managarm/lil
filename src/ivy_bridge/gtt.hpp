#pragma once

#include <lil/intel.h>

#include "src/gtt.hpp"

#define GTT_IVB_CACHE_UNCACHED 0b010

namespace ivb::gtt {

void vmem_clear(LilGpu *gpu);
void vmem_map(LilGpu *gpu, uint64_t host, GpuAddr gpu_addr);

} // namespace ivb::gtt
