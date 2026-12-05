#pragma once

#include <lil/intel.h>

#include "src/gtt.hpp"

#define GTT_IVB_CACHE_UNCACHED 0b010

void lil_ivb_vmem_clear(LilGpu *gpu);
void lil_ivb_vmem_map(LilGpu *gpu, uint64_t host, GpuAddr gpu_addr);
