#pragma once

#include <lil/intel.h>

namespace ivb::interrupt {

void enable(LilGpu *gpu, uint32_t enable_mask);
void process(LilGpu *gpu);

} // namespace ivb::interrupt
