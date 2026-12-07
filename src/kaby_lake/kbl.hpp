#pragma once

#include <lil/intel.h>
#include <lil/vbt-types.h>
#include <stdint.h>

#include "src/base.hpp"

template <Generation G>
    requires GenIn<G, regs::KBL>
struct GpuOps<G> : Gpu {
	using Gpu::Gpu;

	void gtt_clear();
	void gtt_map(uint64_t host, GpuAddr gpu_addr);
};

namespace kbl {

template <Generation G>
    requires GenIn<G, regs::KBL>
void init_gpu(GpuImpl<G> *gpu);

} // namespace kbl
