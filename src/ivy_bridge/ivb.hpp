#pragma once

#include <stdint.h>

#include "src/base.hpp"

template <Generation G>
    requires GenIn<G, regs::IVB>
struct GpuOps<G> : Gpu {
	using Gpu::Gpu;

	void gtt_clear();
	void gtt_map(uint64_t host, GpuAddr gpu_addr);

	void enable_interrupts(uint32_t mask);
	void handle_interrupts();
};

namespace ivb {

template <Generation G>
    requires GenIn<G, regs::IVB>
void init_gpu(GpuImpl<G> *gpu);

} // namespace ivb
