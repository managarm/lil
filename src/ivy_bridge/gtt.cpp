#include <lil/imports.h>

#include "src/gtt.hpp"
#include "src/ivy_bridge/ivb.hpp"

#define GTT_IVB_CACHE_UNCACHED 0b010

// Flushes GTT updates so the display engine sees the new PTEs.
static void flush_gtt(Gpu *gpu) {
	volatile uint32_t *gfx_flsh_cntl = (uint32_t *)(gpu->mmio_start + 0x101008);
	*gfx_flsh_cntl = 1;
	(void)*gfx_flsh_cntl;
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void GpuOps<G>::gtt_clear() {
	for (size_t i = 0; i < (gtt_size >> 12); i++) {
		GTT32_ENTRY(this, i << 12) = 0;
	}
	flush_gtt(this);
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void GpuOps<G>::gtt_map(uint64_t host, GpuAddr gpu_addr) {
	if ((host & ~0xFFFFFFFFFF) != 0)
		lil_panic("Ivy Bridge GPU only supports 40-bit host addresses");

	GTT32_ENTRY(this, gpu_addr) =
	    host | (((host >> 32) & 0xFF) << 4) | GTT_IVB_CACHE_UNCACHED | GTT_PAGE_PRESENT;
	flush_gtt(this);
}

template void GpuOps<Generation::SandyBridge>::gtt_clear();
template void GpuOps<Generation::IvyBridge>::gtt_clear();
template void GpuOps<Generation::SandyBridge>::gtt_map(uint64_t, GpuAddr);
template void GpuOps<Generation::IvyBridge>::gtt_map(uint64_t, GpuAddr);
