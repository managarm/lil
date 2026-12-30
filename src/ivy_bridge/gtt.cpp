#include <lil/imports.h>

#include "regs/gt.hpp"
#include "regs/mmio.hpp"
#include "src/gtt.hpp"
#include "src/ivy_bridge/ivb.hpp"

#define GTT_IVB_CACHE_UNCACHED 0b010

// Flushes GTT updates so the display engine sees the new PTEs.
template <Generation G>
void flush_gtt(Gpu *gpu) {
	using regs::gt::GFX_FLSH_CNTL;
	regs::Mmio<G> mmio{gpu->mmio_start};
	regs::write<GFX_FLSH_CNTL>(mmio, GFX_FLSH_CNTL::Flush{true});
	regs::posting_read<GFX_FLSH_CNTL>(mmio);
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void GpuOps<G>::gtt_clear() {
	for (size_t i = 0; i < (gtt_size >> 12); i++) {
		GTT32_ENTRY(this, i << 12) = 0;
	}
	flush_gtt<G>(this);
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void GpuOps<G>::gtt_map(uint64_t host, GpuAddr gpu_addr, uint8_t) {
	if ((host & ~0xFFFFFFFFFF) != 0)
		lil_panic("Ivy Bridge GPU only supports 40-bit host addresses");

	GTT32_ENTRY(this, gpu_addr) =
	    host | (((host >> 32) & 0xFF) << 4) | GTT_IVB_CACHE_UNCACHED | GTT_PAGE_PRESENT;
	flush_gtt<G>(this);
}

template void GpuOps<Generation::SandyBridge>::gtt_clear();
template void GpuOps<Generation::IvyBridge>::gtt_clear();
template void GpuOps<Generation::SandyBridge>::gtt_map(uint64_t, GpuAddr, uint8_t);
template void GpuOps<Generation::IvyBridge>::gtt_map(uint64_t, GpuAddr, uint8_t);
