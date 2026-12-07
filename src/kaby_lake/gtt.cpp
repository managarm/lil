#include <lil/imports.h>

#include "src/gtt.hpp"
#include "src/helpers.hpp"
#include "src/kaby_lake/kbl.hpp"

// TODO: Servers can support up to 46-bits, but I don't see a way to determine when it's the case.
#define GTT_HAW 39

template <Generation G>
    requires GenIn<G, regs::KBL>
void GpuOps<G>::gtt_clear() {
	for (size_t i = 0; i < (gtt_size >> 12); i++) {
		GTT64_ENTRY(this, i << 12) = 0;
	}
}

template <Generation G>
    requires GenIn<G, regs::KBL>
void GpuOps<G>::gtt_map(uint64_t host, GpuAddr gpu_addr) {
	if ((gpu_addr >> 12) >= (gtt_size / 8))
		lil_panic("GPU address beyond range of global GTT");

	uint64_t mask = ((1UL << GTT_HAW) - 1) & ~0xFFF;

	if ((host & ~mask) != 0)
		lil_panic("Kaby Lake GPUs only support " STRINGIFY(GTT_HAW) "-bit host addresses");

	GTT64_ENTRY(this, gpu_addr) = (host & mask) | GTT_PAGE_PRESENT;
}

template void GpuOps<Generation::KabyLake>::gtt_clear();
template void GpuOps<Generation::KabyLake>::gtt_map(uint64_t, GpuAddr);
