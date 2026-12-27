#include <lil/imports.h>

#include "src/gtt.hpp"
#include "src/kaby_lake/kbl.hpp"

// TODO: Servers can support up to 46-bits, but I don't see a way to determine when it's the case.
#define GTT_HAW 39

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
void GpuOps<G>::gtt_clear() {
	gtt::clear64(this);
}

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
void GpuOps<G>::gtt_map(uint64_t host, GpuAddr gpu_addr) {
	gtt::map64(this, host, gpu_addr, GTT_HAW);
}

template void GpuOps<Generation::KabyLake>::gtt_clear();
template void GpuOps<Generation::GeminiLake>::gtt_clear();
template void GpuOps<Generation::KabyLake>::gtt_map(uint64_t, GpuAddr);
template void GpuOps<Generation::GeminiLake>::gtt_map(uint64_t, GpuAddr);
