#include <lil/imports.h>

#include "src/base.hpp"
#include "src/gtt.hpp"

namespace gtt {

void clear64(Gpu *gpu) {
	for (size_t i = 0; i < gpu->gtt_size / 8; i++) {
		GTT64_ENTRY(gpu, i << 12) = 0;
	}
}

void map64(Gpu *gpu, uint64_t host, GpuAddr gpu_addr, unsigned address_bits, uint64_t flags) {
	if ((gpu_addr >> 12) >= (gpu->gtt_size / 8))
		lil_panic("GPU address beyond range of global GTT");

	uint64_t mask = ((1UL << address_bits) - 1) & ~0xFFF;

	if ((host & ~mask) != 0) {
		lil_log(ERROR, "the GTT only maps %u-bit host addresses\n", address_bits);
		lil_panic("host address beyond range of the GTT");
	}

	GTT64_ENTRY(gpu, gpu_addr) = (host & mask) | flags | GTT_PAGE_PRESENT;
}

} // namespace gtt
