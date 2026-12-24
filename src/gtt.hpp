#pragma once

#include <lil/intel.h>
#include <stdint.h>

struct Gpu;

#define GTT_PAGE_PRESENT 1

#define GTT64_ENTRY(gpu, gpu_addr)                                                                 \
	(*(volatile uint64_t *)((gpu)->gtt_address + ((gpu_addr) >> 12) * 8))
#define GTT32_ENTRY(gpu, gpu_addr)                                                                 \
	(*(volatile uint32_t *)((gpu)->gtt_address + ((gpu_addr) >> 12) * 4))

// The global GTT with 64-bit entries, of KBL and later generations.
namespace gtt {

void clear64(Gpu *gpu);

// Maps the page at host to gpu_addr; host must fit into the entry's address_bits. flags are further
// bits of the entry.
void map64(Gpu *gpu, uint64_t host, GpuAddr gpu_addr, unsigned address_bits, uint64_t flags);

} // namespace gtt
