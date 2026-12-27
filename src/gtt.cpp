#include <lil/imports.h>

#include "regs/gt.hpp"
#include "regs/mmio.hpp"
#include "src/base.hpp"
#include "src/gtt.hpp"

namespace {

template <typename Fn>
auto with_mmio(Gpu *gpu, Fn &&fn) {
	switch (gpu->generation()) {
		case regs::Generation::KabyLake:
			return fn(regs::Mmio<regs::Generation::KabyLake>{gpu->mmio_start});
		case regs::Generation::GeminiLake:
			return fn(regs::Mmio<regs::Generation::GeminiLake>{gpu->mmio_start});
		case regs::Generation::PantherLake:
			return fn(regs::Mmio<regs::Generation::PantherLake>{gpu->mmio_start});
		default:
			lil_panic("the global GTT is not used on this generation");
	}
}

// Flushes the GGTT TLBs
void flush_gtt(Gpu *gpu) {
	using regs::gt::GFX_FLSH_CNTL;
	with_mmio(gpu, [](auto mmio) {
		regs::write<GFX_FLSH_CNTL>(mmio, GFX_FLSH_CNTL::Flush{true});
		regs::posting_read<GFX_FLSH_CNTL>(mmio);
	});
}

} // namespace

namespace gtt {

void clear64(Gpu *gpu) {
	for (size_t i = 0; i < gpu->gtt_size / 8; i++) {
		GTT64_ENTRY(gpu, i << 12) = 0;
	}
}

void map64(Gpu *gpu, uint64_t host, GpuAddr gpu_addr, unsigned address_bits) {
	if ((gpu_addr >> 12) >= (gpu->gtt_size / 8))
		lil_panic("GPU address beyond range of global GTT");

	uint64_t mask = ((1UL << address_bits) - 1) & ~0xFFF;

	if ((host & ~mask) != 0) {
		lil_log(ERROR, "the GTT only maps %u-bit host addresses\n", address_bits);
		lil_panic("host address beyond range of the GTT");
	}

	GTT64_ENTRY(gpu, gpu_addr) = (host & mask) | GTT_PAGE_PRESENT;

	flush_gtt(gpu);
}

} // namespace gtt
