#include <lil/imports.h>
#include <lil/intel.h>

#include "src/connector.hpp"
#include "src/crtc.hpp"
#include "src/gpu.hpp"
#include "src/ivy_bridge/ivb.hpp"

#include "src/pci.hpp"

#define PCI_MGGC0 0x50

static uint32_t get_gtt_size(Gpu *gpu) {
	uint16_t mggc0 = gpu->pci_read<uint16_t>(PCI_MGGC0);
	uint8_t size = ((mggc0 >> 8) & 0b11);
	if (size == 3)
		lil_panic("Reserved GTT Size");

	return size * 1024 * 1024;
}

PllLilLimits ivb_limits_single_lvds = {
    .dot = {.min = 25000, .max = 350000},
    .vco = {.min = 1760000, .max = 3510000},
    .n = {.min = 1, .max = 3},
    .m = {.min = 79, .max = 118},
    .m1 = {.min = 12, .max = 22},
    .m2 = {.min = 5, .max = 9},
    .p = {.min = 28, .max = 112},
    .p1 = {.min = 2, .max = 8},
    .p2 = {.dot_limit = 225000, .slow = 14, .fast = 14},
};

namespace ivb {

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void init_gpu(GpuImpl<G> *ret) {
	ret->gpio_start = 0xC0000;
	uintptr_t base = 0;
	uintptr_t len = 0;
	lil_get_bar(ret->dev, 0, &base, &len);
	ret->mmio_start = base;

	// the GTT follows the 2 MiB of registers in BAR 0
	ret->gtt_address = ret->mmio_start + 0x200000;
	ret->gtt_size = get_gtt_size(ret);

	base = 0;
	len = 0;
	lil_get_bar(ret->dev, 2, &base, &len);
	ret->vram = base;

	// TODO currently we only support LVDS

	ret->num_connectors = 1;
	ret->connectors = Connector<G>::allocate(ret->num_connectors);

	ret->connectors[0].id = 0;
	ret->connectors[0].type = LVDS;
	ret->connectors[0].limits = ivb_limits_single_lvds;
	ret->connectors[0].on_pch = true;
	ret->connectors[0].crtc = Crtc<G>::create(&ret->connectors[0], 0, TRANSCODER_A, false);
}

template void init_gpu(GpuImpl<Generation::SandyBridge> *);
template void init_gpu(GpuImpl<Generation::IvyBridge> *);

} // namespace ivb
