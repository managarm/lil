#include <lil/imports.h>
#include <lil/intel.h>

#include "src/gpu.hpp"
#include "src/ivy_bridge/ivb.hpp"
#include "src/kaby_lake/kbl.hpp"
#include "src/pch.hpp"
#include "src/pci.hpp"
#include "src/vbt/vbt.hpp"

namespace {

template <Generation G>
GpuImpl<G> *create(void *device, uint16_t pch_id) {
	auto gpu = new GpuImpl<G>{device, pch_id};
	pch::get_gen(gpu);
	return gpu;
}

} // namespace

bool lil_init_gpu(LilGpu **ret, void *device, uint16_t pch_id) {
	auto config_0 = lil_pci_readd(device, PCI_HDR_VENDOR_ID);
	if (config_0 == 0xffffffff)
		return false;

	uint16_t device_id = (uint16_t)(config_0 >> 16);
	uint16_t vendor_id = (uint16_t)config_0;
	if (vendor_id != 0x8086)
		return false;

	uint16_t pci_class = lil_pci_readw(device, PCI_HDR_SUBCLASS);
	if (pci_class != 0x300)
		return false;

	switch (device_id) {
		case 0x0116: {
			auto gpu = create<Generation::SandyBridge>(device, pch_id);
			if (!vbt::parse(gpu))
				lil_log(
				    WARNING, "ivb: no usable VBT; the outputs come from the port straps alone\n"
				);
			ivb::init_gpu(gpu);
			*ret = gpu;
			return true;
		}

		case 0x0166: {
			auto gpu = create<Generation::IvyBridge>(device, pch_id);
			if (!vbt::parse(gpu))
				lil_log(
				    WARNING, "ivb: no usable VBT; the outputs come from the port straps alone\n"
				);
			ivb::init_gpu(gpu);
			*ret = gpu;
			return true;
		}

		case 0x5916:
		case 0x5917: {
			auto gpu = create<Generation::KabyLake>(device, pch_id);
			vbt::init(gpu);

			uint8_t prog_if = gpu->pci_read<uint8_t>(PCI_HDR_PROG_IF);
			lil_assert(!prog_if);
			kbl::init_gpu(gpu);
			*ret = gpu;
			return true;
		}

		default:
			return false;
	}
}
