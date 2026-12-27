#include <lil/imports.h>
#include <lil/intel.h>

#include "src/gpu.hpp"
#include "src/ivy_bridge/ivb.hpp"
#include "src/kaby_lake/kbl.hpp"
#include "src/panther_lake/ptl.hpp"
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

		// Linux: include/drm/intel/pciids.h, INTEL_GLK_IDS
		case 0x3184:
		case 0x3185: {
			auto gpu = create<Generation::GeminiLake>(device, pch_id);
			vbt::init(gpu);

			uint8_t prog_if = gpu->pci_read<uint8_t>(PCI_HDR_PROG_IF);
			lil_assert(!prog_if);
			kbl::init_gpu(gpu);
			*ret = gpu;
			return true;
		}

		// Linux: include/drm/intel/pciids.h, INTEL_PTL_IDS
		case 0xB080:
		case 0xB081:
		case 0xB082:
		case 0xB083:
		case 0xB084:
		case 0xB085:
		case 0xB086:
		case 0xB087:
		case 0xB08F:
		case 0xB090:
		case 0xB0A0:
		case 0xB0B0: {
			auto gpu = create<Generation::PantherLake>(device, pch_id);
			vbt::parse(gpu);
			if (!ptl::init_gpu(gpu)) {
				delete gpu;
				return false;
			}
			*ret = gpu;
			return true;
		}

		default:
			return false;
	}
}
