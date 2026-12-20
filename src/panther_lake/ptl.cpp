#include <lil/imports.h>
#include <lil/intel.h>

#include "src/connector.hpp"
#include "src/crtc.hpp"
#include "src/gpu.hpp"
#include "src/gtt.hpp"
#include "src/panther_lake/ptl.hpp"

namespace {

// The graphics GTT memory size in GGC, as 1 MiB << value; 0 means no GTT. Linux:
// xe/xe_ggtt.c, probe_gsm_size()
constexpr uint16_t pci_ggc = 0x50;

size_t gtt_size(Gpu *gpu) {
	auto ggms = (gpu->pci_read<uint16_t>(pci_ggc) >> 6) & 0b11;
	return ggms ? size_t{1} << (20 + ggms) : 0;
}

// The entries hold the address in bits 45:12. Linux: xe/regs/xe_gtt_defs.h,
// GEN12_GGTT_PTE_ADDR_MASK
constexpr unsigned gtt_address_bits = 46;

} // namespace

template <Generation G>
    requires GenIn<G, regs::PTL>
void GpuOps<G>::gtt_clear() {
	gtt::clear64(this);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void GpuOps<G>::gtt_map(uint64_t host, GpuAddr gpu_addr) {
	gtt::map64(this, host, gpu_addr, gtt_address_bits);
}

template struct GpuOps<Generation::PantherLake>;

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
bool init_gpu(GpuImpl<G> *gpu) {
	uintptr_t base = 0;
	uintptr_t len = 0;
	lil_get_bar(gpu->dev, 0, &base, &len);
	gpu->mmio_start = base;

	// The registers take the lower half of BAR 0 and the GTT the upper half.
	gpu->gtt_address = base + len / 2;
	gpu->gtt_size = gtt_size(gpu);
	if (!gpu->gtt_size || gpu->gtt_size > len / 2) {
		lil_log(
		    ERROR, "ptl: %zu bytes of GTT do not fit into the %zu byte BAR 0\n", gpu->gtt_size, len
		);
		return false;
	}

	// BAR 2 exposes stolen memory rather than a GTT aperture. Linux: i915/gt/intel_ggtt.c,
	// gen8_gmch_probe()
	gpu->vram = 0;

	if (!gpu->bdb) {
		lil_log(ERROR, "ptl: no usable VBT\n");
		return false;
	}

	auto edp = vbt_edp_port(*gpu->bdb);
	gpu->num_connectors = edp ? 1 : 0;
	gpu->connectors = Connector<G>::allocate(gpu->num_connectors);
	if (edp) {
		gpu->edp = *edp;

		auto &con = gpu->connectors[0];
		con.id = 0;
		con.type = EDP;
		con.ddi_id = DDI_A;
		con.aux_ch = AUX_CH_A;
		con.crtc = Crtc<G>::create(&con, 0, TRANSCODER_A, false);

		power_up_edp_aux(gpu);
	} else {
		lil_log(WARNING, "ptl: the VBT has no eDP panel on port A; no outputs are supported\n");
	}

	return true;
}

template bool init_gpu(GpuImpl<Generation::PantherLake> *);

} // namespace ptl
