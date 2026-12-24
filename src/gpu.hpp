#pragma once

#include <stdint.h>

#include "regs/mmio.hpp"
#include "src/base.hpp"

// GpuImpl<G>, the type of a GPU of generation G.
//
// This type serves only to implement functions depending on `Generation G` as a type or value.
// Function pointers of `LilGpu` are set up in the constructor.
template <Generation G>
struct GpuImpl final : GpuOps<G> {
	GpuImpl(void *dev, uint16_t pch_dev) : GpuOps<G>(dev, pch_dev) {
		static_assert(
		    requires(GpuOps<G> &ops, uint64_t host, GpuAddr gpu_addr, uint8_t pat_index) {
			    ops.gtt_clear();
			    ops.gtt_map(host, gpu_addr, pat_index);
		    }, "GpuOps<G> must provide gtt_clear() and gtt_map()"
		);

		this->vmem_clear = [](LilGpu *gpu) { from(gpu)->gtt_clear(); };
		this->vmem_map = [](LilGpu *gpu, uint64_t host, GpuAddr address, uint8_t pat_index) {
			from(gpu)->gtt_map(host, address, pat_index);
		};

		if constexpr (requires(GpuImpl &gpu, LilCrtc *const *crtcs, const LilModeInfo *modes) {
			              gpu.check_crtc_modes(size_t{}, crtcs, modes);
		              }) {
			this->check_modeset =
			    [](LilGpu *gpu, size_t count, LilCrtc *const *crtcs, const LilModeInfo *modes) {
				    return from(gpu)->check_crtc_modes(count, crtcs, modes);
			    };
		} else {
			this->check_modeset = nullptr;
		}

		if constexpr (requires(GpuImpl &gpu) { gpu.handle_interrupts(); }) {
			this->enable_display_interrupt = [](LilGpu *gpu, uint32_t mask) {
				from(gpu)->enable_interrupts(mask);
			};
			this->process_interrupt = [](LilGpu *gpu) { from(gpu)->handle_interrupts(); };
		} else {
			this->enable_display_interrupt = nullptr;
			this->process_interrupt = nullptr;
		}
	}

	static GpuImpl *from(LilGpu *lil_gpu) {
		auto gpu = static_cast<Gpu *>(lil_gpu);
		lil_assert(gpu->generation() == G);
		return static_cast<GpuImpl *>(gpu);
	}

	Generation generation() const override { return G; }

	regs::Mmio<G> mmio() const { return regs::Mmio<G>{this->mmio_start}; }
};
