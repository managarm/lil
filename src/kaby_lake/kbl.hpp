#pragma once

#include <lil/intel.h>
#include <lil/vbt-types.h>
#include <span>
#include <stdint.h>

#include "src/base.hpp"

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
struct GpuOps<G> : Gpu {
	using Gpu::Gpu;

	void gtt_clear();
	void gtt_map(uint64_t host, GpuAddr gpu_addr);
};

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
struct PlaneOps<G> : LilPlane {
	static std::span<uint32_t> formats();
	bool set_surface(GpuImpl<G> *gpu, GpuAddr address, GpuAddr line_stride);

	void page_flip(GpuImpl<G> *gpu);

	void enable(GpuImpl<G> *gpu, const LilModeInfo &mode, bool vblank_wait);
	void disable(GpuImpl<G> *gpu);
	void set_size(GpuImpl<G> *gpu, const LilModeInfo &mode);

private:
	void wait_for_vblank(GpuImpl<G> *gpu);
};

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
struct CrtcOps<G> : LilCrtc {
	void modeset(GpuImpl<G> *gpu);
	void disable(GpuImpl<G> *gpu);
};

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
struct ConnectorOps<G> : LilConnector {
	bool connected(GpuImpl<G> *gpu);
	LilConnectorInfo info(GpuImpl<G> *gpu);
};

namespace kbl {

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
void init_gpu(GpuImpl<G> *gpu);

} // namespace kbl
