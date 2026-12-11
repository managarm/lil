#pragma once

#include <lil/intel.h>
#include <span>
#include <stdint.h>

#include "src/base.hpp"

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
struct GpuOps<G> : Gpu {
	using Gpu::Gpu;

	void gtt_clear();
	void gtt_map(uint64_t host, GpuAddr gpu_addr);

	void enable_interrupts(uint32_t mask);
	void handle_interrupts();
};

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
struct PlaneOps<G> : LilPlane {
	static std::span<uint32_t> formats();

	bool set_surface(GpuImpl<G> *gpu, GpuAddr address, GpuAddr line_stride);
};

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
struct CrtcOps<G> : LilCrtc {
	void modeset(GpuImpl<G> *gpu);
	void disable(GpuImpl<G> *gpu);
};

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
struct ConnectorOps<G> : LilConnector {
	bool connected(GpuImpl<G> *gpu);
	LilConnectorInfo info(GpuImpl<G> *gpu);

	// The raw port control register.
	uint32_t port_state(GpuImpl<G> *gpu);
	void set_port_state(GpuImpl<G> *gpu, uint32_t state);
};

namespace ivb {

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void init_gpu(GpuImpl<G> *gpu);

// Disables the display hardware the firmware left enabled and sets up the PCH reference clocks,
// once the connectors are known.
template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void init_display(GpuImpl<G> *gpu);

} // namespace ivb
