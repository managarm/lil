#pragma once

#include <lil/intel.h>
#include <optional>
#include <span>
#include <stdint.h>

#include "src/base.hpp"
#include "src/dp-aux.hpp"

namespace ptl {

// The port of the eDP panel, as the VBT's child device describes it. Only port A is supported, the
// one port with a C10 PHY.
struct EdpPort {
	bool lane_reversal = false;
	// The lanes that are wired up, if the VBT says.
	std::optional<uint8_t> max_lanes;
};

} // namespace ptl

template <Generation G>
    requires GenIn<G, regs::PTL>
struct GpuOps<G> : Gpu {
	using Gpu::Gpu;

	// Valid if the GPU has an eDP connector.
	ptl::EdpPort edp{};

	void gtt_clear();
	void gtt_map(uint64_t host, GpuAddr gpu_addr);
};

template <Generation G>
    requires GenIn<G, regs::PTL>
struct PlaneOps<G> : LilPlane {
	static std::span<uint32_t> formats();

	bool set_surface(GpuImpl<G> *gpu, GpuAddr address, GpuAddr line_stride);
};

template <Generation G>
    requires GenIn<G, regs::PTL>
struct CrtcOps<G> : LilCrtc {
	LilError modeset(GpuImpl<G> *gpu);
	void disable(GpuImpl<G> *gpu);
};

template <Generation G>
    requires GenIn<G, regs::PTL>
struct ConnectorOps<G> : LilConnector {
	bool connected(GpuImpl<G> *gpu);
	LilConnectorInfo info(GpuImpl<G> *gpu);
};

namespace ptl {

// The eDP port that the VBT describes; std::nullopt if it has none on port A.
std::optional<EdpPort> vbt_edp_port(const vbt::Bdb &bdb);

// Powers up the eDP panel's AUX channel, which stays on from then on.
template <Generation G>
    requires GenIn<G, regs::PTL>
void power_up_edp_aux(GpuImpl<G> *gpu);

// The eDP panel's AUX channel, once it is powered up.
template <Generation G>
    requires GenIn<G, regs::PTL>
dp_aux::Channel edp_aux();

// Fails if the GPU's BARs or its VBT cannot be used.
template <Generation G>
    requires GenIn<G, regs::PTL>
bool init_gpu(GpuImpl<G> *gpu);

} // namespace ptl
