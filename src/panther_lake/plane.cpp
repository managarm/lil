#include <array>
#include <lil/fourcc.h>
#include <lil/imports.h>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;

namespace {

std::array<uint32_t, 1> supported_formats = {
    FORMAT_XRGB8888,
};

// Linux: skl_universal_plane.c, adl_plane_max_stride() and tgl_plane_min_alignment()
constexpr GpuAddr max_stride = 128 * 1024;
constexpr GpuAddr surface_alignment = 4096;

// Longer than a frame at the lowest refresh rate of a panel.
constexpr uint64_t vblank_timeout_us = 100'000;

template <Generation G>
void write_surface(regs::Mmio<G> mmio, regs::Pipe pipe, GpuAddr surface, GpuAddr stride) {
	// Linear surfaces count the stride in 64 bytes.
	regs::write<PRI_STRIDE>(
	    mmio, pipe, PRI_STRIDE::StrideUnits{static_cast<uint16_t>(stride / 64)}
	);
	// Written last, as it arms the plane's other registers.
	regs::write<PRI_SURF>(mmio, pipe, PRI_SURF::BaseAddress{surface});
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_plane(
    GpuImpl<G> *gpu, regs::Pipe pipe, const PlaneConfig &plane, GpuAddr surface, GpuAddr stride
) {
	auto mmio = gpu->mmio();

	// Linux: skl_universal_plane.c, icl_plane_update_noarm() and icl_plane_update_arm()
	regs::write<PLANE_POS>(mmio, pipe, PLANE_POS::X{plane.x}, PLANE_POS::Y{plane.y});
	regs::write<PLANE_SIZE>(
	    mmio,
	    pipe,
	    PLANE_SIZE::Width{static_cast<uint16_t>(plane.width - 1)},
	    PLANE_SIZE::Height{static_cast<uint16_t>(plane.height - 1)}
	);
	regs::write<PRI_TILEOFF>(
	    mmio, pipe, PRI_TILEOFF::StartX{plane.offset_x}, PRI_TILEOFF::StartY{plane.offset_y}
	);
	regs::write<PLANE_COLOR_CTL>(mmio, pipe, PLANE_COLOR_CTL::PlaneGammaDisable{true});
	regs::write<PLANE_CTL>(
	    mmio,
	    pipe,
	    PLANE_CTL::Enable{plane.enabled},
	    PLANE_CTL::ArbSlots{plane.arb_slots},
	    PLANE_CTL::Format{plane.format},
	    PLANE_CTL::RgbxOrder{plane.rgbx_order},
	    PLANE_CTL::TiledSurface{plane.tiling},
	    PLANE_CTL::Rotation{plane.rotation}
	);
	write_surface(mmio, pipe, surface, stride);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void flip_plane(GpuImpl<G> *gpu, regs::Pipe pipe, GpuAddr surface, GpuAddr stride) {
	write_surface(gpu->mmio(), pipe, surface, stride);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_plane(GpuImpl<G> *gpu, regs::Pipe pipe) {
	auto mmio = gpu->mmio();

	regs::write<PLANE_CTL>(mmio, pipe, regs::Value<PLANE_CTL, G>{});
	regs::write<PRI_SURF>(mmio, pipe, regs::Value<PRI_SURF, G>{});
	// Counted after the writes: a vertical blank before them does not latch them.
	auto frame = regs::get<PIPE_FRMCOUNT::Count>(regs::read<PIPE_FRMCOUNT>(mmio, pipe));

	// The plane stops fetching at the next vertical blank, which only comes while the pipe runs.
	auto transcoder = static_cast<regs::Transcoder>(std::to_underlying(pipe));
	if (!regs::get<TRANSCODER_CONF::State>(regs::read<TRANSCODER_CONF>(mmio, transcoder)))
		return;
	for (uint64_t waited = 0; waited < vblank_timeout_us; waited += 100) {
		if (regs::get<PIPE_FRMCOUNT::Count>(regs::read<PIPE_FRMCOUNT>(mmio, pipe)) != frame)
			return;
		lil_usleep(100);
	}
	lil_log(WARNING, "ptl: no vertical blank on pipe %u\n", std::to_underlying(pipe));
}

template void
enable_plane(GpuImpl<Generation::PantherLake> *, regs::Pipe, const PlaneConfig &, GpuAddr, GpuAddr);
template void flip_plane(GpuImpl<Generation::PantherLake> *, regs::Pipe, GpuAddr, GpuAddr);
template void disable_plane(GpuImpl<Generation::PantherLake> *, regs::Pipe);

} // namespace ptl

template <Generation G>
    requires GenIn<G, regs::PTL>
std::span<uint32_t> PlaneOps<G>::formats() {
	return supported_formats;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
bool PlaneOps<G>::set_surface(GpuImpl<G> *gpu, GpuAddr address, GpuAddr line_stride) {
	if (line_stride > max_stride || line_stride % 64 != 0 || address % surface_alignment != 0)
		return false;

	surface_address = address;

	auto pipe = static_cast<regs::Pipe>(pipe_id);
	auto &state = gpu->pipes[pipe_id];
	state.surface = address;
	state.stride = line_stride;

	// Without a CRTC, the surface is programmed when the CRTC is enabled.
	if (!state.config)
		return true;

	if (state.plane_enabled) {
		ptl::flip_plane(gpu, pipe, address, line_stride);
		return true;
	}

	ptl::enable_plane(gpu, pipe, state.config->plane, address, line_stride);
	state.plane_enabled = true;
	ptl::verify(
	    *state.config, ptl::read_hw_state(gpu, state.config->port), ptl::read_display_state(gpu)
	);
	return true;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
bool PlaneOps<G>::surface_pending(GpuImpl<G> *gpu) {
	const auto &state = gpu->pipes[pipe_id];
	if (!state.plane_enabled)
		return false;
	auto live = regs::read<PLANE_SURFLIVE>(gpu->mmio(), static_cast<regs::Pipe>(pipe_id));
	return regs::get<PLANE_SURFLIVE::BaseAddress>(live) != state.surface;
}

template struct PlaneOps<Generation::PantherLake>;
