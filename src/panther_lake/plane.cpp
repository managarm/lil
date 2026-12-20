#include <array>
#include <lil/fourcc.h>

#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

namespace {

std::array<uint32_t, 1> supported_formats = {
    FORMAT_XRGB8888,
};

// Linux: skl_universal_plane.c, adl_plane_max_stride()
constexpr GpuAddr max_stride = 128 * 1024;

} // namespace

template <Generation G>
    requires GenIn<G, regs::PTL>
std::span<uint32_t> PlaneOps<G>::formats() {
	return supported_formats;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
bool PlaneOps<G>::set_surface(GpuImpl<G> *gpu, GpuAddr address, GpuAddr line_stride) {
	if (line_stride > max_stride || line_stride % 64 != 0)
		return false;

	// The surface is programmed when the CRTC is enabled.
	surface_address = address;
	return true;
}

template struct PlaneOps<Generation::PantherLake>;
