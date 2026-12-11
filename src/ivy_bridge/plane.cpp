#include <array>
#include <lil/fourcc.h>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "src/gpu.hpp"
#include "src/ivy_bridge/ivb.hpp"

namespace {

std::array<uint32_t, 1> supported_formats = {
    FORMAT_XRGB8888,
};

} // namespace

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
std::span<uint32_t> PlaneOps<G>::formats() {
	return supported_formats;
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
bool PlaneOps<G>::set_surface(GpuImpl<G> *gpu, GpuAddr address, GpuAddr line_stride) {
	using namespace regs::cpu;

	// The stride must be at most 32 KiB and 64 byte aligned.
	if (line_stride > 32 * 1024 || line_stride % 64 != 0)
		return false;

	surface_address = address;

	// Without a pipe, the surface is programmed on the next modeset.
	if (pipe_id == ivb::no_pipe)
		return true;

	auto mmio = gpu->mmio();
	auto pipe = static_cast<regs::Pipe>(pipe_id);

	// PRI_SURF takes a 4 KiB aligned address; the rest of it is the linear offset.
	regs::write<PRI_LINOFF>(mmio, pipe, PRI_LINOFF::Offset{address & 0xFFF});
	regs::write<PRI_TILEOFF>(mmio, pipe, PRI_TILEOFF::StartY{0}, PRI_TILEOFF::StartX{0});
	regs::write<PRI_STRIDE>(mmio, pipe, PRI_STRIDE::Stride{static_cast<uint16_t>(line_stride)});
	// Written last, as it arms the double buffered registers above.
	regs::write<PRI_SURF>(mmio, pipe, PRI_SURF::BaseAddress{address & ~0xFFFu});

	return true;
}

template struct PlaneOps<Generation::SandyBridge>;
template struct PlaneOps<Generation::IvyBridge>;
