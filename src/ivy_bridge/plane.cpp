#include "src/ivy_bridge/plane.hpp"

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"

namespace ivb::plane {

bool
update_primary_surface(LilGpu *gpu, LilPlane *plane, GpuAddr surface_address, GpuAddr line_stride) {
	using namespace regs::cpu;

	// The stride must be at most 32 KiB and 64 byte aligned.
	if (line_stride > 32 * 1024 || line_stride % 64 != 0)
		return false;

	regs::Mmio<regs::Generation::IvyBridge> mmio{gpu->mmio_start};
	auto pipe = static_cast<regs::Pipe>(plane->pipe_id);

	gpu->connectors[plane->pipe_id].crtc->planes[0].surface_address = surface_address;

	// PRI_SURF takes a 4 KiB aligned address; the rest of it is the linear offset.
	mmio.write<PRI_LINOFF>(pipe, PRI_LINOFF::Offset{surface_address & 0xFFF});
	mmio.write<PRI_TILEOFF>(pipe, PRI_TILEOFF::StartY{0}, PRI_TILEOFF::StartX{0});
	mmio.write<PRI_STRIDE>(pipe, PRI_STRIDE::Stride{static_cast<uint16_t>(line_stride)});
	// Written last, as it arms the double buffered registers above.
	mmio.write<PRI_SURF>(pipe, PRI_SURF::BaseAddress{surface_address & ~0xFFFu});

	return true;
}

} // namespace ivb::plane
