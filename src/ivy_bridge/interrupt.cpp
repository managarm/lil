#include <utility>

#include "src/ivy_bridge/ivb.hpp"

namespace {

struct PipeInterruptBits {
	uint32_t vblank;
	uint32_t vsync;
};

// The vblank and vsync bits of a pipe in the DE interrupt registers.
template <Generation G>
constexpr PipeInterruptBits pipe_bits(regs::Pipe pipe) {
	if constexpr (G == Generation::SandyBridge) {
		// SNB: IHD-OS-V3 Pt2-05 11, 2.5.1 Display Engine Interrupt Registers Bit Definition, p. 24
		constexpr PipeInterruptBits bits[] = {{1u << 7, 1u << 3}, {1u << 15, 1u << 11}};
		return bits[std::to_underlying(pipe)];
	} else {
		constexpr PipeInterruptBits bits[] = {
		    {1u << 0, 1u << 1}, {1u << 5, 1u << 6}, {1u << 10, 1u << 11}
		};
		return bits[std::to_underlying(pipe)];
	}
}

} // namespace

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void GpuOps<G>::enable_interrupts(uint32_t enable_mask) {
	auto gpu = this;
	volatile uint32_t *de_isr = (uint32_t *)(gpu->mmio_start + 0x44000);
	volatile uint32_t *de_imr = (uint32_t *)(gpu->mmio_start + 0x44004);
	// iir is write 1 to clear
	volatile uint32_t *de_iir = (uint32_t *)(gpu->mmio_start + 0x44008);
	volatile uint32_t *de_ier = (uint32_t *)(gpu->mmio_start + 0x4400C);
	// global interrupt enable (this bit is only present in the IER register).
	*de_ier |= (1u << 31);

	auto enable = [&](uint32_t bit) {
		*de_iir |= bit;
		*de_imr &= ~bit;
		*de_ier |= bit;
	};

	if (enable_mask & VBLANK_A)
		enable(pipe_bits<G>(regs::Pipe::A).vblank);
	if (enable_mask & VSYNC_A)
		enable(pipe_bits<G>(regs::Pipe::A).vsync);
	if (enable_mask & VBLANK_B)
		enable(pipe_bits<G>(regs::Pipe::B).vblank);
	if (enable_mask & VSYNC_B)
		enable(pipe_bits<G>(regs::Pipe::B).vsync);

	if constexpr (regs::index_available(G, regs::Pipe::C)) {
		if (enable_mask & VBLANK_C)
			enable(pipe_bits<G>(regs::Pipe::C).vblank);
		if (enable_mask & VSYNC_C)
			enable(pipe_bits<G>(regs::Pipe::C).vsync);
	}
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void GpuOps<G>::handle_interrupts() {
	auto gpu = this;
	volatile uint32_t *de_iir = (uint32_t *)(gpu->mmio_start + 0x44008);
	uint32_t iir = *de_iir;
	uint32_t handled = 0;
	// Pipes move between connectors on modeset, so the events go to the pipe's current CRTC.
	for (auto pipe : regs::all<regs::Pipe, G>) {
		auto bits = pipe_bits<G>(pipe);
		handled |= bits.vblank | bits.vsync;
		auto crtc = gpu->pipes[std::to_underlying(pipe)].crtc;
		if (!crtc)
			continue;
		crtc->connector->vblank = iir & bits.vblank;
		crtc->connector->vsync = iir & bits.vsync;
	}
	// write 1 to clear interrupt conditions
	*de_iir = iir | handled;
}

template void GpuOps<Generation::SandyBridge>::enable_interrupts(uint32_t);
template void GpuOps<Generation::IvyBridge>::enable_interrupts(uint32_t);
template void GpuOps<Generation::SandyBridge>::handle_interrupts();
template void GpuOps<Generation::IvyBridge>::handle_interrupts();
