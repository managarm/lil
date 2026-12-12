#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "src/ivy_bridge/ivb.hpp"

namespace {

using regs::cpu::DEIER;
using regs::cpu::DEIIR;
using regs::cpu::DEIMR;
using regs::cpu::DEISR;

// Clears the event, then unmasks and enables it.
template <typename F, Generation G>
void enable_event(regs::Mmio<G> mmio, regs::Pipe pipe) {
	regs::write<DEIIR>(mmio, F{pipe, true});
	regs::modify<DEIMR>(mmio, F{pipe, false});
	regs::modify<DEIER>(mmio, F{pipe, true});
}

} // namespace

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void GpuOps<G>::enable_interrupts(uint32_t enable_mask) {
	regs::Mmio<G> mmio{mmio_start};
	regs::modify<DEIER>(mmio, DEIER::MasterInterruptControl{true});

	if (enable_mask & VBLANK_A)
		enable_event<DEISR::PipeVblank>(mmio, regs::Pipe::A);
	if (enable_mask & VSYNC_A)
		enable_event<DEISR::PipeVsync>(mmio, regs::Pipe::A);
	if (enable_mask & VBLANK_B)
		enable_event<DEISR::PipeVblank>(mmio, regs::Pipe::B);
	if (enable_mask & VSYNC_B)
		enable_event<DEISR::PipeVsync>(mmio, regs::Pipe::B);

	if constexpr (regs::index_available(G, regs::Pipe::C)) {
		if (enable_mask & VBLANK_C)
			enable_event<DEISR::PipeVblank>(mmio, regs::Pipe::C);
		if (enable_mask & VSYNC_C)
			enable_event<DEISR::PipeVsync>(mmio, regs::Pipe::C);
	}
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void GpuOps<G>::handle_interrupts() {
	regs::Mmio<G> mmio{mmio_start};
	auto iir = regs::read<DEIIR>(mmio);
	auto handled = iir;
	// Pipes move between connectors on modeset, so the events go to the pipe's current CRTC.
	for (auto pipe : regs::all<regs::Pipe, G>) {
		handled.set(DEISR::PipeVblank{pipe, true}, DEISR::PipeVsync{pipe, true});
		auto crtc = pipes[std::to_underlying(pipe)].crtc;
		if (!crtc)
			continue;
		crtc->connector->vblank = regs::get<DEISR::PipeVblank>(iir, pipe);
		crtc->connector->vsync = regs::get<DEISR::PipeVsync>(iir, pipe);
	}
	// Clears the pending events, these included.
	regs::write<DEIIR>(mmio, handled);
}

template void GpuOps<Generation::SandyBridge>::enable_interrupts(uint32_t);
template void GpuOps<Generation::IvyBridge>::enable_interrupts(uint32_t);
template void GpuOps<Generation::SandyBridge>::handle_interrupts();
template void GpuOps<Generation::IvyBridge>::handle_interrupts();
