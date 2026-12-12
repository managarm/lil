#pragma once

#include <array>
#include <lil/intel.h>
#include <span>
#include <stdint.h>

#include "regs/cpu_display.hpp"
#include "src/base.hpp"

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
struct GpuOps<G> : Gpu {
	using Gpu::Gpu;

	// A CRTC holds a pipe, with its FDI link and PCH transcoder of the same index, and one of the
	// PCH DPLLs from commit_modeset() until shutdown().
	struct PipeSlot {
		LilCrtc *crtc = nullptr;
		uint32_t dpll = 0;
	};

	// A PCH DPLL clocks every transcoder that selects it, so CRTCs share one only when they need
	// the same divisors and mode.
	struct PchDpll {
		uint32_t users = 0;
		uint32_t fp = 0;
		uint32_t ctl = 0;
	};

	std::array<PipeSlot, regs::all<regs::Pipe, G>.size()> pipes{};
	std::array<PchDpll, 2> dplls{};

	// WM1 to WM3 as the firmware left them, or 0 unless they were computed for the LVDS panel.
	std::array<uint32_t, regs::index_count<regs::LpWatermark>> firmware_lp_wm{};

	void gtt_clear();
	void gtt_map(uint64_t host, GpuAddr gpu_addr);

	void enable_interrupts(uint32_t mask);
	void handle_interrupts();

	// Implements LilGpu::check_modeset().
	LilError check_crtc_modes(size_t count, LilCrtc *const *crtcs, const LilModeInfo *modes);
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
	LilError modeset(GpuImpl<G> *gpu);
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

// The pipe_id of a CRTC or plane that holds no pipe.
inline constexpr uint32_t no_pipe = UINT32_MAX;

// The highest pixel clock of a pipe: 90% of the fixed 400 MHz display core clock, as Linux
// allows.
inline constexpr Hertz<Prefix::Kilo> max_pipe_pixel_clock = 360_MHz;

// The highest pixel clock that FDI carries at bpp, which every PCH port needs.
Hertz<Prefix::Kilo> max_fdi_pixel_clock(uint32_t bpp);

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void init_gpu(GpuImpl<G> *gpu);

// Disables the display hardware the firmware left enabled and sets up the PCH reference clocks,
// once the connectors are known.
template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void init_display(GpuImpl<G> *gpu);

} // namespace ivb
