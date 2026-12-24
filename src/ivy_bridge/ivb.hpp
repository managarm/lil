#pragma once

#include <array>
#include <lil/intel.h>
#include <optional>
#include <span>
#include <stdint.h>

#include "regs/cpu_display.hpp"
#include "regs/pch_display.hpp"
#include "src/base.hpp"

namespace vbt {
class Bdb;
} // namespace vbt

namespace ivb {

// The LVDS panel, as the firmware set up its port and as the VBT describes it.
struct LvdsPanel {
	// The port sends the odd and even pixels over two channels, at half the pixel clock each.
	bool dual_channel = false;
	// 6 for 18-bit panels, 8 for 24-bit ones.
	uint32_t bpc = 6;
	// The PCH DPLL takes the 120 MHz SSC reference instead of the non-spread one.
	bool ssc = true;
	// The panel's mode from the VBT, for panels without an EDID.
	std::optional<LilModeInfo> vbt_mode;
};

} // namespace ivb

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

	// Valid if the GPU has an LVDS connector.
	ivb::LvdsPanel lvds_panel{};

	void gtt_clear();
	void gtt_map(uint64_t host, GpuAddr gpu_addr, uint8_t pat_index);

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

// The signals a digital port carries, as its VBT child devices describe them.
struct PortSignals {
	// DVI, which lil's HDMI connectors drive.
	bool dvi = false;
	bool dp = false;
};

// What the VBT's child devices say about the outputs.
struct VbtOutputs {
	// Whether a child device describes an LVDS panel.
	bool lvds = false;
	// The signals of each digital port that a child device describes.
	std::array<std::optional<PortSignals>, regs::index_count<regs::DigitalPort>> ports{};
};

// The outputs that the VBT describes; std::nullopt if it has no child devices.
std::optional<VbtOutputs> vbt_outputs(const vbt::Bdb &bdb);

// The LVDS panel, from the LVDS port as the firmware left it and from the VBT, if there is one.
template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
LvdsPanel lvds_panel(regs::Value<regs::pch::LVDS_CTL, G> port, const vbt::Bdb *bdb);

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void init_gpu(GpuImpl<G> *gpu);

// Disables the display hardware the firmware left enabled and sets up the PCH reference clocks,
// once the connectors are known.
template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void init_display(GpuImpl<G> *gpu);

} // namespace ivb
