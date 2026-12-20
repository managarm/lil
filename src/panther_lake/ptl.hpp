#pragma once

#include <expected>
#include <lil/intel.h>
#include <optional>
#include <span>
#include <stdint.h>

#include "regs/cpu_display.hpp"
#include "src/base.hpp"
#include "src/dp-aux.hpp"

namespace ptl {

// The timings of a transcoder, in pixels and lines (not minus 1).
struct Timings {
	uint16_t htotal = 0;
	uint16_t hactive = 0;
	uint16_t hblank_start = 0;
	uint16_t hblank_end = 0;
	uint16_t hsync_start = 0;
	uint16_t hsync_end = 0;
	uint16_t vtotal = 0;
	uint16_t vactive = 0;
	// Vertical blank starts TRANS_SET_CONTEXT_LATENCY lines after vactive.
	uint16_t vblank_end = 0;
	uint16_t vsync_start = 0;
	uint16_t vsync_end = 0;

	bool operator==(const Timings &) const = default;
};

// The primary plane (plane 1) of a pipe, without its surface.
struct PlaneConfig {
	bool enabled = false;
	uint8_t arb_slots = 0;
	regs::cpu::PLANE_CTL::PixelFormat format{};
	bool rgbx_order = false;
	regs::cpu::PLANE_CTL::Tiling tiling{};
	uint8_t rotation = 0;
	uint16_t width = 0;
	uint16_t height = 0;
	uint16_t x = 0;
	uint16_t y = 0;
	uint16_t offset_x = 0;
	uint16_t offset_y = 0;
};

// The display hardware's state that a CRTC's mode determines, as compute_config() computes it.
struct ModeConfig {
	// Also the index of the pipe.
	regs::Transcoder transcoder{};
	Timings timings;
	uint16_t pipe_width = 0;
	uint16_t pipe_height = 0;
	bool hsync_high = false;
	bool vsync_high = false;
	uint8_t bpc = 0;
	PlaneConfig plane;
};

// The display hardware's state as read_hw_state() reads it back.
struct HwState {
	// The transcoder that drives port A in DisplayPort SST mode; the other members describe it,
	// its pipe and that pipe's primary plane, and are 0 without one.
	std::optional<regs::Transcoder> transcoder;
	bool transcoder_enabled = false;
	Timings timings;
	uint16_t pipe_width = 0;
	uint16_t pipe_height = 0;
	bool hsync_high = false;
	bool vsync_high = false;
	// From TRANS_DDI_FUNC_CTL and PIPE_MISC.
	uint8_t bpc = 0;
	uint8_t pipe_bpc = 0;
	uint8_t lanes = 0;
	PlaneConfig plane;
	bool plane_gamma_disabled = false;
	// In bytes.
	uint32_t plane_stride = 0;
	GpuAddr plane_surface = 0;
};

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

	// The state that the firmware left the hardware in.
	ptl::HwState boot_state{};

	void gtt_clear();
	void gtt_map(uint64_t host, GpuAddr gpu_addr);

	// Implements LilGpu::check_modeset().
	LilError check_crtc_modes(size_t count, LilCrtc *const *crtcs, const LilModeInfo *modes);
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

template <Generation G>
    requires GenIn<G, regs::PTL>
HwState read_hw_state(GpuImpl<G> *gpu);

void log_hw_state(const HwState &state);

// The configuration of the eDP CRTC for mode.
std::expected<ModeConfig, LilError> compute_config(const LilModeInfo &mode);

// Logs every field in which the hardware's state differs from config; true if there is none.
bool verify(const ModeConfig &config, const HwState &state);

// Reads the modes of the eDP panel's EDID into out; returns their number.
template <Generation G>
    requires GenIn<G, regs::PTL>
size_t read_edid_modes(GpuImpl<G> *gpu, LilModeInfo *out, size_t max);

// Turns off what the firmware may have left enabled that lil does not program: PSR, FBC, the
// scalers, planes 2 to 5, the cursors and the display C-states.
template <Generation G>
    requires GenIn<G, regs::PTL>
void quiesce(GpuImpl<G> *gpu);

// Fails if the GPU's BARs or its VBT cannot be used.
template <Generation G>
    requires GenIn<G, regs::PTL>
bool init_gpu(GpuImpl<G> *gpu);

} // namespace ptl
