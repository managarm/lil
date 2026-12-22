#include <algorithm>
#include <lil/imports.h>

#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError
GpuOps<G>::check_crtc_modes(size_t count, LilCrtc *const *crtcs, const LilModeInfo *modes) {
	if (count > 1)
		return LIL_NO_RESOURCES;

	auto state = ptl::read_hw_state(GpuImpl<G>::from(this));
	for (size_t i = 0; i < count; i++) {
		auto config = ptl::compute_config(GpuImpl<G>::from(this), modes[i]);
		if (!config)
			return config.error();
		if (!ptl::matches_unprogrammed_layers(*config, state)) {
			lil_log(
			    WARNING, "ptl: the mode needs a change beyond the pipe, which lil cannot make yet\n"
			);
			return LIL_UNSUPPORTED;
		}
	}
	return LIL_SUCCESS;
}

template LilError
GpuOps<Generation::PantherLake>::check_crtc_modes(size_t, LilCrtc *const *, const LilModeInfo *);

namespace {

// Turns off what is enabled of the CRTC's backlight, plane, pipe, port and panel power, in that
// order. The CRTC has no configuration until a modeset succeeds.
template <Generation G>
    requires GenIn<G, regs::PTL>
void tear_down(GpuImpl<G> *gpu, unsigned pipe_id) {
	if (gpu->backlight_enabled) {
		// Linux: intel_dp.c, intel_edp_backlight_off()
		ptl::disable_panel_backlight(
		    gpu, gpu->backlight.controller, uint32_t{gpu->panel_delays.backlight_off} * 100
		);
		if (gpu->backlight.display_pwm())
			ptl::disable_backlight_pwm(gpu, gpu->backlight.controller);
		gpu->backlight_enabled = false;
	}

	auto &state = gpu->pipes[pipe_id];
	if (state.plane_enabled) {
		ptl::disable_plane(gpu, static_cast<regs::Pipe>(pipe_id));
		state.plane_enabled = false;
	}
	if (state.transcoder_enabled) {
		ptl::disable_pipe(gpu, static_cast<regs::Transcoder>(pipe_id));
		state.transcoder_enabled = false;
	}
	if (state.port_enabled) {
		ptl::disable_port(gpu, static_cast<regs::Transcoder>(pipe_id));
		state.port_enabled = false;
	}
	if (gpu->panel_powered) {
		ptl::power_down_panel(gpu, gpu->backlight.controller);
		gpu->panel_powered = false;
	}
	state.config.reset();
}

} // namespace

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError CrtcOps<G>::modeset(GpuImpl<G> *gpu) {
	auto config = ptl::compute_config(gpu, current_mode);
	if (!config)
		return config.error();
	if (!ptl::matches_unprogrammed_layers(*config, ptl::read_hw_state(gpu)))
		return LIL_UNSUPPORTED;

	// What is still enabled, such as the firmware's configuration when disable() was skipped, is
	// turned off first, so that the modeset programs everything in full.
	tear_down(gpu, pipe_id);

	// The panel and the port stay on after a failed training, so that disable() turns them off.
	gpu->panel_powered = true;
	ptl::power_up_panel(gpu, config->panel_power);
	auto &state = gpu->pipes[pipe_id];
	state.port_enabled = true;
	if (auto err = ptl::enable_port(gpu, *config); err != LIL_SUCCESS)
		return err;
	ptl::log_sink_link(gpu);

	state.config = *config;
	ptl::enable_pipe(gpu, *config);
	state.transcoder_enabled = true;

	// The plane is enabled once it has a surface.
	if (state.stride) {
		ptl::enable_plane(
		    gpu, static_cast<regs::Pipe>(pipe_id), config->plane, state.surface, state.stride
		);
		state.plane_enabled = true;
	}

	if (config->backlight) {
		// Keep the firmware's duty cycle, as Linux does. Without one, take the VBT's initial level,
		// which Linux only logs, or full brightness if the VBT has none.
		uint32_t period = config->backlight->period;
		const auto &boot = gpu->boot_state;
		const auto &vbt = gpu->backlight;
		uint64_t duty;
		if (boot.backlight.pwm_enabled && boot.backlight_duty && boot.backlight_duty <= period) {
			duty = boot.backlight_duty;
		} else {
			duty = uint64_t{period} * (vbt.level ? vbt.level : 255) / 255;
		}
		// The VBT's minimum, of which some are bogus and as high as the maximum. Linux:
		// intel_backlight.c, get_backlight_min_vbt()
		uint32_t min_level = std::min<uint32_t>(vbt.min_level, 64);
		duty = std::max(duty, uint64_t{period} * min_level / 255);
		ptl::enable_backlight_pwm(gpu, *config->backlight, static_cast<uint32_t>(duty));
	}
	// Backlights that something else controls need the panel power sequencer's enable, too. Linux:
	// intel_dp.c, intel_edp_backlight_on()
	ptl::enable_panel_backlight(
	    gpu, gpu->backlight.controller, uint32_t{gpu->panel_delays.backlight_on} * 100
	);
	gpu->backlight_enabled = true;

	if (state.plane_enabled)
		ptl::verify(*config, ptl::read_hw_state(gpu));
	return LIL_SUCCESS;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void CrtcOps<G>::disable(GpuImpl<G> *gpu) {
	tear_down(gpu, pipe_id);

	auto &state = gpu->pipes[pipe_id];
	// The surface may be freed while the CRTC is off; the next one comes with set_surface().
	state.surface = 0;
	state.stride = 0;
}

template struct CrtcOps<Generation::PantherLake>;
