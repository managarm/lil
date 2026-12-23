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

	for (size_t i = 0; i < count; i++) {
		auto config = ptl::compute_config(
		    GpuImpl<G>::from(this), ptl::connector_port(*crtcs[i]->connector), modes[i]
		);
		if (!config)
			return config.error();
	}
	return LIL_SUCCESS;
}

template LilError
GpuOps<Generation::PantherLake>::check_crtc_modes(size_t, LilCrtc *const *, const LilModeInfo *);

namespace {

template <Generation G>
    requires GenIn<G, regs::PTL>
void turn_on_backlight(GpuImpl<G> *gpu, const ptl::EdpConfig &config) {
	const auto &backlight = config.backlight;
	if (backlight) {
		// Keep the firmware's duty cycle, as Linux does. Without one, take the VBT's initial level,
		// which Linux only logs, or full brightness if the VBT has none.
		uint32_t period = backlight->period;
		const auto &boot = *gpu->boot_state.edp;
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
		ptl::enable_backlight_pwm(gpu, *backlight, static_cast<uint32_t>(duty));
	}
	// Backlights that something else controls need the panel power sequencer's enable, too. Linux:
	// intel_dp.c, intel_edp_backlight_on()
	ptl::enable_panel_backlight(
	    gpu, gpu->backlight.controller, uint32_t{gpu->panel_delays.backlight_on} * 100
	);
	gpu->backlight_enabled = true;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void turn_off_backlight(GpuImpl<G> *gpu) {
	// Linux: intel_dp.c, intel_edp_backlight_off()
	ptl::disable_panel_backlight(
	    gpu, gpu->backlight.controller, uint32_t{gpu->panel_delays.backlight_off} * 100
	);
	if (gpu->backlight.display_pwm())
		ptl::disable_backlight_pwm(gpu, gpu->backlight.controller);
	gpu->backlight_enabled = false;
}

// Turns off what is enabled of the CRTC's backlight, plane, pipe, port, panel power and PLL, in
// that order. The CRTC has no configuration until a modeset succeeds.
template <Generation G>
    requires GenIn<G, regs::PTL>
void tear_down(GpuImpl<G> *gpu, unsigned pipe_id) {
	if (gpu->backlight_enabled)
		turn_off_backlight(gpu);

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
	if (gpu->pll_enabled) {
		ptl::disable_pll(gpu, regs::Port::A);
		gpu->pll_enabled = false;
		ptl::request_pm_demand(gpu, ptl::idle_pm_demand(gpu->boot_display));
	}
	state.config.reset();
}

// Powers the panel up and trains its link. After a failure, tear_down() turns off what is on.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError enable_link(GpuImpl<G> *gpu, unsigned pipe_id, const ptl::ModeConfig &config) {
	// Linux powers the panel up before starting the PLL, as Bspec does. Linux: intel_ddi.c,
	// intel_ddi_pre_pll_enable()
	ptl::request_pm_demand(gpu, config.pm_demand);
	gpu->panel_powered = true;
	ptl::power_up_panel(gpu, config.edp->panel_power);
	gpu->pll_enabled = true;
	if (auto err = ptl::enable_pll(gpu, config.port, config.pll, config.port_clock);
	    err != LIL_SUCCESS)
		return err;
	gpu->pipes[pipe_id].port_enabled = true;
	return ptl::enable_port(gpu, config);
}

// The eDP panel's part of a modeset, which trains the link before the pipe runs.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError
modeset_edp(GpuImpl<G> *gpu, unsigned pipe_id, const LilModeInfo &mode, ptl::ModeConfig config) {
	auto err = enable_link(gpu, pipe_id, config);
	if (err != LIL_SUCCESS) {
		// If the link is already the fastest one, it gets a second try. Linux:
		// intel_dp_link_training.c, intel_dp_get_link_train_fallback_values()
		lil_log(WARNING, "ptl: trying again with the eDP panel's fastest link\n");
		gpu->use_fastest_link = true;
		auto fastest = ptl::compute_config(gpu, config.port, mode);
		if (!fastest)
			return fastest.error();
		config = *fastest;
		tear_down(gpu, pipe_id);
		err = enable_link(gpu, pipe_id, config);
	}
	// What is on after a failure stays on until disable() turns it off.
	if (err != LIL_SUCCESS)
		return err;
	ptl::log_sink_link(gpu);

	auto &state = gpu->pipes[pipe_id];

	state.config = config;
	ptl::enable_pipe(gpu, config);
	state.transcoder_enabled = true;

	// The plane is enabled once it has a surface.
	if (state.stride) {
		ptl::enable_plane(
		    gpu, static_cast<regs::Pipe>(pipe_id), config.plane, state.surface, state.stride
		);
		state.plane_enabled = true;
	}

	turn_on_backlight(gpu, *config.edp);
	return LIL_SUCCESS;
}

} // namespace

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError CrtcOps<G>::modeset(GpuImpl<G> *gpu) {
	auto port = ptl::connector_port(*connector);
	auto config = ptl::compute_config(gpu, port, current_mode);
	if (!config)
		return config.error();

	// What is still enabled, such as the firmware's configuration when disable() was skipped, is
	// turned off first, so that the modeset programs everything in full.
	tear_down(gpu, pipe_id);

	if (auto err = modeset_edp(gpu, pipe_id, current_mode, *config); err != LIL_SUCCESS)
		return err;

	const auto &state = gpu->pipes[pipe_id];
	if (state.plane_enabled)
		ptl::verify(*state.config, ptl::read_hw_state(gpu, port), ptl::read_display_state(gpu));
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
