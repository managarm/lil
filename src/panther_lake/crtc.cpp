#include <algorithm>
#include <lil/imports.h>
#include <utility>

#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError
GpuOps<G>::check_crtc_modes(size_t count, LilCrtc *const *crtcs, const LilModeInfo *modes) {
	uint8_t used_ports = 0;
	for (size_t i = 0; i < count; i++) {
		auto port = ptl::connector_port(*crtcs[i]->connector);
		uint8_t mask = 1 << std::to_underlying(port);
		if (used_ports & mask)
			return LIL_NO_RESOURCES;
		used_ports |= mask;

		auto config = ptl::compute_config(GpuImpl<G>::from(this), port, modes[i]);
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

// Requests the PM demand of the active pipes, after one was enabled or disabled.
template <Generation G>
    requires GenIn<G, regs::PTL>
void request_active_pm_demand(GpuImpl<G> *gpu) {
	ptl::request_pm_demand(
	    gpu, ptl::compute_pm_demand(gpu->boot_display, ptl::active_configs(gpu))
	);
}

// Raises the PM demand to what the pipe of config needs in addition to the active ones, without
// lowering it before the pipe is enabled. Linux: intel_pmdemand.c,
// intel_pmdemand_pre_plane_update()
template <Generation G>
    requires GenIn<G, regs::PTL>
void raise_pm_demand(GpuImpl<G> *gpu, const ptl::ModeConfig &config) {
	auto active = ptl::active_configs(gpu);
	active[std::to_underlying(config.transcoder)] = &config;
	auto demand = ptl::compute_pm_demand(gpu->boot_display, active);
	ptl::request_pm_demand(gpu, ptl::max_pm_demand(gpu->pm_demand, demand));
}

// Turns off what is enabled of the port's backlight, plane, pipe, buffer, panel power, PLL and
// Type-C PHY, in that order, whichever transcoder drives the port. The port's CRTC on pipe_id has
// no configuration until a modeset succeeds.
template <Generation G>
    requires GenIn<G, regs::PTL>
void tear_down(GpuImpl<G> *gpu, regs::Port port, unsigned pipe_id) {
	bool edp = port == regs::Port::A;
	gpu->pipes[pipe_id].config.reset();
	if (edp && gpu->backlight_enabled)
		turn_off_backlight(gpu);

	auto &state = gpu->port_state(port);
	if (state.transcoder_enabled) {
		auto pipe = std::to_underlying(state.transcoder);
		if (gpu->pipes[pipe].plane_enabled) {
			ptl::disable_plane(gpu, static_cast<regs::Pipe>(pipe));
			gpu->pipes[pipe].plane_enabled = false;
		}
		ptl::disable_pipe(gpu, state.transcoder);
		// If the firmware lit HDMI from it.
		gpu->boot_display.other_transcoders &= ~(1 << std::to_underlying(state.transcoder));
		ptl::write_pkgc_latency(gpu);
		state.transcoder_enabled = false;
	}
	if (state.buffer_enabled) {
		if (edp)
			ptl::disable_port(gpu, state.transcoder);
		else
			ptl::disable_hdmi_port(gpu, state.transcoder);
		state.buffer_enabled = false;
	}
	if (edp && gpu->panel_powered) {
		ptl::power_down_panel(gpu, gpu->backlight.controller);
		gpu->panel_powered = false;
	}
	bool pll_enabled = state.pll_enabled;
	if (pll_enabled) {
		ptl::disable_pll(gpu, port);
		state.pll_enabled = false;
	}
	if (state.typec_connected) {
		ptl::disconnect_typec(gpu);
		state.typec_connected = false;
	}
	if (pll_enabled)
		request_active_pm_demand(gpu);
}

// Powers the panel up and trains its link. After a failure, tear_down() turns off what is on.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError enable_link(GpuImpl<G> *gpu, const ptl::ModeConfig &config) {
	auto &state = gpu->port_state(config.port);

	// Linux powers the panel up before starting the PLL, as Bspec does. Linux: intel_ddi.c,
	// intel_ddi_pre_pll_enable()
	raise_pm_demand(gpu, config);
	gpu->panel_powered = true;
	ptl::power_up_panel(gpu, config.edp->panel_power);
	state.pll_enabled = true;
	if (auto err = ptl::enable_pll(gpu, config.port, config.pll, config.port_clock);
	    err != LIL_SUCCESS)
		return err;
	state.transcoder = config.transcoder;
	state.buffer_enabled = true;
	return ptl::enable_port(gpu, config);
}

// Enables the transcoder and pipe of config, which the CRTC on pipe_id has from then on.
template <Generation G>
    requires GenIn<G, regs::PTL>
void start_pipe(GpuImpl<G> *gpu, unsigned pipe_id, const ptl::ModeConfig &config) {
	gpu->pipes[pipe_id].config = config;
	ptl::enable_pipe(gpu, config);
	gpu->port_state(config.port).transcoder_enabled = true;
	ptl::write_pkgc_latency(gpu);
}

// Enables the plane of the running pipe, unless it has yet to get a surface.
template <Generation G>
    requires GenIn<G, regs::PTL>
void show_surface(GpuImpl<G> *gpu, unsigned pipe_id) {
	auto &state = gpu->pipes[pipe_id];
	if (!state.stride)
		return;
	ptl::enable_plane(
	    gpu, static_cast<regs::Pipe>(pipe_id), state.config->plane, state.surface, state.stride
	);
	state.plane_enabled = true;
}

// The eDP panel's part of a modeset, which trains the link before the pipe runs.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError
modeset_edp(GpuImpl<G> *gpu, unsigned pipe_id, const LilModeInfo &mode, ptl::ModeConfig config) {
	auto err = enable_link(gpu, config);
	if (err != LIL_SUCCESS) {
		// If the link is already the fastest one, it gets a second try. Linux:
		// intel_dp_link_training.c, intel_dp_get_link_train_fallback_values()
		lil_log(WARNING, "ptl: trying again with the eDP panel's fastest link\n");
		gpu->use_fastest_link = true;
		auto fastest = ptl::compute_config(gpu, config.port, mode);
		if (!fastest)
			return fastest.error();
		config = *fastest;
		tear_down(gpu, config.port, pipe_id);
		err = enable_link(gpu, config);
	}
	if (err != LIL_SUCCESS)
		return err;
	ptl::log_sink_link(gpu);

	start_pipe(gpu, pipe_id, config);
	show_surface(gpu, pipe_id);
	turn_on_backlight(gpu, *config.edp);
	return LIL_SUCCESS;
}

// HDMI's part of a modeset, which enables the port once the pipe runs. After a failure, tear_down()
// turns off what is on.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError modeset_hdmi(GpuImpl<G> *gpu, unsigned pipe_id, const ptl::ModeConfig &config) {
	auto &state = gpu->port_state(config.port);

	raise_pm_demand(gpu, config);
	state.typec_connected = true;
	if (auto err = ptl::connect_typec(gpu); err != LIL_SUCCESS)
		return err;
	state.pll_enabled = true;
	if (auto err = ptl::enable_pll(gpu, config.port, config.pll, config.port_clock);
	    err != LIL_SUCCESS)
		return err;

	state.transcoder = config.transcoder;
	state.buffer_enabled = true;
	ptl::prepare_hdmi_transcoder(gpu, config);
	start_pipe(gpu, pipe_id, config);
	ptl::enable_hdmi_port(gpu, config);
	show_surface(gpu, pipe_id);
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
	tear_down(gpu, port, pipe_id);

	auto err = port == regs::Port::A ? modeset_edp(gpu, pipe_id, current_mode, *config)
	                                 : modeset_hdmi(gpu, pipe_id, *config);
	if (err != LIL_SUCCESS) {
		// A PLL without an active pipe would not count towards the PM demand of later modesets.
		tear_down(gpu, port, pipe_id);
		// Also if the modeset failed before the PLL was on.
		request_active_pm_demand(gpu);
		return err;
	}

	request_active_pm_demand(gpu);

	const auto &state = gpu->pipes[pipe_id];
	if (state.plane_enabled)
		ptl::verify_modeset(gpu, *state.config);
	return LIL_SUCCESS;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void CrtcOps<G>::disable(GpuImpl<G> *gpu) {
	tear_down(gpu, ptl::connector_port(*connector), pipe_id);

	auto &state = gpu->pipes[pipe_id];
	// The surface may be freed while the CRTC is off; the next one comes with set_surface().
	state.surface = 0;
	state.stride = 0;
}

template struct CrtcOps<Generation::PantherLake>;
