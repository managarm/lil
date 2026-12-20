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
			    WARNING,
			    "ptl: the mode needs a change beyond the plane, which lil cannot make yet\n"
			);
			return LIL_UNSUPPORTED;
		}
	}
	return LIL_SUCCESS;
}

template LilError
GpuOps<Generation::PantherLake>::check_crtc_modes(size_t, LilCrtc *const *, const LilModeInfo *);

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError CrtcOps<G>::modeset(GpuImpl<G> *gpu) {
	auto config = ptl::compute_config(gpu, current_mode);
	if (!config)
		return config.error();
	if (!ptl::matches_unprogrammed_layers(*config, ptl::read_hw_state(gpu)))
		return LIL_UNSUPPORTED;

	auto &state = gpu->pipes[pipe_id];
	state.config = *config;

	// The plane is enabled once it has a surface. One that is still enabled without one, such as
	// the firmware's when disable() was skipped, is turned off, so that set_surface() programs it
	// in full rather than only flipping it.
	auto pipe = static_cast<regs::Pipe>(pipe_id);
	if (state.stride) {
		ptl::enable_plane(gpu, pipe, config->plane, state.surface, state.stride);
		state.plane_enabled = true;
		ptl::verify(*config, ptl::read_hw_state(gpu));
	} else if (state.plane_enabled) {
		ptl::disable_plane(gpu, pipe);
		state.plane_enabled = false;
	}
	return LIL_SUCCESS;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void CrtcOps<G>::disable(GpuImpl<G> *gpu) {
	auto &state = gpu->pipes[pipe_id];
	if (state.plane_enabled) {
		ptl::disable_plane(gpu, static_cast<regs::Pipe>(pipe_id));
		state.plane_enabled = false;
	}
	state.config.reset();
	// The surface may be freed while the CRTC is off; the next one comes with set_surface().
	state.surface = 0;
	state.stride = 0;
}

template struct CrtcOps<Generation::PantherLake>;
