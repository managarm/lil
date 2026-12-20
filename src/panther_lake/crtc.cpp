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
		auto config = ptl::compute_config(modes[i]);
		if (!config)
			return config.error();
	}

	// Until the plane is programmed, no commit can show its framebuffer.
	if (count)
		return LIL_UNSUPPORTED;
	return LIL_SUCCESS;
}

template LilError
GpuOps<Generation::PantherLake>::check_crtc_modes(size_t, LilCrtc *const *, const LilModeInfo *);

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError CrtcOps<G>::modeset(GpuImpl<G> *gpu) {
	lil_log(WARNING, "ptl: modesetting is not supported yet\n");
	return LIL_UNSUPPORTED;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void CrtcOps<G>::disable(GpuImpl<G> *gpu) {}

template struct CrtcOps<Generation::PantherLake>;
