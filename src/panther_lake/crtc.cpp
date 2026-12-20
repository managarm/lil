#include <lil/imports.h>

#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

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
