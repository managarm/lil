#include <lil/imports.h>

#include "src/connector.hpp"
#include "src/panther_lake/ptl.hpp"

template <Generation G>
    requires GenIn<G, regs::PTL>
bool ConnectorOps<G>::connected(GpuImpl<G> *gpu) {
	// The eDP panel is built in.
	return type == EDP;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilConnectorInfo ConnectorOps<G>::info(GpuImpl<G> *gpu) {
	return {.num_modes = 0, .modes = nullptr};
}

template struct ConnectorOps<Generation::PantherLake>;
