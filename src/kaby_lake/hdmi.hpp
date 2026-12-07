#pragma once

#include <lil/intel.h>

#include "src/crtc.hpp"

namespace kbl::hdmi {

bool pre_enable(LilGpu *gpu, LilConnector *con);
bool is_connected(LilGpu *gpu, LilConnector *con);
LilConnectorInfo get_connector_info(LilGpu *gpu, LilConnector *con);
template <Generation G>
    requires GenIn<G, regs::KBL>
void shutdown(GpuImpl<G> *gpu, Crtc<G> *crtc);
template <Generation G>
    requires GenIn<G, regs::KBL>
void commit_modeset(GpuImpl<G> *gpu, Crtc<G> *crtc);
void pll_enable_sequence(LilGpu *gpu, LilCrtc *crtc);

} // namespace kbl::hdmi
