#pragma once

#include <lil/intel.h>

#include "src/crtc.hpp"

namespace kbl::hdmi {

bool pre_enable(Gpu *gpu, LilConnector *con);
bool is_connected(Gpu *gpu, LilConnector *con);
LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *con);
template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
void shutdown(GpuImpl<G> *gpu, Crtc<G> *crtc);
template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
void commit_modeset(GpuImpl<G> *gpu, Crtc<G> *crtc);
void pll_enable_sequence(Gpu *gpu, LilCrtc *crtc);

} // namespace kbl::hdmi
