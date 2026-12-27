#pragma once

#include <lil/intel.h>

#include "src/crtc.hpp"

namespace kbl::dp {

bool is_connected(Gpu *gpu, struct LilConnector *connector);
LilConnectorInfo get_connector_info(Gpu *gpu, struct LilConnector *connector);
bool pre_enable(Gpu *gpu, LilConnector *con);
template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
void commit_modeset(GpuImpl<G> *gpu, Crtc<G> *crtc);
template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
void crtc_shutdown(GpuImpl<G> *gpu, Crtc<G> *crtc);

} // namespace kbl::dp
