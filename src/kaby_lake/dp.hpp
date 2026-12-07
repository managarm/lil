#pragma once

#include <lil/intel.h>

#include "src/crtc.hpp"

namespace kbl::dp {

bool is_connected(struct LilGpu *gpu, struct LilConnector *connector);
LilConnectorInfo get_connector_info(struct LilGpu *gpu, struct LilConnector *connector);
bool pre_enable(LilGpu *gpu, LilConnector *con);
template <Generation G>
    requires GenIn<G, regs::KBL>
void commit_modeset(GpuImpl<G> *gpu, Crtc<G> *crtc);
template <Generation G>
    requires GenIn<G, regs::KBL>
void crtc_shutdown(GpuImpl<G> *gpu, Crtc<G> *crtc);

} // namespace kbl::dp
