#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::edp {

bool pre_enable(Gpu *gpu, LilConnector *con);
bool aux_readable(Gpu *gpu, LilConnector *con);
void
validate_clocks_for_bpp(Gpu *gpu, LilCrtc *crtc, uint32_t lanes, uint32_t link_rate, uint32_t *bpp);

} // namespace kbl::edp
