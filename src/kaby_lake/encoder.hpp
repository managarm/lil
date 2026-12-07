#pragma once

#include <lil/intel.h>

#include "src/vbt/vbt-types.hpp"

struct Gpu;

namespace kbl::encoder {

void edp_init(Gpu *gpu, LilEncoder *enc);
void dp_init(Gpu *gpu, LilEncoder *enc, struct child_device *dev);
void hdmi_init(Gpu *gpu, LilEncoder *enc, struct child_device *dev);

} // namespace kbl::encoder
