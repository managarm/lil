#pragma once

#include <lil/intel.h>

#include "src/vbt/blocks.hpp"

struct Gpu;

namespace kbl::encoder {

void edp_init(Gpu *gpu, LilEncoder *enc);
void dp_init(Gpu *gpu, LilEncoder *enc, const vbt::ChildDeviceView &dev);
void hdmi_init(Gpu *gpu, LilEncoder *enc, const vbt::ChildDeviceView &dev);

} // namespace kbl::encoder
