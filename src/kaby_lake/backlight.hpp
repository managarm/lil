#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::backlight {

// Program the panel's duty and south engine PWM before enabling it
void setup(Gpu *gpu, LilConnector *con);

// Turn the panel backlight on for a connector
void enable(Gpu *gpu, LilConnector *con);

} // namespace kbl::backlight
