#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::cdclk {

uint32_t dec_to_int(uint32_t cdclk_freq_decimal);
void set_freq(Gpu *gpu, uint32_t cdclk_freq_int);
void set_for_pixel_clock(Gpu *gpu, uint32_t *clock);

} // namespace kbl::cdclk
