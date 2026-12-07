#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::setup {

void setup(Gpu *gpu);
void initialize_display(Gpu *gpu);
void psr_disable(Gpu *gpu);
void hotplug_enable(Gpu *gpu);

} // namespace kbl::setup
