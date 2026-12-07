#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::pci {

void detect(Gpu *gpu);

}
