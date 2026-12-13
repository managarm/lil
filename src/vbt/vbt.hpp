#pragma once

#include <stdint.h>

#include <lil/intel.h>

struct Gpu;

namespace vbt {

// Locates the VBT and parses its BDB into gpu->bdb; panics without a usable one.
void init(Gpu *gpu);
void setup_children(Gpu *gpu);

LilDdiId dvo_to_ddi(uint8_t dvo_id);
const char *dvo_get_name(uint8_t dvo);

} // namespace vbt
