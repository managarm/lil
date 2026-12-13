#pragma once

#include <stdint.h>

#include <lil/intel.h>

struct Gpu;

namespace vbt {

// Locates the VBT and parses its BDB into gpu->bdb; false without a usable one.
bool parse(Gpu *gpu);

// parse(), and checks for the blocks that every generation reads; panics without them.
void init(Gpu *gpu);
void setup_children(Gpu *gpu);

LilDdiId dvo_to_ddi(uint8_t dvo_id);
const char *dvo_get_name(uint8_t dvo);

} // namespace vbt
