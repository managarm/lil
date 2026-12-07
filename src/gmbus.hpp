#pragma once

#include <lil/intel.h>

#include <stddef.h>
#include <stdint.h>

struct Gpu;

namespace gmbus {

uint8_t get_mode_info(Gpu *gpu, LilConnector *con, LilModeInfo *out);

bool read(Gpu *gpu, LilConnector *con, uint8_t offset, uint8_t index, size_t len, uint8_t *buf);
bool write(Gpu *gpu, LilConnector *con, uint8_t offset, uint8_t index, size_t len, uint8_t *buf);

} // namespace gmbus
