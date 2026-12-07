#pragma once

#include <lil/intel.h>

#include "src/edid.hpp"

struct Gpu;

namespace kbl::dp::aux {

uint8_t native_read(Gpu *gpu, LilConnector *con, uint16_t addr);
void native_readn(Gpu *gpu, LilConnector *con, uint16_t addr, size_t n, void *buf);
void native_write(Gpu *gpu, LilConnector *con, uint16_t addr, uint8_t v);
void native_writen(Gpu *gpu, LilConnector *con, uint16_t addr, size_t n, void *buf);

LilError i2c_read(Gpu *gpu, LilConnector *con, uint16_t addr, uint8_t len, uint8_t *buf);
LilError i2c_write(Gpu *gpu, LilConnector *con, uint16_t addr, uint8_t len, uint8_t *buf);

void read_edid(Gpu *gpu, LilConnector *con, DisplayData *buf);

bool dual_mode_read(Gpu *gpu, LilConnector *con, uint8_t offset, void *buffer, size_t size);

} // namespace kbl::dp::aux
