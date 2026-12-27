#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::ddi {

bool buf_enabled(Gpu *gpu, LilCrtc *crtc);
bool hotplug_detected(Gpu *gpu, enum LilDdiId ddi_id);
void buffer_setup_translations(Gpu *gpu, LilConnector *con, uint32_t reg);
LilError power_enable(Gpu *gpu, LilCrtc *crtc);
void power_disable(Gpu *gpu, LilConnector *con);
void balance_leg_set(Gpu *gpu, enum LilDdiId ddi_id, uint8_t balance_leg);
void clock_disable(Gpu *gpu, LilCrtc *crtc);

} // namespace kbl::ddi
