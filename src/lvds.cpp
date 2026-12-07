#include "src/lvds.hpp"
#include "src/base.hpp"
#include "src/gmbus.hpp"

#include <lil/imports.h>

#define LVDS_CTL 0xE1180

namespace lvds {

bool is_connected(Gpu *gpu, LilConnector *connector) {
	(void)connector;
	volatile uint32_t *lvds_ctl = (uint32_t *)(gpu->mmio_start + LVDS_CTL);
	return *lvds_ctl & (1 << 1);
}

LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector) {
	(void)connector;
	LilConnectorInfo ret = {};
	auto info = reinterpret_cast<LilModeInfo *>(lil_malloc(sizeof(LilModeInfo) * 4));
	ret.num_modes = gmbus::get_mode_info(gpu, connector, info);
	ret.modes = info;
	return ret;
}

void set_state(Gpu *gpu, LilConnector *connector, uint32_t state) {
	(void)connector;
	volatile uint32_t *lvds_ctl = (uint32_t *)(gpu->mmio_start + LVDS_CTL);
	*lvds_ctl = state;
	(void)lvds_ctl;
}

uint32_t get_state(Gpu *gpu, LilConnector *connector) {
	(void)connector;
	volatile uint32_t *lvds_ctl = (uint32_t *)(gpu->mmio_start + LVDS_CTL);
	return *lvds_ctl;
}

} // namespace lvds
