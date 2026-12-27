#include <lil/imports.h>

#include "src/connector.hpp"
#include "src/kaby_lake/dp.hpp"
#include "src/kaby_lake/hdmi.hpp"
#include "src/kaby_lake/kbl.hpp"

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
bool ConnectorOps<G>::connected(GpuImpl<G> *gpu) {
	switch (type) {
		case EDP:
		case DISPLAYPORT:
			return kbl::dp::is_connected(gpu, this);
		case HDMI:
			return kbl::hdmi::is_connected(gpu, this);
		default:
			lil_panic("connected: connector type unhandled");
	}
}

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
LilConnectorInfo ConnectorOps<G>::info(GpuImpl<G> *gpu) {
	switch (type) {
		case EDP:
		case DISPLAYPORT:
			return kbl::dp::get_connector_info(gpu, this);
		case HDMI:
			return kbl::hdmi::get_connector_info(gpu, this);
		default:
			lil_panic("info: connector type unhandled");
	}
}

template struct ConnectorOps<Generation::KabyLake>;
template struct ConnectorOps<Generation::GeminiLake>;
