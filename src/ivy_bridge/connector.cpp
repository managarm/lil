#include <lil/imports.h>

#include "src/connector.hpp"
#include "src/ivy_bridge/ivb.hpp"
#include "src/lvds.hpp"

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
bool ConnectorOps<G>::connected(GpuImpl<G> *gpu) {
	switch (type) {
		case LVDS:
			return lvds::is_connected(gpu, this);
		default:
			lil_panic("connected: connector type unhandled");
	}
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
LilConnectorInfo ConnectorOps<G>::info(GpuImpl<G> *gpu) {
	switch (type) {
		case LVDS:
			return lvds::get_connector_info(gpu, this);
		default:
			lil_panic("info: connector type unhandled");
	}
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
uint32_t ConnectorOps<G>::port_state(GpuImpl<G> *gpu) {
	switch (type) {
		case LVDS:
			return lvds::get_state(gpu, this);
		default:
			lil_panic("port_state: connector type unhandled");
	}
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void ConnectorOps<G>::set_port_state(GpuImpl<G> *gpu, uint32_t state) {
	switch (type) {
		case LVDS:
			lvds::set_state(gpu, this, state);
			break;
		default:
			lil_panic("set_port_state: connector type unhandled");
	}
}

template struct ConnectorOps<Generation::SandyBridge>;
template struct ConnectorOps<Generation::IvyBridge>;
