#include <lil/imports.h>

#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/connector.hpp"
#include "src/ivy_bridge/digital-port.hpp"
#include "src/ivy_bridge/dp.hpp"
#include "src/ivy_bridge/hdmi.hpp"
#include "src/ivy_bridge/ivb.hpp"
#include "src/lvds.hpp"

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
bool ConnectorOps<G>::connected(GpuImpl<G> *gpu) {
	switch (type) {
		case LVDS:
			return lvds::is_connected(gpu, this);
		case HDMI:
			return ivb::hdmi::is_connected(gpu, this);
		case DISPLAYPORT:
			return ivb::dp::is_connected(gpu, this);
		default:
			lil_panic("connected: connector type unhandled");
	}
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
LilConnectorInfo ConnectorOps<G>::info(GpuImpl<G> *gpu) {
	switch (type) {
		case LVDS:
			return lvds::get_connector_info(gpu, this, gpu->lvds_panel.vbt_mode);
		case HDMI:
			return ivb::hdmi::get_connector_info(gpu, this);
		case DISPLAYPORT:
			return ivb::dp::get_connector_info(gpu, this);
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
		case HDMI:
			return regs::read<regs::pch::HDMI_CTL>(gpu->mmio(), ivb::digital_port(this)).raw();
		case DISPLAYPORT:
			return regs::read<regs::pch::DP_CTL>(gpu->mmio(), ivb::digital_port(this)).raw();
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
		case HDMI:
			regs::write<regs::pch::HDMI_CTL>(
			    gpu->mmio(), ivb::digital_port(this), regs::Value<regs::pch::HDMI_CTL, G>{state}
			);
			break;
		case DISPLAYPORT:
			regs::write<regs::pch::DP_CTL>(
			    gpu->mmio(), ivb::digital_port(this), regs::Value<regs::pch::DP_CTL, G>{state}
			);
			break;
		default:
			lil_panic("set_port_state: connector type unhandled");
	}
}

template struct ConnectorOps<Generation::SandyBridge>;
template struct ConnectorOps<Generation::IvyBridge>;
