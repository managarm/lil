#include <lil/imports.h>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "regs/pica.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using regs::get;
using regs::Port;
using regs::cpu::DDI_BUF_CTL;
using regs::pica::PORT_BUF_CTL1;

namespace {

// Linux: intel_ddi.c, intel_wait_ddi_buf_active(), intel_wait_ddi_buf_idle() and
// mtl_ddi_enable_d2d()
constexpr uint64_t buf_timeout_us = 10'000;
constexpr uint64_t d2d_timeout_us = 100;

DDI_BUF_CTL::Width ddi_buf_width(uint8_t lanes) {
	switch (lanes) {
		case 1:
			return DDI_BUF_CTL::Width::X1;
		case 2:
			return DDI_BUF_CTL::Width::X2;
		default:
			return DDI_BUF_CTL::Width::X4;
	}
}

PORT_BUF_CTL1::Width port_buf_width(uint8_t lanes) {
	switch (lanes) {
		case 1:
			return PORT_BUF_CTL1::Width::X1;
		case 2:
			return PORT_BUF_CTL1::Width::X2;
		default:
			return PORT_BUF_CTL1::Width::X4;
	}
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_d2d_link(GpuImpl<G> *gpu, Port port) {
	auto mmio = gpu->mmio();

	// Linux: intel_ddi.c, mtl_ddi_enable_d2d()
	regs::modify<DDI_BUF_CTL>(mmio, port, DDI_BUF_CTL::D2dLinkEnable{true});
	if (!wait_for(d2d_timeout_us, [&] {
		    return get<DDI_BUF_CTL::D2dLinkState>(regs::read<DDI_BUF_CTL>(mmio, port));
	    }))
		lil_log(WARNING, "ptl: port %s's D2D link does not come up\n", port_name(port));
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_port_buffer(GpuImpl<G> *gpu, Port port, const BufferConfig &config) {
	auto mmio = gpu->mmio();

	// Linux: intel_ddi.c, mtl_port_buf_ctl_program(), intel_ddi_buf_enable() and
	// intel_wait_ddi_buf_active()
	regs::modify<PORT_BUF_CTL1>(
	    mmio,
	    port,
	    PORT_BUF_CTL1::PortWidth{port_buf_width(config.phy_lanes)},
	    PORT_BUF_CTL1::DataWidth{config.phy_data_width},
	    PORT_BUF_CTL1::PortReversal{config.phy_reversal}
	);
	regs::write<DDI_BUF_CTL>(
	    mmio,
	    port,
	    DDI_BUF_CTL::Enable{config.enabled},
	    DDI_BUF_CTL::D2dLinkEnable{config.d2d},
	    DDI_BUF_CTL::DataWidth{config.data_width},
	    DDI_BUF_CTL::PortReversal{config.reversal},
	    DDI_BUF_CTL::PortWidth{ddi_buf_width(config.lanes)}
	);
	if (!wait_for(buf_timeout_us, [&] {
		    return !get<PORT_BUF_CTL1::PhyIdle>(regs::read<PORT_BUF_CTL1>(mmio, port));
	    }))
		lil_log(WARNING, "ptl: port %s's buffer does not become active\n", port_name(port));
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_port_buffer(GpuImpl<G> *gpu, Port port) {
	auto mmio = gpu->mmio();

	// Linux: intel_ddi.c, intel_ddi_buf_disable() and mtl_ddi_disable_d2d()
	regs::modify<DDI_BUF_CTL>(mmio, port, DDI_BUF_CTL::Enable{false});
	if (!wait_for(buf_timeout_us, [&] {
		    return get<PORT_BUF_CTL1::PhyIdle>(regs::read<PORT_BUF_CTL1>(mmio, port));
	    }))
		lil_log(WARNING, "ptl: port %s's buffer does not become idle\n", port_name(port));
	regs::modify<DDI_BUF_CTL>(mmio, port, DDI_BUF_CTL::D2dLinkEnable{false});
	if (!wait_for(d2d_timeout_us, [&] {
		    return !get<DDI_BUF_CTL::D2dLinkState>(regs::read<DDI_BUF_CTL>(mmio, port));
	    }))
		lil_log(WARNING, "ptl: port %s's D2D link does not go down\n", port_name(port));
}

template void enable_d2d_link(GpuImpl<Generation::PantherLake> *, Port);
template void enable_port_buffer(GpuImpl<Generation::PantherLake> *, Port, const BufferConfig &);
template void disable_port_buffer(GpuImpl<Generation::PantherLake> *, Port);

} // namespace ptl
