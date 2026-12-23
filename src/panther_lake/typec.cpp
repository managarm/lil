#include <lil/imports.h>

#include "regs/mmio.hpp"
#include "regs/pica.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::pica;
using regs::get;
using regs::Port;
using regs::TcPort;

// The PHY of port TC1 belongs to the Type-C subsystem (TCSS), which has to be powered and to hand
// the PHY over to the display. TC1 has an HDMI connector: Linux calls that a legacy port.

namespace {

// Linux: intel_tc.c, xelpdp_tc_power_request_wa(), tc_phy_wait_for_ready() and
// xelpdp_tc_phy_wait_for_tcss_power()
constexpr uint64_t mailbox_timeout_us = 10'000;
constexpr uint64_t ready_timeout_us = 500'000;
constexpr uint64_t power_timeout_us = 5'000;

// Tells the TCSS about a change of the power request, which its power states may miss otherwise.
// Linux: intel_tc.c, xelpdp_tc_power_request_wa(), Wa_14020908590
template <Generation G>
void announce_power_request(regs::Mmio<G> mmio, bool enable) {
	auto idle = [&] {
		return ptl::wait_for(mailbox_timeout_us, [&] {
			return !get<TCSS_DISP_MAILBOX_IN_CMD::RunBusy>(
			    regs::read<TCSS_DISP_MAILBOX_IN_CMD>(mmio)
			);
		});
	};
	if (!idle()) {
		lil_log(WARNING, "ptl: the Type-C subsystem's mailbox is busy\n");
		return;
	}
	regs::write<TCSS_DISP_MAILBOX_IN_DATA>(mmio, TCSS_DISP_MAILBOX_IN_DATA::Data{enable ? 1u : 0u});
	regs::write<TCSS_DISP_MAILBOX_IN_CMD>(
	    mmio, TCSS_DISP_MAILBOX_IN_CMD::RunBusy{true}, TCSS_DISP_MAILBOX_IN_CMD::Command{1}
	);
	if (!idle())
		lil_log(WARNING, "ptl: the Type-C subsystem's mailbox does not answer\n");
}

template <Generation G>
void request_power(regs::Mmio<G> mmio, bool enable) {
	announce_power_request(mmio, enable);
	regs::modify<PORT_BUF_CTL1>(mmio, Port::Tc1, PORT_BUF_CTL1::TcssPowerRequest{enable});
}

template <Generation G>
bool wait_for_power(regs::Mmio<G> mmio, bool enable) {
	return ptl::wait_for(power_timeout_us, [&] {
		return get<PORT_BUF_CTL1::TcssPowerState>(regs::read<PORT_BUF_CTL1>(mmio, Port::Tc1))
		       == enable;
	});
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
TypecState read_typec(regs::Mmio<G> mmio) {
	auto status = regs::read<TCSS_DDI_STATUS>(mmio, TcPort::Tc1);
	auto buf = regs::read<PORT_BUF_CTL1>(mmio, Port::Tc1);
	return {
	    // All ones mean that the TCSS is in its TC-cold state. Linux: intel_tc.c,
	    // adlp_tc_phy_is_ready()
	    .ready = status.raw() != ~uint32_t{0} && get<TCSS_DDI_STATUS::Ready>(status),
	    .power_requested = get<PORT_BUF_CTL1::TcssPowerRequest>(buf),
	    .powered = get<PORT_BUF_CTL1::TcssPowerState>(buf),
	    .owned = get<PORT_BUF_CTL1::TcPhyOwnership>(buf),
	};
}

void log_typec(const TypecState &state) {
	lil_log(
	    INFO,
	    "ptl: port TC1's PHY is %sready and owned by the %s, Type-C subsystem power %s "
	    "(requested %u)\n",
	    state.ready ? "" : "not ",
	    state.owned ? "display" : "Type-C subsystem",
	    state.powered ? "on" : "off",
	    state.power_requested
	);
}

bool verify_typec(const TypecState &state) {
	bool same = true;
	auto check = [&](const char *name, bool actual) {
		if (actual)
			return;
		lil_log(WARNING, "ptl: verify: %s is 0 instead of 1\n", name);
		same = false;
	};
	check("Type-C PHY ready", state.ready);
	check("Type-C subsystem power request", state.power_requested);
	check("Type-C subsystem power", state.powered);
	check("Type-C PHY ownership", state.owned);
	return same;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError connect_typec(GpuImpl<G> *gpu) {
	auto mmio = gpu->mmio();

	// Linux: intel_tc.c, xelpdp_tc_phy_connect() and xelpdp_tc_phy_enable_tcss_power()
	request_power(mmio, true);
	if (!wait_for(ready_timeout_us, [&] { return read_typec(mmio).ready; })) {
		lil_log(ERROR, "ptl: port TC1's PHY does not become ready\n");
		return LIL_TIMEOUT;
	}
	if (!wait_for_power(mmio, true)) {
		lil_log(ERROR, "ptl: the Type-C subsystem does not power up\n");
		return LIL_TIMEOUT;
	}
	regs::modify<PORT_BUF_CTL1>(mmio, Port::Tc1, PORT_BUF_CTL1::TcPhyOwnership{true});
	return LIL_SUCCESS;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void disconnect_typec(GpuImpl<G> *gpu) {
	auto mmio = gpu->mmio();

	// Linux: intel_tc.c, xelpdp_tc_phy_disconnect()
	regs::modify<PORT_BUF_CTL1>(mmio, Port::Tc1, PORT_BUF_CTL1::TcPhyOwnership{false});
	request_power(mmio, false);
	if (!wait_for_power(mmio, false))
		lil_log(WARNING, "ptl: the Type-C subsystem does not power down\n");
}

template TypecState read_typec(regs::Mmio<Generation::PantherLake>);
template LilError connect_typec(GpuImpl<Generation::PantherLake> *);
template void disconnect_typec(GpuImpl<Generation::PantherLake> *);

} // namespace ptl
