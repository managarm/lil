#include <algorithm>
#include <lil/imports.h>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;
using regs::get;

namespace {

// Linux: intel_pmdemand.c, intel_pmdemand_check_prev_transaction() and intel_pmdemand_poll()
constexpr uint64_t request_timeout_us = 10'000;

template <Generation G>
bool wait_for_request(regs::Mmio<G> mmio) {
	return ptl::wait_for(request_timeout_us, [&] {
		return !get<PMDEMAND_REQUEST1::Request>(regs::read<PMDEMAND_REQUEST1>(mmio));
	});
}

uint16_t to_mhz(uint32_t khz) { return static_cast<uint16_t>((khz + 999) / 1000); }

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void read_pm_demand(regs::Mmio<G> mmio, DisplayState &state) {
	auto request0 = regs::read<PMDEMAND_REQUEST0>(mmio);
	auto request1 = regs::read<PMDEMAND_REQUEST1>(mmio);
	state.pm_demand = {
	    .voltage_index = get<PMDEMAND_REQUEST0::VoltageIndex>(request0),
	    .pipes = get<PMDEMAND_REQUEST0::Pipes>(request0),
	    .phys = get<PMDEMAND_REQUEST0::Phys>(request0),
	    .plls = get<PMDEMAND_REQUEST1::Plls>(request1),
	    .cdclk = get<PMDEMAND_REQUEST1::Cdclk>(request1),
	    .ddi_clock = get<PMDEMAND_REQUEST1::DdiClock>(request1),
	};
	state.qgv_bandwidth = get<PMDEMAND_REQUEST0::QgvBandwidth>(request0);
	state.qgv_index = get<PMDEMAND_REQUEST0::QgvIndex>(request0);
}

template void read_pm_demand(regs::Mmio<Generation::PantherLake>, DisplayState &);

PmDemand max_pm_demand(const PmDemand &a, const PmDemand &b) {
	return {
	    .voltage_index = std::max(a.voltage_index, b.voltage_index),
	    .pipes = std::max(a.pipes, b.pipes),
	    .phys = std::max(a.phys, b.phys),
	    .plls = std::max(a.plls, b.plls),
	    .cdclk = std::max(a.cdclk, b.cdclk),
	    .ddi_clock = std::max(a.ddi_clock, b.ddi_clock),
	};
}

PmDemand compute_pm_demand(const DisplayState &boot, const ActiveConfigs &active) {
	// Linux: intel_pmdemand.c, intel_pmdemand_atomic_check(). The CDCLK PLL counts as a PLL, and
	// display 30 needs no voltage index (intel_cdclk.c, xe3lpd_calc_voltage_level()).
	PmDemand demand{.plls = 1, .cdclk = to_mhz(boot.cdclk)};
	for (const auto *config : active) {
		if (!config)
			continue;
		demand.pipes++;
		demand.ddi_clock = std::max(demand.ddi_clock, to_mhz(config->port_clock));
		// The PHYs of Type-C ports count neither as PHYs nor as PLLs. Linux: intel_pmdemand.c,
		// intel_pmdemand_update_phys_mask()
		if (config->port == regs::Port::A) {
			demand.phys++;
			demand.plls++;
		}
	}
	return boot.other_transcoders ? max_pm_demand(demand, boot.pm_demand) : demand;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void request_pm_demand(GpuImpl<G> *gpu, const PmDemand &demand) {
	if (demand == gpu->pm_demand)
		return;
	auto mmio = gpu->mmio();

	// Linux: intel_pmdemand.c, intel_pmdemand_program_params(). The firmware's QGV point stays.
	if (!wait_for_request(mmio) || !wait_for(request_timeout_us, [&] {
		    return !get<DCPR_STATUS_1::PmDemandInFlight>(regs::read<DCPR_STATUS_1>(mmio));
	    })) {
		lil_log(WARNING, "ptl: the previous PM demand is still pending\n");
		return;
	}
	regs::modify<PMDEMAND_REQUEST0>(
	    mmio,
	    PMDEMAND_REQUEST0::VoltageIndex{demand.voltage_index},
	    PMDEMAND_REQUEST0::Pipes{demand.pipes},
	    PMDEMAND_REQUEST0::Phys{demand.phys}
	);
	regs::modify<PMDEMAND_REQUEST1>(
	    mmio,
	    PMDEMAND_REQUEST1::Cdclk{demand.cdclk},
	    PMDEMAND_REQUEST1::DdiClock{demand.ddi_clock},
	    PMDEMAND_REQUEST1::Plls{demand.plls}
	);
	regs::modify<PMDEMAND_REQUEST1>(mmio, PMDEMAND_REQUEST1::Request{true});
	gpu->pm_demand = demand;
	if (!wait_for_request(mmio))
		lil_log(WARNING, "ptl: the PM demand is not answered\n");
}

template void request_pm_demand(GpuImpl<Generation::PantherLake> *, const PmDemand &);

} // namespace ptl
