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

ptl::PmDemand with_other_transcoders(ptl::PmDemand demand, const ptl::DisplayState &boot) {
	if (!boot.other_transcoders)
		return demand;
	const auto &other = boot.pm_demand;
	return {
	    .voltage_index = std::max(demand.voltage_index, other.voltage_index),
	    .pipes = std::max(demand.pipes, other.pipes),
	    .phys = std::max(demand.phys, other.phys),
	    .plls = std::max(demand.plls, other.plls),
	    .cdclk = std::max(demand.cdclk, other.cdclk),
	    .ddi_clock = std::max(demand.ddi_clock, other.ddi_clock),
	};
}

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

PmDemand compute_pm_demand(const DisplayState &boot, uint32_t rate) {
	// Linux: intel_pmdemand.c, intel_pmdemand_atomic_check(). The CDCLK PLL counts as a PLL, and
	// display 30 needs no voltage index (intel_cdclk.c, xe3lpd_calc_voltage_level()).
	return with_other_transcoders(
	    {
	        .voltage_index = 0,
	        .pipes = 1,
	        .phys = 1,
	        .plls = 2,
	        .cdclk = to_mhz(boot.cdclk),
	        .ddi_clock = to_mhz(rate),
	    },
	    boot
	);
}

PmDemand idle_pm_demand(const DisplayState &boot) {
	return with_other_transcoders(
	    {
	        .voltage_index = 0,
	        .pipes = 0,
	        .phys = 0,
	        .plls = 1,
	        .cdclk = to_mhz(boot.cdclk),
	        .ddi_clock = 0,
	    },
	    boot
	);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void request_pm_demand(GpuImpl<G> *gpu, const PmDemand &demand) {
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
	if (!wait_for_request(mmio))
		lil_log(WARNING, "ptl: the PM demand is not answered\n");
}

template void request_pm_demand(GpuImpl<Generation::PantherLake> *, const PmDemand &);

} // namespace ptl
