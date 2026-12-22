#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;
using regs::get;

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void read_pm_demand(regs::Mmio<G> mmio, HwState &state) {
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

template void read_pm_demand(regs::Mmio<Generation::PantherLake>, HwState &);

PmDemand compute_pm_demand(uint32_t cdclk, uint32_t rate) {
	// Linux: intel_pmdemand.c, intel_pmdemand_atomic_check(). The CDCLK PLL counts as a PLL, and
	// display 30 needs no voltage index (intel_cdclk.c, xe3lpd_calc_voltage_level()).
	return {
	    .voltage_index = 0,
	    .pipes = 1,
	    .phys = 1,
	    .plls = 2,
	    .cdclk = static_cast<uint16_t>((cdclk + 999) / 1000),
	    .ddi_clock = static_cast<uint16_t>((rate + 999) / 1000),
	};
}

} // namespace ptl
