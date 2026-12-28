#include <lil/imports.h>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "regs/pica.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;
using regs::DbufSlice;
using regs::get;
using regs::Pipe;
using regs::Port;
using regs::pica::PICA_PW_CTL;

// lil relies on the firmware for the power wells, the DBUF slices and the MBUS.

namespace {

constexpr uint8_t slice_mask(DbufSlice a, DbufSlice b) {
	return 1 << std::to_underlying(a) | 1 << std::to_underlying(b);
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
PowerState read_power(regs::Mmio<G> mmio) {
	// The wells' state is that of all requests, whichever register it is read from.
	auto wells = regs::read<PWR_WELL_CTL_DRIVER>(mmio);
	PowerState power{
	    .pg2 = get<PWR_WELL_CTL_BIOS::Pg2State>(wells),
	    .tc_pica = get<PICA_PW_CTL::PowerState>(regs::read<PICA_PW_CTL>(mmio)),
	    .mbus_joined = get<MBUS_CTL::Join>(regs::read<MBUS_CTL>(mmio)),
	};
	for (auto pipe : regs::all<Pipe, G>) {
		if (get<PWR_WELL_CTL_BIOS::PipeState>(wells, pipe))
			power.pipes |= 1 << std::to_underlying(pipe);
	}
	for (auto slice : regs::all<DbufSlice, G>) {
		if (get<DBUF_SLICE_CTL::PowerState>(regs::read<DBUF_SLICE_CTL>(mmio, slice)))
			power.dbuf_slices |= 1 << std::to_underlying(slice);
	}
	return power;
}

template PowerState read_power(regs::Mmio<Generation::PantherLake>);

void log_power(const PowerState &power) {
	lil_log(
	    INFO,
	    "ptl: power well 2 %s, pipes powered %#x, DBUF slices powered %#x, MBUS %s, Type-C PICA "
	    "power %s\n",
	    power.pg2 ? "on" : "off",
	    power.pipes,
	    power.dbuf_slices,
	    power.mbus_joined ? "joined" : "split",
	    power.tc_pica ? "on" : "off"
	);
}

const char *missing_power(const PowerState &power, Port port) {
	if (!(power.pipes & 1 << std::to_underlying(port_transcoder(port))))
		return "the pipe's power well";
	// While the MBUS is split, pipe A uses the first two slices and pipe B the others. Linux:
	// skl_watermark.c, adlp_allowed_dbufs
	uint8_t slices = port == Port::A ? slice_mask(DbufSlice::S1, DbufSlice::S2)
	                                 : slice_mask(DbufSlice::S3, DbufSlice::S4);
	if ((power.dbuf_slices & slices) != slices)
		return "the pipe's DBUF slices";
	if (power.mbus_joined)
		return "a split MBUS";
	// Linux: intel_display_power_map.c, XE3LPD_PW_2_POWER_DOMAINS and xe2lpd_pwdoms_pica_tc
	if (port == Port::Tc1 && !power.pg2)
		return "power well 2";
	if (port == Port::Tc1 && !power.tc_pica)
		return "the Type-C ports' PICA power";
	return nullptr;
}

} // namespace ptl
