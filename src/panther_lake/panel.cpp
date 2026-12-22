#include <algorithm>
#include <lil/imports.h>

#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::pch;
using regs::get;

namespace {

// The sequencer counts the power cycle delay in 100 ms, plus 1.
constexpr uint16_t power_cycle_unit = 1000;

// The longest delays that the sequencer's fields hold.
constexpr uint16_t max_delay = 0x1FFF;
constexpr uint16_t max_power_cycle = 30 * power_cycle_unit;

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
PanelPowerConfig read_panel_power(regs::Mmio<G> mmio, regs::PanelController controller) {
	auto status = regs::read<PPS_STATUS>(mmio, controller);
	auto control = regs::read<PPS_CONTROL>(mmio, controller);
	auto on = regs::read<PPS_ON_DELAYS>(mmio, controller);
	auto off = regs::read<PPS_OFF_DELAYS>(mmio, controller);
	uint8_t cycle = get<PPS_CONTROL::PowerCycleDelay>(control);
	return {
	    .controller = controller,
	    .on = get<PPS_STATUS::PanelPowerOn>(status),
	    .target_on = get<PPS_CONTROL::PowerStateTarget>(control),
	    .force_vdd = get<PPS_CONTROL::ForceVdd>(control),
	    .power_down_on_reset = get<PPS_CONTROL::PowerDownOnReset>(control),
	    .delays = {
	        .power_up = get<PPS_ON_DELAYS::PowerUp>(on),
	        .backlight_on = get<PPS_ON_DELAYS::BacklightOn>(on),
	        .backlight_off = get<PPS_OFF_DELAYS::BacklightOff>(off),
	        .power_down = get<PPS_OFF_DELAYS::PowerDown>(off),
	        .power_cycle = static_cast<uint16_t>(cycle ? (cycle - 1) * power_cycle_unit : 0),
	    },
	};
}

template PanelPowerConfig
    read_panel_power(regs::Mmio<Generation::PantherLake>, regs::PanelController);

PanelDelays compute_panel_delays(const PanelDelays &boot, const PanelDelays &vbt) {
	// The longer one of the firmware's and the VBT's delay, or the limit of the eDP 1.3
	// specification without either. Linux: intel_pps.c, pps_init_delays() and
	// pps_init_delays_spec()
	auto pick = [](uint16_t boot, uint16_t vbt, uint16_t spec, uint16_t max) {
		uint16_t delay = std::max(boot, vbt);
		return std::min(delay ? delay : spec, max);
	};
	return {
	    .power_up = pick(boot.power_up, vbt.power_up, 2100, max_delay),
	    .backlight_on = pick(boot.backlight_on, vbt.backlight_on, 500, max_delay),
	    .backlight_off = pick(boot.backlight_off, vbt.backlight_off, 500, max_delay),
	    .power_down = pick(boot.power_down, vbt.power_down, 5000, max_delay),
	    .power_cycle = pick(boot.power_cycle, vbt.power_cycle, 5100, max_power_cycle),
	};
}

PanelPowerConfig compute_panel_power(regs::PanelController controller, const PanelDelays &delays) {
	// lil waits for the backlight's delays itself, so the sequencer's are as short as possible.
	// Linux: intel_pps.c, pps_init_delays()
	auto sequencer = delays;
	sequencer.backlight_on = 1;
	sequencer.backlight_off = 1;
	sequencer.power_cycle = static_cast<uint16_t>(
	    (delays.power_cycle + power_cycle_unit - 1) / power_cycle_unit * power_cycle_unit
	);
	return {
	    .controller = controller,
	    .on = true,
	    .target_on = true,
	    .force_vdd = false,
	    .power_down_on_reset = true,
	    .delays = sequencer,
	};
}

} // namespace ptl
