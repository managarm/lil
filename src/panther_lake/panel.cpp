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

// Linux: intel_pps.c, wait_panel_status()
constexpr uint32_t status_timeout_ms = 5000;

// Polls the sequencer until done() holds for its status, every ms as its delays are long. Like
// Linux, only logs a timeout: without power, the panel fails link training.
template <Generation G, typename F>
void
wait_for_status(regs::Mmio<G> mmio, regs::PanelController controller, const char *what, F done) {
	auto status = regs::read<PPS_STATUS>(mmio, controller);
	for (uint32_t waited = 0; !done(status); waited++) {
		if (waited == status_timeout_ms) {
			lil_log(ERROR, "ptl: the eDP panel does not %s (PPS_STATUS %#x)\n", what, status.raw());
			return;
		}
		lil_sleep(1);
		status = regs::read<PPS_STATUS>(mmio, controller);
	}
}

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
	    .backlight = get<PPS_CONTROL::BacklightEnable>(control),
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

template <Generation G>
    requires GenIn<G, regs::PTL>
void write_panel_delays(GpuImpl<G> *gpu, const PanelPowerConfig &config) {
	auto mmio = gpu->mmio();
	const auto &delays = config.delays;

	// Linux: intel_pps.c, pps_init_registers()
	regs::write<PPS_ON_DELAYS>(
	    mmio,
	    config.controller,
	    PPS_ON_DELAYS::PowerUp{delays.power_up},
	    PPS_ON_DELAYS::BacklightOn{delays.backlight_on}
	);
	regs::write<PPS_OFF_DELAYS>(
	    mmio,
	    config.controller,
	    PPS_OFF_DELAYS::PowerDown{delays.power_down},
	    PPS_OFF_DELAYS::BacklightOff{delays.backlight_off}
	);
	regs::modify<PPS_CONTROL>(
	    mmio,
	    config.controller,
	    PPS_CONTROL::PowerCycleDelay{
	        static_cast<uint8_t>(delays.power_cycle / power_cycle_unit + 1)
	    }
	);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void power_up_panel(GpuImpl<G> *gpu, const PanelPowerConfig &config) {
	auto mmio = gpu->mmio();
	auto controller = config.controller;

	// Linux: intel_pps.c, intel_pps_on_unlocked(), wait_panel_power_cycle() and wait_panel_on()
	wait_for_status(mmio, controller, "finish its power cycle", [](auto status) {
		return !get<PPS_STATUS::PanelPowerOn>(status)
		       && get<PPS_STATUS::SequenceProgress>(status) == PPS_STATUS::Sequence::None
		       && !get<PPS_STATUS::PowerCycleDelayActive>(status)
		       && get<PPS_STATUS::SequenceState>(status) == PPS_STATUS::state_off_idle;
	});
	regs::modify<PPS_CONTROL>(
	    mmio,
	    controller,
	    PPS_CONTROL::PowerStateTarget{config.target_on},
	    PPS_CONTROL::PowerDownOnReset{config.power_down_on_reset}
	);
	regs::posting_read<PPS_CONTROL>(mmio, controller);
	wait_for_status(mmio, controller, "power up", [](auto status) {
		return get<PPS_STATUS::PanelPowerOn>(status)
		       && get<PPS_STATUS::SequenceProgress>(status) == PPS_STATUS::Sequence::None
		       && get<PPS_STATUS::SequenceState>(status) == PPS_STATUS::state_on_idle;
	});
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void
enable_panel_backlight(GpuImpl<G> *gpu, regs::PanelController controller, uint32_t on_delay_us) {
	// Linux: intel_pps.c, intel_pps_backlight_on()
	lil_usleep(on_delay_us);
	regs::modify<PPS_CONTROL>(gpu->mmio(), controller, PPS_CONTROL::BacklightEnable{true});
	regs::posting_read<PPS_CONTROL>(gpu->mmio(), controller);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void
disable_panel_backlight(GpuImpl<G> *gpu, regs::PanelController controller, uint32_t off_delay_us) {
	// Linux: intel_pps.c, intel_pps_backlight_off()
	regs::modify<PPS_CONTROL>(gpu->mmio(), controller, PPS_CONTROL::BacklightEnable{false});
	regs::posting_read<PPS_CONTROL>(gpu->mmio(), controller);
	lil_usleep(off_delay_us);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void power_down_panel(GpuImpl<G> *gpu, regs::PanelController controller) {
	auto mmio = gpu->mmio();

	// Some panels stop working unless the VDD override goes off together with the power. Linux:
	// intel_pps.c, intel_pps_off_unlocked() and wait_panel_off()
	regs::modify<PPS_CONTROL>(
	    mmio,
	    controller,
	    PPS_CONTROL::PowerStateTarget{false},
	    PPS_CONTROL::PowerDownOnReset{false},
	    PPS_CONTROL::ForceVdd{false},
	    PPS_CONTROL::BacklightEnable{false}
	);
	regs::posting_read<PPS_CONTROL>(mmio, controller);
	wait_for_status(mmio, controller, "power down", [](auto status) {
		return !get<PPS_STATUS::PanelPowerOn>(status)
		       && get<PPS_STATUS::SequenceProgress>(status) == PPS_STATUS::Sequence::None;
	});
}

template void write_panel_delays(GpuImpl<Generation::PantherLake> *, const PanelPowerConfig &);
template void power_up_panel(GpuImpl<Generation::PantherLake> *, const PanelPowerConfig &);
template void
enable_panel_backlight(GpuImpl<Generation::PantherLake> *, regs::PanelController, uint32_t);
template void
disable_panel_backlight(GpuImpl<Generation::PantherLake> *, regs::PanelController, uint32_t);
template void power_down_panel(GpuImpl<Generation::PantherLake> *, regs::PanelController);

template <Generation G>
    requires GenIn<G, regs::PTL>
regs::PanelController active_panel_controller(regs::Mmio<G> mmio) {
	// Linux: intel_pps.c, pps_initial_setup()
	for (auto controller : regs::all<regs::PanelController, G>) {
		if (get<PPS_STATUS::PanelPowerOn>(regs::read<PPS_STATUS>(mmio, controller)))
			return controller;
	}
	for (auto controller : regs::all<regs::PanelController, G>) {
		if (get<PPS_CONTROL::ForceVdd>(regs::read<PPS_CONTROL>(mmio, controller)))
			return controller;
	}
	return regs::PanelController::First;
}

template regs::PanelController active_panel_controller(regs::Mmio<Generation::PantherLake>);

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
	    .backlight = true,
	    .delays = sequencer,
	};
}

} // namespace ptl
