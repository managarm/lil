#include <lil/imports.h>

#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::pch;

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_backlight(GpuImpl<G> *gpu, const BacklightConfig &config, uint32_t duty) {
	auto mmio = gpu->mmio();
	auto controller = config.controller;

	// The PWM is programmed while it is disabled. Linux: intel_backlight.c, cnp_enable_backlight()
	regs::modify<BXT_BLC_PWM_CTL>(mmio, controller, BXT_BLC_PWM_CTL::Enable{false});
	regs::write<BXT_BLC_PWM_FREQ>(mmio, controller, BXT_BLC_PWM_FREQ::Period{config.period});
	regs::write<BXT_BLC_PWM_DUTY>(mmio, controller, BXT_BLC_PWM_DUTY::DutyCycle{duty});
	regs::write<BXT_BLC_PWM_CTL>(mmio, controller, BXT_BLC_PWM_CTL::Polarity{config.polarity});
	regs::posting_read<BXT_BLC_PWM_CTL>(mmio, controller);
	regs::write<BXT_BLC_PWM_CTL>(
	    mmio,
	    controller,
	    BXT_BLC_PWM_CTL::Polarity{config.polarity},
	    BXT_BLC_PWM_CTL::Enable{config.pwm_enabled}
	);

	// Linux: intel_pps.c, intel_pps_backlight_on()
	regs::modify<PPS_CONTROL>(mmio, controller, PPS_CONTROL::BacklightEnable{config.enabled});
	regs::posting_read<PPS_CONTROL>(mmio, controller);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_backlight(GpuImpl<G> *gpu, regs::PanelController controller, uint32_t off_delay_us) {
	auto mmio = gpu->mmio();

	// Linux: intel_dp.c, intel_edp_backlight_off(); intel_pps.c, intel_pps_backlight_off();
	// intel_backlight.c, cnp_disable_backlight()
	regs::modify<PPS_CONTROL>(mmio, controller, PPS_CONTROL::BacklightEnable{false});
	regs::posting_read<PPS_CONTROL>(mmio, controller);
	lil_usleep(off_delay_us);
	regs::write<BXT_BLC_PWM_DUTY>(mmio, controller, BXT_BLC_PWM_DUTY::DutyCycle{0});
	regs::modify<BXT_BLC_PWM_CTL>(mmio, controller, BXT_BLC_PWM_CTL::Enable{false});
}

template void
enable_backlight(GpuImpl<Generation::PantherLake> *, const BacklightConfig &, uint32_t);
template void
disable_backlight(GpuImpl<Generation::PantherLake> *, regs::PanelController, uint32_t);

} // namespace ptl
