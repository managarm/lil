#include <lil/imports.h>

#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::pch;

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_backlight_pwm(GpuImpl<G> *gpu, const BacklightConfig &config, uint32_t duty) {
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
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_backlight_pwm(GpuImpl<G> *gpu, regs::PanelController controller) {
	auto mmio = gpu->mmio();

	// Linux: intel_backlight.c, cnp_disable_backlight()
	regs::write<BXT_BLC_PWM_DUTY>(mmio, controller, BXT_BLC_PWM_DUTY::DutyCycle{0});
	regs::modify<BXT_BLC_PWM_CTL>(mmio, controller, BXT_BLC_PWM_CTL::Enable{false});
}

template void
enable_backlight_pwm(GpuImpl<Generation::PantherLake> *, const BacklightConfig &, uint32_t);
template void disable_backlight_pwm(GpuImpl<Generation::PantherLake> *, regs::PanelController);

} // namespace ptl
