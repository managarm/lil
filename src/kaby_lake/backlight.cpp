#include <lil/imports.h>
#include <lil/intel.h>

#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/base.hpp"
#include "src/kaby_lake/backlight.hpp"
#include "src/regs.hpp"

namespace kbl::backlight {

void setup(Gpu *gpu, LilConnector *con) {
	if (con->type != EDP)
		return;

	// We don't need to do any setup for GLK
	if (gpu->is(regs::GLK))
		return;

	LilEncoderEdp *edp = &con->encoder->edp;
	if (edp->backlight_control_method_type != 2 || edp->backlight_inverter_type != 2)
		return;

	Hertz<Prefix::None, uint16_t> pwm_freq{edp->pwm_inv_freq};
	uint32_t backlight_level = (gpu->ref_clock_freq / pwm_freq) >> 4;

	if (backlight_level < 100) {
		backlight_level = 100;
	}

	uint32_t backlight_val =
	    (backlight_level << 16) | (backlight_level * edp->initial_brightness / 0xFF);
	REG(BLC_PWM_DATA) = backlight_val;
	REG(SBLC_PWM_CTL2) = backlight_val;
	uint32_t sblc_pwm_ctl1 = REG(SBLC_PWM_CTL1);

	if (edp->backlight_inverter_polarity) {
		sblc_pwm_ctl1 |= 0x20000000;
	} else {
		sblc_pwm_ctl1 &= ~0x20000000;
	}

	REG(SBLC_PWM_CTL1) = sblc_pwm_ctl1;
}

void enable(Gpu *gpu, LilConnector *con) {
	if (con->type != EDP)
		return;

	LilCrtc *crtc = con->crtc;
	LilEncoder *enc = con->encoder;

	if (enc->edp.t8 > enc->edp.pwm_on_to_backlight_enable) {
		lil_usleep(100 * (enc->edp.t8 - enc->edp.pwm_on_to_backlight_enable));
	}

	if (gpu->is(regs::GLK)) {
		// The native PWM runs off the 19.2 MHz reference and is then enabled through the PPS
		const LilEncoderEdp *edp = &enc->edp;
		uint32_t pwm_freq = edp->pwm_inv_freq ? edp->pwm_inv_freq : 200;
		uint32_t freq = (19200000u + pwm_freq / 2) / pwm_freq;
		uint32_t duty = freq * edp->initial_brightness / 0xFF;

		regs::Mmio<regs::Generation::GeminiLake> mmio{gpu->mmio_start};
		constexpr auto panel = regs::PanelController::First;

		regs::write<regs::pch::BXT_BLC_PWM_FREQ>(
		    mmio, panel, regs::pch::BXT_BLC_PWM_FREQ::Period{freq}
		);
		regs::write<regs::pch::BXT_BLC_PWM_DUTY>(
		    mmio, panel, regs::pch::BXT_BLC_PWM_DUTY::DutyCycle{duty}
		);
		regs::write<regs::pch::BXT_BLC_PWM_CTL>(
		    mmio,
		    panel,
		    regs::pch::BXT_BLC_PWM_CTL::Polarity{edp->backlight_inverter_polarity != 0},
		    regs::pch::BXT_BLC_PWM_CTL::Enable{true}
		);

		// Let the PWM come up before the backlight is enabled through the PPS
		lil_usleep(1000000 / pwm_freq + 100 * edp->pwm_on_to_backlight_enable);

		regs::modify<regs::pch::PPS_CONTROL>(
		    mmio, panel, regs::pch::PPS_CONTROL::BacklightEnable{true}
		);
	} else if (enc->edp.backlight_control_method_type == 2) {
		uint32_t blc_pwm_pipe = 0;

		if (crtc->pipe_id == 1) {
			blc_pwm_pipe = 0x20000000;
		} else if (crtc->pipe_id == 2) {
			blc_pwm_pipe = 0x40000000;
		}

		REG(BLC_PWM_CTL) = (REG(BLC_PWM_CTL) & 0x9FFFFFFF) | blc_pwm_pipe;
		REG(BLC_PWM_CTL) |= BLC_PWM_CTL_PWM_ENABLE;
		REG(SBLC_PWM_CTL1) |= SBLC_PWM_CTL1_PWM_PCH_ENABLE;

		lil_usleep(1000000 / enc->edp.pwm_inv_freq + 100 * enc->edp.pwm_on_to_backlight_enable);

		REG(PP_CONTROL) |= PP_CONTROL_BACKLIGHT;
	}
}

} // namespace kbl::backlight
