#include <lil/imports.h>
#include <lil/intel.h>

#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/base.hpp"
#include "src/kaby_lake/pps.hpp"
#include "src/regs.hpp"

namespace kbl::pps {

void init(Gpu *gpu, LilConnector *con) {
	LilEncoderEdp *edp = &con->encoder->edp;

	if (gpu->is(regs::GLK)) {
		// BXT/GLK have no PP_DIVISOR
		regs::Mmio<regs::Generation::GeminiLake> mmio{gpu->mmio_start};
		constexpr auto panel = regs::PanelController::First;

		regs::write<regs::pch::PPS_ON_DELAYS>(
		    mmio,
		    panel,
		    regs::pch::PPS_ON_DELAYS::PowerUp{static_cast<uint16_t>(edp->t1_t3)},
		    regs::pch::PPS_ON_DELAYS::BacklightOn{1}
		);
		regs::write<regs::pch::PPS_OFF_DELAYS>(
		    mmio,
		    panel,
		    regs::pch::PPS_OFF_DELAYS::PowerDown{static_cast<uint16_t>(edp->t10)},
		    regs::pch::PPS_OFF_DELAYS::BacklightOff{1}
		);
		regs::modify<regs::pch::PPS_CONTROL>(
		    mmio, panel, regs::pch::PPS_CONTROL::PowerCycleDelay{static_cast<uint8_t>(edp->t11_12)}
		);
		regs::modify<regs::pch::PPS_CONTROL>(
		    mmio, panel, regs::pch::PPS_CONTROL::PowerDownOnReset{true}
		);
	} else {
		uint32_t ref_div = gpu->ref_clock_freq / 10_kHz;
		REG(PP_OFF_DELAYS) = (edp->t10 << 16) | (REG(PP_OFF_DELAYS) & 0xE000E000);
		REG(PP_DIVISOR) = (edp->t11_12 & 0xFF) | (((ref_div >> 1) - 1) << 8);
		REG(PP_CONTROL) |= PP_CONTROL_RESET;
	}
}

void power_on(Gpu *gpu, LilConnector *con) {
	(void)con;

	regs::Mmio<regs::Generation::GeminiLake> mmio{gpu->mmio_start};
	constexpr auto panel = regs::PanelController::First;

	regs::modify<regs::pch::PPS_CONTROL>(
	    mmio,
	    panel,
	    regs::pch::PPS_CONTROL::PowerStateTarget{true},
	    regs::pch::PPS_CONTROL::PowerDownOnReset{true},
	    regs::pch::PPS_CONTROL::ForceVdd{true}
	);
	(void)regs::wait<regs::pch::PPS_STATUS>(
	    mmio, panel, regs::pch::PPS_STATUS::PanelPowerOn{true}, 500000
	);
	lil_log(
	    VERBOSE,
	    "glk: PPS PP_STATUS=0x%08x PP_CONTROL=0x%08x\n",
	    regs::read<regs::pch::PPS_STATUS>(mmio, panel).raw(),
	    regs::read<regs::pch::PPS_CONTROL>(mmio, panel).raw()
	);
}

} // namespace kbl::pps
