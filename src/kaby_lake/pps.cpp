#include <lil/imports.h>
#include <lil/intel.h>

#include "src/base.hpp"
#include "src/kaby_lake/pps.hpp"
#include "src/regs.hpp"

namespace kbl::pps {

void init(Gpu *gpu, LilConnector *con) {
	LilEncoderEdp *edp = &con->encoder->edp;

	uint32_t ref_div = gpu->ref_clock_freq / 10_kHz;
	REG(PP_OFF_DELAYS) = (edp->t10 << 16) | (REG(PP_OFF_DELAYS) & 0xE000E000);
	REG(PP_DIVISOR) = (edp->t11_12 & 0xFF) | (((ref_div >> 1) - 1) << 8);
	REG(PP_CONTROL) |= PP_CONTROL_RESET;
}

} // namespace kbl::pps
