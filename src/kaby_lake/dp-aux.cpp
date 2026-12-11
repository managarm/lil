#include <lil/imports.h>
#include <lil/intel.h>

#include "src/base.hpp"
#include "src/dp-aux.hpp"
#include "src/gmbus.hpp"
#include "src/kaby_lake/dp-aux.hpp"
#include "src/regs.hpp"

namespace {

// SKL and up derive the AUX clock divider themselves.
dp_aux::Channel channel(LilConnector *con) {
	return {
	    .ctl = DDI_AUX_CTL(con->aux_ch),
	    .ctl_bits = DDI_AUX_CTL_TIMEOUT_VAL_MAX | DDI_AUX_CTL_SKL_FW_SYNC_PULSE(32)
	                | DDI_AUX_CTL_SKL_SYNC_PULSE(32),
	};
}

} // namespace

namespace kbl::dp::aux {

LilError i2c_read(Gpu *gpu, LilConnector *con, uint16_t addr, uint8_t len, uint8_t *buf) {
	return dp_aux::i2c_read(gpu, channel(con), static_cast<uint8_t>(addr), buf, len);
}

LilError i2c_write(Gpu *gpu, LilConnector *con, uint16_t addr, uint8_t len, uint8_t *buf) {
	return dp_aux::i2c_write(gpu, channel(con), static_cast<uint8_t>(addr), buf, len);
}

uint8_t native_read(Gpu *gpu, LilConnector *con, uint16_t addr) {
	uint8_t value = 0;
	dp_aux::native_read(gpu, channel(con), addr, &value, 1);
	return value;
}

void native_readn(Gpu *gpu, LilConnector *con, uint16_t addr, size_t n, void *buf) {
	dp_aux::native_read(gpu, channel(con), addr, buf, n);
}

void native_write(Gpu *gpu, LilConnector *con, uint16_t addr, uint8_t v) {
	dp_aux::native_write(gpu, channel(con), addr, &v, 1);
}

void native_writen(Gpu *gpu, LilConnector *con, uint16_t addr, size_t n, void *buf) {
	dp_aux::native_write(gpu, channel(con), addr, buf, n);
}

void read_edid(Gpu *gpu, LilConnector *con, DisplayData *buf) {
	dp_aux::read_edid_block(gpu, channel(con), 0, buf);
}

#define DP_DUAL_MODE_ADDR 0x40

bool dual_mode_read(Gpu *gpu, LilConnector *con, uint8_t offset, void *buffer, size_t size) {
	if (gmbus::read(gpu, con, DP_DUAL_MODE_ADDR, offset, size, (uint8_t *)(buffer))
	    != LilError::LIL_SUCCESS)
		return false;

	return true;
}

} // namespace kbl::dp::aux
