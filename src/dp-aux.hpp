#pragma once

#include <lil/intel.h>
#include <stddef.h>
#include <stdint.h>

struct Gpu;

// DisplayPort AUX channel transactions, which every generation from SNB to KBL performs the same
// way through its own registers: a control register, followed by five data registers holding up
// to 20 bytes in big-endian order. The busy, done, timeout, receive error and message size bits of
// the control register are also the same.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.8.2 DP_AUX_CTL and 3.8.3 DP_AUX_DATA, pp. 89-91
namespace dp_aux {

struct Channel {
	// The MMIO offset of the control register.
	uint32_t ctl;
	// The generation's bits of the control register for every transaction: the timeout, the
	// precharge or sync pulses, and the clock divider.
	uint32_t ctl_bits;
};

// The most bytes a native or I2C-over-AUX transaction moves.
constexpr size_t max_payload = 16;

// Reads or writes len bytes of the sink's DPCD at address.
LilError native_read(Gpu *gpu, const Channel &ch, uint32_t address, void *buf, size_t len);
LilError native_write(Gpu *gpu, const Channel &ch, uint32_t address, const void *buf, size_t len);

// Reads or writes len bytes from the I2C device at the 7-bit address over the AUX channel, in one
// I2C transaction.
LilError i2c_read(Gpu *gpu, const Channel &ch, uint8_t address, void *buf, size_t len);
LilError i2c_write(Gpu *gpu, const Channel &ch, uint8_t address, const void *buf, size_t len);

// Wakes the sink up to D0, or puts it into D3.
void set_sink_power(Gpu *gpu, const Channel &ch, bool on);

// Reads the 128 byte EDID block from the sink's DDC.
LilError read_edid_block(Gpu *gpu, const Channel &ch, uint8_t block, void *buf);

} // namespace dp_aux
