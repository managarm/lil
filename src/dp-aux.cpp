#include <algorithm>
#include <lil/imports.h>

#include "src/base.hpp"
#include "src/dp-aux.hpp"
#include "src/dpcd.hpp"

namespace dp_aux {

namespace {

constexpr uint8_t set_power_d0 = 0x1;
constexpr uint8_t set_power_d3 = 0x2;

constexpr uint32_t ctl_send_busy = 1u << 31;
constexpr uint32_t ctl_done = 1u << 30;
constexpr uint32_t ctl_timeout_error = 1u << 28;
constexpr uint32_t ctl_receive_error = 1u << 25;
constexpr uint32_t ctl_message_size_shift = 20;
constexpr uint32_t ctl_message_size_mask = 0x1F;

// The most bytes in a message, including the header.
constexpr size_t max_message = 20;

// Request types of the header. I2C requests with MOT (middle of transaction) keep the I2C
// transaction open; an address-only request without it ends the transaction with a stop.
constexpr uint8_t request_i2c_write = 0x0;
constexpr uint8_t request_i2c_read = 0x1;
constexpr uint8_t request_i2c_mot = 0x4;
constexpr uint8_t request_native_write = 0x8;
constexpr uint8_t request_native_read = 0x9;

// Replies, in bits 5:4 of the first byte for the AUX channel and in bits 7:6 for I2C.
constexpr uint8_t reply_nack = 0b01;
constexpr uint8_t reply_defer = 0b10;

// Attempts of a message whose transfer times out or fails, and of a request that the sink defers.
constexpr int max_transfer_attempts = 5;
constexpr int max_request_attempts = 32;

// The I2C address of the EDID.
constexpr uint8_t ddc_address = 0x50;

volatile uint32_t *reg(Gpu *gpu, uint32_t offset) {
	return reinterpret_cast<volatile uint32_t *>(gpu->mmio_start + offset);
}

// Waits up to 10 ms for the channel to be idle.
bool wait_idle(volatile uint32_t *ctl) {
	for (int i = 0; i < 1000; i++) {
		if (!(*ctl & ctl_send_busy))
			return true;
		lil_usleep(10);
	}
	return false;
}

// Sends a message and receives the reply into rx, which takes up to max_message bytes.
LilError transfer(
    Gpu *gpu, const Channel &ch, const uint8_t *tx, size_t tx_size, uint8_t *rx, size_t *received
) {
	volatile uint32_t *ctl = reg(gpu, ch.ctl);
	volatile uint32_t *data = ctl + 1;

	if (!wait_idle(ctl))
		return LIL_TIMEOUT;

	for (int attempt = 0; attempt < max_transfer_attempts; attempt++) {
		for (size_t i = 0; i < tx_size; i += 4) {
			uint32_t word = 0;
			for (size_t j = 0; j < 4 && i + j < tx_size; j++)
				word |= uint32_t{tx[i + j]} << (24 - 8 * j);
			data[i / 4] = word;
		}

		*ctl = ctl_send_busy | ctl_done | ctl_timeout_error | ctl_receive_error
		       | (static_cast<uint32_t>(tx_size) << ctl_message_size_shift) | ch.ctl_bits;
		bool idle = wait_idle(ctl);
		uint32_t status = *ctl;
		// Clear the sticky status bits, without starting another transaction.
		*ctl = (status & ~ctl_send_busy) | ctl_done | ctl_timeout_error | ctl_receive_error;
		if (!idle)
			return LIL_TIMEOUT;

		// Timeouts happen when no sink is connected, and receive errors when it is slow to wake.
		if (status & (ctl_timeout_error | ctl_receive_error)) {
			lil_usleep(500);
			continue;
		}
		if (!(status & ctl_done))
			continue;

		size_t size = (status >> ctl_message_size_shift) & ctl_message_size_mask;
		if (size == 0 || size > max_message)
			continue;

		for (size_t i = 0; i < size; i += 4) {
			uint32_t word = data[i / 4];
			for (size_t j = 0; j < 4 && i + j < size; j++)
				rx[i + j] = static_cast<uint8_t>(word >> (24 - 8 * j));
		}
		*received = size;
		return LIL_SUCCESS;
	}

	return LIL_TIMEOUT;
}

// Sends a request of len bytes, retrying while the sink defers it; a len of 0 makes an address-only
// I2C request. Reads store the data bytes in rx_data and their count in rx_len, which may be fewer
// than len for I2C. A NACK fails the request with LIL_TIMEOUT, as the sink did not take it.
LilError request(
    Gpu *gpu,
    const Channel &ch,
    uint8_t type,
    uint32_t address,
    const uint8_t *tx_data,
    size_t len,
    uint8_t *rx_data = nullptr,
    size_t *rx_len = nullptr
) {
	lil_assert(len <= max_payload);
	bool i2c = !(type & request_native_write);
	bool read = type & request_i2c_read;

	uint8_t tx[max_message] = {};
	tx[0] = static_cast<uint8_t>((type << 4) | ((address >> 16) & 0xF));
	tx[1] = static_cast<uint8_t>(address >> 8);
	tx[2] = static_cast<uint8_t>(address);
	size_t tx_size = 3;
	if (len) {
		tx[3] = static_cast<uint8_t>(len - 1);
		tx_size = 4;
		if (!read) {
			memcpy(tx + 4, tx_data, len);
			tx_size += len;
		}
	}

	for (int attempt = 0; attempt < max_request_attempts; attempt++) {
		uint8_t rx[max_message] = {};
		size_t received = 0;
		if (auto err = transfer(gpu, ch, tx, tx_size, rx, &received); err != LIL_SUCCESS)
			return err;

		uint8_t native_reply = (rx[0] >> 4) & 0x3;
		uint8_t i2c_reply = (rx[0] >> 6) & 0x3;
		if (native_reply == reply_defer || (i2c && i2c_reply == reply_defer)) {
			lil_usleep(500);
			continue;
		}
		if (native_reply == reply_nack || (i2c && i2c_reply == reply_nack))
			return LIL_TIMEOUT;

		if (read && len) {
			size_t count = std::min(received - 1, len);
			memcpy(rx_data, rx + 1, count);
			*rx_len = count;
		}
		return LIL_SUCCESS;
	}

	return LIL_TIMEOUT;
}

} // namespace

LilError native_read(Gpu *gpu, const Channel &ch, uint32_t address, void *buf, size_t len) {
	auto out = static_cast<uint8_t *>(buf);
	for (size_t off = 0; off < len;) {
		size_t chunk = std::min(len - off, max_payload);
		size_t got = 0;
		auto err =
		    request(gpu, ch, request_native_read, address + off, nullptr, chunk, out + off, &got);
		if (err != LIL_SUCCESS)
			return err;
		// Native reads return every byte that was asked for.
		if (got != chunk)
			return LIL_TIMEOUT;
		off += got;
	}
	return LIL_SUCCESS;
}

LilError native_write(Gpu *gpu, const Channel &ch, uint32_t address, const void *buf, size_t len) {
	auto in = static_cast<const uint8_t *>(buf);
	for (size_t off = 0; off < len;) {
		size_t chunk = std::min(len - off, max_payload);
		if (auto err = request(gpu, ch, request_native_write, address + off, in + off, chunk);
		    err != LIL_SUCCESS)
			return err;
		off += chunk;
	}
	return LIL_SUCCESS;
}

LilError i2c_read(Gpu *gpu, const Channel &ch, uint8_t address, void *buf, size_t len) {
	auto out = static_cast<uint8_t *>(buf);
	int empty_replies = 0;
	for (size_t off = 0; off < len;) {
		size_t chunk = std::min(len - off, max_payload);
		size_t got = 0;
		auto err = request(
		    gpu, ch, request_i2c_read | request_i2c_mot, address, nullptr, chunk, out + off, &got
		);
		if (err != LIL_SUCCESS)
			return err;
		// The sink may return fewer bytes than asked for; the rest follows in the next request.
		if (!got && ++empty_replies == max_request_attempts)
			return LIL_TIMEOUT;
		off += got;
	}
	return request(gpu, ch, request_i2c_read, address, nullptr, 0);
}

LilError i2c_write(Gpu *gpu, const Channel &ch, uint8_t address, const void *buf, size_t len) {
	auto in = static_cast<const uint8_t *>(buf);
	for (size_t off = 0; off < len;) {
		size_t chunk = std::min(len - off, max_payload);
		if (auto err =
		        request(gpu, ch, request_i2c_write | request_i2c_mot, address, in + off, chunk);
		    err != LIL_SUCCESS)
			return err;
		off += chunk;
	}
	return request(gpu, ch, request_i2c_write, address, nullptr, 0);
}

// Blocks from 2 up would need the E-DDC segment pointer, written in the same I2C transaction as
// the offset.
LilError read_edid_block(Gpu *gpu, const Channel &ch, uint8_t block, void *buf) {
	if (block >= 2)
		return LIL_UNSUPPORTED;

	uint8_t offset = block * 128;
	if (auto err = i2c_write(gpu, ch, ddc_address, &offset, 1); err != LIL_SUCCESS)
		return err;
	return i2c_read(gpu, ch, ddc_address, buf, 128);
}

// SET_POWER only exists from DPCD 1.1 on; older sinks NACK it, which is ignored. A sink can need
// up to 1 ms to wake up and answer.
void set_sink_power(Gpu *gpu, const Channel &ch, bool on) {
	uint8_t state = on ? set_power_d0 : set_power_d3;
	for (int attempt = 0; attempt < 3; attempt++) {
		if (native_write(gpu, ch, SET_POWER, &state, 1) == LIL_SUCCESS || !on)
			return;
		lil_sleep(1);
	}
}

} // namespace dp_aux
