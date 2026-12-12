#include <algorithm>
#include <lil/imports.h>

#include "src/dp-link-training.hpp"
#include "src/dpcd.hpp"

namespace dp_training {

namespace {

// TRAINING_PATTERN_SET values, and the bit that turns scrambling off, as it is during training.
constexpr uint8_t sink_pattern_disable = 0x00;
constexpr uint8_t sink_pattern_1 = 0x01;
constexpr uint8_t sink_pattern_2 = 0x02;
constexpr uint8_t sink_pattern_3 = 0x03;
constexpr uint8_t scrambling_disable = 0x20;

// The status bits of each lane in LANE0_1_STATUS and LANE2_3_STATUS, and of all lanes in
// LANE_ALIGN_STATUS_UPDATED.
constexpr uint8_t lane_cr_done = 0x1;
constexpr uint8_t lane_channel_eq_done = 0x2;
constexpr uint8_t lane_symbol_locked = 0x4;
constexpr uint8_t interlane_align_done = 0x1;

// TRAINING_AUX_RD_INTERVAL counts 4 ms in its low 7 bits.
constexpr uint8_t aux_rd_interval_mask = 0x7F;

// How often clock recovery tries one voltage swing level and in total, and how often channel
// equalization tries.
constexpr int max_same_vswing_attempts = 5;
constexpr int max_cr_attempts = 32;
constexpr int max_eq_attempts = 5;

// LANE0_1_STATUS to ADJUST_REQUEST_LANE2_3.
struct LinkStatus {
	uint8_t lanes[2];
	uint8_t align;
	uint8_t sink_status;
	uint8_t adjust[2];
};

// The 4 bits of a lane in LANE0_1_STATUS/LANE2_3_STATUS or ADJUST_REQUEST_LANE0_1/_2_3.
uint8_t lane_bits(const uint8_t *bytes, uint32_t lane) {
	return (bytes[lane / 2] >> (4 * (lane % 2))) & 0xF;
}

bool lanes_have(const uint8_t *status, uint32_t lanes, uint8_t bits) {
	for (uint32_t lane = 0; lane < lanes; lane++) {
		if ((lane_bits(status, lane) & bits) != bits)
			return false;
	}
	return true;
}

struct Trainer {
	Gpu *gpu;
	const dp_aux::Channel &aux;
	Port &port;
	const Params &params;

	// The highest drive settings that any lane asks for, which hold the voltage swing in bits 1:0
	// and the pre-emphasis in bits 3:2 of each lane's 4 bits, limited to what the port supports.
	Drive requested_drive(const uint8_t *adjust) const {
		Drive drive = {};
		for (uint32_t lane = 0; lane < params.lanes; lane++) {
			uint8_t request = lane_bits(adjust, lane);
			drive.vswing = std::max<uint8_t>(drive.vswing, request & 0x3);
			drive.preemph = std::max<uint8_t>(drive.preemph, (request >> 2) & 0x3);
		}
		drive.vswing = std::min(drive.vswing, port.max_vswing());
		drive.preemph = std::min(drive.preemph, port.max_preemph(drive.vswing));
		return drive;
	}

	// TRAINING_LANEx_SET for the drive settings, with the flags that tell the sink not to ask for
	// more.
	uint8_t lane_set(Drive drive) const {
		uint8_t value = drive.vswing | (drive.preemph << TRAINING_PREEMPHASIS_SHIFT);
		if (drive.vswing == port.max_vswing())
			value |= TRAINING_MAX_SWING_REACHED;
		if (drive.preemph == port.max_preemph(drive.vswing))
			value |= TRAINING_MAX_PREEMPHASIS_REACHED;
		return value;
	}

	// Sets the training pattern and the drive settings on the port, and the same on the sink, as
	// TRAINING_PATTERN_SET followed by TRAINING_LANEx_SET.
	LilError set_training(Pattern pattern, uint8_t sink_pattern, Drive drive) {
		port.set_training(pattern, drive);

		uint8_t training[1 + 4] = {static_cast<uint8_t>(sink_pattern | scrambling_disable)};
		for (uint32_t lane = 0; lane < params.lanes; lane++)
			training[1 + lane] = lane_set(drive);
		return dp_aux::native_write(gpu, aux, TRAINING_PATTERN_SET, training, 1 + params.lanes);
	}

	LilError read_status(LinkStatus *status) {
		return dp_aux::native_read(gpu, aux, DP_LANE0_1_STATUS, status, sizeof(*status));
	}

	// The waits before reading the lane status, as Linux has them: clock recovery waits 100 us,
	// or TRAINING_AUX_RD_INTERVAL before DPCD 1.4; channel equalization waits the interval, or
	// 400 us if it is 0.
	uint32_t cr_delay_us() const {
		uint32_t interval = params.training_aux_rd_interval & aux_rd_interval_mask;
		if (!interval || params.dpcd_rev >= DPCD_REV_14)
			return 100;
		return interval * 4000;
	}

	uint32_t eq_delay_us() const {
		uint32_t interval = params.training_aux_rd_interval & aux_rd_interval_mask;
		return interval ? interval * 4000 : 400;
	}

	// Clock recovery with training pattern 1: raise the drive settings as the sink asks, until
	// every lane has recovered the clock.
	LilError clock_recovery(Drive *drive) {
		*drive = {};
		if (auto err = set_training(Pattern::Pattern1, sink_pattern_1, *drive); err != LIL_SUCCESS)
			return err;

		int same_vswing = 0;
		for (int attempt = 0; attempt < max_cr_attempts; attempt++) {
			lil_usleep(cr_delay_us());
			LinkStatus status;
			if (auto err = read_status(&status); err != LIL_SUCCESS)
				return err;
			if (lanes_have(status.lanes, params.lanes, lane_cr_done))
				return LIL_SUCCESS;

			Drive next = requested_drive(status.adjust);
			if (next.vswing == drive->vswing) {
				if (drive->vswing == port.max_vswing() || ++same_vswing == max_same_vswing_attempts)
					break;
			} else {
				same_vswing = 0;
			}
			*drive = next;
			if (auto err = set_training(Pattern::Pattern1, sink_pattern_1, *drive);
			    err != LIL_SUCCESS)
				return err;
		}

		lil_log(ERROR, "dp: clock recovery failed\n");
		return LIL_TIMEOUT;
	}

	// Channel equalization with training pattern 2 or 3: adjust the drive settings as the sink
	// asks, until every lane is equalized and symbol locked and the lanes are aligned.
	LilError channel_equalization(Drive drive) {
		auto pattern = params.tps3 ? Pattern::Pattern3 : Pattern::Pattern2;
		uint8_t sink_pattern = params.tps3 ? sink_pattern_3 : sink_pattern_2;

		for (int attempt = 0; attempt < max_eq_attempts; attempt++) {
			if (auto err = set_training(pattern, sink_pattern, drive); err != LIL_SUCCESS)
				return err;

			lil_usleep(eq_delay_us());
			LinkStatus status;
			if (auto err = read_status(&status); err != LIL_SUCCESS)
				return err;
			if (!lanes_have(status.lanes, params.lanes, lane_cr_done))
				break;
			if (lanes_have(status.lanes, params.lanes, lane_channel_eq_done | lane_symbol_locked)
			    && (status.align & interlane_align_done))
				return LIL_SUCCESS;

			drive = requested_drive(status.adjust);
		}

		lil_log(ERROR, "dp: channel equalization failed\n");
		return LIL_TIMEOUT;
	}
};

} // namespace

LilError train(Gpu *gpu, const dp_aux::Channel &aux, Port &port, const Params &params) {
	lil_assert(params.lanes == 1 || params.lanes == 2 || params.lanes == 4);
	Trainer trainer{.gpu = gpu, .aux = aux, .port = port, .params = params};

	Drive drive;
	if (auto err = trainer.clock_recovery(&drive); err != LIL_SUCCESS)
		return err;
	if (auto err = trainer.channel_equalization(drive); err != LIL_SUCCESS)
		return err;

	port.set_training(Pattern::Normal, drive);
	uint8_t pattern = sink_pattern_disable;
	return dp_aux::native_write(gpu, aux, TRAINING_PATTERN_SET, &pattern, 1);
}

} // namespace dp_training
