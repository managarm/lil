#pragma once

#include <lil/intel.h>
#include <stdint.h>

#include "src/dp-aux.hpp"

struct Gpu;

// DisplayPort link training as the DisplayPort specification describes it: clock recovery with
// training pattern 1, then channel equalization with training pattern 2 or 3. What the sink sees
// over the AUX channel is the same on every generation; only how the source sets its training
// pattern and drive settings differs, which a Port provides.
namespace dp_training {

enum class Pattern {
	Pattern1,
	Pattern2,
	Pattern3,
	Idle,
	// The link is not in training and carries pixels.
	Normal,
};

// The voltage swing and pre-emphasis levels, from 0 (0.4 V, 0 dB) to 3 (1.2 V, 9.5 dB).
struct Drive {
	uint8_t vswing;
	uint8_t preemph;
};

// The source side of a link.
struct Port {
	// The highest voltage swing level, and the highest pre-emphasis level at a voltage swing level.
	virtual uint8_t max_vswing() const = 0;
	virtual uint8_t max_preemph(uint8_t vswing) const = 0;

	// Sends the training pattern with the drive settings, which are within the limits above.
	virtual void set_training(Pattern pattern, Drive drive) = 0;

protected:
	~Port() = default;
};

struct Params {
	uint32_t lanes;
	// DPCD_REV and TRAINING_AUX_RD_INTERVAL of the sink, which set the waits between steps.
	uint8_t dpcd_rev;
	uint8_t training_aux_rd_interval;
	// Whether channel equalization uses training pattern 3, which HBR2 requires and the source and
	// sink must both support.
	bool tps3 = false;
};

// Trains the link of an enabled port, whose sink has its LINK_BW_SET (or LINK_RATE_SET) and
// LANE_COUNT_SET. After training, both sides have left training and the link carries pixels.
LilError train(Gpu *gpu, const dp_aux::Channel &aux, Port &port, const Params &params);

} // namespace dp_training
