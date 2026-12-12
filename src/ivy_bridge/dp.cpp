#include <algorithm>
#include <lil/imports.h>

#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/base.hpp"
#include "src/dpcd.hpp"
#include "src/edid.hpp"
#include "src/gpu.hpp"
#include "src/ivy_bridge/digital-port.hpp"
#include "src/ivy_bridge/dp.hpp"
#include "src/ivy_bridge/ivb.hpp"

namespace ivb::dp {

namespace {

// DP_AUX_CTL of port B; those of ports C and D follow 0x100 apart.
constexpr uint32_t aux_ctl_base = 0xE4110;

// The 400 us timeout and 10 us precharge, both the defaults.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.8.2 DP_AUX_CTL, pp. 89-90
constexpr uint32_t aux_timeout_400us = 0b00u << 26;
constexpr uint32_t aux_precharge_10us = 5u << 16;

// The rawclk of CPT, for when RAWCLK_FREQ was left at 0.
constexpr Hertz<Prefix::Kilo> cpt_rawclk = 125_MHz;

// The ports carry 1, 2 or 4 lanes at 1.62 or 2.7 Gbps, i.e. symbol clocks of 162 and 270 MHz.
constexpr Hertz<Prefix::Kilo> link_clocks[] = {162_MHz, 270_MHz};
constexpr uint32_t lane_counts[] = {1, 2, 4};

// The modes reported per connector, as many as managarm looks at.
constexpr size_t max_modes = 4;

// Modes are reported if they fit at 18 bpp, as modesets fall back from 8 to 6 bpc where the link
// is too slow.
constexpr uint32_t min_bpp = 18;

// LINK_BW_SET and MAX_LINK_RATE count the link rate in 0.27 Gbps, i.e. the symbol clock in 27 MHz.
constexpr Hertz<Prefix::Kilo> link_rate_unit = 27_MHz;

// DPCD fields that src/dpcd.hpp does not name.
constexpr uint32_t dpcd_downspread_ctrl = 0x107;
constexpr uint8_t channel_coding_8b10b = 0x01;
constexpr uint8_t lane_count_enhanced_framing = 0x80;
constexpr uint8_t training_pattern_disable = 0x00;
constexpr uint8_t training_pattern_1 = 0x01;
constexpr uint8_t training_pattern_2 = 0x02;
constexpr uint8_t scrambling_disable = 0x20;
constexpr uint8_t lane_cr_done = 0x1;
constexpr uint8_t lane_channel_eq_done = 0x2;
constexpr uint8_t lane_symbol_locked = 0x4;
constexpr uint8_t interlane_align_done = 0x1;
constexpr uint8_t set_power_d0 = 0x1;
constexpr uint8_t set_power_d3 = 0x2;

// The highest voltage swing level, and how often clock recovery tries one level and in total.
constexpr uint8_t max_vswing = 3;
constexpr int max_same_vswing_attempts = 5;
constexpr int max_cr_attempts = 32;
constexpr int max_eq_attempts = 5;

// The highest pre-emphasis level that the port supports at a voltage swing level, as their sum
// is at most 3 (1.2 V with no pre-emphasis, 0.4 V with 9.5 dB).
uint8_t max_preemph(uint8_t vswing) { return max_vswing - vswing; }

struct Drive {
	uint8_t vswing;
	uint8_t preemph;
};

// The 4 status bits of a lane in LANE0_1_STATUS and LANE2_3_STATUS.
uint8_t lane_status(const uint8_t *status, uint32_t lane) {
	return (status[lane / 2] >> (4 * (lane % 2))) & 0xF;
}

bool lanes_have(const uint8_t *status, uint32_t lanes, uint8_t bits) {
	for (uint32_t lane = 0; lane < lanes; lane++) {
		if ((lane_status(status, lane) & bits) != bits)
			return false;
	}
	return true;
}

// The highest drive settings that any lane asks for in ADJUST_REQUEST_LANE0_1 and _2_3, which
// hold the voltage swing in bits 1:0 and the pre-emphasis in bits 3:2 of each lane's 4 bits,
// limited to what the port supports.
Drive requested_drive(const uint8_t *adjust, uint32_t lanes) {
	Drive drive = {};
	for (uint32_t lane = 0; lane < lanes; lane++) {
		uint8_t request = lane_status(adjust, lane);
		drive.vswing = std::max<uint8_t>(drive.vswing, request & 0x3);
		drive.preemph = std::max<uint8_t>(drive.preemph, (request >> 2) & 0x3);
	}
	drive.preemph = std::min(drive.preemph, max_preemph(drive.vswing));
	return drive;
}

// TRAINING_LANEx_SET for the drive settings, with the flags that tell the sink not to ask for
// more.
uint8_t lane_set(Drive drive) {
	uint8_t value = drive.vswing | (drive.preemph << TRAINING_PREEMPHASIS_SHIFT);
	if (drive.vswing == max_vswing)
		value |= TRAINING_MAX_SWING_REACHED;
	if (drive.preemph == max_preemph(drive.vswing))
		value |= TRAINING_MAX_PREEMPHASIS_REACHED;
	return value;
}

using regs::pch::DP_CTL;

DP_CTL::Width port_width(uint32_t lanes) {
	switch (lanes) {
		case 1:
			return DP_CTL::Width::X1;
		case 2:
			return DP_CTL::Width::X2;
		case 4:
			return DP_CTL::Width::X4;
	}
	lil_panic("dp: invalid lane count");
}

// Sets the training pattern and the drive settings on the port, and the same on the sink, as
// TRAINING_PATTERN_SET followed by TRAINING_LANEx_SET.
template <Generation G>
LilError set_training(
    GpuImpl<G> *gpu,
    LilConnector *connector,
    const dp_aux::Channel &aux,
    const Link &link,
    DP_CTL::TrainingPattern pattern,
    uint8_t sink_pattern,
    Drive drive
) {
	regs::modify<DP_CTL>(
	    gpu->mmio(),
	    ivb::digital_port(connector),
	    DP_CTL::LinkTraining{pattern},
	    DP_CTL::VoltageSwingLevel{static_cast<DP_CTL::VoltageSwing>(drive.vswing)},
	    DP_CTL::PreEmphasisLevel{static_cast<DP_CTL::PreEmphasis>(drive.preemph)}
	);
	regs::posting_read<DP_CTL>(gpu->mmio(), ivb::digital_port(connector));

	uint8_t training[1 + 4] = {sink_pattern};
	for (uint32_t lane = 0; lane < link.lanes; lane++)
		training[1 + lane] = lane_set(drive);
	return dp_aux::native_write(gpu, aux, TRAINING_PATTERN_SET, training, 1 + link.lanes);
}

// LANE0_1_STATUS to ADJUST_REQUEST_LANE2_3.
struct LinkStatus {
	uint8_t lanes[2];
	uint8_t align;
	uint8_t sink_status;
	uint8_t adjust[2];
};

LilError read_link_status(Gpu *gpu, const dp_aux::Channel &aux, LinkStatus *status) {
	return dp_aux::native_read(gpu, aux, DP_LANE0_1_STATUS, status, sizeof(*status));
}

// Clock recovery with training pattern 1: raise the drive settings as the sink asks, until every
// lane has recovered the clock.
template <Generation G>
LilError clock_recovery(
    GpuImpl<G> *gpu,
    LilConnector *connector,
    const dp_aux::Channel &aux,
    const Link &link,
    Drive *drive
) {
	*drive = {};
	auto err = set_training(
	    gpu,
	    connector,
	    aux,
	    link,
	    DP_CTL::TrainingPattern::Pattern1,
	    training_pattern_1 | scrambling_disable,
	    *drive
	);
	if (err != LIL_SUCCESS)
		return err;

	int same_vswing = 0;
	for (int attempt = 0; attempt < max_cr_attempts; attempt++) {
		lil_usleep(100);
		LinkStatus status;
		if (auto err = read_link_status(gpu, aux, &status); err != LIL_SUCCESS)
			return err;
		if (lanes_have(status.lanes, link.lanes, lane_cr_done))
			return LIL_SUCCESS;

		Drive next = requested_drive(status.adjust, link.lanes);
		if (next.vswing == drive->vswing) {
			if (drive->vswing == max_vswing || ++same_vswing == max_same_vswing_attempts)
				break;
		} else {
			same_vswing = 0;
		}
		*drive = next;
		err = set_training(
		    gpu,
		    connector,
		    aux,
		    link,
		    DP_CTL::TrainingPattern::Pattern1,
		    training_pattern_1 | scrambling_disable,
		    *drive
		);
		if (err != LIL_SUCCESS)
			return err;
	}

	lil_log(ERROR, "dp: clock recovery failed on connector %u\n", connector->id);
	return LIL_TIMEOUT;
}

// Channel equalization with training pattern 2: adjust the drive settings as the sink asks, until
// every lane is equalized and symbol locked and the lanes are aligned.
template <Generation G>
LilError channel_equalization(
    GpuImpl<G> *gpu,
    LilConnector *connector,
    const dp_aux::Channel &aux,
    const Link &link,
    const SinkCaps &caps,
    Drive drive
) {
	// TRAINING_AUX_RD_INTERVAL counts 4 ms; 0 means 400 us.
	uint32_t interval_us = (caps.training_aux_rd_interval & 0x7F) * 4000;
	if (!interval_us)
		interval_us = 400;

	for (int attempt = 0; attempt < max_eq_attempts; attempt++) {
		auto err = set_training(
		    gpu,
		    connector,
		    aux,
		    link,
		    DP_CTL::TrainingPattern::Pattern2,
		    training_pattern_2 | scrambling_disable,
		    drive
		);
		if (err != LIL_SUCCESS)
			return err;

		lil_usleep(interval_us);
		LinkStatus status;
		if (auto err = read_link_status(gpu, aux, &status); err != LIL_SUCCESS)
			return err;
		if (!lanes_have(status.lanes, link.lanes, lane_cr_done))
			break;
		if (lanes_have(status.lanes, link.lanes, lane_channel_eq_done | lane_symbol_locked)
		    && (status.align & interlane_align_done))
			return LIL_SUCCESS;

		drive = requested_drive(status.adjust, link.lanes);
	}

	lil_log(ERROR, "dp: channel equalization failed on connector %u\n", connector->id);
	return LIL_TIMEOUT;
}

} // namespace

LilEncoder *create_encoder(regs::DigitalPort port) {
	auto encoder = static_cast<LilEncoder *>(lil_malloc(sizeof(LilEncoder)));
	memset(encoder, 0, sizeof(*encoder));
	// The DDC pins carry DDC instead of AUX when a DP++ port drives an HDMI adapter.
	encoder->dp.ddc_pin = ivb::ddc_pin(port);
	encoder->dp.aux_ch = static_cast<uint8_t>(AUX_CH_B + std::to_underlying(port));
	return encoder;
}

namespace {

template <Generation G>
Hertz<Prefix::Kilo> rawclk(Gpu *gpu) {
	regs::Mmio<G> mmio{gpu->mmio_start};
	Hertz<Prefix::Kilo> freq =
	    regs::get<regs::pch::RAWCLK_FREQ::Frequency>(regs::read<regs::pch::RAWCLK_FREQ>(mmio));
	return freq != 0_kHz ? freq : cpt_rawclk;
}

} // namespace

// The AUX logic runs at twice the 1 MHz bit clock, divided down from rawclk.
dp_aux::Channel aux_channel(Gpu *gpu, const LilConnector *connector) {
	auto clock = gpu->is(regs::SNB) ? rawclk<Generation::SandyBridge>(gpu)
	                                : rawclk<Generation::IvyBridge>(gpu);
	uint32_t divider = (clock + 1_MHz) / 2_MHz;

	auto port = std::to_underlying(ivb::digital_port(connector));
	return {
	    .ctl = aux_ctl_base + 0x100 * port,
	    .ctl_bits = aux_timeout_400us | aux_precharge_10us | divider,
	};
}

namespace {

// Reads the sink's capabilities without touching the kept link limits.
LilError read_dpcd_caps(Gpu *gpu, const LilConnector *connector, SinkCaps *caps) {
	uint8_t dpcd[TRAINING_AUX_RD_INTERVAL + 1] = {};
	auto err = dp_aux::native_read(gpu, aux_channel(gpu, connector), DPCD_REV, dpcd, sizeof(dpcd));
	if (err != LIL_SUCCESS)
		return err;
	if (!dpcd[DPCD_REV])
		return LIL_UNSUPPORTED;

	// The fastest link rate and the most lanes that both the port and the sink support.
	Hertz<Prefix::Kilo> sink_clock = link_rate_unit * dpcd[MAX_LINK_RATE];
	uint32_t sink_lanes = dpcd[MAX_LANE_COUNT] & MAX_LANE_COUNT_MASK;
	Hertz<Prefix::Kilo> link_clock = 0_kHz;
	for (auto clock : link_clocks) {
		if (clock <= sink_clock)
			link_clock = clock;
	}
	uint32_t lanes = 0;
	for (uint32_t count : lane_counts) {
		if (count <= sink_lanes)
			lanes = count;
	}
	if (link_clock == 0_kHz || !lanes)
		return LIL_UNSUPPORTED;

	*caps = {
	    .dpcd_rev = dpcd[DPCD_REV],
	    .link_clock = link_clock,
	    .lanes = lanes,
	    .enhanced_framing = (dpcd[MAX_LANE_COUNT] & MAX_LANE_COUNT_ENHANCED_FRAME_CAP) != 0,
	    .training_aux_rd_interval = dpcd[TRAINING_AUX_RD_INTERVAL],
	};
	return LIL_SUCCESS;
}

} // namespace

LilError read_sink_caps(Gpu *gpu, const LilConnector *connector, SinkCaps *caps) {
	auto &cache = connector->encoder->dp;
	cache.dp_lane_count = 0;
	if (auto err = read_dpcd_caps(gpu, connector, caps); err != LIL_SUCCESS)
		return err;

	Hertz<Prefix::Kilo> link_clock = caps->link_clock;
	uint32_t lanes = caps->lanes;
	cache.dp_max_link_rate = static_cast<uint8_t>(link_clock / link_rate_unit);
	cache.dp_lane_count = static_cast<uint8_t>(lanes);
	cache.support_enhanced_frame_caps = caps->enhanced_framing;
	return LIL_SUCCESS;
}

// Checks don't talk to the sink, so that page flips stay fast.
LilError sink_caps(Gpu *gpu, const LilConnector *connector, SinkCaps *caps) {
	auto &cache = connector->encoder->dp;
	if (!cache.dp_lane_count)
		return read_sink_caps(gpu, connector, caps);

	*caps = {
	    .dpcd_rev = 0,
	    .link_clock = link_rate_unit * cache.dp_max_link_rate,
	    .lanes = cache.dp_lane_count,
	    .enhanced_framing = cache.support_enhanced_frame_caps,
	    .training_aux_rd_interval = 0,
	};
	return LIL_SUCCESS;
}

bool lower_link_limits(Gpu *gpu, const LilConnector *connector, const Link &failed) {
	auto &cache = connector->encoder->dp;
	if (failed.link_clock > link_clocks[0]) {
		Hertz<Prefix::Kilo> lower = link_clocks[0];
		for (auto clock : link_clocks) {
			if (clock < failed.link_clock)
				lower = clock;
		}
		cache.dp_max_link_rate = static_cast<uint8_t>(lower / link_rate_unit);
		cache.dp_lane_count = static_cast<uint8_t>(failed.lanes);
		return true;
	}

	if (failed.lanes > 1) {
		SinkCaps caps;
		if (read_sink_caps(gpu, connector, &caps) != LIL_SUCCESS)
			return false;
		cache.dp_lane_count = static_cast<uint8_t>(failed.lanes / 2);
		return true;
	}

	return false;
}

std::optional<Link>
choose_link(const SinkCaps &caps, Hertz<Prefix::Kilo> pixel_clock, uint32_t bpp) {
	for (auto clock : link_clocks) {
		for (uint32_t lanes : lane_counts) {
			if (clock > caps.link_clock || lanes > caps.lanes)
				continue;
			// Each lane carries 8 bits per symbol.
			if (pixel_clock.kHz<uint64_t>() * bpp <= clock.kHz<uint64_t>() * lanes * 8)
				return Link{
				    .link_clock = clock,
				    .lanes = lanes,
				    .enhanced_framing = caps.enhanced_framing,
				};
		}
	}
	return std::nullopt;
}

// SET_POWER only exists from DPCD 1.1 on; older sinks NACK it, which is ignored. A sink can need
// up to 1 ms to wake up and answer.
void set_sink_power(Gpu *gpu, const LilConnector *connector, bool on) {
	auto aux = aux_channel(gpu, connector);
	uint8_t state = on ? set_power_d0 : set_power_d3;
	for (int attempt = 0; attempt < 3; attempt++) {
		if (dp_aux::native_write(gpu, aux, SET_POWER, &state, 1) == LIL_SUCCESS || !on)
			return;
		lil_sleep(1);
	}
}

// The port is enabled with training pattern 1, then the link is trained as the DisplayPort
// specification describes: clock recovery, then channel equalization.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.8.1 DP_CTL, pp. 86-88
template <Generation G>
LilError enable_port(GpuImpl<G> *gpu, LilConnector *connector, const Link &link) {
	auto mmio = gpu->mmio();
	auto port = ivb::digital_port(connector);
	auto aux = aux_channel(gpu, connector);

	// TODO: take lane reversal from the VBT.
	regs::write<DP_CTL>(
	    mmio,
	    port,
	    DP_CTL::PortEnable{true},
	    DP_CTL::VoltageSwingLevel{DP_CTL::VoltageSwing::mV400},
	    DP_CTL::PreEmphasisLevel{DP_CTL::PreEmphasis::dB0},
	    DP_CTL::PortWidth{port_width(link.lanes)},
	    DP_CTL::LinkTraining{DP_CTL::TrainingPattern::Pattern1}
	);
	regs::posting_read<DP_CTL>(mmio, port);

	set_sink_power(gpu, connector, true);

	// The kept link limits may have been lowered after a failed training, so leave them alone.
	SinkCaps caps;
	if (auto err = read_dpcd_caps(gpu, connector, &caps); err != LIL_SUCCESS)
		return err;

	// LINK_BW_SET and LANE_COUNT_SET, then DOWNSPREAD_CTRL and MAIN_LINK_CHANNEL_CODING_SET; the
	// PCH DPLL runs from the non-spread reference.
	uint8_t link_config[2] = {
	    static_cast<uint8_t>(link.link_clock / link_rate_unit),
	    static_cast<uint8_t>(
	        link.lanes | (link.enhanced_framing ? lane_count_enhanced_framing : 0)
	    ),
	};
	uint8_t coding[2] = {0, channel_coding_8b10b};
	if (auto err = dp_aux::native_write(gpu, aux, LINK_BW_SET, link_config, sizeof(link_config));
	    err != LIL_SUCCESS)
		return err;
	if (caps.dpcd_rev >= DPCD_REV_11)
		dp_aux::native_write(gpu, aux, dpcd_downspread_ctrl, coding, sizeof(coding));

	Drive drive;
	if (auto err = clock_recovery(gpu, connector, aux, link, &drive); err != LIL_SUCCESS)
		return err;
	if (auto err = channel_equalization(gpu, connector, aux, link, caps, drive); err != LIL_SUCCESS)
		return err;

	regs::modify<DP_CTL>(mmio, port, DP_CTL::LinkTraining{DP_CTL::TrainingPattern::Normal});
	regs::posting_read<DP_CTL>(mmio, port);
	uint8_t pattern = training_pattern_disable;
	return dp_aux::native_write(gpu, aux, TRAINING_PATTERN_SET, &pattern, 1);
}

template <Generation G>
void disable_port(GpuImpl<G> *gpu, LilConnector *connector) {
	auto mmio = gpu->mmio();
	auto port = ivb::digital_port(connector);
	regs::modify<DP_CTL>(mmio, port, DP_CTL::LinkTraining{DP_CTL::TrainingPattern::Idle});
	regs::posting_read<DP_CTL>(mmio, port);
	regs::modify<DP_CTL>(mmio, port, DP_CTL::PortEnable{false}, DP_CTL::AudioOutputEnable{false});
	regs::posting_read<DP_CTL>(mmio, port);
}

template LilError enable_port(GpuImpl<Generation::SandyBridge> *, LilConnector *, const Link &);
template LilError enable_port(GpuImpl<Generation::IvyBridge> *, LilConnector *, const Link &);
template void disable_port(GpuImpl<Generation::SandyBridge> *, LilConnector *);
template void disable_port(GpuImpl<Generation::IvyBridge> *, LilConnector *);

// A sink is connected if it answers on the AUX channel with a DPCD. An HDMI adapter on a DP++
// port does not, and is found by the port's HDMI connector instead.
bool is_connected(Gpu *gpu, LilConnector *connector) {
	SinkCaps caps;
	return read_sink_caps(gpu, connector, &caps) == LIL_SUCCESS;
}

// The modes of the sink's EDID that the link, FDI and the pipe can carry at 6 bpc.
LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector) {
	auto modes = static_cast<LilModeInfo *>(lil_malloc(sizeof(LilModeInfo) * max_modes));
	memset(modes, 0, sizeof(LilModeInfo) * max_modes);

	SinkCaps caps;
	if (read_sink_caps(gpu, connector, &caps) != LIL_SUCCESS)
		return {.num_modes = 0, .modes = modes};

	auto aux = aux_channel(gpu, connector);
	DisplayData edid = {};
	if (dp_aux::read_edid_block(gpu, aux, 0, &edid) != LIL_SUCCESS)
		return {.num_modes = 0, .modes = modes};

	uint8_t extension[edid::block_size] = {};
	const uint8_t *cta = nullptr;
	if (edid.numExtensions && dp_aux::read_edid_block(gpu, aux, 1, extension) == LIL_SUCCESS
	    && extension[0] == edid::cta_extension_tag)
		cta = extension;

	// Each lane carries 8 bits per symbol.
	Hertz<Prefix::Kilo> link_max = caps.link_clock * (caps.lanes * 8) / min_bpp;
	Hertz<Prefix::Kilo> max_clock =
	    std::min({link_max, ivb::max_fdi_pixel_clock(min_bpp), ivb::max_pipe_pixel_clock});

	size_t count = edid::collect_modes(&edid, cta, 0_kHz, max_clock, modes, max_modes);
	if (!count)
		lil_log(WARNING, "dp: the sink has no mode up to %u kHz\n", max_clock.kHz());
	return {.num_modes = static_cast<uint32_t>(count), .modes = modes};
}

} // namespace ivb::dp
