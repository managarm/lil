#include <algorithm>
#include <lil/imports.h>

#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/base.hpp"
#include "src/dp-link-training.hpp"
#include "src/dpcd.hpp"
#include "src/edid.hpp"
#include "src/gpu.hpp"
#include "src/ivy_bridge/digital-port.hpp"
#include "src/ivy_bridge/dp.hpp"
#include "src/ivy_bridge/ivb.hpp"

namespace ivb::dp {

namespace {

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
constexpr uint8_t set_power_d0 = 0x1;
constexpr uint8_t set_power_d3 = 0x2;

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

DP_CTL::TrainingPattern training_pattern(dp_training::Pattern pattern) {
	switch (pattern) {
		case dp_training::Pattern::Pattern1:
			return DP_CTL::TrainingPattern::Pattern1;
		case dp_training::Pattern::Pattern2:
			return DP_CTL::TrainingPattern::Pattern2;
		case dp_training::Pattern::Idle:
			return DP_CTL::TrainingPattern::Idle;
		case dp_training::Pattern::Normal:
			return DP_CTL::TrainingPattern::Normal;
		case dp_training::Pattern::Pattern3:
			break;
	}
	lil_panic("dp: the PCH ports have no training pattern 3");
}

// The source side of link training on a PCH port, whose voltage swing and pre-emphasis levels add
// up to at most 3 (1.2 V with no pre-emphasis, 0.4 V with 9.5 dB).
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.8.1 DP_CTL, pp. 86-88
template <Generation G>
struct TrainingPort final : dp_training::Port {
	TrainingPort(GpuImpl<G> *gpu, regs::DigitalPort port) : gpu{gpu}, port{port} {}

	uint8_t max_vswing() const override { return 3; }
	uint8_t max_preemph(uint8_t vswing) const override { return 3 - vswing; }

	void set_training(dp_training::Pattern pattern, dp_training::Drive drive) override {
		regs::modify<DP_CTL>(
		    gpu->mmio(),
		    port,
		    DP_CTL::LinkTraining{training_pattern(pattern)},
		    DP_CTL::VoltageSwingLevel{static_cast<DP_CTL::VoltageSwing>(drive.vswing)},
		    DP_CTL::PreEmphasisLevel{static_cast<DP_CTL::PreEmphasis>(drive.preemph)}
		);
		regs::posting_read<DP_CTL>(gpu->mmio(), port);
	}

	GpuImpl<G> *gpu;
	regs::DigitalPort port;
};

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

// The AUX logic runs at twice the 1 MHz bit clock, divided down from rawclk. The 400 us timeout
// and 10 us precharge are the defaults.
template <Generation G>
dp_aux::Channel port_aux_channel(Gpu *gpu, regs::DigitalPort port) {
	using regs::pch::DP_AUX_CTL;
	uint32_t divider = (rawclk<G>(gpu) + 1_MHz) / 2_MHz;
	auto bits = regs::Value<DP_AUX_CTL, G>{}.set(
	    DP_AUX_CTL::TimeoutTimer{DP_AUX_CTL::Timeout::Us400},
	    DP_AUX_CTL::PrechargeTime{5},
	    DP_AUX_CTL::BitClockDivider{static_cast<uint16_t>(divider)}
	);
	return {
	    .ctl = DP_AUX_CTL::addresses[std::to_underlying(port)],
	    .ctl_bits = bits.raw(),
	};
}

} // namespace

dp_aux::Channel aux_channel(Gpu *gpu, const LilConnector *connector) {
	auto port = ivb::digital_port(connector);
	return gpu->is(regs::SNB) ? port_aux_channel<Generation::SandyBridge>(gpu, port)
	                          : port_aux_channel<Generation::IvyBridge>(gpu, port);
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

// The port is enabled with training pattern 1, then the link is trained.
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

	TrainingPort<G> training_port{gpu, port};
	auto err = dp_training::train(
	    gpu,
	    aux,
	    training_port,
	    {
	        .lanes = link.lanes,
	        .dpcd_rev = caps.dpcd_rev,
	        .training_aux_rd_interval = caps.training_aux_rd_interval,
	    }
	);
	if (err != LIL_SUCCESS)
		lil_log(ERROR, "dp: link training failed on connector %u\n", connector->id);
	return err;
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
