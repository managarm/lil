#include <lil/imports.h>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "regs/pica.hpp"
#include "src/dp-aux.hpp"
#include "src/dpcd.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

namespace {

// SUPPORTED_LINK_RATES counts in 200 kHz of the bit rate; the symbol clock is a tenth of it.
constexpr uint32_t supported_rate_unit = 20;

// TPS3 support only counts from DPCD 1.2 on. Linux: drm_dp_helper.h, drm_dp_tps3_supported()
constexpr uint8_t dpcd_rev_12 = 0x12;

// eDP 1.4, from which sinks list SUPPORTED_LINK_RATES. Linux: intel_dp.c,
// intel_edp_set_sink_rates()
constexpr uint8_t edp_rev_14 = 0x03;

using regs::get;
using regs::Port;
using regs::Transcoder;
using regs::cpu::DDI_BUF_CTL;
using regs::cpu::DP_TP_CTL;
using regs::cpu::DP_TP_STATUS;
using regs::cpu::TRANSCODER_CLK_SEL;
using regs::cpu::TRANSCODER_DP2_CTL;
using regs::pica::PORT_BUF_CTL1;

// Linux: intel_ddi.c, intel_wait_ddi_buf_active(), intel_wait_ddi_buf_idle(),
// mtl_ddi_enable_d2d() and intel_ddi_set_idle_link_train()
constexpr uint64_t buf_timeout_us = 10'000;
constexpr uint64_t d2d_timeout_us = 100;
constexpr uint64_t idle_pattern_timeout_us = 2'000;

constexpr uint8_t lane_count_enhanced_framing = 0x80;

DDI_BUF_CTL::Width ddi_buf_width(uint8_t lanes) {
	switch (lanes) {
		case 1:
			return DDI_BUF_CTL::Width::X1;
		case 2:
			return DDI_BUF_CTL::Width::X2;
		default:
			return DDI_BUF_CTL::Width::X4;
	}
}

PORT_BUF_CTL1::Width port_buf_width(uint8_t lanes) {
	switch (lanes) {
		case 1:
			return PORT_BUF_CTL1::Width::X1;
		case 2:
			return PORT_BUF_CTL1::Width::X2;
		default:
			return PORT_BUF_CTL1::Width::X4;
	}
}

DP_TP_CTL::Training training_pattern(dp_training::Pattern pattern) {
	switch (pattern) {
		case dp_training::Pattern::Pattern1:
			return DP_TP_CTL::Training::Pattern1;
		case dp_training::Pattern::Pattern2:
			return DP_TP_CTL::Training::Pattern2;
		case dp_training::Pattern::Pattern3:
			return DP_TP_CTL::Training::Pattern3;
		case dp_training::Pattern::Idle:
			return DP_TP_CTL::Training::Idle;
		case dp_training::Pattern::Normal:
			return DP_TP_CTL::Training::Normal;
	}
	return DP_TP_CTL::Training::Normal;
}

// The source side of link training on port A, whose C10 PHY takes the swing and pre-emphasis
// levels of the DisplayPort 1.4 table, which add up to at most 3. Linux: intel_ddi.c,
// intel_ddi_set_link_train(), intel_ddi_set_idle_link_train() and intel_ddi_dp_voltage_max()
template <Generation G>
struct TrainingPort final : dp_training::Port {
	TrainingPort(GpuImpl<G> *gpu, Transcoder transcoder, uint8_t lanes)
	: gpu{gpu},
	  transcoder{transcoder},
	  lanes{lanes} {}

	uint8_t max_vswing() const override { return 3; }
	uint8_t max_preemph(uint8_t vswing) const override { return 3 - vswing; }

	void set_training(dp_training::Pattern pattern, dp_training::Drive drive) override {
		auto mmio = gpu->mmio();
		// Levels that failed to apply are tried again with the next pattern.
		if (!levels_set || drive.vswing != levels.vswing || drive.preemph != levels.preemph) {
			levels_set = ptl::set_signal_levels(gpu, lanes, drive) == LIL_SUCCESS;
			if (!levels_set)
				lil_log(WARNING, "ptl: setting the PHY's drive levels failed\n");
			levels = drive;
		}

		// The link leaves training through idle patterns, of which the hardware has to send a few
		// before the stream starts.
		if (pattern == dp_training::Pattern::Normal) {
			regs::modify<DP_TP_CTL>(
			    mmio, transcoder, DP_TP_CTL::LinkTraining{DP_TP_CTL::Training::Idle}
			);
			if (!ptl::wait_for(idle_pattern_timeout_us, [&] {
				    return get<DP_TP_STATUS::IdleDone>(regs::read<DP_TP_STATUS>(mmio, transcoder));
			    }))
				lil_log(WARNING, "ptl: port A does not send idle patterns\n");
		}
		regs::modify<DP_TP_CTL>(
		    mmio, transcoder, DP_TP_CTL::LinkTraining{training_pattern(pattern)}
		);
	}

	GpuImpl<G> *gpu;
	Transcoder transcoder;
	uint8_t lanes;
	dp_training::Drive levels{};
	bool levels_set = false;
};

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
std::optional<SinkCaps> read_sink_caps(GpuImpl<G> *gpu) {
	auto aux = edp_aux<G>();
	uint8_t dpcd[TRAINING_AUX_RD_INTERVAL + 1] = {};
	uint8_t edp_rev = 0;
	if (dp_aux::native_read(gpu, aux, DPCD_REV, dpcd, sizeof(dpcd)) != LIL_SUCCESS
	    || !dpcd[DPCD_REV]
	    || dp_aux::native_read(gpu, aux, EDP_DPCD_REV, &edp_rev, 1) != LIL_SUCCESS)
		return std::nullopt;

	// Like Linux, take the extended capabilities unless their revision is lower. Linux:
	// drm_dp_helper.c, drm_dp_read_extended_dpcd_caps()
	if (dpcd[TRAINING_AUX_RD_INTERVAL] & TRAINING_AUX_RD_EXTENDED_CAPS_PRESENT) {
		uint8_t extended[sizeof(dpcd)] = {};
		if (dp_aux::native_read(gpu, aux, EXTENDED_DPCD_REV, extended, sizeof(extended))
		        == LIL_SUCCESS
		    && extended[DPCD_REV] >= dpcd[DPCD_REV])
			memcpy(dpcd, extended, sizeof(dpcd));
	}

	SinkCaps caps{
	    .dpcd_rev = dpcd[DPCD_REV],
	    .edp_rev = edp_rev,
	    .max_rate = dpcd[MAX_LINK_RATE] * link_bw_unit,
	    .max_lanes = static_cast<uint8_t>(dpcd[MAX_LANE_COUNT] & MAX_LANE_COUNT_MASK),
	    .enhanced_framing = (dpcd[MAX_LANE_COUNT] & MAX_LANE_COUNT_ENHANCED_FRAME_CAP) != 0,
	    .tps3 = dpcd[DPCD_REV] >= dpcd_rev_12
	            && (dpcd[MAX_LANE_COUNT] & MAX_LANE_COUNT_TPS3_SUPPORTED) != 0,
	    .ssc = (dpcd[MAX_DOWNSPREAD] & MAX_DOWNSPREAD_0_5) != 0,
	    .training_aux_rd_interval = dpcd[TRAINING_AUX_RD_INTERVAL],
	};

	// Linux: intel_dp.c, intel_edp_set_sink_rates()
	if (edp_rev >= edp_rev_14) {
		uint8_t rates[2 * std::tuple_size_v<decltype(caps.rates)>] = {};
		if (dp_aux::native_read(gpu, aux, SUPPORTED_LINK_RATES, rates, sizeof(rates))
		    == LIL_SUCCESS) {
			for (; caps.num_rates < caps.rates.size(); caps.num_rates++) {
				uint32_t rate = rates[2 * caps.num_rates] | rates[2 * caps.num_rates + 1] << 8;
				if (!rate)
					break;
				caps.rates[caps.num_rates] = rate * supported_rate_unit;
			}
		}
	}
	return caps;
}

template std::optional<SinkCaps> read_sink_caps(GpuImpl<Generation::PantherLake> *);

void log_sink_caps(const SinkCaps &caps) {
	lil_log(
	    INFO,
	    "ptl: the eDP panel has DPCD %#x, eDP %#x, up to %u kHz over %u lanes%s%s%s, AUX read "
	    "interval %u, %zu listed link rates\n",
	    caps.dpcd_rev,
	    caps.edp_rev,
	    caps.max_rate,
	    caps.max_lanes,
	    caps.enhanced_framing ? ", enhanced framing" : "",
	    caps.tps3 ? ", TPS3" : "",
	    caps.ssc ? ", SSC" : "",
	    caps.training_aux_rd_interval,
	    caps.num_rates
	);
	for (size_t i = 0; i < caps.num_rates; i++)
		lil_log(INFO, "ptl: the eDP panel's link rate %zu is %u kHz\n", i, caps.rates[i]);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void log_sink_link(GpuImpl<G> *gpu) {
	auto aux = edp_aux<G>();
	uint8_t link[2] = {};
	uint8_t rate_set = 0;
	uint8_t status[3] = {};
	if (dp_aux::native_read(gpu, aux, LINK_BW_SET, link, sizeof(link)) != LIL_SUCCESS
	    || dp_aux::native_read(gpu, aux, LINK_RATE_SET, &rate_set, 1) != LIL_SUCCESS
	    || dp_aux::native_read(gpu, aux, DP_LANE0_1_STATUS, status, sizeof(status))
	           != LIL_SUCCESS) {
		lil_log(WARNING, "ptl: reading the eDP panel's link configuration failed\n");
		return;
	}

	const auto &caps = gpu->edp_sink;
	uint32_t rate = link[0] * link_bw_unit;
	if (!link[0] && rate_set < caps.num_rates)
		rate = caps.rates[rate_set];
	lil_log(
	    INFO,
	    "ptl: the eDP panel's link: LINK_BW_SET %#x, LINK_RATE_SET %u, %u kHz over %u lanes%s; "
	    "lane status %#x %#x, alignment %#x\n",
	    link[0],
	    rate_set,
	    rate,
	    link[1] & MAX_LANE_COUNT_MASK,
	    link[1] & MAX_LANE_COUNT_ENHANCED_FRAME_CAP ? " with enhanced framing" : "",
	    status[0],
	    status[1],
	    status[2]
	);
}

template void log_sink_link(GpuImpl<Generation::PantherLake> *);

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError enable_port(GpuImpl<G> *gpu, const ModeConfig &config) {
	auto mmio = gpu->mmio();
	auto transcoder = config.transcoder;
	const auto &port = config.port;

	// Linux: intel_ddi.c, mtl_ddi_pre_enable_dp(), without the PLL, which runs.
	regs::modify<PORT_BUF_CTL1>(mmio, PORT_BUF_CTL1::IoSelectTbt{port.tbt_io});
	regs::write<TRANSCODER_CLK_SEL>(mmio, transcoder, TRANSCODER_CLK_SEL::Phy{port.clock_phy});
	regs::write<TRANSCODER_DP2_CTL>(mmio, transcoder, regs::Value<TRANSCODER_DP2_CTL, G>{});
	write_ddi_func(mmio, config, false);
	dp_aux::set_sink_power(gpu, edp_aux<G>(), true);

	// Linux: intel_ddi.c, mtl_ddi_prepare_link_retrain(), intel_ddi_buf_enable() and
	// intel_wait_ddi_buf_active()
	regs::write<DP_TP_CTL>(
	    mmio,
	    transcoder,
	    DP_TP_CTL::Enable{port.transport_enabled},
	    DP_TP_CTL::ModeMst{port.transport_mst},
	    DP_TP_CTL::EnhancedFraming{port.enhanced_framing},
	    DP_TP_CTL::LinkTraining{DP_TP_CTL::Training::Pattern1}
	);
	regs::modify<DDI_BUF_CTL>(mmio, Port::A, DDI_BUF_CTL::D2dLinkEnable{true});
	if (!wait_for(d2d_timeout_us, [&] {
		    return get<DDI_BUF_CTL::D2dLinkState>(regs::read<DDI_BUF_CTL>(mmio, Port::A));
	    }))
		lil_log(WARNING, "ptl: port A's D2D link does not come up\n");
	TrainingPort<G> training_port{gpu, transcoder, config.lanes};
	training_port.set_training(dp_training::Pattern::Pattern1, {});
	regs::modify<PORT_BUF_CTL1>(
	    mmio,
	    PORT_BUF_CTL1::PortWidth{port_buf_width(port.phy_lanes)},
	    PORT_BUF_CTL1::DataWidth{port.phy_data_width},
	    PORT_BUF_CTL1::PortReversal{port.phy_reversal}
	);
	regs::write<DDI_BUF_CTL>(
	    mmio,
	    Port::A,
	    DDI_BUF_CTL::Enable{port.enabled},
	    DDI_BUF_CTL::D2dLinkEnable{port.d2d},
	    DDI_BUF_CTL::DataWidth{port.data_width},
	    DDI_BUF_CTL::PortReversal{port.reversal},
	    DDI_BUF_CTL::PortWidth{ddi_buf_width(port.lanes)}
	);
	if (!wait_for(buf_timeout_us, [&] {
		    return !get<PORT_BUF_CTL1::PhyIdle>(regs::read<PORT_BUF_CTL1>(mmio));
	    }))
		lil_log(WARNING, "ptl: port A's buffer does not become active\n");

	// The sink's link configuration. Linux: intel_dp_link_training.c,
	// intel_dp_prepare_link_train(), intel_dp_link_training_set_mode() and
	// intel_dp_link_training_set_bw()
	auto aux = edp_aux<G>();
	uint8_t mode[2] = {0, MAIN_LINK_CHANNEL_CODING_8B10B};
	dp_aux::native_write(gpu, aux, DOWNSPREAD_CTRL, mode, sizeof(mode));
	auto lane_count = static_cast<uint8_t>(
	    config.lanes | (port.enhanced_framing ? lane_count_enhanced_framing : 0)
	);
	LilError err;
	if (config.link_bw) {
		uint8_t link[2] = {config.link_bw, lane_count};
		err = dp_aux::native_write(gpu, aux, LINK_BW_SET, link, sizeof(link));
	} else {
		// Some eDP muxes lose the sink's rates when powered down, unless they see them read again.
		// Linux: intel_dp_link_training.c, intel_dp_prepare_link_train(), WaEdpLinkRateDataReload
		uint8_t rates[2 * std::tuple_size_v<decltype(SinkCaps::rates)>];
		dp_aux::native_read(gpu, aux, SUPPORTED_LINK_RATES, rates, sizeof(rates));
		err = dp_aux::native_write(gpu, aux, LANE_COUNT_SET, &lane_count, 1);
		if (err == LIL_SUCCESS)
			err = dp_aux::native_write(gpu, aux, LINK_RATE_SET, &config.rate_select, 1);
	}
	if (err != LIL_SUCCESS) {
		lil_log(ERROR, "ptl: configuring the eDP panel's link failed\n");
		return err;
	}

	const auto &sink = gpu->edp_sink;
	err = dp_training::train(
	    gpu,
	    aux,
	    training_port,
	    {
	        .lanes = config.lanes,
	        .dpcd_rev = sink.dpcd_rev,
	        .training_aux_rd_interval = sink.training_aux_rd_interval,
	        .tps3 = sink.tps3,
	    }
	);
	if (err != LIL_SUCCESS)
		lil_log(ERROR, "ptl: training the eDP panel's link failed\n");
	return err;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_port(GpuImpl<G> *gpu, Transcoder transcoder) {
	auto mmio = gpu->mmio();

	// Linux: intel_ddi.c, intel_ddi_post_disable_dp(), intel_ddi_buf_disable() and
	// mtl_ddi_disable_d2d(), without panel power and the PLL.
	dp_aux::set_sink_power(gpu, edp_aux<G>(), false);
	regs::modify<DDI_BUF_CTL>(mmio, Port::A, DDI_BUF_CTL::Enable{false});
	if (!wait_for(buf_timeout_us, [&] {
		    return get<PORT_BUF_CTL1::PhyIdle>(regs::read<PORT_BUF_CTL1>(mmio));
	    }))
		lil_log(WARNING, "ptl: port A's buffer does not become idle\n");
	regs::modify<DDI_BUF_CTL>(mmio, Port::A, DDI_BUF_CTL::D2dLinkEnable{false});
	if (!wait_for(d2d_timeout_us, [&] {
		    return !get<DDI_BUF_CTL::D2dLinkState>(regs::read<DDI_BUF_CTL>(mmio, Port::A));
	    }))
		lil_log(WARNING, "ptl: port A's D2D link does not go down\n");
	regs::modify<DP_TP_CTL>(mmio, transcoder, DP_TP_CTL::Enable{false});
	regs::write<TRANSCODER_DP2_CTL>(mmio, transcoder, regs::Value<TRANSCODER_DP2_CTL, G>{});
	regs::write<TRANSCODER_CLK_SEL>(mmio, transcoder, regs::Value<TRANSCODER_CLK_SEL, G>{});
	regs::modify<PORT_BUF_CTL1>(mmio, PORT_BUF_CTL1::IoSelectTbt{false});
}

template LilError enable_port(GpuImpl<Generation::PantherLake> *, const ModeConfig &);
template void disable_port(GpuImpl<Generation::PantherLake> *, Transcoder);

} // namespace ptl
