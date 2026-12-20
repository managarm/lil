#include <lil/imports.h>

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
	    "ptl: the eDP panel has DPCD %#x, eDP %#x, up to %u kHz over %u lanes%s%s, AUX read "
	    "interval "
	    "%u, %zu listed link rates\n",
	    caps.dpcd_rev,
	    caps.edp_rev,
	    caps.max_rate,
	    caps.max_lanes,
	    caps.enhanced_framing ? ", enhanced framing" : "",
	    caps.tps3 ? ", TPS3" : "",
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

} // namespace ptl
