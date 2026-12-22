#include <algorithm>
#include <lil/imports.h>
#include <utility>

#include "regs/mmio.hpp"
#include "regs/pica.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/c10-pll.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::pica;
using regs::get;
using regs::PhyLane;

namespace {

constexpr unsigned num_tx = 4;

// The power states of the PHY's lanes. Linux: intel_cx0_phy_regs.h, XELPDP_P0_STATE_ACTIVE and
// XELPDP_P2_STATE_READY
constexpr uint8_t state_p0 = 0x0;
constexpr uint8_t state_p2 = 0x2;

constexpr uint8_t lane_mask(bool lane0, bool lane1) { return lane0 | lane1 << 1; }

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
PllConfig read_pll(GpuImpl<G> *gpu) {
	auto mmio = gpu->mmio();
	auto clock = regs::read<PORT_CLOCK_CTL>(mmio);
	auto buf3 = regs::read<PORT_BUF_CTL3>(mmio);
	PllConfig pll{
	    .pll_requests = lane_mask(
	        get<PORT_CLOCK_CTL::Lane0PllRequest>(clock), get<PORT_CLOCK_CTL::Lane1PllRequest>(clock)
	    ),
	    .pll_acks = lane_mask(
	        get<PORT_CLOCK_CTL::Lane0PllAck>(clock), get<PORT_CLOCK_CTL::Lane1PllAck>(clock)
	    ),
	    .refclk_requests = lane_mask(
	        get<PORT_CLOCK_CTL::Lane0RefclkRequest>(clock),
	        get<PORT_CLOCK_CTL::Lane1RefclkRequest>(clock)
	    ),
	    .refclk_acks = lane_mask(
	        get<PORT_CLOCK_CTL::Lane0RefclkAck>(clock), get<PORT_CLOCK_CTL::Lane1RefclkAck>(clock)
	    ),
	    .ddi_clock = get<PORT_CLOCK_CTL::DdiClockSelect>(clock),
	    .forward_clock = get<PORT_CLOCK_CTL::ForwardClockUngate>(clock),
	    .lane1_clock = get<PORT_CLOCK_CTL::Lane1ClockSelect>(clock),
	    .ssc = get<PORT_CLOCK_CTL::SscEnablePllB>(clock),
	    .ready_state = get<PORT_BUF_CTL2::ReadyState>(regs::read<PORT_BUF_CTL2>(mmio)),
	    .active_state = get<PORT_BUF_CTL3::ActiveState>(buf3),
	    .staggering_delay = get<PORT_BUF_CTL3::PllLaneStaggeringDelay>(buf3),
	    .c10 = {},
	};

	// The PHY only answers while its PLL runs. Linux: intel_cx0_phy.c,
	// intel_cx0pll_readout_hw_state(), intel_c10pll_readout_hw_state() and
	// intel_readout_lane_count()
	if (!pll.pll_requests || begin_phy_access(gpu) != LIL_SUCCESS)
		return pll;
	auto read = [&](PhyLane lane, uint16_t address) {
		return phy_read(gpu, lane, address).value_or(0);
	};
	for (unsigned i = 0; i < pll.c10.pll.size(); i++)
		pll.c10.pll[i] = read(PhyLane::Zero, c10::vdr_pll0 + i);
	pll.c10.cmn = read(PhyLane::Zero, c10::vdr_cmn0);
	pll.c10.tx = read(PhyLane::Zero, c10::vdr_tx0);
	for (unsigned ln = 0; ln < num_tx; ln++) {
		if (read(static_cast<PhyLane>(ln / 2), c10::tx_control2(ln)) & c10::control2_disable_tx)
			pll.disabled_tx |= 1 << ln;
	}
	return pll;
}

template PllConfig read_pll(GpuImpl<Generation::PantherLake> *);

void log_pll(const PllConfig &pll) {
	lil_log(
	    INFO,
	    "ptl: port A's PLL: lanes requested %#x, acknowledged %#x, reference clock requested %#x, "
	    "acknowledged %#x, DDI clock %#x%s%s%s; lane states ready %#x, active %#x, staggering %u; "
	    "disabled transmitters %#x\n",
	    pll.pll_requests,
	    pll.pll_acks,
	    pll.refclk_requests,
	    pll.refclk_acks,
	    std::to_underlying(pll.ddi_clock),
	    pll.forward_clock ? ", forwarded" : "",
	    pll.lane1_clock ? ", from lane 1" : "",
	    pll.ssc ? ", SSC" : "",
	    pll.ready_state,
	    pll.active_state,
	    pll.staggering_delay,
	    pll.disabled_tx
	);
	const auto &c = pll.c10;
	lil_log(
	    INFO,
	    "ptl: C10 PLL at %u kHz: tx %#x, cmn %#x, registers %02x %02x %02x %02x  %02x %02x %02x "
	    "%02x  %02x %02x %02x %02x  %02x %02x %02x %02x  %02x %02x %02x %02x\n",
	    c10::pll_rate(c),
	    c.tx,
	    c.cmn,
	    c.pll[0],
	    c.pll[1],
	    c.pll[2],
	    c.pll[3],
	    c.pll[4],
	    c.pll[5],
	    c.pll[6],
	    c.pll[7],
	    c.pll[8],
	    c.pll[9],
	    c.pll[10],
	    c.pll[11],
	    c.pll[12],
	    c.pll[13],
	    c.pll[14],
	    c.pll[15],
	    c.pll[16],
	    c.pll[17],
	    c.pll[18],
	    c.pll[19]
	);
}

PllConfig compute_pll(uint32_t rate, uint8_t lanes, bool reversal, bool ssc) {
	// The lane that generates the port's clock. Linux: intel_cx0_phy.c, intel_cx0pll_enable(),
	// intel_program_port_clock_ctl(), intel_cx0_setup_powerdown() and
	// intel_cx0_program_phy_lane()
	uint8_t master = reversal ? 0b10 : 0b01;
	uint8_t disabled = reversal ? 0b1111 >> lanes : 0b1111 << lanes & 0b1111;
	PllConfig pll{
	    .pll_requests = master,
	    .pll_acks = master,
	    .refclk_requests = master,
	    .refclk_acks = master,
	    .ddi_clock = PORT_CLOCK_CTL::DdiClock::MaxPclk,
	    .forward_clock = true,
	    .lane1_clock = reversal,
	    .ssc = ssc,
	    .ready_state = state_p2,
	    .active_state = state_p0,
	    .staggering_delay = 0,
	    .disabled_tx = disabled,
	    .c10 = {},
	};
	for (const auto &entry : c10::edp_plls) {
		if (entry.rate == rate)
			pll.c10 = entry.pll;
	}
	if (!ssc)
		std::fill(pll.c10.pll.begin() + c10::ssc_begin, pll.c10.pll.begin() + c10::ssc_end, 0);
	return pll;
}

bool verify_pll(const PllConfig &config, const PllConfig &state) {
	bool same = true;
	auto check = [&](const char *name, unsigned computed, unsigned actual) {
		if (computed == actual)
			return;
		lil_log(WARNING, "ptl: verify: %s is %#x instead of %#x\n", name, actual, computed);
		same = false;
	};
	check("PLL request", config.pll_requests, state.pll_requests);
	check("PLL acknowledgement", config.pll_acks, state.pll_acks);
	check("PLL reference clock request", config.refclk_requests, state.refclk_requests);
	check("PLL reference clock acknowledgement", config.refclk_acks, state.refclk_acks);
	check("DDI clock", std::to_underlying(config.ddi_clock), std::to_underlying(state.ddi_clock));
	check("forward clock", config.forward_clock, state.forward_clock);
	check("lane 1 clock", config.lane1_clock, state.lane1_clock);
	check("PLL SSC", config.ssc, state.ssc);
	check("PHY ready state", config.ready_state, state.ready_state);
	check("PHY active state", config.active_state, state.active_state);
	check("PLL staggering delay", config.staggering_delay, state.staggering_delay);
	check("disabled transmitters", config.disabled_tx, state.disabled_tx);
	check("C10 PLL tx", config.c10.tx, state.c10.tx);
	check("C10 PLL cmn", config.c10.cmn, state.c10.cmn);
	for (size_t i = 0; i < config.c10.pll.size(); i++) {
		if (config.c10.pll[i] == state.c10.pll[i])
			continue;
		lil_log(
		    WARNING,
		    "ptl: verify: C10 PLL register %zu is %#x instead of %#x\n",
		    i,
		    state.c10.pll[i],
		    config.c10.pll[i]
		);
		same = false;
	}
	return same;
}

std::optional<Link>
select_link(const EdpPort &port, const SinkCaps &sink, uint32_t pixel_clock, uint8_t max_bpc) {
	// The bits of EdpRejectedRates are in the order of the PLL table.
	auto usable = [&](size_t index) {
		uint32_t rate = c10::edp_plls[index].rate;
		if ((port.max_rate && rate > port.max_rate) || (port.rejected_rates & (1u << index)))
			return false;
		if (sink.num_rates) {
			auto end = sink.rates.begin() + sink.num_rates;
			return std::find(sink.rates.begin(), end, rate) != end;
		}
		// Sinks without a list only have DisplayPort's standard rates. Linux: intel_dp.c,
		// intel_dp_set_dpcd_sink_rates()
		return rate <= sink.max_rate
		       && (rate == 162'000 || rate == 270'000 || rate == 540'000 || rate == 810'000);
	};
	uint8_t max_lanes = std::min(sink.max_lanes, port.max_lanes.value_or(num_tx));

	// The most bits per color come first, then the lowest rate, then the fewest lanes; bits per
	// color go in steps of 2, as Linux tries bpp in steps of 6. lil has no DSC. Linux: intel_dp.c,
	// intel_dp_max_bpp() and intel_dp_compute_link_config_wide()
	for (uint8_t bpc = max_bpc; bpc >= 6; bpc -= 2) {
		uint64_t data_rate = (uint64_t{pixel_clock} * bpc * 3 + 7) / 8;
		for (size_t i = 0; i < c10::edp_plls.size(); i++) {
			if (!usable(i))
				continue;
			for (uint8_t lanes = 1; lanes <= max_lanes && lanes <= num_tx; lanes *= 2) {
				uint32_t rate = c10::edp_plls[i].rate;
				if (data_rate <= uint64_t{rate} * lanes)
					return Link{.rate = rate, .lanes = lanes, .bpc = bpc};
			}
		}
	}
	return std::nullopt;
}

} // namespace ptl
