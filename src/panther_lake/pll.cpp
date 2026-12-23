#include <algorithm>
#include <lil/imports.h>
#include <span>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "regs/pica.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/c10-pll.hpp"
#include "src/panther_lake/c20-pll.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::pica;
using regs::get;
using regs::PhyLane;
using regs::Port;

namespace {

constexpr unsigned num_tx = 4;

// Linux: intel_cx0_phy.c, intel_c20_pll_program()
constexpr uint64_t cal_done_delay_us = 4000;

// The power states of the PHY's lanes. Linux: intel_cx0_phy_regs.h, XELPDP_P0_STATE_ACTIVE,
// XELPDP_P2_STATE_READY (also XELPDP_P2_STATE_RESET), XELPDP_P2PG_STATE_DISABLE and
// XELPDP_P4PG_STATE_DISABLE
constexpr uint8_t state_p0 = 0x0;
constexpr uint8_t state_p2 = 0x2;
constexpr uint8_t state_p2pg = 0x9;
constexpr uint8_t state_p4pg = 0xC;

// Linux: intel_cx0_phy_regs.h
constexpr uint64_t soc_ready_timeout_us = 100;
constexpr uint64_t reset_start_timeout_us = 10;
constexpr uint64_t refclk_timeout_us = 10;
constexpr uint64_t reset_end_timeout_us = 15'000;
constexpr uint64_t pll_enable_timeout_us = 3200;
constexpr uint64_t pll_disable_timeout_us = 20;

constexpr uint8_t lane_mask(bool lane0, bool lane1) { return lane0 | lane1 << 1; }

uint8_t pll_acks(auto clock) {
	return lane_mask(
	    get<PORT_CLOCK_CTL::Lane0PllAck>(clock), get<PORT_CLOCK_CTL::Lane1PllAck>(clock)
	);
}

uint8_t refclk_acks(auto clock) {
	return lane_mask(
	    get<PORT_CLOCK_CTL::Lane0RefclkAck>(clock), get<PORT_CLOCK_CTL::Lane1RefclkAck>(clock)
	);
}

// Resets the PHY's lanes, after which they are in state P2. Linux: intel_cx0_phy.c,
// intel_cx0_phy_lane_reset() and intel_cx0_setup_powerdown()
template <Generation G>
void reset_lanes(GpuImpl<G> *gpu, Port port, const ptl::PllConfig &config) {
	auto mmio = gpu->mmio();
	auto status = [&] {
		auto buf = regs::read<PORT_BUF_CTL2>(mmio, port);
		return lane_mask(
		    get<PORT_BUF_CTL2::Lane0PhyStatus>(buf), get<PORT_BUF_CTL2::Lane1PhyStatus>(buf)
		);
	};

	if (!ptl::wait_for(soc_ready_timeout_us, [&] {
		    return get<PORT_BUF_CTL1::SocPhyReady>(regs::read<PORT_BUF_CTL1>(mmio, port));
	    }))
		lil_log(
		    WARNING, "ptl: port %s's PHY does not leave the SoC's reset\n", ptl::port_name(port)
		);
	regs::modify<PORT_BUF_CTL2>(
	    mmio, port, PORT_BUF_CTL2::Lane0PipeReset{true}, PORT_BUF_CTL2::Lane1PipeReset{true}
	);
	if (!ptl::wait_for(reset_start_timeout_us, [&] { return status() == 0b11; }))
		lil_log(
		    WARNING, "ptl: the lanes of port %s's PHY do not enter reset\n", ptl::port_name(port)
		);

	regs::modify<PORT_CLOCK_CTL>(
	    mmio,
	    port,
	    PORT_CLOCK_CTL::Lane0RefclkRequest{(config.refclk_requests & 0b01) != 0},
	    PORT_CLOCK_CTL::Lane1RefclkRequest{(config.refclk_requests & 0b10) != 0}
	);
	if (!ptl::wait_for(refclk_timeout_us, [&] {
		    return refclk_acks(regs::read<PORT_CLOCK_CTL>(mmio, port)) == config.refclk_acks;
	    }))
		lil_log(WARNING, "ptl: port %s's PHY gets no reference clock\n", ptl::port_name(port));

	ptl::change_phy_power(gpu, port, state_p2);
	regs::modify<PORT_BUF_CTL2>(mmio, port, PORT_BUF_CTL2::ReadyState{config.ready_state});
	regs::modify<PORT_BUF_CTL3>(
	    mmio,
	    port,
	    PORT_BUF_CTL3::ActiveState{config.active_state},
	    PORT_BUF_CTL3::PllLaneStaggeringDelay{config.staggering_delay}
	);

	regs::modify<PORT_BUF_CTL2>(
	    mmio, port, PORT_BUF_CTL2::Lane0PipeReset{false}, PORT_BUF_CTL2::Lane1PipeReset{false}
	);
	if (!ptl::wait_for(reset_end_timeout_us, [&] { return status() == 0; }))
		lil_log(
		    WARNING, "ptl: the lanes of port %s's PHY do not leave reset\n", ptl::port_name(port)
		);
}

// Writes a C10 PHY's PLL registers and turns off the transmitters that the link does not use.
// Linux: intel_cx0_phy.c, intel_c10_pll_program() and intel_cx0_program_phy_lane()
template <Generation G>
LilError write_c10_config(GpuImpl<G> *gpu, Port port, const ptl::PllConfig &config) {
	namespace cx0 = ptl::cx0;
	namespace c10 = ptl::c10;
	const auto &c10_pll = *config.c10;

	if (auto err = ptl::begin_phy_access(gpu, port); err != LIL_SUCCESS)
		return err;

	// Like Linux, a failed transaction does not stop the ones after it; the first error is
	// returned.
	LilError err = LIL_SUCCESS;
	auto note = [&](LilError result) {
		if (err == LIL_SUCCESS)
			err = result;
	};
	auto write = [&](uint16_t address, uint8_t data, bool committed) {
		note(ptl::phy_write(gpu, port, PhyLane::Zero, address, data, committed));
	};
	auto modify = [&](PhyLane lane, uint16_t address, uint8_t clear, uint8_t set) {
		note(ptl::phy_modify(gpu, port, lane, address, clear, set, true));
	};

	// Lane 0 holds the PLL's registers, also for reversed lanes.
	for (unsigned i = 0; i < c10_pll.pll.size(); i++)
		write(c10::vdr_pll0 + i, c10_pll.pll[i], i % 4 == 0);
	write(c10::vdr_cmn0, c10_pll.cmn, true);
	write(c10::vdr_tx0, c10_pll.tx, true);
	for (auto lane : regs::all<PhyLane, G>)
		modify(lane, cx0::vdr_custom_width, cx0::custom_width_mask, 0);
	modify(PhyLane::Zero, c10::vdr_control1, 0, c10::control_master_lane | c10::control_update_cfg);

	note(ptl::begin_phy_access(gpu, port));
	for (unsigned ln = 0; ln < num_tx; ln++)
		modify(
		    static_cast<PhyLane>(ln / 2),
		    cx0::tx_control2(ln),
		    cx0::control2_disable_tx,
		    config.disabled_tx & (1 << ln) ? cx0::control2_disable_tx : 0
		);
	for (auto lane : regs::all<PhyLane, G>)
		modify(lane, c10::vdr_control1, 0, c10::control_update_cfg);
	return err;
}

// The same for a C20 PHY, whose configuration lies in its SRAM. Linux: intel_cx0_phy.c,
// intel_c20_pll_program() and intel_cx0_program_phy_lane()
template <Generation G>
LilError write_c20_config(GpuImpl<G> *gpu, Port port, const ptl::PllConfig &config) {
	namespace cx0 = ptl::cx0;
	namespace c20 = ptl::c20;
	const auto &pll = *config.c20;

	// The new configuration goes into the context that the PHY does not use.
	auto serdes_rate = ptl::phy_read(gpu, port, PhyLane::Zero, c20::vdr_serdes_rate);
	if (!serdes_rate)
		return serdes_rate.error();
	bool use_b = !(*serdes_rate & c20::serdes_context_b);
	const auto &context = use_b ? c20::context_b : c20::context_a;

	LilError err = LIL_SUCCESS;
	auto note = [&](LilError result) {
		if (err == LIL_SUCCESS)
			err = result;
	};
	auto write_words = [&](uint16_t address, const auto &words) {
		for (auto word : words)
			note(ptl::c20_sram_write(gpu, port, address--, word));
	};
	auto modify = [&](PhyLane lane, uint16_t address, uint8_t clear, uint8_t set) {
		note(ptl::phy_modify(gpu, port, lane, address, clear, set, true));
	};
	auto modify_both = [&](uint16_t address, uint8_t clear, uint8_t set) {
		for (auto lane : regs::all<PhyLane, G>)
			modify(lane, address, clear, set);
	};

	// Calibrate the PLL anew, in case that the PHY ran another protocol before.
	for (unsigned i = 0; i < c20::num_cal_done_banks; i++)
		note(ptl::c20_sram_write(gpu, port, c20::mpllb_cal_done_bank + i, 0));
	lil_usleep(cal_done_delay_us);

	write_words(context.tx, pll.tx);
	write_words(context.cmn, pll.cmn);
	write_words(context.mpllb, pll.mpllb);
	modify_both(cx0::vdr_custom_width, cx0::custom_width_mask, pll.custom_width);
	modify_both(c20::vdr_serdes_rate, c20::serdes_rate_mask, pll.serdes_rate);
	modify_both(c20::vdr_hdmi_rate, c20::hdmi_rate_mask, pll.hdmi_rate);
	// The PHY must not switch to a context that was not written in full.
	if (err != LIL_SUCCESS)
		return err;
	modify_both(
	    c20::vdr_serdes_rate, c20::serdes_context_b, use_b ? c20::serdes_context_b : uint8_t{0}
	);

	for (unsigned ln = 0; ln < num_tx; ln++)
		modify(
		    static_cast<PhyLane>(ln / 2),
		    cx0::tx_control2(ln),
		    cx0::control2_disable_tx,
		    config.disabled_tx & (1 << ln) ? cx0::control2_disable_tx : 0
		);
	return err;
}

// Reads the context that the PHY uses. Linux: intel_cx0_phy.c, intel_c20pll_readout_hw_state() and
// intel_c20_readout_vdr_params()
template <Generation G>
ptl::c20::Pll read_c20_pll(GpuImpl<G> *gpu, Port port) {
	namespace cx0 = ptl::cx0;
	namespace c20 = ptl::c20;

	auto read = [&](uint16_t address) -> uint8_t {
		return ptl::phy_read(gpu, port, PhyLane::Zero, address).value_or(0);
	};
	auto read_words = [&](uint16_t address, auto &words) {
		for (auto &word : words)
			word = ptl::c20_sram_read(gpu, port, address--).value_or(0);
	};

	c20::Pll pll;
	uint8_t serdes_rate = read(c20::vdr_serdes_rate);
	const auto &context = serdes_rate & c20::serdes_context_b ? c20::context_b : c20::context_a;
	pll.custom_width = read(cx0::vdr_custom_width) & cx0::custom_width_mask;
	pll.serdes_rate = serdes_rate & c20::serdes_rate_mask;
	pll.hdmi_rate = read(c20::vdr_hdmi_rate) & c20::hdmi_rate_mask;
	read_words(context.tx, pll.tx);
	read_words(context.cmn, pll.cmn);
	read_words(context.mpllb, pll.mpllb);
	return pll;
}

void log_c20_pll(const ptl::c20::Pll &pll) {
	const auto &m = pll.mpllb;
	lil_log(
	    INFO,
	    "ptl: C20 PLL at %u kHz: tx %04x %04x %04x, cmn %04x %04x %04x %04x, MPLLB %04x %04x %04x "
	    "%04x %04x %04x %04x %04x %04x %04x %04x; custom width %u, protocol and rate %#x, HDMI "
	    "rate %u\n",
	    ptl::c20::pll_rate(pll),
	    pll.tx[0],
	    pll.tx[1],
	    pll.tx[2],
	    pll.cmn[0],
	    pll.cmn[1],
	    pll.cmn[2],
	    pll.cmn[3],
	    m[0],
	    m[1],
	    m[2],
	    m[3],
	    m[4],
	    m[5],
	    m[6],
	    m[7],
	    m[8],
	    m[9],
	    m[10],
	    pll.custom_width,
	    pll.serdes_rate,
	    pll.hdmi_rate
	);
}

// The clocks and power states for a port whose lanes lanes are used.
ptl::PllConfig compute_port_clock(uint8_t lanes, bool reversal, bool ssc) {
	// The lane that generates the port's clock. Linux: intel_cx0_phy.c, intel_cx0pll_enable(),
	// intel_program_port_clock_ctl(), intel_cx0_setup_powerdown() and
	// intel_cx0_program_phy_lane()
	uint8_t master = reversal ? 0b10 : 0b01;
	uint8_t disabled = reversal ? 0b1111 >> lanes : 0b1111 << lanes & 0b1111;
	return {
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
	    .c10 = std::nullopt,
	    .c20 = std::nullopt,
	};
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
PllConfig read_pll(GpuImpl<G> *gpu, Port port) {
	auto mmio = gpu->mmio();
	auto clock = regs::read<PORT_CLOCK_CTL>(mmio, port);
	auto buf3 = regs::read<PORT_BUF_CTL3>(mmio, port);
	PllConfig pll{
	    .pll_requests = lane_mask(
	        get<PORT_CLOCK_CTL::Lane0PllRequest>(clock), get<PORT_CLOCK_CTL::Lane1PllRequest>(clock)
	    ),
	    .pll_acks = pll_acks(clock),
	    .refclk_requests = lane_mask(
	        get<PORT_CLOCK_CTL::Lane0RefclkRequest>(clock),
	        get<PORT_CLOCK_CTL::Lane1RefclkRequest>(clock)
	    ),
	    .refclk_acks = refclk_acks(clock),
	    .ddi_clock = get<PORT_CLOCK_CTL::DdiClockSelect>(clock),
	    .forward_clock = get<PORT_CLOCK_CTL::ForwardClockUngate>(clock),
	    .lane1_clock = get<PORT_CLOCK_CTL::Lane1ClockSelect>(clock),
	    .ssc = get<PORT_CLOCK_CTL::SscEnablePllB>(clock),
	    .ready_state = get<PORT_BUF_CTL2::ReadyState>(regs::read<PORT_BUF_CTL2>(mmio, port)),
	    .active_state = get<PORT_BUF_CTL3::ActiveState>(buf3),
	    .staggering_delay = get<PORT_BUF_CTL3::PllLaneStaggeringDelay>(buf3),
	    .c10 = std::nullopt,
	    .c20 = std::nullopt,
	};

	// The PHY only answers while its PLL runs. Linux: intel_cx0_phy.c,
	// intel_cx0pll_readout_hw_state(), intel_c10pll_readout_hw_state(),
	// intel_c20pll_readout_hw_state() and intel_readout_lane_count()
	if (!pll.pll_requests)
		return pll;
	auto read = [&](PhyLane lane, uint16_t address) {
		return phy_read(gpu, port, lane, address).value_or(0);
	};
	if (port == Port::A) {
		if (begin_phy_access(gpu, port) != LIL_SUCCESS)
			return pll;
		auto &c10_pll = pll.c10.emplace();
		for (unsigned i = 0; i < c10_pll.pll.size(); i++)
			c10_pll.pll[i] = read(PhyLane::Zero, c10::vdr_pll0 + i);
		c10_pll.cmn = read(PhyLane::Zero, c10::vdr_cmn0);
		c10_pll.tx = read(PhyLane::Zero, c10::vdr_tx0);
	} else {
		program_msgbus_timer(gpu, port);
		pll.c20 = read_c20_pll(gpu, port);
	}
	for (unsigned ln = 0; ln < num_tx; ln++) {
		if (read(static_cast<PhyLane>(ln / 2), cx0::tx_control2(ln)) & cx0::control2_disable_tx)
			pll.disabled_tx |= 1 << ln;
	}
	return pll;
}

template PllConfig read_pll(GpuImpl<Generation::PantherLake> *, Port);

void log_pll(Port port, const PllConfig &pll) {
	lil_log(
	    INFO,
	    "ptl: port %s's PLL: lanes requested %#x, acknowledged %#x, reference clock requested %#x, "
	    "acknowledged %#x, DDI clock %#x%s%s%s; lane states ready %#x, active %#x, staggering %u; "
	    "disabled transmitters %#x\n",
	    port_name(port),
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
	if (pll.c20)
		log_c20_pll(*pll.c20);
	if (!pll.c10)
		return;
	const auto &c = *pll.c10;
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

PllConfig compute_edp_pll(uint32_t rate, uint8_t lanes, bool reversal, bool ssc) {
	auto pll = compute_port_clock(lanes, reversal, ssc);
	pll.c10.emplace();
	for (const auto &entry : c10::edp_plls) {
		if (entry.rate == rate)
			pll.c10 = entry.pll;
	}
	if (!ssc)
		std::fill(pll.c10->pll.begin() + c10::ssc_begin, pll.c10->pll.begin() + c10::ssc_end, 0);
	return pll;
}

PllConfig compute_hdmi_pll(uint32_t rate, bool reversal) {
	// Linux: intel_cx0_phy.c, intel_c20pll_calc_state()
	constexpr uint8_t lanes = 4;
	auto pll = compute_port_clock(lanes, reversal, false);
	pll.c20 = c20::compute_hdmi_pll(rate);
	for (const auto &entry : c20::hdmi_plls) {
		// Linux: intel_dpll.c, intel_dpll_clock_matches()
		if (entry.rate + 1 >= rate && entry.rate <= rate + 1)
			pll.c20 = entry.pll;
	}
	return pll;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError enable_pll(GpuImpl<G> *gpu, Port port, const PllConfig &config, uint32_t rate) {
	auto mmio = gpu->mmio();

	// Linux: intel_cx0_phy.c, intel_cx0pll_enable() and intel_program_port_clock_ctl(). The timer
	// of the message buses has to be set before the first power state change.
	program_msgbus_timer(gpu, port);
	regs::modify<PORT_BUF_CTL1>(mmio, port, PORT_BUF_CTL1::PortReversal{config.lane1_clock});
	regs::modify<PORT_CLOCK_CTL>(
	    mmio,
	    port,
	    PORT_CLOCK_CTL::Lane1ClockSelect{config.lane1_clock},
	    PORT_CLOCK_CTL::ForwardClockUngate{config.forward_clock},
	    PORT_CLOCK_CTL::DdiClockSelect{config.ddi_clock},
	    PORT_CLOCK_CTL::SscEnablePllA{false},
	    PORT_CLOCK_CTL::SscEnablePllB{config.ssc}
	);
	reset_lanes(gpu, port, config);
	change_phy_power(gpu, port, config.ready_state);
	auto err =
	    config.c20 ? write_c20_config(gpu, port, config) : write_c10_config(gpu, port, config);
	if (err != LIL_SUCCESS) {
		lil_log(ERROR, "ptl: configuring port %s's PHY failed\n", port_name(port));
		return err;
	}

	regs::write<regs::cpu::DDI_CLK_VALFREQ>(
	    mmio, port, regs::cpu::DDI_CLK_VALFREQ::Frequency{rate}
	);
	regs::modify<PORT_CLOCK_CTL>(
	    mmio,
	    port,
	    PORT_CLOCK_CTL::Lane0PllRequest{(config.pll_requests & 0b01) != 0},
	    PORT_CLOCK_CTL::Lane1PllRequest{(config.pll_requests & 0b10) != 0}
	);
	if (!wait_for(pll_enable_timeout_us, [&] {
		    return pll_acks(regs::read<PORT_CLOCK_CTL>(mmio, port)) == config.pll_acks;
	    })) {
		lil_log(ERROR, "ptl: port %s's PLL does not lock\n", port_name(port));
		return LIL_TIMEOUT;
	}
	return LIL_SUCCESS;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_pll(GpuImpl<G> *gpu, Port port) {
	auto mmio = gpu->mmio();

	// Linux: intel_cx0_phy.c, intel_cx0pll_disable() and cx0_power_control_disable_val()
	program_msgbus_timer(gpu, port);
	change_phy_power(gpu, port, port == Port::A ? state_p2pg : state_p4pg);
	regs::modify<PORT_CLOCK_CTL>(
	    mmio,
	    port,
	    PORT_CLOCK_CTL::Lane0PllRequest{false},
	    PORT_CLOCK_CTL::Lane1PllRequest{false},
	    PORT_CLOCK_CTL::Lane0RefclkRequest{false},
	    PORT_CLOCK_CTL::Lane1RefclkRequest{false}
	);
	regs::write<regs::cpu::DDI_CLK_VALFREQ>(mmio, port, regs::cpu::DDI_CLK_VALFREQ::Frequency{0});
	if (!wait_for(pll_disable_timeout_us, [&] {
		    auto clock = regs::read<PORT_CLOCK_CTL>(mmio, port);
		    return !pll_acks(clock) && !refclk_acks(clock);
	    }))
		lil_log(WARNING, "ptl: port %s's PLL does not stop\n", port_name(port));
	regs::modify<PORT_CLOCK_CTL>(
	    mmio, port, PORT_CLOCK_CTL::DdiClockSelect{PORT_CLOCK_CTL::DdiClock::None}
	);
	regs::modify<PORT_CLOCK_CTL>(mmio, port, PORT_CLOCK_CTL::ForwardClockUngate{false});
}

template LilError enable_pll(GpuImpl<Generation::PantherLake> *, Port, const PllConfig &, uint32_t);
template void disable_pll(GpuImpl<Generation::PantherLake> *, Port);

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
	if (config.c20) {
		const auto &c = *config.c20;
		auto s = state.c20.value_or(c20::Pll{});
		auto check_words = [&](const char *name, const auto &computed, const auto &actual) {
			for (size_t i = 0; i < computed.size(); i++) {
				if (computed[i] == actual[i])
					continue;
				lil_log(
				    WARNING,
				    "ptl: verify: C20 PLL %s word %zu is %#x instead of %#x\n",
				    name,
				    i,
				    actual[i],
				    computed[i]
				);
				same = false;
			}
		};
		check_words("tx", c.tx, s.tx);
		check_words("cmn", c.cmn, s.cmn);
		check_words("MPLLB", c.mpllb, s.mpllb);
		check("C20 custom width", c.custom_width, s.custom_width);
		check("C20 protocol and rate", c.serdes_rate, s.serdes_rate);
		check("C20 HDMI rate", c.hdmi_rate, s.hdmi_rate);
	}
	if (!config.c10)
		return same;
	const auto &c = *config.c10;
	auto s = state.c10.value_or(c10::Pll{});
	check("C10 PLL tx", c.tx, s.tx);
	check("C10 PLL cmn", c.cmn, s.cmn);
	for (size_t i = 0; i < c.pll.size(); i++) {
		if (c.pll[i] == s.pll[i])
			continue;
		lil_log(
		    WARNING,
		    "ptl: verify: C10 PLL register %zu is %#x instead of %#x\n",
		    i,
		    s.pll[i],
		    c.pll[i]
		);
		same = false;
	}
	return same;
}

std::optional<Link> select_link(
    const EdpPort &port, const SinkCaps &sink, uint32_t pixel_clock, uint8_t max_bpc, bool fastest
) {
	// The bits of EdpRejectedRates are in the order of the PLL table.
	auto usable = [&](size_t index) {
		uint32_t rate = c10::edp_plls[index].rate;
		if ((port.max_rate && rate > port.max_rate) || (port.rejected_rates & (1u << index)))
			return false;
		if (sink.num_rates)
			return std::ranges::contains(std::span{sink.rates}.first(sink.num_rates), rate);
		// Sinks without a list only have DisplayPort's standard rates. Linux: intel_dp.c,
		// intel_dp_set_dpcd_sink_rates()
		return rate <= sink.max_rate
		       && (rate == 162'000 || rate == 270'000 || rate == 540'000 || rate == 810'000);
	};
	uint8_t max_lanes = std::min(sink.max_lanes, port.max_lanes.value_or(num_tx));

	// The most bits per color come first, then the lowest (or highest) rate, then the fewest (or
	// most) lanes; bits per color go in steps of 2, as Linux tries bpp in steps of 6. lil has no
	// DSC. Linux: intel_dp.c, intel_dp_max_bpp() and intel_dp_compute_link_config_wide()
	for (uint8_t bpc = max_bpc; bpc >= 6; bpc -= 2) {
		uint64_t data_rate = (uint64_t{pixel_clock} * bpc * 3 + 7) / 8;
		for (size_t n = 0; n < c10::edp_plls.size(); n++) {
			size_t i = fastest ? c10::edp_plls.size() - 1 - n : n;
			if (!usable(i))
				continue;
			for (uint8_t step = 1; step <= num_tx; step *= 2) {
				uint8_t lanes = fastest ? num_tx / step : step;
				uint32_t rate = c10::edp_plls[i].rate;
				if (lanes <= max_lanes && data_rate <= uint64_t{rate} * lanes)
					return Link{.rate = rate, .lanes = lanes, .bpc = bpc};
			}
		}
	}
	return std::nullopt;
}

} // namespace ptl
