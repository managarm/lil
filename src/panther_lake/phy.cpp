#include <lil/imports.h>
#include <utility>

#include "regs/mmio.hpp"
#include "regs/pica.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/c10-trans.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::pica;
using regs::get;
using regs::PhyLane;
using regs::Port;
using regs::port_lane;
using regs::PortLane;

// Transactions with a port's PHY over the message bus of each of its lanes. Linux:
// intel_cx0_phy.c, __intel_cx0_read_once(), __intel_cx0_write_once(), intel_cx0_wait_for_ack()
// and intel_cx0_bus_reset(). PSR and display C-states must be off, which quiesce() sees to.

namespace {

// Linux: intel_cx0_phy_regs.h, XELPDP_MSGBUS_TIMEOUT_MS
constexpr uint64_t msgbus_timeout_us = 1000;
// Transactions are tried this many times. Linux: intel_cx0_phy.c, __intel_cx0_read()
constexpr int msgbus_attempts = 3;
// Linux: intel_cx0_phy_regs.h, XELPDP_PORT_MSGBUS_TIMER_VAL
constexpr uint32_t msgbus_timer = 0xA000;

const char *lane_name(PortLane lane) {
	return regs::IndexValues<PortLane>::values[std::to_underlying(lane)].name;
}

template <Generation G>
void clear_response(regs::Mmio<G> mmio, PortLane lane) {
	regs::modify<P2M_MSGBUS_STATUS>(
	    mmio, lane, P2M_MSGBUS_STATUS::ResponseReady{true}, P2M_MSGBUS_STATUS::ErrorSet{true}
	);
}

template <Generation G>
void bus_reset(regs::Mmio<G> mmio, PortLane lane) {
	regs::write<M2P_MSGBUS_CTL>(mmio, lane, M2P_MSGBUS_CTL::TransactionReset{true});
	if (!ptl::wait_for(msgbus_timeout_us, [&] {
		    return !get<M2P_MSGBUS_CTL::TransactionReset>(regs::read<M2P_MSGBUS_CTL>(mmio, lane));
	    })) {
		lil_log(WARNING, "ptl: the message bus of PHY lane %s does not reset\n", lane_name(lane));
		return;
	}
	clear_response(mmio, lane);
}

template <Generation G>
bool wait_idle(regs::Mmio<G> mmio, PortLane lane) {
	return ptl::wait_for(msgbus_timeout_us, [&] {
		return !get<M2P_MSGBUS_CTL::TransactionPending>(regs::read<M2P_MSGBUS_CTL>(mmio, lane));
	});
}

// The PHY's response to a committed write or a read; resets the bus on a failure.
template <Generation G>
std::expected<uint8_t, LilError>
wait_for_ack(regs::Mmio<G> mmio, PortLane lane, P2M_MSGBUS_STATUS::Command command) {
	regs::Value<P2M_MSGBUS_STATUS, G> status{};
	bool ready = ptl::wait_for(msgbus_timeout_us, [&] {
		status = regs::read<P2M_MSGBUS_STATUS>(mmio, lane);
		return get<P2M_MSGBUS_STATUS::ResponseReady>(status);
	});
	if (!ready || get<P2M_MSGBUS_STATUS::ErrorSet>(status)
	    || get<P2M_MSGBUS_STATUS::CommandType>(status) != command) {
		bus_reset(mmio, lane);
		return std::unexpected(ready ? LIL_UNSUPPORTED : LIL_TIMEOUT);
	}
	return get<P2M_MSGBUS_STATUS::Data>(status);
}

template <Generation G>
std::expected<uint8_t, LilError> read_once(regs::Mmio<G> mmio, PortLane lane, uint16_t address) {
	if (!wait_idle(mmio, lane)) {
		bus_reset(mmio, lane);
		return std::unexpected(LIL_TIMEOUT);
	}
	clear_response(mmio, lane);
	regs::write<M2P_MSGBUS_CTL>(
	    mmio,
	    lane,
	    M2P_MSGBUS_CTL::TransactionPending{true},
	    M2P_MSGBUS_CTL::CommandType{M2P_MSGBUS_CTL::Command::Read},
	    M2P_MSGBUS_CTL::Address{address}
	);
	auto data = wait_for_ack(mmio, lane, P2M_MSGBUS_STATUS::Command::ReadAck);
	if (data)
		clear_response(mmio, lane);
	return data;
}

template <Generation G>
LilError
write_once(regs::Mmio<G> mmio, PortLane lane, uint16_t address, uint8_t data, bool committed) {
	if (!wait_idle(mmio, lane)) {
		bus_reset(mmio, lane);
		return LIL_TIMEOUT;
	}
	clear_response(mmio, lane);
	regs::write<M2P_MSGBUS_CTL>(
	    mmio,
	    lane,
	    M2P_MSGBUS_CTL::TransactionPending{true},
	    M2P_MSGBUS_CTL::CommandType{
	        committed ? M2P_MSGBUS_CTL::Command::WriteCommitted
			          : M2P_MSGBUS_CTL::Command::WriteUncommitted
	    },
	    M2P_MSGBUS_CTL::Data{data},
	    M2P_MSGBUS_CTL::Address{address}
	);
	if (!wait_idle(mmio, lane)) {
		bus_reset(mmio, lane);
		return LIL_TIMEOUT;
	}

	if (committed) {
		if (auto ack = wait_for_ack(mmio, lane, P2M_MSGBUS_STATUS::Command::WriteAck); !ack)
			return ack.error();
	} else if (get<P2M_MSGBUS_STATUS::ErrorSet>(regs::read<P2M_MSGBUS_STATUS>(mmio, lane))) {
		bus_reset(mmio, lane);
		return LIL_UNSUPPORTED;
	}
	clear_response(mmio, lane);
	return LIL_SUCCESS;
}

// Linux: intel_cx0_phy_regs.h, XELPDP_PORT_POWERDOWN_UPDATE_TIMEOUT_MS
constexpr uint64_t powerdown_timeout_us = 2000;

// Overrides the levels of the port's first lanes transmitters. Like Linux, a failed transaction
// does not stop the ones after it; the first error is returned. Linux: intel_cx0_phy.c,
// intel_cx0_phy_set_signal_levels()
template <Generation G>
LilError
write_tx_levels(GpuImpl<G> *gpu, Port port, uint8_t lanes, const ptl::cx0::TxLevels &tx_levels) {
	namespace cx0 = ptl::cx0;

	LilError err = LIL_SUCCESS;
	auto modify = [&](PhyLane lane, uint16_t address, uint8_t clear, uint8_t set) {
		auto result = ptl::phy_modify(gpu, port, lane, address, clear, set, true);
		if (err == LIL_SUCCESS)
			err = result;
	};
	for (unsigned ln = 0; ln < lanes; ln++) {
		auto lane = static_cast<PhyLane>(ln / 2);
		uint8_t levels[] = {tx_levels.pre_cursor, tx_levels.vswing, tx_levels.post_cursor};
		for (unsigned control = 0; control < 3; control++)
			modify(lane, cx0::vdr_override(ln, control), cx0::override_level_mask, levels[control]);
	}
	for (auto lane : regs::all<PhyLane, G>)
		modify(lane, cx0::vdr_ovrd, 0, cx0::ovrd_tx1 | cx0::ovrd_tx2);
	return err;
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void program_msgbus_timer(GpuImpl<G> *gpu, Port port) {
	// Linux: intel_cx0_phy.c, intel_cx0_program_msgbus_timer()
	for (auto lane : regs::all<PhyLane, G>)
		regs::modify<MSGBUS_TIMER>(
		    gpu->mmio(), port_lane(port, lane), MSGBUS_TIMER::Timeout{msgbus_timer}
		);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
std::expected<uint8_t, LilError>
phy_read(GpuImpl<G> *gpu, Port port, PhyLane lane, uint16_t address) {
	auto bus = port_lane(port, lane);
	std::expected<uint8_t, LilError> data = std::unexpected(LIL_TIMEOUT);
	for (int attempt = 0; attempt < msgbus_attempts; attempt++) {
		data = read_once(gpu->mmio(), bus, address);
		if (data)
			return data;
	}
	lil_log(WARNING, "ptl: reading %#x of PHY lane %s failed\n", address, lane_name(bus));
	return data;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError phy_write(
    GpuImpl<G> *gpu, Port port, PhyLane lane, uint16_t address, uint8_t data, bool committed
) {
	auto bus = port_lane(port, lane);
	LilError err = LIL_TIMEOUT;
	for (int attempt = 0; attempt < msgbus_attempts; attempt++) {
		err = write_once(gpu->mmio(), bus, address, data, committed);
		if (err == LIL_SUCCESS)
			return err;
	}
	lil_log(WARNING, "ptl: writing %#x of PHY lane %s failed\n", address, lane_name(bus));
	return err;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError phy_modify(
    GpuImpl<G> *gpu,
    Port port,
    PhyLane lane,
    uint16_t address,
    uint8_t clear,
    uint8_t set,
    bool committed
) {
	// Linux: intel_cx0_phy.c, __intel_cx0_rmw()
	auto old = phy_read(gpu, port, lane, address);
	if (!old)
		return old.error();
	uint8_t value = (*old & ~clear) | set;
	if (value == *old)
		return LIL_SUCCESS;
	return phy_write(gpu, port, lane, address, value, committed);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
std::expected<uint16_t, LilError> c20_sram_read(GpuImpl<G> *gpu, Port port, uint16_t address) {
	// Linux: intel_cx0_phy.c, intel_c20_sram_read(). Lane 0 has the SRAM.
	auto write = [&](uint16_t reg, uint8_t data, bool committed) {
		return phy_write(gpu, port, PhyLane::Zero, reg, data, committed);
	};
	if (auto err = write(c20::sram_read_address_high, address >> 8, false); err != LIL_SUCCESS)
		return std::unexpected(err);
	if (auto err = write(c20::sram_read_address_low, address & 0xFF, true); err != LIL_SUCCESS)
		return std::unexpected(err);
	auto high = phy_read(gpu, port, PhyLane::Zero, c20::sram_read_data_high);
	if (!high)
		return std::unexpected(high.error());
	auto low = phy_read(gpu, port, PhyLane::Zero, c20::sram_read_data_low);
	if (!low)
		return std::unexpected(low.error());
	return static_cast<uint16_t>(*high << 8 | *low);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError c20_sram_write(GpuImpl<G> *gpu, Port port, uint16_t address, uint16_t data) {
	// Linux: intel_cx0_phy.c, intel_c20_sram_write(). The last write commits the word, so it must
	// not follow a failed one.
	const struct {
		uint16_t reg;
		uint8_t data;
		bool committed;
	} writes[] = {
	    {c20::sram_write_address_high, static_cast<uint8_t>(address >> 8), false},
	    {c20::sram_write_address_low, static_cast<uint8_t>(address), false},
	    {c20::sram_write_data_high, static_cast<uint8_t>(data >> 8), false},
	    {c20::sram_write_data_low, static_cast<uint8_t>(data), true},
	};
	for (const auto &w : writes) {
		if (auto err = phy_write(gpu, port, PhyLane::Zero, w.reg, w.data, w.committed);
		    err != LIL_SUCCESS)
			return err;
	}
	return LIL_SUCCESS;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void change_phy_power(GpuImpl<G> *gpu, Port port, uint8_t power_state) {
	auto mmio = gpu->mmio();

	// Linux: intel_cx0_phy.c, intel_cx0_powerdown_change_sequence()
	regs::modify<PORT_BUF_CTL2>(
	    mmio,
	    port,
	    PORT_BUF_CTL2::Lane0PowerdownState{power_state},
	    PORT_BUF_CTL2::Lane1PowerdownState{power_state}
	);
	for (auto lane : regs::all<PhyLane, G>) {
		auto bus = port_lane(port, lane);
		if (!wait_idle(mmio, bus))
			bus_reset(mmio, bus);
	}
	regs::modify<PORT_BUF_CTL2>(
	    mmio,
	    port,
	    PORT_BUF_CTL2::Lane0PowerdownUpdate{true},
	    PORT_BUF_CTL2::Lane1PowerdownUpdate{true}
	);
	if (!wait_for(powerdown_timeout_us, [&] {
		    auto buf = regs::read<PORT_BUF_CTL2>(mmio, port);
		    return !get<PORT_BUF_CTL2::Lane0PowerdownUpdate>(buf)
		           && !get<PORT_BUF_CTL2::Lane1PowerdownUpdate>(buf);
	    }))
		lil_log(
		    WARNING,
		    "ptl: port %s's PHY does not change to power state %#x\n",
		    port_name(port),
		    power_state
		);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError begin_phy_access(GpuImpl<G> *gpu, Port port) {
	// Reading the PHY's registers needs message bus access on the lane. Linux: intel_cx0_phy.c,
	// intel_c10pll_readout_hw_state()
	program_msgbus_timer(gpu, port);
	for (auto lane : regs::all<PhyLane, G>) {
		if (auto err =
		        phy_modify(gpu, port, lane, c10::vdr_control1, 0, c10::control_msgbus_access, true);
		    err != LIL_SUCCESS)
			return err;
	}
	return LIL_SUCCESS;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
std::expected<PhyTx, LilError> read_phy_tx(GpuImpl<G> *gpu, Port port) {
	if (auto err = begin_phy_access(gpu, port); err != LIL_SUCCESS)
		return std::unexpected(err);

	PhyTx tx;
	auto read = [&](PhyLane lane, uint16_t address, uint8_t &out) {
		auto value = phy_read(gpu, port, lane, address);
		if (value)
			out = *value;
		return value.has_value();
	};
	uint8_t cmn3 = 0;
	uint8_t tx1 = 0;
	if (!read(PhyLane::Zero, c10::vdr_cmn3, cmn3) || !read(PhyLane::Zero, c10::vdr_tx1, tx1)
	    || !read(PhyLane::Zero, cx0::vdr_ovrd, tx.overrides))
		return std::unexpected(LIL_TIMEOUT);
	tx.vboost = cmn3 >> c10::level3_shift;
	tx.termctl = tx1 >> c10::level3_shift;
	for (unsigned ln = 0; ln < tx.levels.size(); ln++) {
		auto lane = static_cast<PhyLane>(ln / 2);
		for (unsigned control = 0; control < 3; control++) {
			if (!read(lane, cx0::vdr_override(ln, control), tx.levels[ln][control]))
				return std::unexpected(LIL_TIMEOUT);
			tx.levels[ln][control] &= cx0::override_level_mask;
		}
	}
	return tx;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError set_signal_levels(GpuImpl<G> *gpu, Port port, uint8_t lanes, dp_training::Drive drive) {
	// The table's index of a swing and pre-emphasis level. Linux: intel_ddi.c,
	// index_to_dp_signal_levels
	constexpr uint8_t swing_offsets[] = {0, 4, 7, 9};
	const auto &entry = c10::trans_dp14[swing_offsets[drive.vswing] + drive.preemph];

	// Linux: intel_cx0_phy.c, intel_cx0_phy_set_signal_levels(),
	// intel_c10_get_tx_vboost_lvl() and intel_c10_get_tx_term_ctl() for eDP
	constexpr uint8_t vboost = 4;
	constexpr uint8_t termctl = 2;
	// Like Linux, a failed transaction does not stop the ones after it; the first error is
	// returned.
	program_msgbus_timer(gpu, port);
	LilError err = LIL_SUCCESS;
	auto note = [&](LilError result) {
		if (err == LIL_SUCCESS)
			err = result;
	};
	auto both = [&](uint16_t address, uint8_t clear, uint8_t set, bool committed) {
		for (auto lane : regs::all<PhyLane, G>)
			note(phy_modify(gpu, port, lane, address, clear, set, committed));
	};
	both(c10::vdr_control1, 0, c10::control_msgbus_access, true);
	both(c10::vdr_cmn3, c10::level3_mask, vboost << c10::level3_shift, false);
	both(c10::vdr_tx1, c10::level3_mask, termctl << c10::level3_shift, true);
	note(write_tx_levels(gpu, port, lanes, entry));
	both(c10::vdr_control1, 0, c10::control_update_cfg, true);
	return err;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError set_hdmi_signal_levels(GpuImpl<G> *gpu, Port port, uint8_t lanes) {
	// Linux: intel_ddi_buf_trans.c, _mtl_c20_trans_hdmi, whose first entry Linux always uses
	program_msgbus_timer(gpu, port);
	return write_tx_levels(gpu, port, lanes, {.vswing = 48, .pre_cursor = 0, .post_cursor = 0});
}

void log_phy_tx(const PhyTx &tx) {
	lil_log(
	    INFO,
	    "ptl: PHY vboost %u, termination %u, overrides %#x, transmitter levels (pre-cursor, "
	    "swing, post-cursor) %u/%u/%u, %u/%u/%u, %u/%u/%u, %u/%u/%u\n",
	    tx.vboost,
	    tx.termctl,
	    tx.overrides,
	    tx.levels[0][0],
	    tx.levels[0][1],
	    tx.levels[0][2],
	    tx.levels[1][0],
	    tx.levels[1][1],
	    tx.levels[1][2],
	    tx.levels[2][0],
	    tx.levels[2][1],
	    tx.levels[2][2],
	    tx.levels[3][0],
	    tx.levels[3][1],
	    tx.levels[3][2]
	);
}

template LilError
set_signal_levels(GpuImpl<Generation::PantherLake> *, Port, uint8_t, dp_training::Drive);
template LilError set_hdmi_signal_levels(GpuImpl<Generation::PantherLake> *, Port, uint8_t);
template void program_msgbus_timer(GpuImpl<Generation::PantherLake> *, Port);
template std::expected<uint16_t, LilError>
c20_sram_read(GpuImpl<Generation::PantherLake> *, Port, uint16_t);
template LilError c20_sram_write(GpuImpl<Generation::PantherLake> *, Port, uint16_t, uint16_t);
template void change_phy_power(GpuImpl<Generation::PantherLake> *, Port, uint8_t);
template LilError begin_phy_access(GpuImpl<Generation::PantherLake> *, Port);
template std::expected<PhyTx, LilError> read_phy_tx(GpuImpl<Generation::PantherLake> *, Port);
template std::expected<uint8_t, LilError>
phy_read(GpuImpl<Generation::PantherLake> *, Port, PhyLane, uint16_t);
template LilError
phy_write(GpuImpl<Generation::PantherLake> *, Port, PhyLane, uint16_t, uint8_t, bool);
template LilError
phy_modify(GpuImpl<Generation::PantherLake> *, Port, PhyLane, uint16_t, uint8_t, uint8_t, bool);

} // namespace ptl
