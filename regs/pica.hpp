#pragma once

// Registers of the PICA block, which holds the ports' PHY-side registers and AUX channels from
// Lunar Lake on.
//
// PTL: Linux v7.3, drivers/gpu/drm/i915/display/ (cited per register)

#include <stdint.h>
#include <utility>

#include "regs/base.hpp"
#include "regs/cpu_display.hpp"

namespace regs {

// The AUX channels of the PICA block. Port A's channel follows those of the Type-C ports.
//
// PTL: intel_dp_aux_regs.h, __xe2lpd_aux_ch_idx()
enum class AuxChannel : uint8_t { A };

template <>
struct IndexValues<AuxChannel> {
	static constexpr IndexValue values[] = {{"A", PTL}};
};

// The two lanes of a port's C10 or C20 PHY, each of which drives two of the port's transmitters and
// has its own message bus.
//
// PTL: intel_cx0_phy.c, INTEL_CX0_LANE0 and INTEL_CX0_LANE1
enum class PhyLane : uint8_t { Zero, One };

template <>
struct IndexValues<PhyLane> {
	static constexpr IndexValue values[] = {{"0", PTL}, {"1", PTL}};
};

// The PHY lanes of all ports, which index the registers of their message buses.
enum class PortLane : uint8_t { A0, A1, Tc1Lane0, Tc1Lane1 };

template <>
struct IndexValues<PortLane> {
	static constexpr IndexValue values[] = {
	    {"A/0", PTL}, {"A/1", PTL}, {"TC1/0", PTL}, {"TC1/1", PTL}
	};
};

constexpr PortLane port_lane(Port port, PhyLane lane) {
	return static_cast<PortLane>(
	    std::to_underlying(port) * index_count<PhyLane> + std::to_underlying(lane)
	);
}

static_assert(port_lane(Port::A, PhyLane::One) == PortLane::A1);
static_assert(port_lane(Port::Tc1, PhyLane::One) == PortLane::Tc1Lane1);

// The ports of the Type-C subsystem, whether they have a USB-C connector or another one.
//
// PTL: intel_display.h, enum tc_port
enum class TcPort : uint8_t { Tc1, Tc2, Tc3, Tc4 };

template <>
struct IndexValues<TcPort> {
	static constexpr IndexValue values[] = {{"TC1", PTL}, {"TC2", PTL}, {"TC3", PTL}, {"TC4", PTL}};
};

} // namespace regs

namespace regs::pica {

#pragma mark - AUX channels

// DisplayPort AUX channel control
//
// The five data registers of the channel follow it, with up to 20 bytes in big-endian order.
//
// PTL: intel_dp_aux_regs.h, XELPDP_DP_AUX_CH_CTL
struct DP_AUX_CH_CTL : Register<DP_AUX_CH_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<AuxChannel>(0x16FA10).stride(0x200);

	enum class Timeout : uint8_t {
		Us400 = 0b00,
		Us600 = 0b01,
		Us800 = 0b10,
		Max = 0b11,
	};

	// Starts a transaction, and reads 1 until it has completed or timed out.
	struct SendBusy : Field<bool, bit(31)> {};
	struct Done : Field<bool, bit(30)> {};
	struct TimeoutError : Field<bool, bit(28)> {};
	// How long to wait for the sink's reply.
	struct TimeoutTimer : Field<Timeout, bits(27, 26)> {};
	struct ReceiveError : Field<bool, bit(25)> {};
	// The bytes sent, including the header, and those received once Done.
	struct MessageSize : Field<uint8_t, bits(24, 20)> {};
	// Powers the channel up. It is ready 600 us later, as the status bit is not to be relied on.
	//
	// PTL: intel_display_power_well.c, xelpdp_aux_power_well_enable()
	struct PowerRequest : Field<bool, bit(19)> {};
	// The sync pulses of fast wake and of other transactions, minus 1.
	struct FastWakeSyncPulses : Field<uint8_t, bits(9, 5)> {};
	struct SyncPulses : Field<uint8_t, bits(4, 0)> {};

	using fields = FieldList<
	    SendBusy,
	    Done,
	    TimeoutError,
	    TimeoutTimer,
	    ReceiveError,
	    MessageSize,
	    PowerRequest,
	    FastWakeSyncPulses,
	    SyncPulses>;
};

static_assert(check<DP_AUX_CH_CTL>());

#pragma mark - Power

// The power well of the Type-C ports' part of the PICA block
//
// PTL: intel_dp_aux_regs.h, XE2LPD_PICA_PW_CTL
struct PICA_PW_CTL : Register<PICA_PW_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x16FE04);

	struct PowerRequest : Field<bool, bit(31)> {};
	struct PowerState : RoField<bool, bit(30)> {};

	using fields = FieldList<PowerRequest, PowerState>;
};

static_assert(check<PICA_PW_CTL>());

#pragma mark - Type-C subsystem

// The Type-C subsystem's status of a port; all ones while it is in its TC-cold power state.
//
// PTL: intel_display_regs.h, TCSS_DDI_STATUS
struct TCSS_DDI_STATUS : Register<TCSS_DDI_STATUS> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = per<TcPort>(0x161500).stride(4);

	// 0 for none, 3 to 5 for C to E. PTL: intel_tc.h, enum intel_tc_pin_assignment
	struct PinAssignment : Field<uint8_t, bits(28, 25)> {};
	// Whether the display may take the port's PHY.
	struct Ready : Field<bool, bit(2)> {};
	// Whether a sink is connected through Thunderbolt or DP alternate mode.
	struct LiveTbt : Field<bool, bit(1)> {};
	struct LiveAlt : Field<bool, bit(0)> {};

	using fields = FieldList<PinAssignment, Ready, LiveTbt, LiveAlt>;
};

// The mailbox through which the display sends commands to the Type-C subsystem.
//
// PTL: intel_cx0_phy_regs.h, TCSS_DISP_MAILBOX_IN_CMD and TCSS_DISP_MAILBOX_IN_DATA
struct TCSS_DISP_MAILBOX_IN_CMD : Register<TCSS_DISP_MAILBOX_IN_CMD> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x161300);

	// Submits the command, and reads 1 until it has been processed.
	struct RunBusy : Field<bool, bit(31)> {};
	struct Command : Field<uint8_t, bits(7, 0)> {};

	using fields = FieldList<RunBusy, Command>;
};

struct TCSS_DISP_MAILBOX_IN_DATA : Register<TCSS_DISP_MAILBOX_IN_DATA> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x161304);

	struct Data : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Data>;
};

static_assert(check<TCSS_DDI_STATUS, TCSS_DISP_MAILBOX_IN_CMD, TCSS_DISP_MAILBOX_IN_DATA>());

#pragma mark - Port buffers

// Port buffer control 1, the PHY-side counterpart of DDI_BUF_CTL.
//
// PTL: intel_cx0_phy_regs.h, XELPDP_PORT_BUF_CTL1
struct PORT_BUF_CTL1 : Register<PORT_BUF_CTL1> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Port>({0x16FA00, 0x16F200});

	enum class Width : uint8_t {
		X1 = 0,
		X2 = 1,
		X4 = 3,
	};

	struct SocPhyReady : RoField<bool, bit(24)> {};
	// 0 for 10-bit data, used for 8b/10b links.
	struct DataWidth : Field<uint8_t, bits(19, 18)> {};
	struct PortReversal : Field<bool, bit(16)> {};
	// Routes the port through Thunderbolt, which only Type-C ports do.
	struct IoSelectTbt : Field<bool, bit(11)> {};
	// Set while the port's PHY is idle: it clears once DDI_BUF_CTL's enable has taken effect.
	struct PhyIdle : RoField<bool, bit(7)> {};
	// Type-C ports only: whether the display owns the PHY, and the power of the Type-C subsystem.
	struct TcPhyOwnership : Field<bool, bit(6)> {};
	struct TcssPowerRequest : Field<bool, bit(5)> {};
	struct TcssPowerState : RoField<bool, bit(4)> {};
	struct PortWidth : Field<Width, bits(3, 1)> {};

	using fields = FieldList<
	    SocPhyReady,
	    DataWidth,
	    PortReversal,
	    IoSelectTbt,
	    PhyIdle,
	    TcPhyOwnership,
	    TcssPowerRequest,
	    TcssPowerState,
	    PortWidth>;
};

// Port buffer control 2: the resets and power states of the lanes of the port's PHY.
//
// PTL: intel_cx0_phy_regs.h, XELPDP_PORT_BUF_CTL2
struct PORT_BUF_CTL2 : Register<PORT_BUF_CTL2> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Port>({0x16FA04, 0x16F204});

	struct Lane0PipeReset : Field<bool, bit(31)> {};
	struct Lane1PipeReset : Field<bool, bit(30)> {};
	// Set while the lane is in reset.
	struct Lane0PhyStatus : RoField<bool, bit(29)> {};
	struct Lane1PhyStatus : RoField<bool, bit(28)> {};
	// Changes the lane's power state to the one below, and reads 1 until it has.
	struct Lane0PowerdownUpdate : Field<bool, bit(25)> {};
	struct Lane1PowerdownUpdate : Field<bool, bit(24)> {};
	struct Lane0PowerdownState : Field<uint8_t, bits(23, 20)> {};
	struct Lane1PowerdownState : Field<uint8_t, bits(19, 16)> {};
	// The power state of lanes that are ready but not active.
	struct ReadyState : Field<uint8_t, bits(7, 4)> {};

	using fields = FieldList<
	    Lane0PipeReset,
	    Lane1PipeReset,
	    Lane0PhyStatus,
	    Lane1PhyStatus,
	    Lane0PowerdownUpdate,
	    Lane1PowerdownUpdate,
	    Lane0PowerdownState,
	    Lane1PowerdownState,
	    ReadyState>;
};

// Port buffer control 3
//
// PTL: intel_cx0_phy_regs.h, XELPDP_PORT_BUF_CTL3
struct PORT_BUF_CTL3 : Register<PORT_BUF_CTL3> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Port>({0x16FA08, 0x16F208});

	struct PllLaneStaggeringDelay : Field<uint8_t, bits(15, 8)> {};
	// The power state of active lanes.
	struct ActiveState : Field<uint8_t, bits(3, 0)> {};

	using fields = FieldList<PllLaneStaggeringDelay, ActiveState>;
};

static_assert(check<PORT_BUF_CTL1, PORT_BUF_CTL2, PORT_BUF_CTL3>());

#pragma mark - Port clocks

// Port clock control: the PLL and reference clock of the lanes of the port's PHY, and the clock
// that the port takes from them.
//
// PTL: intel_cx0_phy_regs.h, XELPDP_PORT_CLOCK_CTL
struct PORT_CLOCK_CTL : Register<PORT_CLOCK_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Port>({0x16FA60, 0x16F260});

	enum class DdiClock : uint8_t {
		None = 0x0,
		MaxPclk = 0x8,
	};

	struct Lane0PllRequest : Field<bool, bit(31)> {};
	struct Lane0PllAck : RoField<bool, bit(30)> {};
	struct Lane0RefclkRequest : Field<bool, bit(29)> {};
	struct Lane0RefclkAck : RoField<bool, bit(28)> {};
	struct Lane1PllRequest : Field<bool, bit(27)> {};
	struct Lane1PllAck : RoField<bool, bit(26)> {};
	struct Lane1RefclkRequest : Field<bool, bit(25)> {};
	struct Lane1RefclkAck : RoField<bool, bit(24)> {};
	struct DdiClockSelect : Field<DdiClock, bits(16, 12)> {};
	struct ForwardClockUngate : Field<bool, bit(10)> {};
	// Takes the clock from lane 1 instead of lane 0, for ports with reversed lanes.
	struct Lane1ClockSelect : Field<bool, bit(8)> {};
	struct SscEnablePllA : Field<bool, bit(1)> {};
	// The C10 PHY's PLL is PLL B.
	struct SscEnablePllB : Field<bool, bit(0)> {};

	using fields = FieldList<
	    Lane0PllRequest,
	    Lane0PllAck,
	    Lane0RefclkRequest,
	    Lane0RefclkAck,
	    Lane1PllRequest,
	    Lane1PllAck,
	    Lane1RefclkRequest,
	    Lane1RefclkAck,
	    DdiClockSelect,
	    ForwardClockUngate,
	    Lane1ClockSelect,
	    SscEnablePllA,
	    SscEnablePllB>;
};

static_assert(check<PORT_CLOCK_CTL>());

#pragma mark - PHY message bus

// Message bus control of a PHY lane: a transaction from the display to the PHY.
//
// PTL: intel_cx0_phy_regs.h, XELPDP_PORT_M2P_MSGBUS_CTL
struct M2P_MSGBUS_CTL : Register<M2P_MSGBUS_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PortLane>({0x16FA40, 0x16FA44, 0x16F240, 0x16F244});

	enum class Command : uint8_t {
		WriteUncommitted = 0x1,
		WriteCommitted = 0x2,
		Read = 0x3,
	};

	// Starts a transaction, and reads 1 until the PHY has taken it.
	struct TransactionPending : Field<bool, bit(31)> {};
	struct CommandType : Field<Command, bits(30, 27)> {};
	struct Data : Field<uint8_t, bits(23, 16)> {};
	// Resets the bus, and reads 1 until it is idle.
	struct TransactionReset : Field<bool, bit(15)> {};
	struct Address : Field<uint16_t, bits(11, 0)> {};

	using fields = FieldList<TransactionPending, CommandType, Data, TransactionReset, Address>;
};

// Message bus status of a PHY lane: the PHY's response.
//
// PTL: intel_cx0_phy_regs.h, XELPDP_PORT_P2M_MSGBUS_STATUS
struct P2M_MSGBUS_STATUS : Register<P2M_MSGBUS_STATUS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PortLane>({0x16FA48, 0x16FA4C, 0x16F248, 0x16F24C});

	enum class Command : uint8_t {
		ReadAck = 0x4,
		WriteAck = 0x5,
	};

	// Set with a response; cleared by writing 1, like ErrorSet.
	struct ResponseReady : Field<bool, bit(31)> {};
	struct CommandType : Field<Command, bits(30, 27)> {};
	struct Data : Field<uint8_t, bits(23, 16)> {};
	struct ErrorSet : Field<bool, bit(15)> {};

	using fields = FieldList<ResponseReady, CommandType, Data, ErrorSet>;
};

// Message bus timer of a PHY lane: how long the hardware waits for a response.
//
// PTL: intel_cx0_phy_regs.h, XELPDP_PORT_MSGBUS_TIMER
struct MSGBUS_TIMER : Register<MSGBUS_TIMER> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<PortLane>({0x16FA58, 0x16FA5C, 0x16F258, 0x16F25C});

	struct TimedOut : Field<bool, bit(31)> {};
	struct Timeout : Field<uint32_t, bits(23, 0)> {};

	using fields = FieldList<TimedOut, Timeout>;
};

static_assert(check<M2P_MSGBUS_CTL, P2M_MSGBUS_STATUS, MSGBUS_TIMER>());

} // namespace regs::pica
