#pragma once

// Registers of the PICA block, which holds the ports' PHY-side registers and AUX channels from
// Lunar Lake on.
//
// PTL: Linux v7.3, drivers/gpu/drm/i915/display/ (cited per register)

#include <stdint.h>

#include "regs/base.hpp"

namespace regs {

// The AUX channels of the PICA block. Port A's channel follows those of the Type-C ports.
//
// PTL: intel_dp_aux_regs.h, __xe2lpd_aux_ch_idx()
enum class AuxChannel : uint8_t { A };

template <>
struct IndexValues<AuxChannel> {
	static constexpr IndexValue values[] = {{"A", PTL}};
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

} // namespace regs::pica
