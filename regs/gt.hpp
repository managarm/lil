#pragma once

// GT and system agent registers.

#include <stdint.h>

#include "regs/base.hpp"

namespace regs::gt {

// Graphics flush control
//
// A write invalidates the system agent TLBs after GTT entries have changed, before the CPU or the
// display engine use the new pages.
//
// SNB: IHD-OS-V1 Pt3-05 11, 1.2.21 MI_UPDATE_GTT, p. 126
// IVB: IHD-OS-V1 Pt3-05 12, 1.2.21 MI_UPDATE_GTT, p. 191
struct GFX_FLSH_CNTL : Register<GFX_FLSH_CNTL> {
	static constexpr Gens gens = SNB | IVB | KBL | GLK | PTL;
	static constexpr auto addresses = at(0x101008);

	// Any value flushes; lil writes 1 here.
	struct Flush : Field<bool, bit(0)> {};

	using fields = FieldList<Flush>;
};

static_assert(check<GFX_FLSH_CNTL>());

} // namespace regs::gt
