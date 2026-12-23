#pragma once

// The drive levels of the C10 PHY for DisplayPort 1.4 links, copied from Linux v7.3,
// drivers/gpu/drm/i915/display/intel_ddi_buf_trans.c, _mtl_c10_trans_dp14.

#include <array>
#include <stdint.h>

namespace ptl::c10 {

struct TransEntry {
	uint8_t vswing;
	uint8_t pre_cursor;
	uint8_t post_cursor;
};

// Indexed by the voltage swing and pre-emphasis levels of DisplayPort link training: the entries
// of swing level 0 with pre-emphasis 0 to 3 come first, then those of swing level 1, and so on.
inline constexpr std::array<TransEntry, 10> trans_dp14 = {{
    {26, 0, 0},  // preset 0
    {33, 0, 6},  // preset 1
    {38, 0, 11}, // preset 2
    {43, 0, 19}, // preset 3
    {39, 0, 0},  // preset 4
    {45, 0, 7},  // preset 5
    {46, 0, 13}, // preset 6
    {46, 0, 0},  // preset 7
    {55, 0, 7},  // preset 8
    {62, 0, 0},  // preset 9
}};

} // namespace ptl::c10
