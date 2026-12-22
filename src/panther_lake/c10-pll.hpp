#pragma once

// The PLL settings of the C10 PHY for the link rates of eDP, copied from Linux v7.3,
// drivers/gpu/drm/i915/display/intel_cx0_phy.c, mtl_c10_edp_tables.

#include <algorithm>
#include <array>
#include <stdint.h>

#include "src/panther_lake/ptl.hpp"

namespace ptl::c10 {

struct PllEntry {
	// The link rate as the symbol clock in kHz.
	uint32_t rate;
	Pll pll;
};

// In increasing order of the rate, with spread-spectrum clocking.
inline constexpr std::array<PllEntry, 9> edp_plls = {{
    {162000, {.tx = 0x10, .cmn = 0x21, .pll = {0xB4, 0x00, 0x30, 0x01, 0x26, 0x0C, 0x98,
                                               0x46, 0x01, 0x01, 0x00, 0x00, 0xC0, 0x00,
                                               0x00, 0x02, 0x84, 0x4F, 0xE5, 0x23}}},
    {216000, {.tx = 0x10, .cmn = 0x21, .pll = {0x04, 0x00, 0xA2, 0x01, 0x33, 0x10, 0x75,
                                               0xB3, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
                                               0x00, 0x02, 0x85, 0x0F, 0xE6, 0x23}}},
    {243000, {.tx = 0x10, .cmn = 0x21, .pll = {0x34, 0x00, 0xDA, 0x01, 0x39, 0x12, 0xE3,
                                               0xE9, 0x01, 0x01, 0x00, 0x00, 0x20, 0x00,
                                               0x00, 0x02, 0x85, 0x8F, 0xE6, 0x23}}},
    {270000, {.tx = 0x10, .cmn = 0x21, .pll = {0xF4, 0x00, 0xF8, 0x00, 0x20, 0x0A, 0x29,
                                               0x10, 0x01, 0x01, 0x00, 0x00, 0xA0, 0x00,
                                               0x00, 0x01, 0x84, 0x4F, 0xE5, 0x23}}},
    {324000, {.tx = 0x10, .cmn = 0x21, .pll = {0xB4, 0x00, 0x30, 0x01, 0x26, 0x0C, 0x98,
                                               0x46, 0x01, 0x01, 0x00, 0x00, 0xC0, 0x00,
                                               0x00, 0x01, 0x85, 0x4F, 0xE6, 0x23}}},
    {432000, {.tx = 0x10, .cmn = 0x21, .pll = {0x04, 0x00, 0xA2, 0x01, 0x33, 0x10, 0x75,
                                               0xB3, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
                                               0x00, 0x01, 0x85, 0x0F, 0xE6, 0x23}}},
    {540000, {.tx = 0x10, .cmn = 0x21, .pll = {0xF4, 0x00, 0xF8, 0x00, 0x20, 0x0A, 0x29,
                                               0x10, 0x01, 0x01, 0x00, 0x00, 0xA0, 0x00,
                                               0x00, 0x00, 0x84, 0x4F, 0xE5, 0x23}}},
    {675000, {.tx = 0x10, .cmn = 0x21, .pll = {0xB4, 0x00, 0x3E, 0x01, 0xA8, 0x0C, 0x33,
                                               0x54, 0x01, 0x01, 0x00, 0x00, 0xC8, 0x00,
                                               0x00, 0x00, 0x85, 0x8F, 0xE6, 0x23}}},
    {810000, {.tx = 0x10, .cmn = 0x21, .pll = {0x34, 0x00, 0x84, 0x01, 0x30, 0x0F, 0x3D,
                                               0x98, 0x01, 0x01, 0x00, 0x00, 0xF0, 0x00,
                                               0x00, 0x00, 0x84, 0x0F, 0xE5, 0x23}}},
}};

// The registers that are 0 without spread-spectrum clocking. Linux: intel_cx0_phy.c,
// C10_PLL_SSC_REG_START_IDX and C10_PLL_SSC_REG_COUNT
inline constexpr size_t ssc_begin = 4;
inline constexpr size_t ssc_end = 9;

// The symbol clock in kHz that the PLL generates from the 38.4 MHz reference clock. Linux:
// intel_cx0_phy.c, intel_c10pll_calc_port_clock()
constexpr uint32_t pll_rate(const Pll &c) {
	const auto &pll = c.pll;
	auto closest = [](uint64_t n, uint64_t d) { return (n + d / 2) / d; };
	constexpr uint32_t refclk = 38'400;
	uint32_t quot = 0;
	uint32_t rem = 0;
	uint32_t den = 1;
	if (pll[0] & (1 << 4)) {
		quot = pll[12] << 8 | pll[11];
		rem = pll[14] << 8 | pll[13];
		den = std::max(pll[10] << 8 | pll[9], 1);
	}
	uint32_t multiplier = ((pll[3] & 0xF) << 8 | pll[2]) / 2 + 16;
	uint32_t tx_clk_div = pll[15] & 0b111;
	return static_cast<uint32_t>(closest(
	    uint64_t{refclk} * ((multiplier << 16) + quot) + closest(uint64_t{refclk} * rem, den),
	    uint64_t{10} << (tx_clk_div + 16)
	));
}

static_assert(std::ranges::all_of(edp_plls, [](const PllEntry &entry) {
	return pll_rate(entry.pll) == entry.rate;
}));

} // namespace ptl::c10
