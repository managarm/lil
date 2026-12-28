#pragma once

// The PLL settings of the C20 PHY for HDMI's TMDS clocks. The table is copied from Linux v7.3,
// drivers/gpu/drm/i915/display/intel_cx0_phy.c, mtl_c20_hdmi_tables, up to the highest clock that
// lil uses.

#include <algorithm>
#include <array>
#include <bit>
#include <stdint.h>

#include "src/panther_lake/ptl.hpp"

namespace ptl::c20 {

struct PllEntry {
	// The TMDS character clock in kHz.
	uint32_t rate;
	Pll pll;
};

inline constexpr std::array<PllEntry, 3> hdmi_plls = {{
    {27000,
	 {.tx = {0xBE88, 0x9800, 0x0000},
	  .cmn = {0x0500, 0x0005, 0x0000, 0x0000},
	  .mpllb =
	      {
              0xA0E0, 0x7D80, 0x0906, 0xBE40, 0x0000, 0x0000, 0x2200, 0x0001, 0x8000, 0x0000, 0x0001
          }}},
    {74250,
	 {.tx = {0xBE88, 0x9800, 0x0000},
	  .cmn = {0x0500, 0x0005, 0x0000, 0x0000},
	  .mpllb =
	      {
              0x609A, 0x7D40, 0xCA06, 0xBE40, 0x0000, 0x0000, 0x2200, 0x0001, 0x5800, 0x0000, 0x0001
          }}},
    {148500,
	 {.tx = {0xBE88, 0x9800, 0x0000},
	  .cmn = {0x0500, 0x0005, 0x0000, 0x0000},
	  .mpllb = {
          0x409A, 0x7D20, 0xCA06, 0xBE40, 0x0000, 0x0000, 0x2200, 0x0001, 0x5800, 0x0000, 0x0001
      }}},
}};

// The settings for a TMDS clock of 25175 to 600000 kHz. Linux: intel_cx0_phy.c,
// intel_c20_compute_hdmi_tmds_pll()
constexpr Pll compute_hdmi_pll(uint32_t rate) {
	auto ilog2 = [](uint64_t value) { return std::bit_width(value) - 1; };
	constexpr uint64_t refclk_hz = 38'400'000;

	// The VCO runs at the bit rate, shifted into the range from 2.5 to 5 GHz.
	uint64_t bit_rate = uint64_t{rate} * 1000 * 10;
	auto tx_clk_div = ilog2(9'999'999'999 / bit_rate);
	auto vco_shift = ilog2(uint64_t{4'999'999'999} * 256 / bit_rate);
	uint64_t vco_hz = (bit_rate << vco_shift) >> 8;
	// In 32.32 fixed point.
	uint64_t multiplier = (vco_hz << 28) / (refclk_hz >> 4);
	// Below 31.25 MHz this is 256, which Linux truncates to the field's 8 bits, i.e. to 0. Whether
	// the hardware wants that or 255 is not known, so lil does what is in use.
	auto div_multiplier = static_cast<uint8_t>((vco_hz * 16 + (bit_rate >> 1)) / bit_rate);
	unsigned vco_range = 0;
	if (vco_hz <= 3'000'000'000)
		vco_range = 3;
	else if (vco_hz <= 3'500'000'000)
		vco_range = 2;
	else if (vco_hz <= 4'000'000'000)
		vco_range = 1;

	auto word = [](uint64_t value) { return static_cast<uint16_t>(value); };
	return {
	    // The second word is that of intel_c20_hdmi_tmds_tx_cgf_1() from display 20 on.
	    .tx = {0xBE88, 0x9805, 0x0000},
	    .cmn = {0x0500, 0x0005, 0x0000, 0x0000},
	    .mpllb = {
	        word(static_cast<uint64_t>(tx_clk_div) << 13 | 2 * (multiplier >> 32)),
	        // CAL_DAC_CODE_31, WORD_CLK_DIV and MPLL_DIV_MULTIPLIER
	        word(31 << 10 | 1 << 8 | div_multiplier),
	        // MPLLB_ANA_FREQ_VCO, CP_PROP_20 and CP_INT_6
	        word(vco_range << 14 | 20 << 7 | 6),
	        // V2I_2, CP_PROP_GS_30 and CP_INT_GS_28
	        word(2 << 14 | 30 << 7 | 28),
	        0x0000,
	        0x0000,
	        // C20_MPLLB_FRACEN and SSC_UP_SPREAD
	        word(1 << 13 | 1 << 9),
	        0xFFFF,
	        word(multiplier >> 16),
	        word(multiplier),
	        0x0001,
	    },
	};
}

// The TMDS clock in kHz that PLL B generates from the 38.4 MHz reference clock. Linux:
// intel_cx0_phy.c, intel_c20pll_calc_port_clock()
constexpr uint32_t pll_rate(const Pll &pll) {
	auto closest = [](uint64_t n, uint64_t d) { return (n + d / 2) / d; };
	const auto &mpllb = pll.mpllb;
	uint64_t frac = 0;
	if (mpllb[6] & (1 << 13))
		frac = mpllb[8] + closest(mpllb[9], std::max<uint64_t>(mpllb[7], 1));
	uint64_t ref = closest(38'400 * 2, uint64_t{1} << ((mpllb[6] >> 10) & 0b111));
	uint64_t vco = closest(ref * ((uint64_t{mpllb[0] & 0xFFFu} << 15) + frac) >> 17, 10);
	return static_cast<uint32_t>(vco << 1 >> (mpllb[0] >> 13) >> (pll.tx[0] & 0b111));
}

static_assert(std::ranges::all_of(hdmi_plls, [](const PllEntry &entry) {
	return pll_rate(entry.pll) == entry.rate;
}));

// The computed settings generate the clock. At 74.25 and 148.5 MHz, they agree with the table
// except for the words that Linux chooses differently there: the charge pump gains, the
// denominator and the transmitters' words. At 27 MHz, Linux's table also has another divider and
// charge pump.
static_assert([] {
	for (uint32_t rate : {25'175u, 65'000u, 108'000u, 138'500u, 148'352u, 154'000u, 165'000u}) {
		uint32_t actual = pll_rate(compute_hdmi_pll(rate));
		if (actual + 1 < rate || actual > rate + 1)
			return false;
	}
	for (const auto &entry : hdmi_plls) {
		if (entry.rate == 27'000)
			continue;
		auto computed = compute_hdmi_pll(entry.rate).mpllb;
		for (size_t i : {0, 1, 2, 6, 8, 9, 10}) {
			if (computed[i] != entry.pll.mpllb[i])
				return false;
		}
	}
	return true;
}());

} // namespace ptl::c20
