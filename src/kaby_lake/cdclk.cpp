#include <lil/imports.h>
#include <lil/intel.h>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "src/base.hpp"
#include "src/kaby_lake/cdclk.hpp"
#include "src/kaby_lake/pcode.hpp"
#include "src/regs.hpp"

namespace {

struct vco_lookup {
	unsigned int decimal;
	unsigned int integer;
};

static struct vco_lookup vco8100_lookup[] = {
    {0x2A1, 0x152},
    {0x382, 0x1C2},
    {0x436, 0x21C},
    {0x544, 0x2A3},
};

static struct vco_lookup vco8640_lookup[] = {
    {0x267, 0x135},
    {0x35E, 0x1B0},
    {0x436, 0x21C},
    {0x4D0, 0x26A},
};

// BXT/GLK take CDCLK from the DE PLL
constexpr uint32_t bxt_reference_khz = 19200;
constexpr uint32_t glk_vco_khz = 633600;

} // namespace

namespace kbl::cdclk {

uint32_t dec_to_int(uint32_t cdclk_freq_decimal) {
	for (size_t i = 0; i < 4; i++) {
		if (vco8100_lookup[i].decimal == cdclk_freq_decimal)
			return vco8100_lookup[i].integer;
		if (vco8640_lookup[i].decimal == cdclk_freq_decimal)
			return vco8640_lookup[i].integer;
	}

	return 0;
}

void set_freq(Gpu *gpu, uint32_t cdclk_freq_int) {
	uint32_t cdfreq_decimal = 0;
	uint32_t cdfreq_select = 0;

	switch (cdclk_freq_int) {
		case 309: {
			cdfreq_decimal = 615;
			cdfreq_select = 0x8000000;
			break;
		}
		case 338: {
			cdfreq_decimal = 673;
			cdfreq_select = 0x8000000;
			break;
		}
		case 432: {
			cdfreq_decimal = 862;
			cdfreq_select = 0;
			break;
		}
		case 450: {
			cdfreq_decimal = 898;
			cdfreq_select = 0;
			break;
		}
		case 540: {
			cdfreq_decimal = 1078;
			cdfreq_select = 0x4000000;
			break;
		}
		case 618: {
			cdfreq_decimal = 1232;
			cdfreq_select = 0xC000000;
			break;
		}
		case 675: {
			cdfreq_decimal = 1348;
			cdfreq_select = 0xC000000;
			break;
		}
		default: {
			lil_log(ERROR, "cdclk_int=%u\n", cdclk_freq_int);
			lil_panic("unhandled cdclk");
		}
	}

	uint32_t big_timeout = 3000;
	uint32_t data0 = 0;
	uint32_t data1 = 0;

	while (1) {
		uint32_t pcode_max_timeout = (big_timeout < 150) ? big_timeout : 150;
		uint32_t pcode_real_timeout = pcode_max_timeout;

		data0 = 3;

		if (!kbl::pcode::rw(
		        gpu, &data0, &data1, pcode::Mailbox::SKL_CDCLK_CONTROL, &pcode_real_timeout
		    ))
			lil_panic("cdclk pcode_rw failed");

		if (data0 & 1) {
			break;
		}

		lil_usleep(10);

		big_timeout = (big_timeout + pcode_real_timeout - pcode_max_timeout) - 10;

		if (!big_timeout)
			lil_panic("timeout in cdclk_set_freq");
	}

	REG(CDCLK_CTL) = cdfreq_decimal | cdfreq_select | (REG(CDCLK_CTL) & 0xF3FFF800);

	lil_usleep(10);

	switch (cdfreq_select) {
		case 0: {
			data0 = 1;
			break;
		}
		case 0x4000000: {
			data0 = 2;
			break;
		}
		case 0x8000000: {
			data0 = 0;
			break;
		}
		case 0xC000000: {
			data0 = 3;
			break;
		}
		default:
			lil_panic("invalid cdfreq_select");
	}

	data1 = 0;

	uint32_t timeout = 100;

	if (!kbl::pcode::rw(gpu, &data0, &data1, pcode::Mailbox::SKL_CDCLK_CONTROL, &timeout))
		lil_panic("timeout in cdclk set");

	gpu->cdclk_freq = cdclk_freq_int;
}

void set_for_pixel_clock(Gpu *gpu, uint32_t *pixel_clock) {
	struct vco_lookup *table = (gpu->vco_8640) ? vco8640_lookup : vco8100_lookup;
	size_t offset = 0;
	uint32_t clock = *pixel_clock;

	while (clock >= 990 * table[offset].integer) {
		if (++offset >= 4) {
			lil_panic("VCO table lookup failed");
		}
	}

	uint32_t cdclk_val = table[offset].integer;

	if (cdclk_val != gpu->cdclk_freq) {
		set_freq(gpu, cdclk_val);
	}
}

void set_bxt_freq(Gpu *gpu, uint32_t cdclk_khz) {
	// BXT/GLK take CDCLK from the DE PLL
	uint32_t ratio = (glk_vco_khz + bxt_reference_khz / 2) / bxt_reference_khz;
	using regs::cpu::BXT_DE_PLL_CTL;
	using regs::cpu::BXT_DE_PLL_ENABLE;

	regs::Mmio<regs::Generation::GeminiLake> mmio{gpu->mmio_start};

	// PCODE has to know about the change before and after it happens
	uint32_t data0 = 0x80000000, data1 = 0;
	uint32_t timeout = 2000;
	if (!kbl::pcode::rw(gpu, &data0, &data1, pcode::Mailbox::HSW_PCODE_DE_WRITE_FREQ_REQ, &timeout))
		lil_panic("GLK CDCLK change notification failed");

	// The DE PLL has to be off while its ratio changes
	auto pll = regs::read<BXT_DE_PLL_ENABLE>(mmio);
	uint32_t old_ratio = regs::get<BXT_DE_PLL_CTL::Ratio>(regs::read<BXT_DE_PLL_CTL>(mmio));
	if (regs::get<BXT_DE_PLL_ENABLE::Enable>(pll) && old_ratio != ratio) {
		regs::write<BXT_DE_PLL_ENABLE>(mmio, BXT_DE_PLL_ENABLE::Enable{false});
		lil_assert(regs::wait<BXT_DE_PLL_ENABLE>(mmio, BXT_DE_PLL_ENABLE::Lock{false}, 1000));
	}

	regs::modify<BXT_DE_PLL_CTL>(mmio, BXT_DE_PLL_CTL::Ratio{static_cast<uint8_t>(ratio)});
	regs::write<BXT_DE_PLL_ENABLE>(mmio, BXT_DE_PLL_ENABLE::Enable{true});
	lil_assert(regs::wait<BXT_DE_PLL_ENABLE>(mmio, BXT_DE_PLL_ENABLE::Lock{true}, 1000));

	uint32_t div = glk_vco_khz / cdclk_khz;
	regs::cpu::CDCLK_CONTROL::Cd2xDivider divider;
	switch (div) {
		case 2:
			divider = regs::cpu::CDCLK_CONTROL::Cd2xDivider::One;
			break;
		case 3:
			divider = regs::cpu::CDCLK_CONTROL::Cd2xDivider::OneAndHalf;
			break;
		case 4:
			divider = regs::cpu::CDCLK_CONTROL::Cd2xDivider::Two;
			break;
		case 8:
			divider = regs::cpu::CDCLK_CONTROL::Cd2xDivider::Four;
			break;
		default:
			lil_panic("unsupported GLK CDCLK divider");
	}
	uint32_t decimal = (cdclk_khz - 1000 + 250) / 500;

	regs::write<regs::cpu::CDCLK_CONTROL>(
	    mmio,
	    regs::cpu::CDCLK_CONTROL::Cd2xDividerSelect{divider},
	    regs::cpu::CDCLK_CONTROL::Cd2xPipe{3},
	    regs::cpu::CDCLK_CONTROL::Decimal{static_cast<uint16_t>(decimal)}
	);

	// Tell PCODE the voltage level the new CDCLK needs
	data0 = (cdclk_khz + 25000 - 1) / 25000;
	data1 = 0;
	timeout = 2000;
	if (!kbl::pcode::rw(gpu, &data0, &data1, pcode::Mailbox::HSW_PCODE_DE_WRITE_FREQ_REQ, &timeout))
		lil_panic("GLK CDCLK change commit failed");

	gpu->cdclk_freq = cdclk_khz / 1000;
}

uint32_t get_bxt_freq(Gpu *gpu) {
	regs::Mmio<regs::Generation::GeminiLake> mmio{gpu->mmio_start};

	auto pll = regs::read<regs::cpu::BXT_DE_PLL_ENABLE>(mmio);
	if (!regs::get<regs::cpu::BXT_DE_PLL_ENABLE::Enable>(pll)
	    || !regs::get<regs::cpu::BXT_DE_PLL_ENABLE::Lock>(pll))
		return 0;

	uint32_t ratio =
	    regs::get<regs::cpu::BXT_DE_PLL_CTL::Ratio>(regs::read<regs::cpu::BXT_DE_PLL_CTL>(mmio));
	uint32_t vco = ratio * bxt_reference_khz;

	uint32_t div = 0;
	switch (regs::get<regs::cpu::CDCLK_CONTROL::Cd2xDividerSelect>(
	    regs::read<regs::cpu::CDCLK_CONTROL>(mmio)
	)) {
		case regs::cpu::CDCLK_CONTROL::Cd2xDivider::One:
			div = 2;
			break;
		case regs::cpu::CDCLK_CONTROL::Cd2xDivider::OneAndHalf:
			div = 3;
			break;
		case regs::cpu::CDCLK_CONTROL::Cd2xDivider::Two:
			div = 4;
			break;
		case regs::cpu::CDCLK_CONTROL::Cd2xDivider::Four:
			div = 8;
			break;
	}
	if (!div)
		return 0;

	return (vco + div / 2) / div;
}

} // namespace kbl::cdclk
