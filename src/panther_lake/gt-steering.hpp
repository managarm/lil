#pragma once

#include <optional>
#include <stddef.h>
#include <stdint.h>

// Which registers of the main GT have several instances. The ranges are those of Linux:
// drivers/gpu/drm/xe/xe_gt_mcr.c, the tables that xe_gt_mcr_init_early() selects for graphics
// versions 20 to 30: xe2lpg_dss_steering_table, xe2lpg_sqidi_psmi_steering_table,
// xe2lpg_instance0_steering_table, xelpg_l3bank_steering_table and xe2_node_steering_table.

namespace ptl::gt {

// What a register has an instance per; it determines which instances exist on this GPU.
enum class Steering : uint8_t { Dss, SqidiPsmi, Instance0, L3Bank, Node };

inline constexpr size_t num_steerings = 5;

struct SteeringRange {
	uint32_t first;
	uint32_t last;
	Steering steering;
};

inline constexpr SteeringRange steering_ranges[] = {
    {0x005200, 0x0052FF, Steering::Dss},       {0x005500, 0x007FFF, Steering::Dss},
    {0x008140, 0x00815F, Steering::Dss},       {0x0094D0, 0x00955F, Steering::Dss},
    {0x009680, 0x0096FF, Steering::Dss},       {0x00D800, 0x00D87F, Steering::Dss},
    {0x00DC00, 0x00DCFF, Steering::Dss},       {0x00DE00, 0x00E8FF, Steering::Dss},
    {0x00E980, 0x00E9FF, Steering::Dss},       {0x013000, 0x0133FF, Steering::Dss},
    {0x000B00, 0x000BFF, Steering::SqidiPsmi}, {0x001000, 0x001FFF, Steering::SqidiPsmi},
    {0x004000, 0x004AFF, Steering::Instance0}, {0x008700, 0x00887F, Steering::Instance0},
    {0x00C800, 0x00CFFF, Steering::Instance0}, {0x00DD00, 0x00DDFF, Steering::Instance0},
    {0x00E900, 0x00E97F, Steering::Instance0}, {0x00F000, 0x00FFFF, Steering::Instance0},
    {0x013400, 0x0135FF, Steering::Instance0}, {0x00B100, 0x00B3FF, Steering::L3Bank},
    {0x00B000, 0x00B0FF, Steering::Node},      {0x00D880, 0x00D8FF, Steering::Node},
};

// Without a value if the register exists once.
constexpr std::optional<Steering> steering_of(uint32_t address) {
	for (const auto &range : steering_ranges) {
		if (address >= range.first && address <= range.last)
			return range.steering;
	}
	return std::nullopt;
}

} // namespace ptl::gt
