#include <algorithm>
#include <lil/imports.h>

#include "src/panther_lake/ptl.hpp"
#include "src/vbt/bdb.hpp"
#include "src/vbt/blocks.hpp"
#include "src/vbt/vbt.hpp"

using vbt::ChildDevice;

namespace {

// The DVO port values of port A. Linux: intel_bios.c, dvo_port_to_port()
constexpr uint8_t dvo_port_hdmi_a = 0;
constexpr uint8_t dvo_port_dp_a = 10;

constexpr uint8_t aux_channel_a = 0x40;

} // namespace

namespace ptl {

std::optional<EdpPort> vbt_edp_port(const vbt::Bdb &bdb) {
	auto defs = bdb.block<vbt::GeneralDefinitions>();
	if (!defs)
		return std::nullopt;

	std::optional<EdpPort> edp;
	for (auto child : vbt::child_devices(*defs)) {
		uint16_t type = child.get<ChildDevice::DeviceType>();
		if (!type)
			continue;

		uint8_t dvo_port = child.get<ChildDevice::DvoPort>();
		uint8_t aux_channel = child.get<ChildDevice::AuxChannel>();
		auto name = vbt::dvo_get_name(dvo_port);
		lil_log(
		    INFO,
		    "ptl: VBT child device of type %#x on %s, AUX channel %#x\n",
		    type,
		    name ? name : "an unknown port",
		    aux_channel
		);

		if (!(type & ChildDevice::TypeDisplayPortOutput)
		    || !(type & ChildDevice::TypeInternalConnector))
			continue;

		if (dvo_port != dvo_port_dp_a && dvo_port != dvo_port_hdmi_a) {
			lil_log(
			    WARNING,
			    "ptl: the eDP panel on %s is not supported, only port A is\n",
			    name ? name : "an unknown port"
			);
			continue;
		}
		if (aux_channel != aux_channel_a) {
			lil_log(
			    WARNING,
			    "ptl: the eDP panel uses AUX channel %#x, which is not supported\n",
			    aux_channel
			);
			continue;
		}
		if (edp) {
			lil_log(WARNING, "ptl: the VBT has a second eDP panel on port A; it is ignored\n");
			continue;
		}

		edp.emplace();
		edp->lane_reversal = child.get_if<ChildDevice::LaneReversal>().value_or(false);
		// Linux: intel_bios.c, intel_bios_dp_max_lane_count()
		if (auto lanes = child.get_if<ChildDevice::DpMaxLaneCount>())
			edp->max_lanes = *lanes + 1;
	}

	return edp;
}

VbtBacklight vbt_backlight(const vbt::Bdb &bdb, vbt::Panel panel) {
	using vbt::LfpBacklight;

	VbtBacklight backlight;
	auto block = bdb.block<LfpBacklight>();
	if (!block) {
		lil_log(WARNING, "ptl: the VBT has no backlight block\n");
		return backlight;
	}
	if (block->get<LfpBacklight::EntrySize>() != LfpBacklight::entry_size) {
		lil_log(
		    WARNING,
		    "ptl: the VBT's backlight entries have %u bytes, not %u\n",
		    block->get<LfpBacklight::EntrySize>(),
		    LfpBacklight::entry_size
		);
		return backlight;
	}

	backlight.type = block->get<LfpBacklight::Type>(panel);
	// Before BDB 191, the PWM of the display engine is the only control method.
	backlight.control_method = block->get_if<LfpBacklight::ControlType>(panel).value_or(2);
	auto controller = block->get_if<LfpBacklight::Controller>(panel).value_or(0);
	if (controller >= regs::index_count<regs::PanelController>) {
		lil_log(WARNING, "ptl: the VBT selects backlight controller %u; using 0\n", controller);
		controller = 0;
	}
	backlight.controller = static_cast<regs::PanelController>(controller);
	backlight.pwm_hz = block->get<LfpBacklight::PwmFreq>(panel).count;
	backlight.active_low = block->get<LfpBacklight::ActiveLowPwm>(panel);

	// Linux: intel_bios.c, parse_lfp_backlight()
	if (auto level = block->get_if<LfpBacklight::BrightnessLevel>(panel)) {
		auto min_level = block->get_if<LfpBacklight::BrightnessMinLevel>(panel).value_or(0);
		auto precision = block->get_if<LfpBacklight::BrightnessPrecisionBits>(panel);
		bool scale = precision ? *precision == 16 : *level > 255;
		// Rounded up, as a level of 0 stands for none.
		auto to_8bit = [&](uint16_t value) -> uint16_t {
			return std::min(scale ? (value + 254) / 255 : value, 255);
		};
		backlight.level = to_8bit(*level);
		backlight.min_level = to_8bit(min_level);
	} else {
		backlight.level = block->get_if<LfpBacklight::Level>(panel).value_or(0);
		backlight.min_level = block->get_if<LfpBacklight::MinBrightness>(panel).value_or(0);
	}

	if (auto edp = bdb.block<vbt::Edp>())
		backlight.off_delay_us = uint32_t{edp->get<vbt::Edp::PowerSeqT9>(panel)} * 100;

	return backlight;
}

PanelDelays vbt_panel_delays(const vbt::Bdb &bdb, vbt::Panel panel) {
	auto edp = bdb.block<vbt::Edp>();
	if (!edp) {
		lil_log(WARNING, "ptl: the VBT has no eDP block\n");
		return {};
	}
	return {
	    .power_up = edp->get<vbt::Edp::PowerSeqT1T3>(panel),
	    .backlight_on = edp->get<vbt::Edp::PowerSeqT8>(panel),
	    .backlight_off = edp->get<vbt::Edp::PowerSeqT9>(panel),
	    .power_down = edp->get<vbt::Edp::PowerSeqT10>(panel),
	    .power_cycle = edp->get<vbt::Edp::PowerSeqT11T12>(panel),
	};
}

} // namespace ptl
