#include <algorithm>
#include <iterator>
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

// The DVO port values of port TC1. Linux: intel_bios.c, xelpd_port_mapping
constexpr uint8_t dvo_port_dp_f = 13;
constexpr uint8_t dvo_port_hdmi_f = 14;

constexpr uint8_t aux_channel_a = 0x40;

// The GMBUS pin pairs of ChildDevice::DdcPin, from 1 on. Linux: intel_bios.c, adlp_ddc_pin_map
constexpr uint8_t ddc_pins[] = {1, 2, 9, 10, 11, 12};
// The pin pair of TC1 in Linux's intel_gmbus.c, gmbus_pins_mtp
constexpr uint8_t default_ddc_pin = 9;

// The symbol clock in kHz of ChildDevice::DpMaxLinkRate and DpMaxLinkRateLegacy; 0 for no limit.
// Rates that port A does not have count as none. Linux: intel_bios.c,
// parse_bdb_230_dp_max_link_rate() and parse_bdb_216_dp_max_link_rate()
template <typename Child>
uint32_t child_max_rate(const Child &child) {
	if (auto rate = child.template get_if<ChildDevice::DpMaxLinkRate>()) {
		constexpr uint32_t rates[] = {0, 162'000, 270'000, 540'000, 810'000, 0, 0, 0};
		return rates[*rate];
	}
	if (auto rate = child.template get_if<ChildDevice::DpMaxLinkRateLegacy>()) {
		constexpr uint32_t rates[] = {810'000, 540'000, 270'000, 162'000};
		return *rate < std::size(rates) ? rates[*rate] : 810'000;
	}
	return 0;
}

// The eDP panel's port, if that is what the child device describes and lil supports it.
template <typename Child>
std::optional<ptl::EdpPort> edp_port(const vbt::Bdb &bdb, const Child &child) {
	uint16_t type = child.template get<ChildDevice::DeviceType>();
	uint8_t dvo_port = child.template get<ChildDevice::DvoPort>();
	uint8_t aux_channel = child.template get<ChildDevice::AuxChannel>();
	auto name = vbt::dvo_get_name(dvo_port);

	if (!(type & ChildDevice::TypeDisplayPortOutput)
	    || !(type & ChildDevice::TypeInternalConnector))
		return std::nullopt;

	if (dvo_port != dvo_port_dp_a && dvo_port != dvo_port_hdmi_a) {
		lil_log(
		    WARNING,
		    "ptl: the eDP panel on %s is not supported, only port A is\n",
		    name ? name : "an unknown port"
		);
		return std::nullopt;
	}
	if (aux_channel != aux_channel_a) {
		lil_log(
		    WARNING,
		    "ptl: the eDP panel uses AUX channel %#x, which is not supported\n",
		    aux_channel
		);
		return std::nullopt;
	}

	ptl::EdpPort edp;
	edp.lane_reversal = child.template get_if<ChildDevice::LaneReversal>().value_or(false);
	// Linux: intel_bios.c, intel_bios_dp_max_lane_count()
	if (auto lanes = child.template get_if<ChildDevice::DpMaxLaneCount>())
		edp.max_lanes = *lanes + 1;
	edp.max_rate = child_max_rate(child);
	// Linux: intel_bios.c, intel_bios_encoder_reject_edp_rate()
	constexpr uint16_t all_rates = 0xFFF;
	edp.rejected_rates = child.template get_if<ChildDevice::EdpRejectedRates>().value_or(0);
	if (edp.rejected_rates == all_rates)
		edp.rejected_rates = 0;
	if (auto features = bdb.block<vbt::GeneralFeatures>())
		edp.ssc = features->get<vbt::GeneralFeatures::EnableSsc>();
	return edp;
}

// The HDMI connector's port, if that is what the child device describes and lil supports it.
template <typename Child>
std::optional<ptl::HdmiPort> hdmi_port(const Child &child) {
	uint16_t type = child.template get<ChildDevice::DeviceType>();
	uint8_t dvo_port = child.template get<ChildDevice::DvoPort>();
	auto name = vbt::dvo_get_name(dvo_port);

	// Linux: intel_bios.c, intel_bios_encoder_supports_hdmi(). Ports that also carry DisplayPort
	// are left out, as they are USB-C or dual-mode connectors.
	if (!(type & ChildDevice::TypeTmdsDviSignaling) || (type & ChildDevice::TypeNotHdmiOutput)
	    || (type & ChildDevice::TypeDisplayPortOutput))
		return std::nullopt;

	if (dvo_port != dvo_port_dp_f && dvo_port != dvo_port_hdmi_f) {
		lil_log(
		    WARNING,
		    "ptl: the HDMI connector on %s is not supported, only port TC1 is\n",
		    name ? name : "an unknown port"
		);
		return std::nullopt;
	}
	if (child.template get_if<ChildDevice::DedicatedExternal>().value_or(false)) {
		lil_log(
		    WARNING, "ptl: HDMI connectors outside of the Type-C subsystem are not supported\n"
		);
		return std::nullopt;
	}

	ptl::HdmiPort hdmi;
	hdmi.lane_reversal = child.template get_if<ChildDevice::LaneReversal>().value_or(false);
	uint8_t vbt_pin = child.template get<ChildDevice::DdcPin>();
	hdmi.ddc_pin =
	    vbt_pin >= 1 && vbt_pin <= std::size(ddc_pins) ? ddc_pins[vbt_pin - 1] : default_ddc_pin;
	return hdmi;
}

} // namespace

namespace ptl {

VbtPorts vbt_ports(const vbt::Bdb &bdb) {
	VbtPorts ports;
	auto defs = bdb.block<vbt::GeneralDefinitions>();
	if (!defs)
		return ports;

	for (auto child : vbt::child_devices(*defs)) {
		uint16_t type = child.get<ChildDevice::DeviceType>();
		if (!type)
			continue;

		uint8_t dvo_port = child.get<ChildDevice::DvoPort>();
		uint8_t aux_channel = child.get<ChildDevice::AuxChannel>();
		auto name = vbt::dvo_get_name(dvo_port);
		lil_log(
		    INFO,
		    "ptl: VBT child device of type %#x on %s, AUX channel %#x, DDC pin %u\n",
		    type,
		    name ? name : "an unknown port",
		    aux_channel,
		    child.get<ChildDevice::DdcPin>()
		);

		if (auto edp = edp_port(bdb, child)) {
			if (ports.edp)
				lil_log(WARNING, "ptl: the VBT has a second eDP panel on port A; it is ignored\n");
			else
				ports.edp = edp;
		}
		if (auto hdmi = hdmi_port(child)) {
			if (ports.hdmi)
				lil_log(WARNING, "ptl: the VBT has a second HDMI connector; it is ignored\n");
			else
				ports.hdmi = hdmi;
		}
	}

	return ports;
}

VbtBacklight vbt_backlight(const vbt::Bdb &bdb, vbt::Panel panel, regs::PanelController fallback) {
	using vbt::LfpBacklight;

	VbtBacklight backlight;
	backlight.controller = fallback;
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
		lil_log(WARNING, "ptl: the VBT selects backlight controller %u\n", controller);
	} else {
		backlight.controller = static_cast<regs::PanelController>(controller);
	}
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

	return backlight;
}

uint32_t vbt_panel_max_rate(const vbt::Bdb &bdb, vbt::Panel panel) {
	auto edp = bdb.block<vbt::Edp>();
	if (!edp)
		return 0;
	// Linux: intel_bios.c, parse_edp()
	return uint32_t{edp->get_if<vbt::Edp::MaxPortLinkRate>(panel).value_or(0)} * 20;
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
