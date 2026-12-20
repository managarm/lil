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

} // namespace ptl
