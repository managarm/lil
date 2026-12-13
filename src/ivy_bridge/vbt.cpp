#include <lil/imports.h>
#include <utility>

#include "regs/pch_display.hpp"
#include "src/edid.hpp"
#include "src/ivy_bridge/ivb.hpp"
#include "src/vbt/bdb.hpp"
#include "src/vbt/blocks.hpp"

using regs::pch::LVDS_CTL;
using vbt::ChildDevice;

namespace {

// The digital port of a child device's DVO port: 1 to 3 for HDMI, 7 to 9 for DisplayPort.
std::optional<regs::DigitalPort> dvo_digital_port(uint8_t dvo_port) {
	switch (dvo_port) {
		case 1:
		case 7:
			return regs::DigitalPort::B;
		case 2:
		case 8:
			return regs::DigitalPort::C;
		case 3:
		case 9:
			return regs::DigitalPort::D;
		default:
			return std::nullopt;
	}
}

// The tables of the panel that the VBT selects.
std::optional<vbt::LfpPanelData> vbt_panel_data(const vbt::Bdb &bdb) {
	auto options = bdb.block<vbt::LfpOptions>();
	if (!options)
		return std::nullopt;

	auto panel = options->get<vbt::LfpOptions::PanelType>();
	if (std::to_underlying(panel) >= vbt::index_count<vbt::Panel>) {
		lil_log(
		    WARNING,
		    "ivb: the VBT selects no LVDS panel (panel type %#x)\n",
		    std::to_underlying(panel)
		);
		return std::nullopt;
	}

	return vbt::lfp_panel_data(bdb, panel);
}

} // namespace

namespace ivb {

std::optional<VbtOutputs> vbt_outputs(const vbt::Bdb &bdb) {
	auto defs = bdb.block<vbt::GeneralDefinitions>();
	if (!defs)
		return std::nullopt;

	std::optional<VbtOutputs> outputs;
	for (auto child : vbt::child_devices(*defs)) {
		uint16_t type = child.get<ChildDevice::DeviceType>();
		if (!type)
			continue;
		if (!outputs)
			outputs.emplace();

		if (type == ChildDevice::TypeLfp || type == ChildDevice::TypeIntLfp) {
			outputs->lvds = true;
			continue;
		}

		auto port = dvo_digital_port(child.get<ChildDevice::DvoPort>());
		if (!port)
			continue;

		// Several child devices may describe one port; it carries what any of them does.
		auto &signals = outputs->ports[std::to_underlying(*port)];
		if (!signals)
			signals.emplace();

		if ((type & ChildDevice::TypeDisplayPortOutput)
		    && (type & ChildDevice::TypeInternalConnector)) {
			lil_log(
			    WARNING,
			    "ivb: the VBT has eDP on port %c, which lil does not support\n",
			    'B' + std::to_underlying(*port)
			);
			continue;
		}

		signals->dvi |= (type & ChildDevice::TypeTmdsDviSignaling) != 0;
		signals->dp |= (type & ChildDevice::TypeDisplayPortOutput) != 0;
	}

	return outputs;
}

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
LvdsPanel lvds_panel(regs::Value<LVDS_CTL, G> port, const vbt::Bdb *bdb) {
	LvdsPanel panel;
	std::optional<vbt::LfpPanelData> data;
	std::optional<LilModeInfo> mode;

	if (bdb) {
		data = vbt_panel_data(*bdb);

		if (auto features = bdb->block<vbt::GeneralFeatures>()) {
			panel.ssc = features->get<vbt::GeneralFeatures::EnableSsc>();
			// The alternate SSC frequency is 100 MHz; lil computes the PCH DPLL divisors for the
			// 120 MHz references only.
			if (panel.ssc && features->get<vbt::GeneralFeatures::SscFreq>()) {
				lil_log(
				    WARNING,
				    "ivb: the VBT asks for 100 MHz SSC, which lil does not support; the LVDS panel "
				    "takes the non-spread reference\n"
				);
				panel.ssc = false;
			}
		}
	}

	if (data) {
		DetailTiming timing;
		static_assert(sizeof(timing) == vbt::LfpPanelData::dtd_size);
		memcpy(&timing, data->dtd, sizeof(timing));
		mode.emplace();
		edid::detail_timing_to_mode(timing, &*mode);
	}

	// The firmware leaves the port configured for the panel, unless it did not light it (with the
	// lid closed, for example); the VBT then has the value it would have programmed, if it is for
	// the panel of the mode above.
	if (regs::get<LVDS_CTL::A0A2ClkAPower>(port) != LVDS_CTL::Power::Up && data && mode
	    && data->fp_timing.get<vbt::FpTiming::XRes>() == mode->hactive
	    && data->fp_timing.get<vbt::FpTiming::YRes>() == mode->vactive)
		port = regs::Value<LVDS_CTL, G>{data->fp_timing.get<vbt::FpTiming::LvdsRegVal>()};

	panel.dual_channel = regs::get<LVDS_CTL::ClkBPower>(port) == LVDS_CTL::Power::Up;
	panel.bpc = regs::get<LVDS_CTL::A3Power>(port) == LVDS_CTL::Power::Up ? 8 : 6;

	if (mode) {
		mode->bpc = panel.bpc;
		mode->bpp = 3 * panel.bpc;
		panel.vbt_mode = mode;
	}

	return panel;
}

template LvdsPanel lvds_panel(regs::Value<LVDS_CTL, Generation::SandyBridge>, const vbt::Bdb *);
template LvdsPanel lvds_panel(regs::Value<LVDS_CTL, Generation::IvyBridge>, const vbt::Bdb *);

} // namespace ivb
