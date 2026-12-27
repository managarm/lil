#include <lil/imports.h>
#include <lil/intel.h>

#include "src/base.hpp"
#include "src/kaby_lake/encoder.hpp"
#include "src/vbt/blocks.hpp"

using vbt::ChildDevice;
using vbt::Edp;
using vbt::GeneralFeatures;
using vbt::LfpBacklight;
using vbt::LfpOptions;

namespace kbl::encoder {

namespace {

// Balance leg values for the iboost levels of child devices.
uint8_t iboost_balance_leg(uint8_t level) {
	switch (level) {
		case 0:
			return 1;
		case 1:
			return 3;
		case 2:
			return 7;
		default:
			return 0;
	}
}

// lil's link rate codes, in units of 270 MHz, for link rates in kHz.
uint8_t link_rate_code(uint32_t khz) {
	switch (khz) {
		case 162000:
			return 6;
		case 270000:
			return 10;
		case 540000:
			return 20;
		default:
			lil_log(ERROR, "unhandled eDP fast link rate %u kHz\n", khz);
			lil_panic("unhandled fast_link_rate");
	}
}

} // namespace

void edp_init(Gpu *gpu, LilEncoder *enc) {
	auto lfp_options = gpu->bdb->block<LfpOptions>();
	if (!lfp_options)
		lil_panic("BDB LFP options not found");

	auto edp = gpu->bdb->block<Edp>();
	if (!edp)
		lil_panic("BDB eDP not found");

	auto lfp_blc = gpu->bdb->block<LfpBacklight>();
	if (!lfp_blc)
		lil_panic("BDB LFP backlight not found");

	vbt::Panel panel = lfp_options->get<LfpOptions::PanelType>();
	if (std::to_underlying(panel) >= vbt::index_count<vbt::Panel>) {
		lil_log(ERROR, "VBT panel type %#x is not supported\n", std::to_underlying(panel));
		lil_panic("unsupported VBT panel type");
	}

	// Without a control type in the VBT, the display's DDI drives the backlight (type 2).
	enc->edp.backlight_control_method_type =
	    lfp_blc->get_if<LfpBacklight::ControlType>(panel).value_or(2);
	enc->edp.backlight_inverter_type = lfp_blc->get<LfpBacklight::Type>(panel);
	enc->edp.backlight_inverter_polarity = lfp_blc->get<LfpBacklight::ActiveLowPwm>(panel);
	enc->edp.pwm_inv_freq = lfp_blc->get<LfpBacklight::PwmFreq>(panel).count;

	// The brightness levels moved in version 234 and are 16 bits wide since; scale them down to
	// the 0 to 255 the rest of the code uses
	if (auto blc = lfp_blc->at_least<234>()) {
		uint16_t level = blc->get<LfpBacklight::BrightnessLevel>(panel);
		uint16_t min_level = blc->get<LfpBacklight::BrightnessMinLevel>(panel);

		bool scale = level > 255;
		if (auto precise = blc->at_least<236>())
			scale = precise->get<LfpBacklight::BrightnessPrecisionBits>(panel) == 16;
		if (scale) {
			level /= 255;
			min_level /= 255;
		}

		if (level > 255)
			level = 255;

		// The level is used as a 0 to 255 fraction, where 0 means full brightness
		enc->edp.initial_brightness = level ? level : 255;
		enc->edp.min_brightness = min_level > 255 ? 255 : min_level;
	} else if (auto old_blc = lfp_blc->in<vbt::min_version, 233>()) {
		// VBTs before version 162 have no level, whose 0 then means full brightness
		uint16_t level = old_blc->get_if<LfpBacklight::Level>(panel).value_or(0);
		enc->edp.initial_brightness = level ? level : 255;
		enc->edp.min_brightness = old_blc->get<LfpBacklight::MinBrightness>(panel);
	}

	enc->edp.ssc_bits = lfp_options->get<LfpOptions::Ssc>(panel);

	auto general_defs = gpu->bdb->block<vbt::GeneralDefinitions>();
	auto children = vbt::child_devices(*general_defs);
	lil_assert(children.size());

	if (gpu->connectors[0].ddi_id) {
		enc->edp.edp_max_lanes = 4;
	} else {
		uint8_t max_lanes = 4;

		// DDI A has two lanes if DDI E, which shares its pins, is in use.
		for (auto dev : children) {
			uint8_t dvo_port = dev.get<ChildDevice::DvoPort>();
			if (dev.get<ChildDevice::DeviceType>() && (dvo_port == 12 || dvo_port == 11))
				max_lanes = 2;
		}

		enc->edp.edp_max_lanes = max_lanes;
	}

	// VBTs before version 173 do not choose the vswing tables; take the normal (not low) ones.
	enc->edp.edp_vswing_preemph = edp->get_if<Edp::VswingPreemph>(panel).value_or(1);
	enc->edp.t3_optimization = edp->get_if<Edp::T3Optimization>(panel).value_or(false);
	enc->edp.t1_t3 = edp->get<Edp::PowerSeqT1T3>(panel);
	enc->edp.t8 = edp->get<Edp::PowerSeqT8>(panel);
	enc->edp.t9 = edp->get<Edp::PowerSeqT9>(panel);
	enc->edp.t10 = edp->get<Edp::PowerSeqT10>(panel);
	enc->edp.t11_12 = (edp->get<Edp::PowerSeqT11T12>(panel) / 1000 + 1);
	enc->edp.edp_fast_link_training = edp->get_if<Edp::FastLinkTraining>(panel).value_or(false);
	enc->edp.edp_fast_link_lanes = edp->get<Edp::FastLinkLanes>(panel);
	enc->edp.pwm_on_to_backlight_enable =
	    edp->get_if<Edp::PwmOnToBacklightEnable>(panel).value_or(0);
	enc->edp.edp_full_link_params_provided =
	    edp->get_if<Edp::FullLinkParamsProvided>(panel).value_or(false);

	auto edp_dev = children[0];
	enc->edp.edp_iboost = edp_dev.get_if<ChildDevice::Iboost>().value_or(false);
	enc->edp.edp_port_reversal = edp_dev.get_if<ChildDevice::LaneReversal>().value_or(false);
	enc->edp.edp_balance_leg_val =
	    iboost_balance_leg(edp_dev.get_if<ChildDevice::DpIboostLevel>().value_or(0));

	// The fast link rate became a link rate in version 224.
	if (auto old = edp->in<vbt::min_version, 223>()) {
		switch (old->get<Edp::FastLinkRate>(panel)) {
			case 0:
				enc->edp.edp_fast_link_rate = 6;
				break;
			case 1:
				enc->edp.edp_fast_link_rate = 10;
				break;
			case 2:
				enc->edp.edp_fast_link_rate = 20;
				break;
			default:
				lil_panic("unhandled fast_link_rate");
		}
	} else if (auto current = edp->at_least<224>()) {
		enc->edp.edp_fast_link_rate =
		    link_rate_code(uint32_t{current->get<Edp::FastLinkTrainingRate>(panel)} * 20);
	}

	switch (edp->get<Edp::ColorDepth>(panel)) {
		case 0:
			enc->edp.edp_color_depth = 18;
			break;
		case 1:
			enc->edp.edp_color_depth = 24;
			break;
		case 2:
			enc->edp.edp_color_depth = 30;
			break;
		case 3:
			enc->edp.edp_color_depth = 36;
			break;
	}

	auto general_features = gpu->bdb->block<GeneralFeatures>();
	if (!general_features)
		lil_panic("BDB general features not found");

	enc->edp.edp_vbios_hotplug_support =
	    general_features->get<GeneralFeatures::VbiosHotplugSupport>();
	enc->edp.dynamic_cdclk_supported = general_features->get<GeneralFeatures::DisplayClockMode>();
}

void dp_init(Gpu *gpu, LilEncoder *enc, const vbt::ChildDeviceView &dev) {
	auto general_features = gpu->bdb->block<GeneralFeatures>();
	if (!general_features)
		lil_panic("BDB general features not found");

	enc->dp.vbios_hotplug_support = general_features->get<GeneralFeatures::VbiosHotplugSupport>();
	enc->dp.ddc_pin = dev.get<ChildDevice::DdcPin>();
	enc->dp.aux_ch = dev.get<ChildDevice::AuxChannel>();

	// Pre-emphasis in bits 2:0, vswing in bits 5:3.
	enc->dp.onboard_redriver_emph_vswing = 0;
	if (auto redriver = dev.at_least<158>()) {
		enc->dp.onboard_redriver_emph_vswing =
		    redriver->get<ChildDevice::DpOnboardRedriverPreemph>()
		    | (redriver->get<ChildDevice::DpOnboardRedriverVswing>() << 3);
	}

	enc->dp.dp_max_link_rate = 0;
	enc->dp.dp_lane_count = 0;
}

void hdmi_init(Gpu *gpu, LilEncoder *enc, const vbt::ChildDeviceView &dev) {
	uint8_t level = dev.get_if<ChildDevice::HdmiIboostLevel>().value_or(0);
	uint8_t iboost_level = iboost_balance_leg(level);
	if (!iboost_level)
		lil_panic("unhandled HDMI iboost level");

	enc->hdmi.ddc_pin = dev.get<ChildDevice::DdcPin>();
	enc->hdmi.aux_ch = dev.get<ChildDevice::AuxChannel>();
	enc->hdmi.iboost_level = iboost_level;
	enc->hdmi.iboost = dev.get_if<ChildDevice::Iboost>().value_or(false);
	enc->hdmi.hdmi_level_shift = dev.get_if<ChildDevice::HdmiLevelShifterValue>().value_or(0);
}

} // namespace kbl::encoder
