#include <lil/imports.h>
#include <numeric>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/edid.hpp"
#include "src/gmbus.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/avi-infoframe.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;
using regs::get;
using regs::TcPort;
using regs::Transcoder;
using regs::pch::PCH_HPD_ISR;
using regs::pch::SHOTPLUG_CTL_TC;

namespace {

// 7-bit I2C address of the EDID on the DDC pins.
constexpr uint8_t edid_address = 0x50;
constexpr uint8_t edid_header[] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
// Linux: drm_edid.c, edid_block_read()
constexpr int edid_attempts = 4;

// The lowest TMDS clock that Linux computes PLL settings of the C20 PHY for, and the highest one
// that sinks take without declaring it. Linux: intel_cx0_phy.c, intel_c20_compute_hdmi_tmds_pll()
constexpr Hertz<Prefix::Kilo> min_tmds_clock = 25'175_kHz;
constexpr Hertz<Prefix::Kilo> max_tmds_clock = 165_MHz;

bool read_edid_block(Gpu *gpu, LilConnector *connector, unsigned block, uint8_t *out) {
	for (int attempt = 0; attempt < edid_attempts; attempt++) {
		if (!gmbus::read(
		        gpu,
		        connector,
		        edid_address,
		        static_cast<uint8_t>(block * edid::block_size),
		        edid::block_size,
		        out
		    ))
			return false;
		if (!std::accumulate(out, out + edid::block_size, uint8_t{0}))
			return true;
	}
	lil_log(WARNING, "ptl: block %u of the HDMI sink's EDID has a wrong checksum\n", block);
	// KVM switches edit the CTA-861 block without correcting it. Linux: drm_edid.c,
	// edid_block_status_valid()
	return block && out[0] == edid::cta_extension_tag;
}

// Fills out sink from the EDID; false if the sink does not answer with a valid one.
bool read_sink(Gpu *gpu, LilConnector *connector, ptl::HdmiSink &sink) {
	uint8_t *block0 = sink.edid_blocks.data();
	if (!read_edid_block(gpu, connector, 0, block0)
	    || memcmp(block0, edid_header, sizeof(edid_header)))
		return false;
	DisplayData base;
	memcpy(&base, block0, sizeof(base));

	uint8_t *block1 = block0 + edid::block_size;
	const uint8_t *cta = nullptr;
	if (base.numExtensions && read_edid_block(gpu, connector, 1, block1)
	    && block1[0] == edid::cta_extension_tag)
		cta = block1;
	if (cta)
		sink.cta = edid::parse_cta(cta);

	sink.num_modes = edid::collect_modes(
	    &base, cta, min_tmds_clock, max_tmds_clock, sink.modes.data(), sink.modes.size()
	);
	for (auto &mode : sink.modes)
		mode.bpc = ptl::hdmi_bpc;
	return true;
}

void log_sink(const ptl::HdmiSink &sink) {
	lil_log(
	    INFO,
	    "ptl: the HDMI connector has %s sink (hotplug pin %u, detection %s)\n",
	    !sink.connected ? "no"
		: sink.cta.hdmi ? "an HDMI"
		                : "a DVI",
	    sink.hotplug_pin,
	    sink.hotplug_detection ? "on" : "off"
	);
	if (!sink.connected)
		return;
	lil_log(
	    INFO,
	    "ptl: the HDMI sink's RGB quantization range is %sselectable\n",
	    sink.cta.rgb_range_selectable ? "" : "not "
	);
	for (size_t i = 0; i < sink.num_modes; i++) {
		const auto &mode = sink.modes[i];
		lil_log(
		    INFO,
		    "ptl: HDMI mode %dx%d, %u kHz, totals %dx%d, sync %d-%d (%d) and %d-%d (%d), video "
		    "code %u\n",
		    mode.hactive,
		    mode.vactive,
		    mode.clock,
		    mode.htotal,
		    mode.vtotal,
		    mode.hsyncStart,
		    mode.hsyncEnd,
		    mode.hsyncPolarity,
		    mode.vsyncStart,
		    mode.vsyncEnd,
		    mode.vsyncPolarity,
		    edid::video_code(mode)
		);
	}
	if (!sink.num_modes)
		lil_log(WARNING, "ptl: the HDMI sink has no mode up to %u kHz\n", max_tmds_clock.kHz());
}

template <Generation G>
void disable_packets(regs::Mmio<G> mmio, Transcoder transcoder) {
	regs::modify<TRANSCODER_DIP_CTL>(
	    mmio,
	    transcoder,
	    TRANSCODER_DIP_CTL::DrmEnable{false},
	    TRANSCODER_DIP_CTL::AdaptiveSyncEnable{false},
	    TRANSCODER_DIP_CTL::VscEnable{false},
	    TRANSCODER_DIP_CTL::GcpEnable{false},
	    TRANSCODER_DIP_CTL::AviEnable{false},
	    TRANSCODER_DIP_CTL::VendorEnable{false},
	    TRANSCODER_DIP_CTL::GmpEnable{false},
	    TRANSCODER_DIP_CTL::SpdEnable{false}
	);
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
bool probe_hdmi(GpuImpl<G> *gpu, LilConnector *connector) {
	auto mmio = gpu->mmio();

	HdmiSink sink;
	sink.hotplug_pin = get<PCH_HPD_ISR::TcHotplug>(regs::read<PCH_HPD_ISR>(mmio), TcPort::Tc1);
	sink.hotplug_detection =
	    get<SHOTPLUG_CTL_TC::Enable>(regs::read<SHOTPLUG_CTL_TC>(mmio), TcPort::Tc1);
	// The pin is only known to follow the sink while the firmware left the detection on.
	if (sink.hotplug_pin || !sink.hotplug_detection)
		sink.connected = read_sink(gpu, connector, sink);

	const auto &last = gpu->hdmi_sink;
	bool changed =
	    !last || last->connected != sink.connected || last->edid_blocks != sink.edid_blocks;
	gpu->hdmi_sink = sink;
	if (changed)
		log_sink(sink);
	return sink.connected;
}

template bool probe_hdmi(GpuImpl<Generation::PantherLake> *, LilConnector *);

LilError compute_hdmi_config(
    ModeConfig &config, const LilModeInfo &mode, const edid::CtaInfo &sink, bool reversal
) {
	if (config.pixel_clock < min_tmds_clock.kHz() || config.pixel_clock > max_tmds_clock.kHz())
		return LIL_UNSUPPORTED;
	config.bpc = hdmi_bpc;
	// Three lanes for the colors and one for the clock.
	config.lanes = 4;
	// With 8 bits per color, a TMDS character carries a color of a pixel.
	config.port_clock = config.pixel_clock;
	config.pll = compute_hdmi_pll(config.port_clock, reversal);

	// Linux: intel_hdmi.c, intel_hdmi_compute_config()
	auto &hdmi = config.hdmi.emplace();
	if (!sink.hdmi) {
		hdmi.mode = TRANSCODER_DDI_FUNC_CTL::Mode::Dvi;
		return LIL_SUCCESS;
	}
	hdmi.mode = TRANSCODER_DDI_FUNC_CTL::Mode::Hdmi;
	hdmi.gcp_enabled = true;
	hdmi.avi_enabled = true;
	uint8_t code = edid::video_code(mode);
	auto aspect = avi::PictureAspect::None;
	// All modes that lil knows the code of have square pixels.
	if (code && mode.hactive * 9 == mode.vactive * 16)
		aspect = avi::PictureAspect::SixteenToNine;
	else if (code && mode.hactive * 3 == mode.vactive * 4)
		aspect = avi::PictureAspect::FourToThree;
	// lil always sends the full range, but only says so if the sink's range is selectable: other
	// sinks take the default range of the mode, the limited one for most modes with a code. Linux
	// also says so if the full range is the default, but lil does not know all codes.
	hdmi.avi = avi::infoframe(code, aspect, sink.rgb_range_selectable);
	return LIL_SUCCESS;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
HdmiConfig read_hdmi(regs::Mmio<G> mmio, Transcoder transcoder) {
	auto ctl = regs::read<TRANSCODER_DIP_CTL>(mmio, transcoder);
	HdmiConfig hdmi{
	    .mode = get<TRANSCODER_DDI_FUNC_CTL::ModeSelect>(
	        regs::read<TRANSCODER_DDI_FUNC_CTL>(mmio, transcoder)
	    ),
	    .gcp_enabled = get<TRANSCODER_DIP_CTL::GcpEnable>(ctl),
	    .gcp = regs::read<TRANSCODER_DIP_GCP>(mmio, transcoder).raw(),
	    .avi_enabled = get<TRANSCODER_DIP_CTL::AviEnable>(ctl),
	    .other_packets =
	        get<TRANSCODER_DIP_CTL::DrmEnable>(ctl)
	        || get<TRANSCODER_DIP_CTL::AdaptiveSyncEnable>(ctl)
	        || get<TRANSCODER_DIP_CTL::VscEnable>(ctl) || get<TRANSCODER_DIP_CTL::VendorEnable>(ctl)
	        || get<TRANSCODER_DIP_CTL::GmpEnable>(ctl) || get<TRANSCODER_DIP_CTL::SpdEnable>(ctl),
	};
	[&]<size_t... N>(std::index_sequence<N...>) {
		((hdmi.avi[N] = regs::read<TRANSCODER_DIP_AVI_DATA<N>>(mmio, transcoder).raw()), ...);
	}(std::make_index_sequence<std::tuple_size_v<avi::Infoframe>>{});
	return hdmi;
}

template HdmiConfig read_hdmi(regs::Mmio<Generation::PantherLake>, Transcoder);

void log_hdmi(const HdmiConfig &hdmi) {
	lil_log(
	    INFO,
	    "ptl: HDMI signal of type %u, general control packet %s (%#x), AVI infoframe %s (%08x %08x "
	    "%08x)%s\n",
	    std::to_underlying(hdmi.mode),
	    hdmi.gcp_enabled ? "enabled" : "disabled",
	    hdmi.gcp,
	    hdmi.avi_enabled ? "enabled" : "disabled",
	    hdmi.avi[0],
	    hdmi.avi[1],
	    hdmi.avi[2],
	    hdmi.other_packets ? ", and other packets" : ""
	);
}

bool verify_hdmi(const HdmiConfig &config, const HdmiConfig &state) {
	bool same = true;
	auto check = [&](const char *name, unsigned computed, unsigned actual) {
		if (computed == actual)
			return;
		lil_log(WARNING, "ptl: verify: %s is %#x instead of %#x\n", name, actual, computed);
		same = false;
	};
	check("HDMI signal type", std::to_underlying(config.mode), std::to_underlying(state.mode));
	check("general control packet enable", config.gcp_enabled, state.gcp_enabled);
	check("AVI infoframe enable", config.avi_enabled, state.avi_enabled);
	check("other HDMI packets", config.other_packets, state.other_packets);
	if (config.gcp_enabled)
		check("general control packet", config.gcp, state.gcp);
	for (size_t i = 0; config.avi_enabled && i < config.avi.size(); i++) {
		uint32_t mask = i ? ~uint32_t{0} : avi::dword0_mask;
		check("AVI infoframe", config.avi[i], state.avi[i] & mask);
	}
	return same;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void prepare_hdmi_transcoder(GpuImpl<G> *gpu, const ModeConfig &config) {
	auto mmio = gpu->mmio();
	auto transcoder = config.transcoder;
	const auto &hdmi = *config.hdmi;

	// Linux: intel_ddi.c, intel_ddi_pre_enable_hdmi(), after the PLL
	regs::write<TRANSCODER_CLK_SEL>(mmio, transcoder, TRANSCODER_CLK_SEL::Phy{config.clock_phy});

	// Linux: intel_hdmi.c, hsw_set_infoframes() and hsw_write_infoframe()
	disable_packets(mmio, transcoder);
	if (hdmi.gcp_enabled) {
		regs::write<TRANSCODER_DIP_GCP>(
		    mmio, transcoder, regs::Value<TRANSCODER_DIP_GCP, G>{hdmi.gcp}
		);
		regs::modify<TRANSCODER_DIP_CTL>(mmio, transcoder, TRANSCODER_DIP_CTL::GcpEnable{true});
	}
	if (hdmi.avi_enabled) {
		[&]<size_t... N>(std::index_sequence<N...>) {
			(regs::write<TRANSCODER_DIP_AVI_DATA<N>>(
			     mmio, transcoder, typename TRANSCODER_DIP_AVI_DATA<N>::Data{hdmi.avi[N]}
			 ),
			 ...);
		}(std::make_index_sequence<std::tuple_size_v<avi::Infoframe>>{});
		regs::modify<TRANSCODER_DIP_CTL>(mmio, transcoder, TRANSCODER_DIP_CTL::AviEnable{true});
	}
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_hdmi_port(GpuImpl<G> *gpu, const ModeConfig &config) {
	// Linux: intel_ddi.c, intel_ddi_enable_hdmi()
	enable_d2d_link(gpu, config.port);
	if (set_hdmi_signal_levels(gpu, config.port, config.lanes) != LIL_SUCCESS)
		lil_log(WARNING, "ptl: setting the drive levels of HDMI failed\n");
	enable_port_buffer(gpu, config.port, config.buffer);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_hdmi_port(GpuImpl<G> *gpu, Transcoder transcoder) {
	auto mmio = gpu->mmio();

	// Linux: intel_ddi.c, intel_ddi_post_disable_hdmi(), without the PLL
	disable_packets(mmio, transcoder);
	disable_port_buffer(gpu, regs::Port::Tc1);
	regs::write<TRANSCODER_CLK_SEL>(mmio, transcoder, regs::Value<TRANSCODER_CLK_SEL, G>{});
}

template void prepare_hdmi_transcoder(GpuImpl<Generation::PantherLake> *, const ModeConfig &);
template void enable_hdmi_port(GpuImpl<Generation::PantherLake> *, const ModeConfig &);
template void disable_hdmi_port(GpuImpl<Generation::PantherLake> *, Transcoder);

} // namespace ptl
