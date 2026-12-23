#include <lil/imports.h>
#include <numeric>

#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/edid.hpp"
#include "src/gmbus.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using regs::get;
using regs::TcPort;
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

LilError compute_hdmi_config(ModeConfig &config, bool reversal) {
	if (config.pixel_clock < min_tmds_clock.kHz() || config.pixel_clock > max_tmds_clock.kHz())
		return LIL_UNSUPPORTED;
	config.bpc = hdmi_bpc;
	// Three lanes for the colors and one for the clock.
	config.lanes = 4;
	// With 8 bits per color, a TMDS character carries a color of a pixel.
	config.port_clock = config.pixel_clock;
	config.pll = compute_hdmi_pll(config.port_clock, reversal);
	return LIL_SUCCESS;
}

} // namespace ptl
