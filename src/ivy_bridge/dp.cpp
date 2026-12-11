#include <algorithm>
#include <lil/imports.h>

#include "src/base.hpp"
#include "src/dpcd.hpp"
#include "src/edid.hpp"
#include "src/ivy_bridge/digital-port.hpp"
#include "src/ivy_bridge/dp.hpp"
#include "src/ivy_bridge/ivb.hpp"

namespace ivb::dp {

namespace {

// DP_AUX_CTL of port B; those of ports C and D follow 0x100 apart.
constexpr uint32_t aux_ctl_base = 0xE4110;

// The 400 us timeout and 10 us precharge, both the defaults.
//
// SNB: IHD-OS-V3 Pt3-05 11, 3.8.2 DP_AUX_CTL, pp. 89-90
constexpr uint32_t aux_timeout_400us = 0b00u << 26;
constexpr uint32_t aux_precharge_10us = 5u << 16;

// RAWCLK_FREQ holds the frequency in MHz in bits 9:0; CPT runs it at 125 MHz.
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.3.5 RAWCLK_FREQ, p. 43
constexpr uint32_t rawclk_freq = 0xC6204;
constexpr uint32_t cpt_rawclk_mhz = 125;

// The ports carry up to 4 lanes at 1.62 or 2.7 Gbps, i.e. symbol clocks of 162 and 270 MHz.
constexpr uint32_t max_lanes = 4;
constexpr uint32_t max_link_clock = 270000;

// The modes reported per connector, as many as managarm looks at.
constexpr size_t max_modes = 4;

// The bits per pixel that modes are reported for.
// TODO: fall back to 18 bpp where the link is too slow.
constexpr uint32_t bpp = 24;

// The symbol clock in kHz of a MAX_LINK_RATE value, which counts 0.27 Gbps.
uint32_t link_clock(uint8_t link_rate) { return uint32_t{link_rate} * 27000; }

} // namespace

LilEncoder *create_encoder(regs::DigitalPort port) {
	auto encoder = static_cast<LilEncoder *>(lil_malloc(sizeof(LilEncoder)));
	memset(encoder, 0, sizeof(*encoder));
	// The DDC pins carry DDC instead of AUX when a DP++ port drives an HDMI adapter.
	encoder->dp.ddc_pin = ivb::ddc_pin(port);
	encoder->dp.aux_ch = static_cast<uint8_t>(AUX_CH_B + std::to_underlying(port));
	return encoder;
}

// The AUX logic runs at twice the 1 MHz bit clock, divided down from rawclk.
dp_aux::Channel aux_channel(Gpu *gpu, const LilConnector *connector) {
	uint32_t rawclk = *reinterpret_cast<volatile uint32_t *>(gpu->mmio_start + rawclk_freq) & 0x3FF;
	if (!rawclk)
		rawclk = cpt_rawclk_mhz;
	uint32_t divider = (rawclk + 1) / 2;

	auto port = std::to_underlying(ivb::digital_port(connector));
	return {
	    .ctl = aux_ctl_base + 0x100 * port,
	    .ctl_bits = aux_timeout_400us | aux_precharge_10us | divider,
	};
}

LilError read_sink_caps(Gpu *gpu, const LilConnector *connector, SinkCaps *caps) {
	uint8_t dpcd[MAX_LANE_COUNT + 1] = {};
	auto err = dp_aux::native_read(gpu, aux_channel(gpu, connector), DPCD_REV, dpcd, sizeof(dpcd));
	if (err != LIL_SUCCESS)
		return err;
	if (!dpcd[DPCD_REV])
		return LIL_UNSUPPORTED;

	*caps = {
	    .dpcd_rev = dpcd[DPCD_REV],
	    .link_clock = std::min(link_clock(dpcd[MAX_LINK_RATE]), max_link_clock),
	    .lanes = std::min<uint32_t>(dpcd[MAX_LANE_COUNT] & MAX_LANE_COUNT_MASK, max_lanes),
	    .enhanced_framing = (dpcd[MAX_LANE_COUNT] & MAX_LANE_COUNT_ENHANCED_FRAME_CAP) != 0,
	};
	return LIL_SUCCESS;
}

// A sink is connected if it answers on the AUX channel with a DPCD. An HDMI adapter on a DP++
// port does not, and is found by the port's HDMI connector instead.
bool is_connected(Gpu *gpu, LilConnector *connector) {
	SinkCaps caps;
	return read_sink_caps(gpu, connector, &caps) == LIL_SUCCESS;
}

// The modes of the sink's EDID that the link, FDI and the pipe can carry at 24 bpp.
LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector) {
	auto modes = static_cast<LilModeInfo *>(lil_malloc(sizeof(LilModeInfo) * max_modes));
	memset(modes, 0, sizeof(LilModeInfo) * max_modes);

	SinkCaps caps;
	if (read_sink_caps(gpu, connector, &caps) != LIL_SUCCESS || !caps.lanes || !caps.link_clock)
		return {.num_modes = 0, .modes = modes};

	auto aux = aux_channel(gpu, connector);
	DisplayData edid = {};
	if (dp_aux::read_edid_block(gpu, aux, 0, &edid) != LIL_SUCCESS)
		return {.num_modes = 0, .modes = modes};

	uint8_t extension[edid::block_size] = {};
	const uint8_t *cta = nullptr;
	if (edid.numExtensions && dp_aux::read_edid_block(gpu, aux, 1, extension) == LIL_SUCCESS
	    && extension[0] == edid::cta_extension_tag)
		cta = extension;

	// Each lane carries 8 bits per symbol.
	auto link_max = static_cast<uint32_t>(uint64_t{caps.link_clock} * caps.lanes * 8 / bpp);
	uint32_t max_clock =
	    std::min({link_max, ivb::max_fdi_pixel_clock(bpp), ivb::max_pipe_pixel_clock});

	size_t count = edid::collect_modes(&edid, cta, 0, max_clock, modes, max_modes);
	if (!count)
		lil_log(WARNING, "dp: the sink has no mode up to %u kHz\n", max_clock);
	return {.num_modes = static_cast<uint32_t>(count), .modes = modes};
}

} // namespace ivb::dp
