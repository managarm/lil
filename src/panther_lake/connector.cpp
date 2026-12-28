#include <lil/imports.h>
#include <limits>
#include <span>

#include "src/connector.hpp"
#include "src/dp-aux.hpp"
#include "src/edid.hpp"
#include "src/panther_lake/ptl.hpp"
#include "src/vbt/blocks.hpp"

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
size_t read_edid_modes(GpuImpl<G> *gpu, LilModeInfo *out, size_t max, uint8_t *pnp_id) {
	auto aux = edp_aux<G>();
	DisplayData edid = {};
	if (auto err = dp_aux::read_edid_block(gpu, aux, 0, &edid); err != LIL_SUCCESS) {
		lil_log(WARNING, "ptl: reading the eDP panel's EDID failed (error %d)\n", err);
		return 0;
	}
	constexpr size_t pnp_id_offset = offsetof(DisplayData, vendorId);
	static_assert(
	    offsetof(DisplayData, structVersion) - pnp_id_offset == vbt::LfpPanelData::pnp_id_size
	);
	memcpy(
	    pnp_id,
	    reinterpret_cast<const uint8_t *>(&edid) + pnp_id_offset,
	    vbt::LfpPanelData::pnp_id_size
	);

	uint8_t extension[edid::block_size] = {};
	const uint8_t *cta = nullptr;
	if (edid.numExtensions && dp_aux::read_edid_block(gpu, aux, 1, extension) == LIL_SUCCESS
	    && extension[0] == edid::cta_extension_tag)
		cta = extension;

	size_t count = edid::collect_modes(
	    &edid, cta, 0_kHz, Hertz<Prefix::Kilo>{std::numeric_limits<uint32_t>::max()}, out, max
	);
	for (size_t i = 0; i < count; i++)
		lil_log(
		    INFO,
		    "ptl: EDID mode %dx%d, %u kHz, %d bpc\n",
		    out[i].hactive,
		    out[i].vactive,
		    out[i].clock,
		    out[i].bpc
		);
	if (!count)
		lil_log(WARNING, "ptl: the eDP panel's EDID has no usable mode\n");
	return count;
}

template size_t
read_edid_modes(GpuImpl<Generation::PantherLake> *, LilModeInfo *, size_t, uint8_t *);

} // namespace ptl

template <Generation G>
    requires GenIn<G, regs::PTL>
bool ConnectorOps<G>::connected(GpuImpl<G> *gpu) {
	// The eDP panel is built in.
	return type == EDP || ptl::probe_hdmi(gpu, this);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilConnectorInfo ConnectorOps<G>::info(GpuImpl<G> *gpu) {
	auto modes = static_cast<LilModeInfo *>(lil_malloc(sizeof(LilModeInfo) * ptl::max_edid_modes));
	memset(modes, 0, sizeof(LilModeInfo) * ptl::max_edid_modes);

	std::span<const LilModeInfo> edid_modes;
	if (type == EDP)
		edid_modes = {gpu->edp_modes.data(), gpu->num_edp_modes};
	else if (gpu->hdmi_sink)
		edid_modes = {gpu->hdmi_sink->modes.data(), gpu->hdmi_sink->num_modes};

	size_t usable = 0;
	for (const auto &mode : edid_modes) {
		if (ptl::compute_config(gpu, ptl::connector_port(*this), mode))
			modes[usable++] = mode;
	}
	return {.num_modes = static_cast<uint32_t>(usable), .modes = modes};
}

template struct ConnectorOps<Generation::PantherLake>;
