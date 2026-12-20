#include <lil/imports.h>
#include <limits>

#include "src/connector.hpp"
#include "src/dp-aux.hpp"
#include "src/edid.hpp"
#include "src/panther_lake/ptl.hpp"

namespace {

constexpr size_t max_modes = 8;

} // namespace

template <Generation G>
    requires GenIn<G, regs::PTL>
bool ConnectorOps<G>::connected(GpuImpl<G> *gpu) {
	// The eDP panel is built in.
	return type == EDP;
}

template <Generation G>
    requires GenIn<G, regs::PTL>
LilConnectorInfo ConnectorOps<G>::info(GpuImpl<G> *gpu) {
	auto modes = static_cast<LilModeInfo *>(lil_malloc(sizeof(LilModeInfo) * max_modes));
	memset(modes, 0, sizeof(LilModeInfo) * max_modes);

	auto aux = ptl::edp_aux<G>();
	DisplayData edid = {};
	if (auto err = dp_aux::read_edid_block(gpu, aux, 0, &edid); err != LIL_SUCCESS) {
		lil_log(WARNING, "ptl: reading the eDP panel's EDID failed (error %d)\n", err);
		return {.num_modes = 0, .modes = modes};
	}

	uint8_t extension[edid::block_size] = {};
	const uint8_t *cta = nullptr;
	if (edid.numExtensions && dp_aux::read_edid_block(gpu, aux, 1, extension) == LIL_SUCCESS
	    && extension[0] == edid::cta_extension_tag)
		cta = extension;

	size_t count = edid::collect_modes(
	    &edid,
	    cta,
	    0_kHz,
	    Hertz<Prefix::Kilo>{std::numeric_limits<uint32_t>::max()},
	    modes,
	    max_modes
	);
	for (size_t i = 0; i < count; i++)
		lil_log(
		    INFO,
		    "ptl: EDID mode %dx%d, %u kHz, %d bpc\n",
		    modes[i].hactive,
		    modes[i].vactive,
		    modes[i].clock,
		    modes[i].bpc
		);
	if (!count)
		lil_log(WARNING, "ptl: the eDP panel's EDID has no usable mode\n");
	return {.num_modes = static_cast<uint32_t>(count), .modes = modes};
}

template struct ConnectorOps<Generation::PantherLake>;
