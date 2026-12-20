#include <lil/imports.h>

#include "src/vbt/bdb.hpp"
#include "src/vbt/blocks.hpp"

namespace vbt {

std::optional<LfpPanelData> lfp_panel_data(const Bdb &bdb, Panel panel) {
	auto ptrs = bdb.block<LfpDataPtrs>();
	auto data = bdb.block<LfpData>();
	if (!ptrs || !data)
		return std::nullopt;

	size_t fp_size = ptrs->get<LfpDataPtrs::FpTimingSize>(panel);
	if (ptrs->get<LfpDataPtrs::NumEntries>() != 3
	    || ptrs->get<LfpDataPtrs::DtdSize>(panel) != LfpPanelData::dtd_size
	    || fp_size < required_size<FpTiming>(bdb.version())) {
		lil_log(WARNING, "VBT: the LFP data table pointers have unexpected table sizes\n");
		return std::nullopt;
	}

	// The pointers count from the start of the BDB header, not from the LFP data block.
	size_t base = bdb.offset_of(data->data());
	auto locate = [&](size_t offset, size_t size) -> const uint8_t * {
		if (offset < base || offset - base > data->size() || data->size() - (offset - base) < size)
			return nullptr;
		return data->data() + (offset - base);
	};

	auto fp = locate(ptrs->get<LfpDataPtrs::FpTimingOffset>(panel), fp_size);
	auto dtd = locate(ptrs->get<LfpDataPtrs::DtdOffset>(panel), LfpPanelData::dtd_size);
	if (!fp || !dtd) {
		lil_log(
		    WARNING,
		    "VBT: the tables of panel %u lie outside the LFP data block\n",
		    static_cast<unsigned>(std::to_underlying(panel))
		);
		return std::nullopt;
	}

	const uint8_t *pnp_id = nullptr;
	if (ptrs->get<LfpDataPtrs::PnpIdSize>(panel) == LfpPanelData::pnp_id_size)
		pnp_id = locate(ptrs->get<LfpDataPtrs::PnpIdOffset>(panel), LfpPanelData::pnp_id_size);

	return LfpPanelData{
	    .fp_timing = {fp, fp_size, bdb.version()},
	    .dtd = dtd,
	    .pnp_id = pnp_id,
	};
}

Panel resolve_panel_type(const Bdb &bdb, const uint8_t *edid_pnp_id) {
	constexpr uint8_t match_pnp_id = 0xFF;

	auto options = bdb.block<LfpOptions>();
	auto vbt_type = options ? std::to_underlying(options->get<LfpOptions::PanelType>()) : 0;
	bool vbt_valid = options && vbt_type < index_count<Panel>;

	if (options && vbt_type == match_pnp_id && edid_pnp_id) {
		// The week and year of manufacture are the last two bytes; an entry without them matches
		// an EDID with any, unless another entry matches in full.
		std::optional<Panel> best;
		for (size_t i = 0; i < index_count<Panel>; i++) {
			auto panel = static_cast<Panel>(i);
			auto data = lfp_panel_data(bdb, panel);
			if (!data || !data->pnp_id)
				continue;
			if (!memcmp(data->pnp_id, edid_pnp_id, LfpPanelData::pnp_id_size)) {
				lil_log(INFO, "VBT: panel %zu has the PnP ID of the EDID\n", i);
				return panel;
			}
			const uint8_t no_date[2] = {};
			if (!best && !memcmp(data->pnp_id, edid_pnp_id, LfpPanelData::pnp_id_size - 2)
			    && !memcmp(data->pnp_id + LfpPanelData::pnp_id_size - 2, no_date, 2))
				best = panel;
		}
		if (best) {
			lil_log(
			    INFO,
			    "VBT: panel %u has the PnP ID of the EDID, without a date\n",
			    static_cast<unsigned>(std::to_underlying(*best))
			);
			return *best;
		}
		lil_log(WARNING, "VBT: no panel has the PnP ID of the EDID\n");
	}

	if (vbt_valid) {
		lil_log(INFO, "VBT: panel type %u\n", static_cast<unsigned>(vbt_type));
		return static_cast<Panel>(vbt_type);
	}

	lil_log(
	    WARNING,
	    "VBT: no usable panel type (%#x); assuming panel 0\n",
	    static_cast<unsigned>(vbt_type)
	);
	return static_cast<Panel>(0);
}

} // namespace vbt
