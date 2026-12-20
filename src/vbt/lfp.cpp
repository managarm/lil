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

} // namespace vbt
