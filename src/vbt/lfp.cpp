#include <lil/imports.h>

#include "src/vbt/bdb.hpp"
#include "src/vbt/blocks.hpp"

namespace vbt {

namespace {

// Where the tables of a panel lie in the LFP data block, as offsets into the block.
struct LfpTables {
	size_t fp_offset;
	size_t fp_size;
	size_t dtd_offset;
	std::optional<size_t> pnp_id_offset;
};

std::optional<LfpTables> tables_from_ptrs(
    const Bdb &bdb, const BlockView<LfpDataPtrs> &ptrs, const BlockView<LfpData> &data, Panel panel
) {
	size_t fp_size = ptrs.get<LfpDataPtrs::FpTimingSize>(panel);
	if (ptrs.get<LfpDataPtrs::NumEntries>() != 3
	    || ptrs.get<LfpDataPtrs::DtdSize>(panel) != LfpPanelData::dtd_size
	    || fp_size < required_size<FpTiming>(bdb.version())) {
		lil_log(WARNING, "VBT: the LFP data table pointers have unexpected table sizes\n");
		return std::nullopt;
	}

	// The pointers count from the start of the BDB header, not from the LFP data block.
	size_t base = bdb.offset_of(data.data());
	auto relative = [&](size_t offset) -> std::optional<size_t> {
		if (offset < base)
			return std::nullopt;
		return offset - base;
	};

	auto fp = relative(ptrs.get<LfpDataPtrs::FpTimingOffset>(panel));
	auto dtd = relative(ptrs.get<LfpDataPtrs::DtdOffset>(panel));
	if (!fp || !dtd)
		return std::nullopt;

	std::optional<size_t> pnp_id;
	if (ptrs.get<LfpDataPtrs::PnpIdSize>(panel) == LfpPanelData::pnp_id_size)
		pnp_id = relative(ptrs.get<LfpDataPtrs::PnpIdOffset>(panel));

	return LfpTables{
	    .fp_offset = *fp,
	    .fp_size = fp_size,
	    .dtd_offset = *dtd,
	    .pnp_id_offset = pnp_id,
	};
}

// Recent VBTs have no LFP data table pointers; their LFP data block holds the FP timing table, the
// DTD and the PnP ID of each panel back to back. Linux: intel_bios.c, generate_lfp_data_ptrs()
std::optional<LfpTables>
tables_without_ptrs(const Bdb &bdb, const BlockView<LfpData> &data, Panel panel) {
	constexpr size_t fp_size = 38;
	constexpr size_t entry_size = fp_size + LfpPanelData::dtd_size + LfpPanelData::pnp_id_size;

	if (bdb.version() < 155 || data.size() < index_count<Panel> * entry_size) {
		lil_log(WARNING, "VBT: no LFP data table pointers, and no tables of the known size\n");
		return std::nullopt;
	}

	size_t entry = std::to_underlying(panel) * entry_size;
	return LfpTables{
	    .fp_offset = entry,
	    .fp_size = fp_size,
	    .dtd_offset = entry + fp_size,
	    .pnp_id_offset = entry + fp_size + LfpPanelData::dtd_size,
	};
}

} // namespace

std::optional<LfpPanelData> lfp_panel_data(const Bdb &bdb, Panel panel) {
	auto data = bdb.block<LfpData>();
	if (!data)
		return std::nullopt;

	auto ptrs = bdb.block<LfpDataPtrs>();
	auto tables =
	    ptrs ? tables_from_ptrs(bdb, *ptrs, *data, panel) : tables_without_ptrs(bdb, *data, panel);
	if (!tables)
		return std::nullopt;

	auto locate = [&](size_t offset, size_t size) -> const uint8_t * {
		if (offset > data->size() || data->size() - offset < size)
			return nullptr;
		return data->data() + offset;
	};

	auto fp = locate(tables->fp_offset, tables->fp_size);
	auto dtd = locate(tables->dtd_offset, LfpPanelData::dtd_size);
	if (!fp || !dtd) {
		lil_log(
		    WARNING,
		    "VBT: the tables of panel %u lie outside the LFP data block\n",
		    static_cast<unsigned>(std::to_underlying(panel))
		);
		return std::nullopt;
	}

	const uint8_t *pnp_id = nullptr;
	if (tables->pnp_id_offset)
		pnp_id = locate(*tables->pnp_id_offset, LfpPanelData::pnp_id_size);

	return LfpPanelData{
	    .fp_timing = {fp, tables->fp_size, bdb.version()},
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
		lil_log(
		    WARNING,
		    "VBT: no panel has the PnP ID of the EDID (%02x%02x %02x%02x); LFP data block %s, "
		    "table pointers %s\n",
		    edid_pnp_id[0],
		    edid_pnp_id[1],
		    edid_pnp_id[2],
		    edid_pnp_id[3],
		    bdb.block<LfpData>() ? "present" : "missing",
		    bdb.block<LfpDataPtrs>() ? "present" : "missing"
		);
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
