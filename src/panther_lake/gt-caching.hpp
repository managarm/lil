#pragma once

#include <array>

#include "regs/gt.hpp"

// The PAT and MOCS tables, which are part of the interface to userspace: the GPU's drivers there
// select entries by index.

namespace ptl::gt {

struct PatEntry {
	bool no_promote;
	bool compressed;
	uint8_t l3_class;
	uint8_t l3_policy;
	uint8_t l4_policy;
	uint8_t coherency;
};

// Linux: drivers/gpu/drm/xe/xe_pat.c, xe3_lpg_pat_table
inline constexpr std::array<PatEntry, 32> pat_table = {{
    {0, 0, 0, 0, 3, 0},
    {0, 0, 0, 0, 3, 2},
    {0, 0, 0, 0, 3, 3},
    {0, 0, 0, 3, 3, 0},
    {0, 0, 0, 3, 0, 2},
    {0, 0, 0, 3, 3, 2},
    {1, 0, 0, 1, 3, 0},
    {0, 0, 0, 3, 0, 3},
    {0, 0, 0, 3, 0, 0},
    {0, 1, 0, 0, 3, 0},
    {0, 1, 0, 3, 0, 0},
    {1, 1, 0, 1, 3, 0},
    {0, 1, 0, 3, 3, 0},
    {0, 0, 0, 0, 0, 0},
    {0, 1, 0, 0, 0, 0},
    {1, 1, 0, 1, 1, 0},
    {0, 1, 0, 0, 3, 2},
    // Reserved.
    {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0},
    {0, 0, 1, 0, 3, 0},
    {0, 1, 1, 0, 3, 0},
    {0, 0, 1, 0, 3, 2},
    {0, 0, 1, 0, 3, 3},
    {0, 0, 2, 0, 3, 0},
    {0, 1, 2, 0, 3, 0},
    {0, 0, 2, 0, 3, 2},
    {0, 0, 2, 0, 3, 3},
    {0, 0, 3, 0, 3, 0},
    {0, 1, 3, 0, 3, 0},
    {0, 0, 3, 0, 3, 2},
    {0, 0, 3, 0, 3, 3},
}};

// Linux: drivers/gpu/drm/xe/xe_pat.c, xe2_pat_ats
inline constexpr PatEntry pat_ats = {0, 0, 0, 0, 3, 3};

struct MocsEntry {
	bool ignore_pat;
	uint8_t l3_policy;
	uint8_t l4_policy;
};

// Linux: drivers/gpu/drm/xe/xe_mocs.c, xe2_mocs_table
inline constexpr std::array<MocsEntry, 5> mocs_table = {{
    {0, 0, 3},
    {1, 0, 3},
    {1, 3, 0},
    {1, 3, 3},
    {1, 0, 0},
}};

// The entry that also fills the rest of the table. Linux: drivers/gpu/drm/xe/xe_mocs.c,
// get_mocs_settings(), unused_entries_index
inline constexpr size_t mocs_unused_entry = 4;

} // namespace ptl::gt
