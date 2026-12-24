#include <lil/imports.h>

#include "src/gpu.hpp"
#include "src/panther_lake/gt-caching.hpp"
#include "src/panther_lake/gt.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::gt;
using regs::MocsIndex;
using regs::PatIndex;

// The registers of the GT that lil sets once, as opposed to those that work with contexts. A reset
// of the GT loses them.

namespace {

// Bits of a register that lil sets.
struct Setting {
	// What the setting is for, to report it.
	const char *name;
	uint32_t address;
	// Whether the register is a masked one, see regs::write_masked().
	bool masked;
	uint32_t mask;
	uint32_t value;
	// The bits of mask that can be read back.
	uint32_t readable = mask;
};

template <regs::SingleRegister Reg, Generation G, typename... Fs>
constexpr Setting setting(const char *name, Fs... fields) {
	return {
	    .name = name,
	    .address = Reg::addresses[0],
	    .masked = Reg::masked,
	    .mask = regs::detail::mask_of<Reg, G>(fields...),
	    .value = regs::Value<Reg, G>{}.set(fields...).raw(),
	};
}

// Sets all bits of the register.
template <typename Reg, Generation G>
constexpr Setting full_setting(const char *name, size_t slot, regs::Value<Reg, G> value) {
	static_assert(!Reg::masked);
	return {
	    .name = name,
	    .address = Reg::addresses[slot],
	    .masked = false,
	    .mask = ~uint32_t{0},
	    .value = value.raw(),
	};
}

template <typename Reg, Generation G>
constexpr regs::Value<Reg, G> pat_value(const ptl::gt::PatEntry &entry) {
	return regs::Value<Reg, G>{}.set(
	    PAT_INDEX::NoPromote{entry.no_promote},
	    PAT_INDEX::Compressed{entry.compressed},
	    PAT_INDEX::L3Class{entry.l3_class},
	    PAT_INDEX::L3Policy{static_cast<PAT_INDEX::L3>(entry.l3_policy)},
	    PAT_INDEX::L4Policy{static_cast<PAT_INDEX::L4>(entry.l4_policy)},
	    PAT_INDEX::CoherencyMode{static_cast<PAT_INDEX::Coherency>(entry.coherency)}
	);
}

// The entries of lil.h's vmem_map().
static_assert(pat_value<PAT_INDEX, Generation::PantherLake>(ptl::gt::pat_table[2]).raw() == 0x0F);
static_assert(pat_value<PAT_INDEX, Generation::PantherLake>(ptl::gt::pat_table[3]).raw() == 0x3C);

// Calls visit() for each setting, in the order in which they are applied.
template <Generation G, typename F>
void for_each_setting(const ptl::gt::State &gt, F visit) {
	// Linux: xe_pat.c, program_pat_mcr(). It only sets how the page tables are accessed on discrete
	// GPUs.
	for (auto i : regs::all<PatIndex, G>) {
		auto slot = std::to_underlying(i);
		visit(full_setting("PAT", slot, pat_value<PAT_INDEX, G>(ptl::gt::pat_table[slot])));
	}
	auto ats = full_setting("PAT", 0, pat_value<PAT_ATS, G>(ptl::gt::pat_ats));
	// On graphics IP 30.01, the caching policies read as 0.
	ats.readable = regs::detail::mask_of<PAT_ATS, G>(PAT_INDEX::CoherencyMode{});
	visit(ats);

	// Linux: xe_gt.c, xe_gt_enable_comp_1wcoh()
	if (gt.compression) {
		constexpr const char *name = "coherent compression";
		visit(setting<GAMREQSTRM_CTRL, G>(name, GAMREQSTRM_CTRL::CompressedOneWay{true}));
		visit(setting<GAMWALK_CTRL, G>(name, GAMWALK_CTRL::CompressedOneWay{true}));
	}

	// Linux: xe_mocs.c, __init_mocs_table()
	for (auto i : regs::all<MocsIndex, G>) {
		auto slot = std::to_underlying(i);
		const auto &table = ptl::gt::mocs_table;
		const auto &entry = table[slot < table.size() ? slot : ptl::gt::mocs_unused_entry];
		visit(full_setting(
		    "MOCS",
		    slot,
		    regs::Value<GLOB_MOCS, G>{}.set(
		        GLOB_MOCS::IgnorePat{entry.ignore_pat},
		        GLOB_MOCS::L3Policy{static_cast<PAT_INDEX::L3>(entry.l3_policy)},
		        GLOB_MOCS::L4Policy{static_cast<PAT_INDEX::L4>(entry.l4_policy)}
		    )
		));
	}
}

} // namespace

namespace ptl::gt {

template <Generation G>
    requires GenIn<G, regs::PTL>
void apply_settings(GpuImpl<G> *gpu) {
	// Linux: xe_reg_sr.c, apply_one_mmio()
	for_each_setting<G>(gpu->gt, [&](const Setting &s) {
		uint32_t rest = 0;
		if (s.masked)
			rest = s.mask << 16;
		else if (s.mask != ~uint32_t{0})
			rest = read_raw(gpu, s.address) & ~s.mask;
		write_raw(gpu, s.address, rest | s.value);
	});

	// Scanout depends on the PAT, so that is only used if it holds what lil wrote.
	gpu->gt.pat_programmed = true;
	for (uint8_t i = 0; i <= 3; i++) {
		if (read<PAT_INDEX>(gpu, static_cast<PatIndex>(i)).raw()
		    != pat_value<PAT_INDEX, G>(pat_table[i]).raw())
			gpu->gt.pat_programmed = false;
	}
}

template <Generation G>
    requires GenIn<G, regs::PTL>
bool verify_settings(GpuImpl<G> *gpu) {
	// Linux: xe_reg_sr.c, xe_reg_sr_readback_check()
	unsigned count = 0;
	unsigned different = 0;
	for_each_setting<G>(gpu->gt, [&](const Setting &s) {
		count++;
		auto actual = read_raw(gpu, s.address) & s.readable;
		auto expected = s.value & s.readable;
		if (actual == expected)
			return;
		different++;
		lil_log(
		    WARNING,
		    "gt: verify: %s: register %#x & %#x is %#x instead of %#x\n",
		    s.name,
		    s.address,
		    s.readable,
		    actual,
		    expected
		);
	});
	lil_log(INFO, "gt: %u of %u settings read back as programmed\n", count - different, count);
	return !different;
}

template void apply_settings(GpuImpl<Generation::PantherLake> *);
template bool verify_settings(GpuImpl<Generation::PantherLake> *);

} // namespace ptl::gt
