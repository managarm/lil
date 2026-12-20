#include <algorithm>
#include <lil/imports.h>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;
using regs::get;

// The watermarks of plane 1 and the cursor, which are computed for linear XRGB8888 surfaces as
// Linux computes them on display 30 (skl_watermark.c). Values in 16.16 fixed point are uint64_t,
// so that no product of a latency and a pixel rate overflows.

namespace {

constexpr uint32_t dbuf_block_size = 512;
constexpr uint32_t bytes_per_pixel = 4;
// Linux: intel_cursor.c, intel_cursor_mode_config_init()
constexpr uint32_t cursor_width = 256;
// The most lines that a watermark can hold. Linux: skl_watermark.c, skl_wm_max_lines()
constexpr uint32_t max_wm_lines = 255;
// The latency that Linux adds to every level when level 0 reports none. Linux: skl_watermark.c,
// wm_read_latency()
constexpr uint16_t read_latency_us = 6;
// Marks a level that cannot be used. Linux: skl_watermark.c, skl_compute_plane_wm()
constexpr uint32_t unusable = UINT16_MAX;

constexpr uint64_t fixed_one = uint64_t{1} << 16;

uint64_t div_round_up(uint64_t a, uint64_t b) { return (a + b - 1) / b; }

// A watermark level as Linux computes it, with the DBUF blocks that it needs.
struct Level {
	ptl::WmLevel wm{};
	uint32_t min_ddb_alloc = 0;
};

// Linux: skl_watermark.c, struct skl_wm_params, for linear surfaces
struct Params {
	uint32_t pixel_rate = 0;
	uint32_t htotal = 0;
	uint32_t plane_bytes_per_line = 0;
	// In 16.16 fixed point.
	uint64_t plane_blocks_per_line = 0;
	uint32_t linetime_us = 0;
};

// Linux: skl_watermark.c, skl_compute_wm_params()
Params wm_params(uint32_t width, uint32_t pixel_rate, uint32_t htotal) {
	Params p{.pixel_rate = pixel_rate, .htotal = htotal};
	p.plane_bytes_per_line = width * bytes_per_pixel;
	p.plane_blocks_per_line =
	    (div_round_up(p.plane_bytes_per_line, dbuf_block_size) + 1) * fixed_one;
	p.linetime_us = div_round_up(uint64_t{htotal} * 1000, pixel_rate);
	return p;
}

// Linux: skl_watermark.c, skl_compute_plane_wm()
Level compute_level(
    unsigned level, uint32_t latency, const Params &p, const Level &prev, bool auto_min_capable
) {
	if (!latency)
		return {.min_ddb_alloc = unusable};

	// Linux: skl_watermark.c, skl_wm_method1() and skl_wm_method2()
	uint64_t method1 =
	    div_round_up(
	        uint64_t{latency} * p.pixel_rate * bytes_per_pixel * fixed_one, 1000 * dbuf_block_size
	    )
	    + fixed_one;
	uint64_t method2 = div_round_up(uint64_t{latency} * p.pixel_rate, uint64_t{p.htotal} * 1000)
	                   * p.plane_blocks_per_line;

	uint64_t selected;
	if (bytes_per_pixel * p.htotal / dbuf_block_size < 1
	    && p.plane_bytes_per_line / dbuf_block_size < 1)
		selected = method2;
	else if (latency >= p.linetime_us)
		selected = method2;
	else
		selected = method1;

	uint64_t blocks = std::max(
	    div_round_up(selected, fixed_one), div_round_up(p.plane_blocks_per_line, fixed_one)
	);
	uint64_t lines = div_round_up(selected, p.plane_blocks_per_line);
	blocks = std::max<uint64_t>(blocks, prev.wm.blocks);
	lines = std::max<uint64_t>(lines, prev.wm.lines);
	uint64_t min_ddb_alloc = blocks + div_round_up(blocks, 10);

	if (lines > max_wm_lines || blocks >= unusable)
		return {.min_ddb_alloc = unusable};

	return {
	    .wm =
	        {
	            .enabled = true,
	            .auto_min_alloc = auto_min_capable && level == 0,
	            .blocks = static_cast<uint16_t>(blocks),
	            .lines = static_cast<uint16_t>(lines),
	        },
	    .min_ddb_alloc = static_cast<uint32_t>(
	        std::min<uint64_t>(std::max(min_ddb_alloc, blocks) + 1, unusable)
	    ),
	};
}

// Linux: skl_watermark.c, skl_compute_transition_wm()
Level compute_transition(const Level &wm0) {
	// The minimum and the configurable amount of display 11 and later.
	constexpr uint32_t offset = 4 + 10;
	uint32_t blocks = static_cast<uint16_t>(wm0.wm.blocks - 1) + offset + 1;
	return {
	    .wm = {.enabled = true, .blocks = static_cast<uint16_t>(blocks)},
	    .min_ddb_alloc = std::max(wm0.min_ddb_alloc, blocks + 1),
	};
}

// The lines of vertical blank that the pipe needs to prefill its planes for a latency, in 16.16
// fixed point. Without scalers or DSC, Linux adds the frame start delay, 20 us for translation
// walks and the latency to the level 0 watermark's lines, which it scales by the pixel rate's share
// of CDCLK. lil takes that share as 1, the largest that a CDCLK carrying the pixel rate allows.
// Linux: skl_prefill.c, skl_prefill_init() and skl_prefill_vblank_too_short()
struct Prefill {
	uint32_t pixel_clock = 0;
	uint32_t htotal = 0;
	// The lines before the latency's.
	uint64_t full = 0;

	uint64_t lines_for(uint32_t us) const {
		return div_round_up(uint64_t{pixel_clock} * (uint64_t{us} << 16), uint64_t{htotal} * 1000);
	}

	bool vblank_too_short(uint32_t guardband, uint32_t latency) const {
		return uint64_t{guardband} << 16 < full + lines_for(latency);
	}
};

template <typename Reg, Generation G>
ptl::WmLevel read_plane_level(regs::Mmio<G> mmio, regs::Pipe pipe) {
	auto v = regs::read<Reg>(mmio, pipe);
	return {
	    .enabled = get<typename Reg::Enable>(v),
	    .ignore_lines = get<typename Reg::IgnoreLines>(v),
	    .auto_min_alloc = get<typename Reg::AutoMinAllocEnable>(v),
	    .blocks = get<typename Reg::Blocks>(v),
	    .lines = get<typename Reg::Lines>(v),
	};
}

template <typename Reg, Generation G>
ptl::WmLevel read_cursor_level(regs::Mmio<G> mmio, regs::Pipe pipe) {
	auto v = regs::read<Reg>(mmio, pipe);
	return {
	    .enabled = get<typename Reg::Enable>(v),
	    .ignore_lines = get<typename Reg::IgnoreLines>(v),
	    .blocks = get<typename Reg::Blocks>(v),
	    .lines = get<typename Reg::Lines>(v),
	};
}

template <typename Reg, Generation G>
void write_plane_level(regs::Mmio<G> mmio, regs::Pipe pipe, const ptl::WmLevel &l) {
	regs::write<Reg>(
	    mmio,
	    pipe,
	    typename Reg::Enable{l.enabled},
	    typename Reg::IgnoreLines{l.ignore_lines},
	    typename Reg::AutoMinAllocEnable{l.auto_min_alloc},
	    typename Reg::Lines{l.lines},
	    typename Reg::Blocks{l.blocks}
	);
}

template <typename Reg, Generation G>
void write_cursor_level(regs::Mmio<G> mmio, regs::Pipe pipe, const ptl::WmLevel &l) {
	regs::write<Reg>(
	    mmio,
	    pipe,
	    typename Reg::Enable{l.enabled},
	    typename Reg::IgnoreLines{l.ignore_lines},
	    typename Reg::Lines{l.lines},
	    typename Reg::Blocks{l.blocks}
	);
}

// The inclusive end of a BUF_CFG register, which is 0 without an allocation. Linux:
// skl_universal_plane.c, skl_plane_ddb_reg_val()
uint16_t ddb_last(ptl::DdbRange range) { return range.end ? range.end - 1 : 0; }

// The blocks of a BUF_CFG register, whose end is inclusive and 0 without an allocation. Linux:
// skl_watermark.c, skl_ddb_entry_init_from_hw()
ptl::DdbRange ddb_range(uint16_t start, uint16_t end) {
	return {.start = start, .end = static_cast<uint16_t>(end ? end + 1 : 0)};
}

template <unsigned N, Generation G>
ptl::DdbRange read_plane_ddb(regs::Mmio<G> mmio, regs::Pipe pipe) {
	auto v = regs::read<PLANE_BUF_CFG_N<N>>(mmio, pipe);
	return ddb_range(get<PLANE_BUF_CFG::Start>(v), get<PLANE_BUF_CFG::End>(v));
}

// Linux: skl_watermark.c, skl_ddb_entry_union()
void add_to(ptl::DdbRange &range, ptl::DdbRange other) {
	if (!other.size())
		return;
	if (!range.size()) {
		range = other;
		return;
	}
	range.start = std::min(range.start, other.start);
	range.end = std::max(range.end, other.end);
}

constexpr const char *level_names[ptl::num_wm_levels] = {
    "watermark 0",
    "watermark 1",
    "watermark 2",
    "watermark 3",
    "watermark 4",
    "watermark 5",
};

void log_level(const char *plane, const char *name, const ptl::WmLevel &l) {
	lil_log(
	    INFO,
	    "ptl: %s %s: %s, %u blocks, %u lines%s%s\n",
	    plane,
	    name,
	    l.enabled ? "enabled" : "disabled",
	    l.blocks,
	    l.lines,
	    l.ignore_lines ? ", lines ignored" : "",
	    l.auto_min_alloc ? ", automatic minimum allocation" : ""
	);
}

void log_plane_wm(const char *name, const ptl::PlaneWm &wm) {
	for (size_t i = 0; i < ptl::num_wm_levels; i++)
		log_level(name, level_names[i], wm.levels[i]);
	log_level(name, "transition watermark", wm.trans);
	log_level(name, "SAGV watermark", wm.sagv);
	log_level(name, "SAGV transition watermark", wm.sagv_trans);
	lil_log(
	    INFO,
	    "ptl: %s DBUF %u-%u, minimum %u, interim %u\n",
	    name,
	    wm.ddb.start,
	    wm.ddb.end,
	    wm.min_ddb,
	    wm.interim_ddb
	);
}

bool verify_plane_wm(const char *name, const ptl::PlaneWm &config, const ptl::PlaneWm &state) {
	bool same = true;
	auto check = [&](const char *what, const char *field, unsigned computed, unsigned actual) {
		if (computed == actual)
			return;
		lil_log(
		    WARNING,
		    "ptl: verify: %s %s%s is %u instead of %u\n",
		    name,
		    what,
		    field,
		    actual,
		    computed
		);
		same = false;
	};
	auto check_level = [&](const char *what, const ptl::WmLevel &c, const ptl::WmLevel &s) {
		check(what, " enable", c.enabled, s.enabled);
		check(what, " ignore lines", c.ignore_lines, s.ignore_lines);
		check(what, " automatic minimum allocation", c.auto_min_alloc, s.auto_min_alloc);
		check(what, " blocks", c.blocks, s.blocks);
		check(what, " lines", c.lines, s.lines);
	};
	for (size_t i = 0; i < ptl::num_wm_levels; i++)
		check_level(level_names[i], config.levels[i], state.levels[i]);
	check_level("transition watermark", config.trans, state.trans);
	check_level("SAGV watermark", config.sagv, state.sagv);
	check_level("SAGV transition watermark", config.sagv_trans, state.sagv_trans);
	check("DBUF", " start", config.ddb.start, state.ddb.start);
	check("DBUF", " end", config.ddb.end, state.ddb.end);
	check("minimum DBUF", "", config.min_ddb, state.min_ddb);
	check("interim DBUF", "", config.interim_ddb, state.interim_ddb);
	return same;
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void read_watermarks(regs::Mmio<G> mmio, regs::Pipe pipe, HwState &state) {
	auto &plane = state.wm.plane;
	plane.levels = {
	    read_plane_level<PLANE_WM<0>>(mmio, pipe),
	    read_plane_level<PLANE_WM<1>>(mmio, pipe),
	    read_plane_level<PLANE_WM<2>>(mmio, pipe),
	    read_plane_level<PLANE_WM<3>>(mmio, pipe),
	    read_plane_level<PLANE_WM<4>>(mmio, pipe),
	    read_plane_level<PLANE_WM<5>>(mmio, pipe),
	};
	plane.trans = read_plane_level<PLANE_WM_TRANS>(mmio, pipe);
	plane.sagv = read_plane_level<PLANE_WM_SAGV>(mmio, pipe);
	plane.sagv_trans = read_plane_level<PLANE_WM_SAGV_TRANS>(mmio, pipe);
	auto buf = regs::read<PLANE_BUF_CFG>(mmio, pipe);
	plane.ddb = ddb_range(get<PLANE_BUF_CFG::Start>(buf), get<PLANE_BUF_CFG::End>(buf));
	auto min_buf = regs::read<PLANE_MIN_BUF_CFG>(mmio, pipe);
	plane.min_ddb = get<PLANE_MIN_BUF_CFG::MinBlocks>(min_buf);
	plane.interim_ddb = get<PLANE_MIN_BUF_CFG::InterimBlocks>(min_buf);
	if (get<PLANE_MIN_BUF_CFG::AutoMinEnable>(min_buf) != (plane.min_ddb || plane.interim_ddb))
		lil_log(WARNING, "ptl: plane 1's automatic minimum DBUF allocation is unexpected\n");

	auto &cursor = state.wm.cursor;
	cursor.levels = {
	    read_cursor_level<CUR_WM<0>>(mmio, pipe),
	    read_cursor_level<CUR_WM<1>>(mmio, pipe),
	    read_cursor_level<CUR_WM<2>>(mmio, pipe),
	    read_cursor_level<CUR_WM<3>>(mmio, pipe),
	    read_cursor_level<CUR_WM<4>>(mmio, pipe),
	    read_cursor_level<CUR_WM<5>>(mmio, pipe),
	};
	cursor.trans = read_cursor_level<CUR_WM_TRANS>(mmio, pipe);
	cursor.sagv = read_cursor_level<CUR_WM_SAGV>(mmio, pipe);
	cursor.sagv_trans = read_cursor_level<CUR_WM_SAGV_TRANS>(mmio, pipe);
	auto cur_buf = regs::read<CUR_BUF_CFG>(mmio, pipe);
	cursor.ddb = ddb_range(get<CUR_BUF_CFG::Start>(cur_buf), get<CUR_BUF_CFG::End>(cur_buf));

	// Linux: skl_watermark.c, skl_wm_get_hw_state()
	state.pipe_ddb = {};
	add_to(state.pipe_ddb, plane.ddb);
	add_to(state.pipe_ddb, read_plane_ddb<2>(mmio, pipe));
	add_to(state.pipe_ddb, read_plane_ddb<3>(mmio, pipe));
	add_to(state.pipe_ddb, read_plane_ddb<4>(mmio, pipe));
	add_to(state.pipe_ddb, read_plane_ddb<5>(mmio, pipe));
	add_to(state.pipe_ddb, cursor.ddb);
}

template void read_watermarks(regs::Mmio<Generation::PantherLake>, regs::Pipe, HwState &);

template <Generation G>
    requires GenIn<G, regs::PTL>
void write_watermarks(regs::Mmio<G> mmio, regs::Pipe pipe, const Watermarks &wm) {
	// Linux: skl_universal_plane.c, skl_write_plane_wm(), and xe3_plane_min_ddb_reg_val()
	const auto &plane = wm.plane;
	write_plane_level<PLANE_WM<0>>(mmio, pipe, plane.levels[0]);
	write_plane_level<PLANE_WM<1>>(mmio, pipe, plane.levels[1]);
	write_plane_level<PLANE_WM<2>>(mmio, pipe, plane.levels[2]);
	write_plane_level<PLANE_WM<3>>(mmio, pipe, plane.levels[3]);
	write_plane_level<PLANE_WM<4>>(mmio, pipe, plane.levels[4]);
	write_plane_level<PLANE_WM<5>>(mmio, pipe, plane.levels[5]);
	write_plane_level<PLANE_WM_TRANS>(mmio, pipe, plane.trans);
	write_plane_level<PLANE_WM_SAGV>(mmio, pipe, plane.sagv);
	write_plane_level<PLANE_WM_SAGV_TRANS>(mmio, pipe, plane.sagv_trans);
	regs::write<PLANE_BUF_CFG>(
	    mmio,
	    pipe,
	    PLANE_BUF_CFG::End{ddb_last(plane.ddb)},
	    PLANE_BUF_CFG::Start{plane.ddb.end ? plane.ddb.start : uint16_t{0}}
	);
	regs::write<PLANE_MIN_BUF_CFG>(
	    mmio,
	    pipe,
	    PLANE_MIN_BUF_CFG::AutoMinEnable{plane.min_ddb || plane.interim_ddb},
	    PLANE_MIN_BUF_CFG::MinBlocks{plane.min_ddb},
	    PLANE_MIN_BUF_CFG::InterimBlocks{plane.interim_ddb}
	);

	// Linux: intel_cursor.c, skl_write_cursor_wm()
	const auto &cursor = wm.cursor;
	write_cursor_level<CUR_WM<0>>(mmio, pipe, cursor.levels[0]);
	write_cursor_level<CUR_WM<1>>(mmio, pipe, cursor.levels[1]);
	write_cursor_level<CUR_WM<2>>(mmio, pipe, cursor.levels[2]);
	write_cursor_level<CUR_WM<3>>(mmio, pipe, cursor.levels[3]);
	write_cursor_level<CUR_WM<4>>(mmio, pipe, cursor.levels[4]);
	write_cursor_level<CUR_WM<5>>(mmio, pipe, cursor.levels[5]);
	write_cursor_level<CUR_WM_TRANS>(mmio, pipe, cursor.trans);
	write_cursor_level<CUR_WM_SAGV>(mmio, pipe, cursor.sagv);
	write_cursor_level<CUR_WM_SAGV_TRANS>(mmio, pipe, cursor.sagv_trans);
	regs::write<CUR_BUF_CFG>(
	    mmio,
	    pipe,
	    CUR_BUF_CFG::End{ddb_last(cursor.ddb)},
	    CUR_BUF_CFG::Start{cursor.ddb.end ? cursor.ddb.start : uint16_t{0}}
	);
	// Arms the disabled cursor's registers, as Linux's disabling of the cursor does.
	regs::write<CUR_BASE>(mmio, pipe, regs::Value<CUR_BASE, G>{});

	// The disabled planes 2 to 5 lose their blocks, which plane 1 and the cursor now hold.
	// Linux: skl_watermark.c, _skl_allocate_plane_ddb()
	regs::write<PLANE_BUF_CFG_N<2>>(mmio, pipe, regs::Value<PLANE_BUF_CFG_N<2>, G>{});
	regs::write<PLANE_BUF_CFG_N<3>>(mmio, pipe, regs::Value<PLANE_BUF_CFG_N<3>, G>{});
	regs::write<PLANE_BUF_CFG_N<4>>(mmio, pipe, regs::Value<PLANE_BUF_CFG_N<4>, G>{});
	regs::write<PLANE_BUF_CFG_N<5>>(mmio, pipe, regs::Value<PLANE_BUF_CFG_N<5>, G>{});
}

template void write_watermarks(regs::Mmio<Generation::PantherLake>, regs::Pipe, const Watermarks &);

void log_watermarks(const HwState &state) {
	lil_log(
	    INFO,
	    "ptl: line time %u/8 us, pipe DBUF %u-%u\n",
	    state.wm.linetime,
	    state.pipe_ddb.start,
	    state.pipe_ddb.end
	);
	log_plane_wm("plane 1", state.wm.plane);
	log_plane_wm("cursor", state.wm.cursor);
}

bool verify_watermarks(const Watermarks &config, const Watermarks &state) {
	bool same = verify_plane_wm("plane 1", config.plane, state.plane);
	if (!verify_plane_wm("cursor", config.cursor, state.cursor))
		same = false;
	if (config.linetime != state.linetime) {
		lil_log(
		    WARNING, "ptl: verify: line time is %u instead of %u\n", state.linetime, config.linetime
		);
		same = false;
	}
	if (config.pkgc_latency != state.pkgc_latency) {
		lil_log(
		    WARNING,
		    "ptl: verify: package C-state latency is %u instead of %u\n",
		    state.pkgc_latency,
		    config.pkgc_latency
		);
		same = false;
	}
	return same;
}

// Linux: skl_watermark.c, adjust_wm_latency()
std::array<uint16_t, num_wm_levels> wm_latencies(const HwState &state) {
	auto wm = state.wm_latency;

	// A level without latency disables the levels above it.
	size_t level = 1;
	while (level < num_wm_levels && wm[level])
		level++;
	for (level++; level < num_wm_levels; level++)
		wm[level] = 0;

	for (level = 1; level < num_wm_levels && wm[level]; level++)
		wm[level] = std::max(wm[level], wm[level - 1]);

	// The reported latencies exclude the memory read latency, unless level 0 reports one.
	if (!wm[0]) {
		wm[0] += read_latency_us;
		for (level = 1; level < num_wm_levels && wm[level]; level++)
			wm[level] += read_latency_us;
	}
	return wm;
}

std::optional<Watermarks> compute_watermarks(const ModeConfig &config, const HwState &state) {
	auto latency = wm_latencies(state);
	const auto &t = config.timings;
	auto pixel_rate = config.pixel_clock;
	Watermarks wm;

	// Linux: intel_display.c, skl_linetime_wm()
	wm.linetime = static_cast<uint16_t>(
	    std::min<uint64_t>(div_round_up(uint64_t{t.htotal} * 1000 * 8, pixel_rate), 0x1FF)
	);

	// Linux: skl_watermark.c, skl_build_plane_wm_single() and skl_compute_wm_levels()
	auto params = wm_params(config.plane.width, pixel_rate, t.htotal);
	std::array<Level, num_wm_levels> levels{};
	for (unsigned i = 0; i < num_wm_levels; i++)
		levels[i] = compute_level(i, latency[i], params, levels[i ? i - 1 : 0], true);
	Level trans{};
	if (state.ipc_enabled)
		trans = compute_transition(levels[0]);
	// lil cannot tell whether SAGV is enabled, which Linux asks the power controller for, and
	// takes the block time as reported.
	Level sagv = compute_level(
	    0, state.sagv_block_time ? state.sagv_block_time + latency[0] : 0, params, levels[0], true
	);
	Level sagv_trans{};
	if (state.ipc_enabled)
		sagv_trans = compute_transition(sagv);

	// Linux: skl_watermark.c, skl_wm_check_vblank()
	Prefill prefill{.pixel_clock = pixel_rate, .htotal = t.htotal};
	prefill.full = (uint64_t{config.pipe.frame_start_delay} << 16) + prefill.lines_for(20)
	               + (uint64_t{levels[0].wm.lines} << 16);
	auto guardband = config.pipe.vrr.guardband;
	int vblank_level = -1;
	for (int i = num_wm_levels - 1; i >= 0; i--) {
		if (!latency[i])
			continue;
		if (!prefill.vblank_too_short(guardband, i ? latency[i] : 0)) {
			vblank_level = i;
			break;
		}
	}
	if (vblank_level < 0) {
		lil_log(WARNING, "ptl: vertical blank is too short to prefill plane 1\n");
		return std::nullopt;
	}
	for (size_t i = vblank_level + 1; i < num_wm_levels; i++)
		levels[i].wm.enabled = false;
	if (state.sagv_block_time && prefill.vblank_too_short(guardband, state.sagv_block_time)) {
		sagv.wm.enabled = false;
		sagv_trans.wm.enabled = false;
	}

	// The cursor is disabled and has no watermarks, but keeps its share of the pipe's DBUF blocks,
	// enough for the highest level that a 256 pixel wide cursor reaches. Linux: skl_watermark.c,
	// skl_cursor_allocation()
	auto cursor_params = wm_params(cursor_width, pixel_rate, t.htotal);
	Level cursor_level{};
	uint32_t cursor_size = 0;
	for (unsigned i = 0; i < num_wm_levels; i++) {
		cursor_level = compute_level(i, latency[i], cursor_params, cursor_level, false);
		if (cursor_level.min_ddb_alloc == unusable)
			break;
		cursor_size = cursor_level.min_ddb_alloc;
	}
	// 32 blocks while a single pipe is active.
	cursor_size = std::max<uint32_t>(cursor_size, 32);

	// Plane 1 gets the rest of the pipe's blocks. Linux: skl_watermark.c,
	// skl_crtc_allocate_plane_ddb()
	auto pipe_ddb = state.pipe_ddb;
	if (pipe_ddb.size() <= cursor_size) {
		lil_log(WARNING, "ptl: the pipe has %u DBUF blocks, too few\n", pipe_ddb.size());
		return std::nullopt;
	}
	uint32_t plane_size = pipe_ddb.size() - cursor_size;
	int level = num_wm_levels - 1;
	while (level >= 0 && levels[level].min_ddb_alloc > plane_size)
		level--;
	if (level < 0) {
		lil_log(
		    WARNING,
		    "ptl: plane 1 needs %u DBUF blocks, of which the pipe has %u\n",
		    levels[0].min_ddb_alloc,
		    plane_size
		);
		return std::nullopt;
	}

	wm.cursor.ddb = {
	    .start = static_cast<uint16_t>(pipe_ddb.end - cursor_size),
	    .end = pipe_ddb.end,
	};
	wm.plane.ddb = {.start = pipe_ddb.start, .end = wm.cursor.ddb.start};
	wm.plane.min_ddb = static_cast<uint16_t>(levels[0].min_ddb_alloc);

	// The levels above the highest that fits stay disabled, with the values of the level below
	// them, which Linux keeps sane for hardware that looks at disabled levels.
	for (size_t i = level + 1; i < num_wm_levels; i++) {
		if (levels[i].min_ddb_alloc > plane_size)
			levels[i] = {};
		if (!levels[i].wm.enabled) {
			levels[i].wm.blocks = levels[i - 1].wm.blocks;
			levels[i].wm.lines = levels[i - 1].wm.lines;
			levels[i].wm.ignore_lines = levels[i - 1].wm.ignore_lines;
		}
	}
	for (auto *l : {&trans, &sagv, &sagv_trans}) {
		if (l->min_ddb_alloc > plane_size)
			*l = {};
	}
	wm.plane.interim_ddb = static_cast<uint16_t>(sagv.min_ddb_alloc);

	for (size_t i = 0; i < num_wm_levels; i++)
		wm.plane.levels[i] = levels[i].wm;
	wm.plane.trans = trans.wm;
	wm.plane.sagv = sagv.wm;
	wm.plane.sagv_trans = sagv_trans.wm;

	// The latency of the highest level from 1 on, rounded up to a multiple of the line time.
	// Linux: skl_watermark.c, intel_program_dpkgc_latency()
	uint32_t pkgc = 0;
	for (size_t i = num_wm_levels - 1; i >= 1 && !pkgc; i--)
		pkgc = latency[i];
	uint32_t linetime_us = div_round_up(wm.linetime, 8);
	wm.pkgc_latency = pkgc && linetime_us
	                      ? static_cast<uint16_t>(div_round_up(pkgc, linetime_us) * linetime_us)
	                      : pkgc_latency_max;
	return wm;
}

} // namespace ptl
