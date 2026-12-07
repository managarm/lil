#include <array>

#include <lil/fourcc.h>
#include <lil/imports.h>

#include "src/helpers.hpp"
#include "src/kaby_lake/kbl.hpp"
#include "src/kaby_lake/watermarks.hpp"
#include "src/plane.hpp"
#include "src/regs.hpp"

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"

namespace {

std::array<uint32_t, 2> supported_formats = {
    FORMAT_XBGR8888,
    FORMAT_XRGB8888,
};

uint32_t linetime_us(uint32_t pixel_clock, uint32_t htotal) {
	return div_u32_ceil(htotal * 1000, pixel_clock);
}

} // namespace

template <Generation G>
    requires GenIn<G, regs::KBL>
std::span<uint32_t> PlaneOps<G>::formats() {
	return supported_formats;
}

template <Generation G>
    requires GenIn<G, regs::KBL>
bool PlaneOps<G>::set_surface(GpuImpl<G> *gpu, GpuAddr address, GpuAddr line_stride) {
	using namespace regs::cpu;

	if (address & 0xFFF)
		return false;

	regs::write<PRI_SURF>(
	    gpu->mmio(), static_cast<regs::Pipe>(pipe_id), PRI_SURF::BaseAddress{address}
	);

	return true;
}

template <Generation G>
    requires GenIn<G, regs::KBL>
void PlaneOps<G>::page_flip(GpuImpl<G> *gpu) {
	using namespace regs::cpu;

	auto mmio = gpu->mmio();
	auto pipe = static_cast<regs::Pipe>(pipe_id);
	regs::write(mmio, pipe, regs::read<PRI_SURF>(mmio, pipe));
}

template <Generation G>
    requires GenIn<G, regs::KBL>
void PlaneOps<G>::wait_for_vblank(GpuImpl<G> *gpu) {
	REG(IIR(pipe_id)) |= 1;

	if (!wait_for_bit_set(REG_PTR(IIR(pipe_id)), 1, 500000, 1000))
		lil_log(WARNING, "timeout on wait_for_vblank\n");
}

template <Generation G>
    requires GenIn<G, regs::KBL>
void PlaneOps<G>::enable(GpuImpl<G> *gpu, const LilModeInfo &mode, bool vblank_wait) {
	uint32_t htotal = mode.htotal;
	uint32_t pixel_clock = mode.clock;

	uint8_t wm[8];
	wm[0] = (gpu->mem_latency_first_set >> 0) & 0xFF;
	wm[1] = (gpu->mem_latency_first_set >> 8) & 0xFF;
	wm[2] = (gpu->mem_latency_first_set >> 16) & 0xFF;
	wm[3] = (gpu->mem_latency_first_set >> 24) & 0xFF;
	wm[4] = (gpu->mem_latency_second_set >> 0) & 0xFF;
	wm[5] = (gpu->mem_latency_second_set >> 8) & 0xFF;
	wm[6] = (gpu->mem_latency_second_set >> 16) & 0xFF;
	wm[7] = (gpu->mem_latency_second_set >> 24) & 0xFF;

	lil_log(VERBOSE, "memory latency levels:\n");
	for (size_t level = 0; level < 8; level++) {
		lil_log(VERBOSE, "\tlevel %zu: %u us\n", level, wm[level]);
	}

	size_t valid_levels = 8;

	for (size_t level = 1; level < valid_levels; level++) {
		if (wm[level] == 0) {
			for (size_t i = level + 1; i < valid_levels; i++) {
				wm[i] = 0;
			}

			valid_levels = level;
			break;
		}
	}

	if (!wm[0]) {
		for (size_t level = 0; level < valid_levels; level++) {
			wm[level] += 2;
		}
	}

	lil_log(VERBOSE, "linetime: %u us\n", linetime_us(pixel_clock, htotal));
	for (size_t level = 0; level < valid_levels; level++) {
		auto [blocks, lines] =
		    kbl::watermarks::calculate(pixel_clock, mode.hactive, htotal, wm[level], level).value();

		if (wm[level]) {
			REG(PLANE_WM(pipe_id, level)) = (1 << 31) | (blocks & 0x3FF) | ((lines & 0x1F) << 14);

			lil_log(
			    VERBOSE,
			    "[%ux%u] level %zu: %zu blocks %zu lines (level %u)\n",
			    mode.hactive,
			    mode.vactive,
			    level,
			    blocks,
			    lines,
			    wm[level]
			);
		}
	}

	uint32_t plane_format = PLANE_CTL_SOURCE_PIXEL_FORMAT_RGB_8_8_8_8 | PLANE_CTL_COLOR_ORDER_BGRX;

	switch (pixel_format) {
		case FORMAT_XBGR8888:
			plane_format = PLANE_CTL_SOURCE_PIXEL_FORMAT_RGB_8_8_8_8 | PLANE_CTL_COLOR_ORDER_RGBX;
			break;
		case FORMAT_XRGB8888:
			plane_format = PLANE_CTL_SOURCE_PIXEL_FORMAT_RGB_8_8_8_8 | PLANE_CTL_COLOR_ORDER_BGRX;
			break;
		default:
			lil_log(WARNING, "invalid/unsupported pixel format for plane; falling back to BGRX");
			break;
	}

	REG(PLANE_CTL(pipe_id)) |= PLANE_CTL_ENABLE | PLANE_CTL_INTERNAL_GAMMA_DISABLE | plane_format;

	page_flip(gpu);

	if (vblank_wait)
		wait_for_vblank(gpu);
}

template <Generation G>
    requires GenIn<G, regs::KBL>
void PlaneOps<G>::disable(GpuImpl<G> *gpu) {
	REG(PLANE_CTL(pipe_id)) &= ~PLANE_CTL_ENABLE;

	page_flip(gpu);
	wait_for_vblank(gpu);

	for (size_t i = 0; i < 8; i++) {
		REG(PLANE_WM_1(pipe_id) + (4 * i)) = 0;
	}

	REG(WM_LINETIME(pipe_id)) = 0;
}

template <Generation G>
    requires GenIn<G, regs::KBL>
void PlaneOps<G>::set_size(GpuImpl<G> *gpu, const LilModeInfo &mode) {
	REG(PLANE_SIZE(pipe_id)) = (mode.hactive - 1) | ((mode.vactive - 1) << 16);
}

template struct PlaneOps<Generation::KabyLake>;

namespace kbl::plane {

namespace {

using Kbl = GpuImpl<Generation::KabyLake>;

Plane<Generation::KabyLake> &primary(LilCrtc *crtc) {
	return *Plane<Generation::KabyLake>::from(&crtc->planes[0]);
}

} // namespace

void page_flip(LilGpu *gpu, LilCrtc *crtc) { primary(crtc).page_flip(Kbl::from(gpu)); }

void enable(LilGpu *gpu, LilCrtc *crtc, bool vblank_wait) {
	primary(crtc).enable(Kbl::from(gpu), crtc->current_mode, vblank_wait);
}

void disable(LilGpu *gpu, LilCrtc *crtc) { primary(crtc).disable(Kbl::from(gpu)); }

void size_set(LilGpu *gpu, LilCrtc *crtc) {
	primary(crtc).set_size(Kbl::from(gpu), crtc->current_mode);
}

} // namespace kbl::plane
