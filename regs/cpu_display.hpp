#pragma once

// CPU (north) display engine registers.
//
// SNB: IHD-OS-V3 Pt2-05 11, Display Registers – CPU Registers
// IVB: IHD-OS-V3 Pt3-05 12, North Display Engine Registers
// KBL: IHD-OS-KBL-Vol 2c-1.17, Command Reference: Registers, Part 2

#include <stdint.h>

#include "regs/base.hpp"

namespace regs::cpu {

#pragma mark - Primary planes

// Primary plane linear offset
//
// Panning of the primary plane in linear memory. The offset is added to the surface address
// (PRI_SURF) to get the address of the first pixel to be displayed; for RGB formats, it must be at
// least pixel aligned. With 180 degree rotation, the unpanned offset is the distance from the
// surface address to the last pixel of the last line of the display data in its unrotated
// orientation.
//
// Ignored when the surface is tiled; PRI_TILEOFF applies then.
//
// HSW and later have no linear offset; PRI_TILEOFF applies to linear surfaces too.
//
// Double buffered: updates at the start of vertical blank or while the pipe is disabled.
//
// SNB: IHD-OS-V3 Pt2-05 11, 4.8.2 DSPALINOFF, p. 170
// IVB: IHD-OS-V3 Pt3-05 12, 5.3.2 PRI_LINOFF, p. 118
struct PRI_LINOFF : Register<PRI_LINOFF> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x70184).stride(0x1000);

	// Offset in bytes from the surface address.
	struct Offset : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Offset>;
};

// Primary plane stride
//
// Distance from the start of one line of the primary plane to the start of the next. May be
// updated through MMIO writes or by a synchronous flip from a command streamer.
//
// Double buffered: arming conditions vary by generation.
//
// SNB: IHD-OS-V3 Pt2-05 11, 4.8.3 DSPASTRIDE, p. 171
// IVB: IHD-OS-V3 Pt3-05 12, 5.3.3 PRI_STRIDE, p. 119
// KBL: IHD-OS-KBL-Vol 2c-1.17, PLANE_STRIDE_?_A, p. 603
struct PRI_STRIDE : Register<PRI_STRIDE> {
	static constexpr Gens gens = SNB | IVB | KBL;
	static constexpr auto addresses = per<Pipe>(0x70188).stride(0x1000);

	// Stride in bytes, at most 32 KiB. It must be a multiple of 64 bytes for linear memory and of
	// 512 bytes for tiled memory.
	struct Stride : Field<uint16_t, bits(15, 6).in_place().on(SNB | IVB)> {};

	// Stride in units: 64 bytes for linear memory, the tile width for tiled memory (512 bytes for
	// X tiles, 128 bytes for legacy Y tiles; Yf tiles depend on the pixel format). At most 32 KiB
	// and 8K pixels; the PRM lists the maximum number of tiles per tiling and pixel format.
	struct StrideUnits : Field<uint16_t, bits(9, 0).on(KBL)> {};

	using fields = FieldList<Stride, StrideUnits>;
};

// Primary plane surface base address
//
// IVB workaround: to prevent false VT-d type 6 errors, align the surface to 256 KiB and map 128
// more GTT entries beyond the end of the displayed surface. Only the entries are used, not the
// pages they map.
//
// KBL: map 136 more GTT entries beyond the end of the displayed surface, and with 180 or 270
// degree rotation, 136 before its start too, wrapping around at the end of the address range.
// Only the entries are used, not the pages they map. With render compression or planar YUV 4:2:0
// formats, this padding is needed for both surfaces, and between them.
//
// SNB: IHD-OS-V3 Pt2-05 11, 4.8.4 DSPASURF, p. 171
// IVB: IHD-OS-V3 Pt3-05 12, 5.3.4 PRI_SURF, p. 120
// KBL: IHD-OS-KBL-Vol 2c-1.17, PLANE_SURF_?_A, p. 607
struct PRI_SURF : Register<PRI_SURF> {
	static constexpr Gens gens = SNB | IVB | KBL;
	static constexpr auto addresses = per<Pipe>(0x7019C).stride(0x1000);

	enum class FlipSource : uint8_t {
		// Render command streamer
		CS = 0,
		// Blitter command streamer
		BCS = 1,
	};

	// Graphics address of the surface, mapped through the global GTT. On SNB and IVB, it must be
	// 4 KiB aligned, and 256 KiB aligned for asynchronous flips of a tiled surface. On KBL, it
	// must be 256 KiB aligned for linear and X tiled surfaces and 1 MiB aligned for Y tiled
	// surfaces.
	struct BaseAddress : Field<uint32_t, bits(31, 12).in_place()> {};
	// The command streamer of the last ring flip, which receives the flip done response.
	struct RingFlipSource : Field<FlipSource, bit(3).on(KBL)> {};

	using fields = FieldList<BaseAddress, RingFlipSource>;
};

// Primary plane tiled offset
//
// Panning of the primary plane: the position of the first pixel to be displayed, relative to the
// start of the surface.
//
// On earlier generations, it applies to tiled surfaces only (PRI_LINOFF applies to linear ones),
// and with 180 degree rotation, the unpanned position is the last pixel of the last line of the
// display data.
//
// Double buffered: generation dependent
//
// SNB: IHD-OS-V3 Pt2-05 11, 4.8.5 DSPATILEOFF, p. 172
// IVB: IHD-OS-V3 Pt3-05 12, 5.3.5 PRI_TILEOFF, p. 121
// KBL: IHD-OS-KBL-Vol 2c-1.17, PLANE_OFFSET_?_A, p. 593
struct PRI_TILEOFF : Register<PRI_TILEOFF> {
	static constexpr Gens gens = SNB | IVB | KBL;
	static constexpr auto addresses = per<Pipe>(0x701A4).stride(0x1000);

	// Vertical offset in lines. On KBL, it must be even for YUV 4:2:2 and 4:2:0 formats with 90
	// or 270 degree rotation.
	struct StartY : Field<uint16_t, bits(27, 16).on(SNB | IVB), bits(28, 16).on(KBL)> {};
	// Horizontal offset in pixels. On KBL, it must be even for YUV 4:2:2 and 4:2:0 formats with 0
	// or 180 degree rotation.
	struct StartX : Field<uint16_t, bits(11, 0).on(SNB | IVB), bits(12, 0).on(KBL)> {};

	using fields = FieldList<StartY, StartX>;
};

static_assert(check<PRI_LINOFF, PRI_STRIDE, PRI_SURF, PRI_TILEOFF>());

} // namespace regs::cpu
