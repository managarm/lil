#pragma once

// CPU (north) display engine registers.
//
// SNB: IHD-OS-V3 Pt2-05 11, Display Registers – CPU Registers
// IVB: IHD-OS-V3 Pt3-05 12, North Display Engine Registers
// KBL: IHD-OS-KBL-Vol 2c-1.17, Command Reference: Registers, Part 2

#include <stdint.h>

#include "regs/base.hpp"

namespace regs::cpu {

#pragma mark - Interrupts

// Display engine interrupt status
//
// The live state of the display engine's interrupt events. DEIMR, DEIIR and DEIER share its bit
// layout: an event latches into DEIIR while it is unmasked in DEIMR, and raises the CPU interrupt
// while it is also enabled in DEIER and the master interrupt control is set.
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.5.1 Display Engine Interrupt Registers Bit Definition, p. 24;
//      2.5.2 DEISR, p. 26
// IVB: IHD-OS-V3 Pt3-05 12, 3.3.1 Display Engine Interrupt Bit Definition, p. 17; 3.3.4 ISR,
//      p. 20
struct DEISR : Register<DEISR> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0x44000);
	static constexpr Access access = Access::RO;

	// High for the duration of the pipe's vertical blank and vertical sync.
	struct PipeVblank : FieldArray<Pipe, bool, bit(7).stride(8).on(SNB), bit(0).stride(5).on(IVB)> {
	};
	struct PipeVsync : FieldArray<Pipe, bool, bit(3).stride(8).on(SNB), bit(1).stride(5).on(IVB)> {
	};
	// High for the duration of a FIFO underrun of the pipe. IVB reports these in ERR_INT.
	struct PipeFifoUnderrun : FieldArray<Pipe, bool, bit(0).stride(8).on(SNB)> {};

	using fields = FieldList<PipeVblank, PipeVsync, PipeFifoUnderrun>;
};

// Display engine interrupt mask; a set bit keeps the event out of DEIIR.
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.5.3 DEIMR, p. 27
// IVB: IHD-OS-V3 Pt3-05 12, 3.4 IMR, p. 21
struct DEIMR : Like<DEIMR, DEISR> {
	static constexpr auto addresses = at(0x44004);
	static constexpr Access access = Access::RW;
};

// Display engine interrupt identity: the unmasked events since they were last cleared.
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.5.4 DEIIR, p. 28
// IVB: IHD-OS-V3 Pt3-05 12, 3.4.1 IIR, p. 22
struct DEIIR : Like<DEIIR, DEISR> {
	static constexpr auto addresses = at(0x44008);
	static constexpr Access access = Access::W1C;
};

// Display engine interrupt enable
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.5.5 DEIER, p. 29
// IVB: IHD-OS-V3 Pt3-05 12, 3.4.2 IER, p. 23
struct DEIER : Like<DEIER, DEISR> {
	static constexpr auto addresses = at(0x4400C);
	static constexpr Access access = Access::RW;

	// No display interrupt reaches the CPU without it. Only DEIER has this bit.
	struct MasterInterruptControl : Field<bool, bit(31)> {};

	using fields = FieldList<DEISR::fields, MasterInterruptControl>;
};

// Error interrupts, set while an error occurs and cleared by writing 1.
//
// IVB: IHD-OS-V3 Pt3-05 12, 3.4.4 ERR_INT, p. 24
struct ERR_INT : Register<ERR_INT> {
	static constexpr Gens gens = IVB;
	static constexpr auto addresses = at(0x44040);
	static constexpr Access access = Access::W1C;

	struct PipeFifoUnderrun : FieldArray<Pipe, bool, bit(0).stride(3)> {};

	using fields = FieldList<PipeFifoUnderrun>;
};

static_assert(check<DEISR, DEIMR, DEIIR, DEIER, ERR_INT>());

#pragma mark - VGA

// VGA display plane control
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.1 VGACNTRL, p. 11
// IVB: IHD-OS-V3 Pt3-05 12, 3.1.1 VGA_CONTROL, p. 12
struct VGA_CONTROL : Register<VGA_CONTROL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0x41000);

	// Turns the VGA plane off. The screen should be turned off through SR01 first.
	struct VgaDisplayDisable : Field<bool, bit(31)> {};

	using fields = FieldList<VgaDisplayDisable>;
};

static_assert(check<VGA_CONTROL>());

#pragma mark - Cursors

// Cursor control
//
// Changes take effect once CUR_BASE is written.
//
// SNB: IHD-OS-V3 Pt2-05 11, 4.6.1 CURACNTR, p. 155
// IVB: IHD-OS-V3 Pt3-05 12, 5.2.1 CUR_CTL, p. 107
struct CUR_CTL : Register<CUR_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x70080).stride(0x1000);

	// The cursor mode is split into bit 5 and bits 2:0; 0 in both disables the cursor, which then
	// stops fetching data at the next vertical blank.
	struct ModeSelectHigh : Field<bool, bit(5)> {};
	struct ModeSelect : Field<uint8_t, bits(2, 0)> {};

	using fields = FieldList<ModeSelectHigh, ModeSelect>;
};

// Cursor base address; writing it arms the other cursor registers.
//
// SNB: IHD-OS-V3 Pt2-05 11, 4.6.2 CURABASE, p. 158
// IVB: IHD-OS-V3 Pt3-05 12, 5.2.2 CUR_BASE, p. 109
struct CUR_BASE : Register<CUR_BASE> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x70084).stride(0x1000);

	// Graphics address of the cursor image, which must be 4 KiB aligned and linear.
	struct BaseAddress : Field<uint32_t, bits(31, 12).in_place()> {};

	using fields = FieldList<BaseAddress>;
};

static_assert(check<CUR_CTL, CUR_BASE>());

#pragma mark - Primary planes

// Primary plane control
//
// The pixel format may only change while the plane is disabled. Enabling the plane takes effect
// once PRI_SURF is written.
//
// SNB: IHD-OS-V3 Pt2-05 11, 4.8.1 DSPACNTR, p. 167
// IVB: IHD-OS-V3 Pt3-05 12, 5.3.1 PRI_CTL, p. 115
struct PRI_CTL : Register<PRI_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x70180).stride(0x1000);

	enum class PixelFormat : uint8_t {
		// 32 bits per pixel: X, R, G, B from the most significant byte; DRM's XRGB8888.
		Bgrx8888 = 0b0110,
	};

	struct PlaneEnable : Field<bool, bit(31)> {};
	struct SourcePixelFormat : Field<PixelFormat, bits(29, 26)> {};
	// Requests data in bursts instead of whenever there is space in the display data buffer.
	struct TrickleFeedDisable : Field<bool, bit(14)> {};

	using fields = FieldList<PlaneEnable, SourcePixelFormat, TrickleFeedDisable>;
};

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

static_assert(check<PRI_CTL, PRI_LINOFF, PRI_STRIDE, PRI_SURF, PRI_TILEOFF>());

} // namespace regs::cpu
