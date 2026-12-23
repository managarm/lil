#pragma once

// CPU (north) display engine registers.
//
// SNB: IHD-OS-V3 Pt2-05 11, Display Registers – CPU Registers
// IVB: IHD-OS-V3 Pt3-05 12, North Display Engine Registers
// KBL: IHD-OS-KBL-Vol 2c-1.17, Command Reference: Registers, Part 2
// PTL: Linux v7.3, drivers/gpu/drm/i915/display/ (cited per register)

#include <stdint.h>

#include "regs/base.hpp"

namespace regs {

// The low power watermarks WM1 to WM3 of SNB and IVB.
enum class LpWatermark : uint8_t { WM1, WM2, WM3 };

template <>
struct IndexValues<LpWatermark> {
	static constexpr IndexValue values[] = {{"WM1"}, {"WM2"}, {"WM3"}};
};

// The transcoders of PTL, each of which feeds the pipe of the same index. There is no eDP
// transcoder.
enum class Transcoder : uint8_t { A, B, C, D };

template <>
struct IndexValues<Transcoder> {
	static constexpr IndexValue values[] = {{"A", PTL}, {"B", PTL}, {"C", PTL}, {"D", PTL}};
};

// The common timing generators, which transcoders A and B can be secondaries of.
//
// PTL: intel_cmtg.c
enum class Cmtg : uint8_t { A, B };

template <>
struct IndexValues<Cmtg> {
	static constexpr IndexValue values[] = {{"A", PTL}, {"B", PTL}};
};

// The DDI ports of PTL that lil knows: port A, the one with a C10 PHY, and the first Type-C port,
// whose C20 PHY belongs to the Type-C subsystem.
//
// PTL: intel_display.c, intel_encoder_is_c10phy(); intel_display_limits.h, enum port
enum class Port : uint8_t { A, Tc1 };

template <>
struct IndexValues<Port> {
	static constexpr IndexValue values[] = {{"A", PTL}, {"TC1", PTL}};
};

// The power slices of the DBUF.
//
// PTL: intel_display_power.h, enum dbuf_slice
enum class DbufSlice : uint8_t { S1, S2, S3, S4 };

template <>
struct IndexValues<DbufSlice> {
	static constexpr IndexValue values[] = {{"S1", PTL}, {"S2", PTL}, {"S3", PTL}, {"S4", PTL}};
};

} // namespace regs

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

#pragma mark - Backlight

// CPU backlight PWM duty cycle
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.9.2 BLC_PWM_CTL, p. 57
// IVB: IHD-OS-V3 Pt3-05 12, 3.9.2 BLC_PWM_DATA, p. 37
struct BLC_PWM_CPU_CTL : Register<BLC_PWM_CPU_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0x48254);

	struct DutyCycle : Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<DutyCycle>;
};

static_assert(check<BLC_PWM_CPU_CTL>());

#pragma mark - Watermarks

// Pipe main watermarks
//
// The number of 64 byte units of data in a plane's FIFO below which the plane requests more from
// memory. The defaults (0x00783818) suit every mode that the memory configuration supports.
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.8.1 WM0_PIPE_A and 2.8.2 WM0_PIPE_B, p. 51
// IVB: IHD-OS-V3 Pt3-05 12, 3.8.1 WM_PIPE, p. 33
struct WM0_PIPE : Register<WM0_PIPE> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>({0x45100, 0x45104, 0x45200});

	struct Primary : Field<uint8_t, bits(22, 16)> {};
	struct Sprite : Field<uint8_t, bits(13, 8).on(SNB), bits(14, 8).on(IVB)> {};
	struct Cursor : Field<uint8_t, bits(4, 0).on(SNB), bits(5, 0).on(IVB)> {};

	using fields = FieldList<Primary, Sprite, Cursor>;
};

// Low power watermarks
//
// Used instead of the main watermarks in the low power states, but only while a single pipe is
// enabled. They are enabled from WM1 up: while one is disabled, those above it must be too.
//
// SNB: IHD-OS-V3 Pt2-05 11, 2.8.3 WM1 to 2.8.5 WM3, pp. 52-54
// IVB: IHD-OS-V3 Pt3-05 12, 3.8.2 WM_LP, p. 34
struct WM_LP : Register<WM_LP> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<LpWatermark>(0x45108).stride(4);

	struct Enable : Field<bool, bit(31)> {};
	// The latency of the low power state in half microseconds.
	struct Latency : Field<uint8_t, bits(30, 24)> {};
	// The number of lines of the primary plane that frame buffer compression needs.
	struct FbcLines : Field<uint8_t, bits(23, 20)> {};
	struct Primary : Field<uint16_t, bits(16, 8).on(SNB), bits(17, 8).on(IVB)> {};
	struct Cursor : Field<uint8_t, bits(5, 0).on(SNB), bits(7, 0).on(IVB)> {};

	using fields = FieldList<Enable, Latency, FbcLines, Primary, Cursor>;
};

static_assert(check<WM0_PIPE, WM_LP>());

#pragma mark - Panel fitters

// Panel fitter window position, of the scaled image within the pipe.
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.5.1 PF_WIN_POS, p. 125
// IVB: IHD-OS-V3 Pt3-05 12, 4.5.2 PF_WIN_POS, p. 91
struct PF_WIN_POS : Register<PF_WIN_POS> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x68070).stride(0x800);

	struct X : Field<uint16_t, bits(28, 16)> {};
	struct Y : Field<uint16_t, bits(11, 0)> {};

	using fields = FieldList<X, Y>;
};

// Panel fitter window size; writing it arms the other panel fitter registers.
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.5.2 PF_WIN_SZ, p. 126
// IVB: IHD-OS-V3 Pt3-05 12, 4.5.3 PF_WIN_SZ, p. 92
struct PF_WIN_SZ : Register<PF_WIN_SZ> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x68074).stride(0x800);

	struct Width : Field<uint16_t, bits(28, 16)> {};
	struct Height : Field<uint16_t, bits(11, 0)> {};

	using fields = FieldList<Width, Height>;
};

// Panel fitter control
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.5.3 PF_CTRL_1, p. 127
// IVB: IHD-OS-V3 Pt3-05 12, 4.5.4 PF_CTRL, p. 93
struct PF_CTRL : Register<PF_CTRL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x68080).stride(0x800);

	struct Enable : Field<bool, bit(31)> {};

	using fields = FieldList<Enable>;
};

static_assert(check<PF_WIN_POS, PF_WIN_SZ, PF_CTRL>());

#pragma mark - Pipe timings

// Pipe horizontal total
//
// The timing registers of a pipe hold each count of pixels or lines minus 1. They are double
// buffered while the pipe is enabled, until the start of vertical blank.
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.1.1 HTOTAL_A, p. 93
// IVB: IHD-OS-V3 Pt3-05 12, 4.1.1 HTOTAL, p. 66
struct HTOTAL : Register<HTOTAL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x60000).stride(0x1000);

	// Active and blank pixels together.
	struct Total : Field<uint16_t, bits(28, 16)> {};
	struct Active : Field<uint16_t, bits(11, 0)> {};

	using fields = FieldList<Total, Active>;
};

// Pipe horizontal blank, from the first blank pixel to the last.
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.1.2 HBLANK_A, p. 94
// IVB: IHD-OS-V3 Pt3-05 12, 4.1.2 HBLANK, p. 67
struct HBLANK : Register<HBLANK> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x60004).stride(0x1000);

	struct End : Field<uint16_t, bits(28, 16)> {};
	struct Start : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<End, Start>;
};

// Pipe horizontal sync
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.1.3 HSYNC_A, p. 95
// IVB: IHD-OS-V3 Pt3-05 12, 4.1.3 HSYNC, p. 68
struct HSYNC : Like<HSYNC, HBLANK> {
	static constexpr auto addresses = per<Pipe>(0x60008).stride(0x1000);
};

// Pipe vertical total
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.1.4 VTOTAL_A, p. 96
// IVB: IHD-OS-V3 Pt3-05 12, 4.1.4 VTOTAL, p. 69
struct VTOTAL : Like<VTOTAL, HTOTAL> {
	static constexpr auto addresses = per<Pipe>(0x6000C).stride(0x1000);
};

// Pipe vertical blank
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.1.5 VBLANK_A, p. 97
// IVB: IHD-OS-V3 Pt3-05 12, 4.1.5 VBLANK, p. 70
struct VBLANK : Like<VBLANK, HBLANK> {
	static constexpr auto addresses = per<Pipe>(0x60010).stride(0x1000);
};

// Pipe vertical sync
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.1.6 VSYNC_A, p. 98
// IVB: IHD-OS-V3 Pt3-05 12, 4.1.6 VSYNC, p. 71
struct VSYNC : Like<VSYNC, HBLANK> {
	static constexpr auto addresses = per<Pipe>(0x60014).stride(0x1000);
};

// Pipe source image size, which the planes are scaled to fit.
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.1.7 PIPEASRC, p. 99
// IVB: IHD-OS-V3 Pt3-05 12, 4.1.7 SRCSZ, p. 72
// PTL: intel_display_regs.h, PIPESRC
struct SRCSZ : Register<SRCSZ> {
	static constexpr Gens gens = SNB | IVB | PTL;
	static constexpr auto addresses = per<Pipe>(0x6001C).stride(0x1000);

	struct Width : Field<uint16_t, bits(27, 16).on(SNB | IVB), bits(31, 16).on(PTL)> {};
	struct Height : Field<uint16_t, bits(11, 0).on(SNB | IVB), bits(15, 0).on(PTL)> {};

	using fields = FieldList<Width, Height>;
};

static_assert(check<HTOTAL, HBLANK, HSYNC, VTOTAL, VBLANK, VSYNC, SRCSZ>());

#pragma mark - Transcoder timings

// Transcoder horizontal total
//
// The timing registers of a transcoder hold each count of pixels or lines minus 1, like those of
// the pipes of SNB and IVB.
//
// PTL: intel_display_regs.h, TRANS_HTOTAL
struct TRANSCODER_HTOTAL : Register<TRANSCODER_HTOTAL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60000).stride(0x1000);

	// Active and blank pixels together.
	struct Total : Field<uint16_t, bits(31, 16)> {};
	struct Active : Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<Total, Active>;
};

// Transcoder horizontal blank, from the first blank pixel to the last.
//
// PTL: intel_display_regs.h, TRANS_HBLANK
struct TRANSCODER_HBLANK : Register<TRANSCODER_HBLANK> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60004).stride(0x1000);

	struct End : Field<uint16_t, bits(31, 16)> {};
	struct Start : Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<End, Start>;
};

// Transcoder horizontal sync
//
// PTL: intel_display_regs.h, TRANS_HSYNC
struct TRANSCODER_HSYNC : Like<TRANSCODER_HSYNC, TRANSCODER_HBLANK> {
	static constexpr auto addresses = per<Transcoder>(0x60008).stride(0x1000);
};

// Transcoder vertical total
//
// PTL: intel_display_regs.h, TRANS_VTOTAL
struct TRANSCODER_VTOTAL : Like<TRANSCODER_VTOTAL, TRANSCODER_HTOTAL> {
	static constexpr auto addresses = per<Transcoder>(0x6000C).stride(0x1000);
};

// Transcoder vertical blank
//
// The hardware ignores Start: vertical blank starts TRANS_SET_CONTEXT_LATENCY lines after the
// active area. Linux writes 1 there (intel_display.c, intel_set_transcoder_timings()).
//
// PTL: intel_display_regs.h, TRANS_VBLANK
struct TRANSCODER_VBLANK : Like<TRANSCODER_VBLANK, TRANSCODER_HBLANK> {
	static constexpr auto addresses = per<Transcoder>(0x60010).stride(0x1000);
};

// Transcoder vertical sync
//
// PTL: intel_display_regs.h, TRANS_VSYNC
struct TRANSCODER_VSYNC : Like<TRANSCODER_VSYNC, TRANSCODER_HBLANK> {
	static constexpr auto addresses = per<Transcoder>(0x60014).stride(0x1000);
};

static_assert(check<
              TRANSCODER_HTOTAL,
              TRANSCODER_HBLANK,
              TRANSCODER_HSYNC,
              TRANSCODER_VTOTAL,
              TRANSCODER_VBLANK,
              TRANSCODER_VSYNC>());

#pragma mark - Transcoder configuration

// Transcoder DDI function control: the port that the transcoder drives, and how.
//
// PTL: intel_display_regs.h, TRANS_DDI_FUNC_CTL
struct TRANSCODER_DDI_FUNC_CTL : Register<TRANSCODER_DDI_FUNC_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60400).stride(0x1000);

	enum class Mode : uint8_t {
		Hdmi = 0b000,
		Dvi = 0b001,
		DpSst = 0b010,
		DpMst = 0b011,
		Dp128b132b = 0b100,
	};

	enum class BitsPerColor : uint8_t {
		Eight = 0b000,
		Ten = 0b001,
		Six = 0b010,
		Twelve = 0b011,
	};

	struct Enable : Field<bool, bit(31)> {};
	// The port, as its index plus 1 (port A is 1); 0 selects none.
	struct Port : Field<uint8_t, bits(30, 27)> {};
	struct ModeSelect : Field<Mode, bits(26, 24)> {};
	struct Bpc : Field<BitsPerColor, bits(22, 20)> {};
	// Set for active high sync pulses.
	struct VsyncHigh : Field<bool, bit(17)> {};
	struct HsyncHigh : Field<bool, bit(16)> {};
	// The lanes, minus 1. Linux also sets it for HDMI, whose TMDS signal takes 4.
	struct PortWidth : Field<uint8_t, bits(3, 1)> {};

	using fields = FieldList<Enable, Port, ModeSelect, Bpc, VsyncHigh, HsyncHigh, PortWidth>;
};

// Transcoder configuration
//
// PTL: intel_display_regs.h, TRANSCONF
struct TRANSCODER_CONF : Register<TRANSCODER_CONF> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x70008).stride(0x1000);

	struct Enable : Field<bool, bit(31)> {};
	// Whether the transcoder actually runs, which lags Enable until it has stopped.
	struct State : RoField<bool, bit(30)> {};
	// 0 for progressive output.
	struct Interlace : Field<uint8_t, bits(23, 21)> {};

	using fields = FieldList<Enable, State, Interlace>;
};

// Transcoder DDI function control 2: port synchronization and the common timing generator.
//
// PTL: intel_display_regs.h, TRANS_DDI_FUNC_CTL2
struct TRANSCODER_DDI_FUNC_CTL2 : Register<TRANSCODER_DDI_FUNC_CTL2> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60404).stride(0x1000);

	struct PortSyncEnable : Field<bool, bit(4)> {};
	struct CmtgSecondary : Field<bool, bit(3)> {};
	struct PortSyncMasterSelect : Field<uint8_t, bits(2, 0)> {};

	using fields = FieldList<PortSyncEnable, CmtgSecondary, PortSyncMasterSelect>;
};

// Transcoder vertical sync shift, for interlaced modes.
//
// PTL: intel_display_regs.h, TRANS_VSYNCSHIFT
struct TRANSCODER_VSYNCSHIFT : Register<TRANSCODER_VSYNCSHIFT> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60028).stride(0x1000);

	// Linux writes the value to the whole register.
	struct Shift : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Shift>;
};

// Transcoder pixel multiplier
//
// PTL: intel_display_regs.h, TRANS_MULT
struct TRANSCODER_MULT : Register<TRANSCODER_MULT> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x6002C).stride(0x1000);

	// Each pixel is sent this many times plus 1.
	struct Multiplier : Field<uint8_t, bits(2, 0)> {};

	using fields = FieldList<Multiplier>;
};

// Transcoder set context latency: the lines between the end of the active area and the start of
// vertical blank, during which double-buffered registers are latched.
//
// PTL: intel_display_regs.h, TRANS_SET_CONTEXT_LATENCY
struct TRANSCODER_SET_CONTEXT_LATENCY : Register<TRANSCODER_SET_CONTEXT_LATENCY> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x6007C).stride(0x1000);

	struct Lines : Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<Lines>;
};

// Transcoder chicken bits
//
// PTL: intel_display_regs.h, CHICKEN_TRANS (_MTL_CHICKEN_TRANS from display 14 on)
struct TRANSCODER_CHICKEN : Register<TRANSCODER_CHICKEN> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x604E0).stride(0x1000);

	// The frame start delay in lines, minus 1.
	struct FrameStartDelay : Field<uint8_t, bits(28, 27)> {};
	// Linux clears it when it disables the transcoder (intel_display.c,
	// intel_disable_transcoder()).
	struct FecStallDisable : Field<bool, bit(23)> {};
	// A DSC workaround that Linux clears when it enables the transcoder on display 14 and later
	// (intel_display.c, intel_enable_transcoder()).
	struct DscInsertSfAtEol : Field<bool, bit(4)> {};

	using fields = FieldList<FrameStartDelay, FecStallDisable, DscInsertSfAtEol>;
};

// The least horizontal blank, in link symbol cycles, that the transcoder leaves on a DisplayPort
// link. Linux only sets it for 128b/132b links and for MST (intel_dp.c,
// intel_dp_compute_min_hblank()).
//
// PTL: intel_display_regs.h, DP_MIN_HBLANK_CTL
struct DP_MIN_HBLANK_CTL : Register<DP_MIN_HBLANK_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x600AC).stride(0x1000);

	// Linux writes the value to the whole register.
	struct SymbolCycles : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<SymbolCycles>;
};

static_assert(check<
              TRANSCODER_DDI_FUNC_CTL,
              TRANSCODER_CONF,
              TRANSCODER_DDI_FUNC_CTL2,
              TRANSCODER_VSYNCSHIFT,
              TRANSCODER_MULT,
              TRANSCODER_SET_CONTEXT_LATENCY,
              TRANSCODER_CHICKEN,
              DP_MIN_HBLANK_CTL>());

#pragma mark - Infoframes

// Transcoder data island packet control: the infoframes and other packets that HDMI, or DisplayPort
// as SDPs, carries during blanking. VIDEO_DIP_CTL in src/regs.hpp describes the register of KBL.
//
// PTL: intel_display_regs.h, HSW_TVIDEO_DIP_CTL
struct TRANSCODER_DIP_CTL : Register<TRANSCODER_DIP_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60200).stride(0x1000);

	struct DrmEnable : Field<bool, bit(28)> {};
	struct AdaptiveSyncEnable : Field<bool, bit(23)> {};
	struct VscEnable : Field<bool, bit(20)> {};
	// The general control packet, TRANSCODER_DIP_GCP.
	struct GcpEnable : Field<bool, bit(16)> {};
	// The AVI infoframe, TRANSCODER_DIP_AVI_DATA.
	struct AviEnable : Field<bool, bit(12)> {};
	struct VendorEnable : Field<bool, bit(8)> {};
	struct GmpEnable : Field<bool, bit(4)> {};
	struct SpdEnable : Field<bool, bit(0)> {};

	using fields = FieldList<
	    DrmEnable,
	    AdaptiveSyncEnable,
	    VscEnable,
	    GcpEnable,
	    AviEnable,
	    VendorEnable,
	    GmpEnable,
	    SpdEnable>;
};

// Transcoder general control packet, which HDMI sinks expect; its color depth and phase only matter
// above 8 bits per color.
//
// PTL: intel_display_regs.h, HSW_TVIDEO_DIP_GCP
struct TRANSCODER_DIP_GCP : Register<TRANSCODER_DIP_GCP> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60210).stride(0x1000);

	struct ColorIndication : Field<bool, bit(2)> {};
	struct DefaultPhaseEnable : Field<bool, bit(1)> {};
	struct AvMute : Field<bool, bit(0)> {};

	using fields = FieldList<ColorIndication, DefaultPhaseEnable, AvMute>;
};

// Dword N (0 to 7) of the transcoder's AVI infoframe, from its first byte in the lowest bits on.
// Byte 3 of the first dword is a hole for the ECC of the header. All dwords have to be written, as
// the hardware computes the ECC over them.
//
// PTL: intel_display_regs.h, HSW_TVIDEO_DIP_AVI_DATA; intel_hdmi.c, intel_write_infoframe() and
// hsw_write_infoframe()
template <unsigned N>
struct TRANSCODER_DIP_AVI_DATA : Register<TRANSCODER_DIP_AVI_DATA<N>> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60220 + N * 4).stride(0x1000);

	struct Data : Register<TRANSCODER_DIP_AVI_DATA<N>>::template Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Data>;
};

static_assert(check<
              TRANSCODER_DIP_CTL,
              TRANSCODER_DIP_GCP,
              TRANSCODER_DIP_AVI_DATA<0>,
              TRANSCODER_DIP_AVI_DATA<7>>());

#pragma mark - VRR timing generator

// Transcoder VRR control
//
// From display 30 on, the transcoder's timings always come from the VRR timing generator, also at
// a fixed refresh rate, which sets VMIN = VMAX = FLIPLINE = vtotal (intel_vrr.c,
// intel_vrr_always_use_vrr_tg()).
//
// PTL: intel_vrr_regs.h, TRANS_VRR_CTL
struct TRANSCODER_VRR_CTL : Register<TRANSCODER_VRR_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60420).stride(0x1000);

	struct Enable : Field<bool, bit(31)> {};
	struct IgnoreMaxShift : Field<bool, bit(30)> {};
	struct FlipLineEnable : Field<bool, bit(29)> {};
	struct DcBalanceAdjustEnable : Field<bool, bit(28)> {};
	struct CmrrEnable : Field<bool, bit(27)> {};
	// The lines before vtotal from which a frame can no longer be extended: vertical blank starts
	// this many lines before the end of the frame.
	struct Guardband : Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<
	    Enable,
	    IgnoreMaxShift,
	    FlipLineEnable,
	    DcBalanceAdjustEnable,
	    CmrrEnable,
	    Guardband>;
};

// The longest frame of the VRR timing generator, in lines minus 1.
//
// PTL: intel_vrr_regs.h, TRANS_VRR_VMAX
struct TRANSCODER_VRR_VMAX : Register<TRANSCODER_VRR_VMAX> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60424).stride(0x1000);

	struct Lines : Field<uint32_t, bits(19, 0)> {};

	using fields = FieldList<Lines>;
};

// The shortest frame of the VRR timing generator, in lines minus 1.
//
// PTL: intel_vrr_regs.h, TRANS_VRR_VMIN
struct TRANSCODER_VRR_VMIN : Register<TRANSCODER_VRR_VMIN> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60434).stride(0x1000);

	struct Lines : Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<Lines>;
};

// The line until which a flip still ends the current frame, in lines minus 1.
//
// PTL: intel_vrr_regs.h, TRANS_VRR_FLIPLINE
struct TRANSCODER_VRR_FLIPLINE : Like<TRANSCODER_VRR_FLIPLINE, TRANSCODER_VRR_VMAX> {
	static constexpr auto addresses = per<Transcoder>(0x60438).stride(0x1000);
};

// The position of the vertical sync pulse for the VRR timing generator, in lines before vtotal.
//
// PTL: intel_vrr_regs.h, TRANS_VRR_VSYNC
struct TRANSCODER_VRR_VSYNC : Register<TRANSCODER_VRR_VSYNC> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60078).stride(0x1000);

	struct End : Field<uint16_t, bits(28, 16)> {};
	struct Start : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<End, Start>;
};

// Transcoder VRR status
//
// PTL: intel_vrr_regs.h, TRANS_VRR_STATUS
struct TRANSCODER_VRR_STATUS : Register<TRANSCODER_VRR_STATUS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x6042C).stride(0x1000);
	static constexpr Access access = Access::RO;

	// Whether the VRR timing generator runs, which lags TRANSCODER_VRR_CTL's enable.
	struct EnableLive : Field<bool, bit(27)> {};

	using fields = FieldList<EnableLive>;
};

// Transcoder push: a push ends a frame of variable length early.
//
// PTL: intel_vrr_regs.h, TRANS_PUSH
struct TRANSCODER_PUSH : Register<TRANSCODER_PUSH> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60A70).stride(0x1000);

	struct Enable : Field<bool, bit(31)> {};
	struct Send : Field<bool, bit(30)> {};
	// Lets PSR and panel replay push frames.
	struct PsrPanelReplayEnable : Field<bool, bit(16)> {};

	using fields = FieldList<Enable, Send, PsrPanelReplayEnable>;
};

// The line, before vtotal, at which the adaptive sync SDP is double-buffered and sent.
//
// PTL: intel_vrr_regs.h, EMP_AS_SDP_TL
struct EMP_AS_SDP_TL : Register<EMP_AS_SDP_TL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60204).stride(0x1000);

	struct TransmissionLine : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<TransmissionLine>;
};

static_assert(check<
              TRANSCODER_VRR_CTL,
              TRANSCODER_VRR_VMAX,
              TRANSCODER_VRR_VMIN,
              TRANSCODER_VRR_FLIPLINE,
              TRANSCODER_VRR_VSYNC,
              TRANSCODER_VRR_STATUS,
              TRANSCODER_PUSH,
              EMP_AS_SDP_TL>());

#pragma mark - Pipe configuration

// Pipe miscellaneous configuration
//
// PTL: intel_display_regs.h, PIPE_MISC
struct PIPE_MISC : Register<PIPE_MISC> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x70030).stride(0x1000);

	enum class BitsPerColor : uint8_t {
		Eight = 0b000,
		Ten = 0b001,
		Six = 0b010,
		Twelve = 0b100,
	};

	// Linux sets it while only planes 1 to 3 and the cursor are active (intel_display.c,
	// is_hdr_mode()).
	struct HdrModePrecision : Field<bool, bit(23)> {};
	struct OutputColorspaceYuv : Field<bool, bit(11)> {};
	struct PixelRoundingTruncate : Field<bool, bit(8)> {};
	// The bits per color of the port's output, which the pipe dithers down to if enabled.
	struct Bpc : Field<BitsPerColor, bits(7, 5)> {};
	struct DitheringEnable : Field<bool, bit(4)> {};
	// 0 is spatial dithering.
	struct DitheringType : Field<uint8_t, bits(3, 2)> {};

	using fields = FieldList<
	    HdrModePrecision,
	    OutputColorspaceYuv,
	    PixelRoundingTruncate,
	    Bpc,
	    DitheringEnable,
	    DitheringType>;
};

// Pipe chicken bits
//
// PTL: intel_display_regs.h, PIPE_CHICKEN
struct PIPE_CHICKEN : Register<PIPE_CHICKEN> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x70038).stride(0x1000);

	// Passes the framebuffer's pixels through the pipe unmodified.
	struct PixelRoundingTruncateFbPassthrough : Field<bool, bit(15)> {};
	// Bypasses the alpha blending math for pixels whose alpha is 0 or 0xFF.
	struct PerPixelAlphaBypass : Field<bool, bit(7)> {};

	using fields = FieldList<PixelRoundingTruncateFbPassthrough, PerPixelAlphaBypass>;
};

// Pipe gamma mode
//
// PTL: intel_color_regs.h, GAMMA_MODE
struct GAMMA_MODE : Register<GAMMA_MODE> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x4A480).stride(0x800);

	struct PreCscGammaEnable : Field<bool, bit(31)> {};
	struct PostCscGammaEnable : Field<bool, bit(30)> {};
	// 0 is the 8-bit legacy LUT.
	struct Mode : Field<uint8_t, bits(1, 0)> {};

	using fields = FieldList<PreCscGammaEnable, PostCscGammaEnable, Mode>;
};

// Pipe color space conversion mode
//
// PTL: intel_color_regs.h, PIPE_CSC_MODE
struct PIPE_CSC_MODE : Register<PIPE_CSC_MODE> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x49028).stride(0x100);

	struct CscEnable : Field<bool, bit(31)> {};
	struct OutputCscEnable : Field<bool, bit(30)> {};

	using fields = FieldList<CscEnable, OutputCscEnable>;
};

// Pipe frame counter, which counts up at the start of each vertical blank.
//
// PTL: intel_display_regs.h, PIPE_FRMCOUNT_G4X
struct PIPE_FRMCOUNT : Register<PIPE_FRMCOUNT> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x70040).stride(0x1000);
	static constexpr Access access = Access::RO;

	struct Count : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Count>;
};

static_assert(check<PIPE_MISC, PIPE_FRMCOUNT, PIPE_CHICKEN, GAMMA_MODE, PIPE_CSC_MODE>());

#pragma mark - Pipe scalers

// Pipe scaler control of scaler N (1 or 2) of a pipe
//
// PTL: intel_display_regs.h, SKL_PS_CTRL
template <unsigned N>
struct PS_CTRL : Register<PS_CTRL<N>> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x68180 + (N - 1) * 0x100).stride(0x800);

	struct Enable : Register<PS_CTRL<N>>::template Field<bool, bit(31)> {};

	using fields = FieldList<Enable>;
};

// Pipe scaler window size, which arms the scaler's other registers.
//
// PTL: intel_display_regs.h, SKL_PS_WIN_SZ
template <unsigned N>
struct PS_WIN_SZ : Register<PS_WIN_SZ<N>> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x68174 + (N - 1) * 0x100).stride(0x800);

	struct Width : Register<PS_WIN_SZ<N>>::template Field<uint16_t, bits(31, 16)> {};
	struct Height : Register<PS_WIN_SZ<N>>::template Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<Width, Height>;
};

static_assert(check<PS_CTRL<1>, PS_CTRL<2>, PS_WIN_SZ<1>, PS_WIN_SZ<2>>());

#pragma mark - Common timing generators

// Common timing generator control
//
// PTL: intel_cmtg_regs.h, TRANS_CMTG_CTL
struct TRANS_CMTG_CTL : Register<TRANS_CMTG_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Cmtg>({0x6FA88, 0x6FB88});

	struct Enable : Field<bool, bit(31)> {};

	using fields = FieldList<Enable>;
};

static_assert(check<TRANS_CMTG_CTL>());

#pragma mark - Panel self refresh

// PSR1 control
//
// PTL: intel_psr_regs.h, EDP_PSR_CTL
struct EDP_PSR_CTL : Register<EDP_PSR_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60800).stride(0x1000);

	struct Enable : Field<bool, bit(31)> {};

	using fields = FieldList<Enable>;
};

// PSR1 status
//
// PTL: intel_psr_regs.h, EDP_PSR_STATUS
struct EDP_PSR_STATUS : Register<EDP_PSR_STATUS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60840).stride(0x1000);
	static constexpr Access access = Access::RO;

	// 0 once PSR has been exited.
	struct State : Field<uint8_t, bits(31, 29)> {};

	using fields = FieldList<State>;
};

// PSR2 (selective update) control
//
// PTL: intel_psr_regs.h, EDP_PSR2_CTL
struct EDP_PSR2_CTL : Register<EDP_PSR2_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60900).stride(0x1000);

	struct Enable : Field<bool, bit(31)> {};

	using fields = FieldList<Enable>;
};

// PSR2 status
//
// PTL: intel_psr_regs.h, EDP_PSR2_STATUS
struct EDP_PSR2_STATUS : Register<EDP_PSR2_STATUS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60940).stride(0x1000);
	static constexpr Access access = Access::RO;

	// 0 once PSR2 has been exited.
	struct State : Field<uint8_t, bits(31, 28)> {};

	using fields = FieldList<State>;
};

// Transcoder DisplayPort 2 control, which holds the panel replay enable.
//
// PTL: intel_display_regs.h, TRANS_DP2_CTL
struct TRANSCODER_DP2_CTL : Register<TRANSCODER_DP2_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x600A0).stride(0x1000);

	struct PanelReplayEnable : Field<bool, bit(30)> {};

	using fields = FieldList<PanelReplayEnable>;
};

static_assert(
    check<EDP_PSR_CTL, EDP_PSR_STATUS, EDP_PSR2_CTL, EDP_PSR2_STATUS, TRANSCODER_DP2_CTL>()
);

#pragma mark - Frame buffer compression

// Frame buffer compression control, of the compressor of the same index as the pipe.
//
// PTL: intel_fbc_regs.h, ILK_DPFC_CONTROL
struct DPFC_CONTROL : Register<DPFC_CONTROL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x43208).stride(0x40);

	struct Enable : Field<bool, bit(31)> {};

	using fields = FieldList<Enable>;
};

static_assert(check<DPFC_CONTROL>());

#pragma mark - Power wells

// The firmware's and the driver's requests for power wells, each next to the well's state; a well
// is on while anyone requests it. The Type-C ports need PG2, and each pipe its own well (PG_A to
// PG_D).
//
// PTL: intel_display_regs.h, HSW_PWR_WELL_CTL1 and HSW_PWR_WELL_CTL2
struct PWR_WELL_CTL_BIOS : Register<PWR_WELL_CTL_BIOS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x45400);

	struct Pg2Request : Field<bool, bit(3)> {};
	struct Pg2State : RoField<bool, bit(2)> {};
	struct PipeRequest : FieldArray<Pipe, bool, bit(11).stride(2)> {};
	struct PipeState : FieldArray<Pipe, bool, bit(10).stride(2)> {};

	using fields = FieldList<Pg2Request, Pg2State, PipeRequest, PipeState>;
};

struct PWR_WELL_CTL_DRIVER : Like<PWR_WELL_CTL_DRIVER, PWR_WELL_CTL_BIOS> {
	static constexpr auto addresses = at(0x45404);
};

static_assert(check<PWR_WELL_CTL_BIOS, PWR_WELL_CTL_DRIVER>());

#pragma mark - Display C-states

// Display C-state enable; DC5 and deeper states need the DMC firmware.
//
// PTL: intel_display_regs.h, DC_STATE_EN
struct DC_STATE_EN : Register<DC_STATE_EN> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x45504);

	struct Dc9 : Field<bool, bit(3)> {};
	// 0: none, 1: up to DC5, 2: up to DC6, 3: up to DC3CO.
	struct UpTo : Field<uint8_t, bits(1, 0)> {};

	using fields = FieldList<Dc9, UpTo>;
};

static_assert(check<DC_STATE_EN>());

#pragma mark - Pipe M/N values

// Pipe data M value 1
//
// The ratios of the pipe's link to the PCH transcoder (FDI) or to CPU eDP: data M/N is the share
// of the link's bandwidth that the pixel data takes, link M/N the ratio of the pixel clock to the
// link's symbol clock. Writing PIPE_LINK_N1 arms all four.
//
// SNB: IHD-OS-V3 Pt2-05 11, 3.1.9 Pipe A M/N Values, p. 100
// IVB: IHD-OS-V3 Pt3-05 12, 4.2.1 DATAM, p. 74
struct PIPE_DATA_M1 : Register<PIPE_DATA_M1> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x60030).stride(0x1000);

	// The transfer unit size minus 1; 63 for the usual 64.
	struct TuSize : Field<uint8_t, bits(30, 25)> {};
	struct DataM : Field<uint32_t, bits(23, 0)> {};

	using fields = FieldList<TuSize, DataM>;
};

// SNB: IHD-OS-V3 Pt2-05 11, 3.1.9 Pipe A M/N Values, p. 100
// IVB: IHD-OS-V3 Pt3-05 12, 4.2.2 DATAN, p. 75
struct PIPE_DATA_N1 : Register<PIPE_DATA_N1> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x60034).stride(0x1000);

	struct DataN : Field<uint32_t, bits(23, 0)> {};

	using fields = FieldList<DataN>;
};

// SNB: IHD-OS-V3 Pt2-05 11, 3.1.9 Pipe A M/N Values, p. 100
// IVB: IHD-OS-V3 Pt3-05 12, 4.2.3 LINKM, p. 76
struct PIPE_LINK_M1 : Register<PIPE_LINK_M1> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x60040).stride(0x1000);

	struct LinkM : Field<uint32_t, bits(23, 0)> {};

	using fields = FieldList<LinkM>;
};

// SNB: IHD-OS-V3 Pt2-05 11, 3.1.9 Pipe A M/N Values, p. 100
// IVB: IHD-OS-V3 Pt3-05 12, 4.2.4 LINKN, p. 77
struct PIPE_LINK_N1 : Register<PIPE_LINK_N1> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x60044).stride(0x1000);

	struct LinkN : Field<uint32_t, bits(23, 0)> {};

	using fields = FieldList<LinkN>;
};

static_assert(check<PIPE_DATA_M1, PIPE_DATA_N1, PIPE_LINK_M1, PIPE_LINK_N1>());

#pragma mark - Transcoder M/N values

// Transcoder data M value 1, with the layout of PIPE_DATA_M1: the M/N values moved to the
// transcoders. Writing TRANSCODER_LINK_N1 arms all four.
//
// PTL: intel_display_regs.h, PIPE_DATA_M1; intel_display.c, intel_set_m_n()
struct TRANSCODER_DATA_M1 : Like<TRANSCODER_DATA_M1, PIPE_DATA_M1> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60030).stride(0x1000);
};

// PTL: intel_display_regs.h, PIPE_DATA_N1
struct TRANSCODER_DATA_N1 : Like<TRANSCODER_DATA_N1, PIPE_DATA_N1> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60034).stride(0x1000);
};

// PTL: intel_display_regs.h, PIPE_LINK_M1
struct TRANSCODER_LINK_M1 : Like<TRANSCODER_LINK_M1, PIPE_LINK_M1> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60040).stride(0x1000);
};

// PTL: intel_display_regs.h, PIPE_LINK_N1
struct TRANSCODER_LINK_N1 : Like<TRANSCODER_LINK_N1, PIPE_LINK_N1> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60044).stride(0x1000);
};

static_assert(
    check<TRANSCODER_DATA_M1, TRANSCODER_DATA_N1, TRANSCODER_LINK_M1, TRANSCODER_LINK_N1>()
);

#pragma mark - FDI

// FDI transmitter control
//
// The CPU side of the FDI link from a pipe to its PCH transcoder. The SNB PRM does not describe
// this register; on SNB, the training pattern lies in bits 29:28 instead, as Linux has it.
//
// IVB: IHD-OS-V3 Pt3-05 12, 4.3.1 FDI_TX_CTL, p. 78
struct FDI_TX_CTL : Register<FDI_TX_CTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x60100).stride(0x1000);

	enum class TrainingPattern : uint8_t {
		Pattern1 = 0b00,
		Pattern2 = 0b01,
		Idle = 0b10,
		// The link is not in training and carries pixels.
		Normal = 0b11,
	};

	struct Enable : Field<bool, bit(31)> {};
	struct LinkTraining : Field<TrainingPattern, bits(29, 28).on(SNB), bits(9, 8).on(IVB)> {};
	// The voltage swing and pre-emphasis, in the encoding that Linux uses for the B stepping of
	// SNB.
	struct VswingPreemphasis : Field<uint8_t, bits(27, 22)> {};
	// The number of lanes minus 1.
	struct PortWidth : Field<uint8_t, bits(21, 19)> {};
	struct EnhancedFraming : Field<bool, bit(18)> {};
	struct PllEnable : Field<bool, bit(14)> {};
	// Required with three pipes, i.e. on IVB.
	struct CompositeSync : Field<bool, bit(11).on(IVB)> {};
	struct AutoTrain : Field<bool, bit(10)> {};

	using fields = FieldList<
	    Enable,
	    LinkTraining,
	    VswingPreemphasis,
	    PortWidth,
	    EnhancedFraming,
	    PllEnable,
	    CompositeSync,
	    AutoTrain>;
};

static_assert(check<FDI_TX_CTL>());

#pragma mark - Pipes

// Pipe configuration
//
// SNB: IHD-OS-V3 Pt2-05 11, 4.1.3 PIPEACONF, p. 139
// IVB: IHD-OS-V3 Pt3-05 12, 5.1.3 PIPE_CONF, p. 100
struct PIPE_CONF : Register<PIPE_CONF> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = per<Pipe>(0x70008).stride(0x1000);

	enum class BitsPerColor : uint8_t {
		Eight = 0b000,
		Ten = 0b001,
		Six = 0b010,
		Twelve = 0b011,
	};

	struct PipeEnable : Field<bool, bit(31)> {};
	// Whether the pipe actually runs, which lags PipeEnable until the pipe has stopped.
	struct PipeState : RoField<bool, bit(30)> {};
	// The PRMs list these bits as reserved; Linux programs the frame start delay into them before
	// HSW, which lil keeps at 0.
	struct FrameStartDelay : Field<uint8_t, bits(28, 27)> {};
	struct Bpc : Field<BitsPerColor, bits(7, 5)> {};
	// Dithers down to Bpc when the planes have more bits per color.
	struct DitheringEnable : Field<bool, bit(4)> {};

	using fields = FieldList<PipeEnable, PipeState, FrameStartDelay, Bpc, DitheringEnable>;
};

static_assert(check<PIPE_CONF>());

#pragma mark - Cursors

// Cursor control
//
// Changes take effect once CUR_BASE is written.
//
// SNB: IHD-OS-V3 Pt2-05 11, 4.6.1 CURACNTR, p. 155
// IVB: IHD-OS-V3 Pt3-05 12, 5.2.1 CUR_CTL, p. 107
// PTL: intel_cursor_regs.h, CURCNTR
struct CUR_CTL : Register<CUR_CTL> {
	static constexpr Gens gens = SNB | IVB | PTL;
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
// PTL: intel_cursor_regs.h, CURBASE
struct CUR_BASE : Register<CUR_BASE> {
	static constexpr Gens gens = SNB | IVB | PTL;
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
// PTL: skl_universal_plane_regs.h, PLANE_STRIDE
struct PRI_STRIDE : Register<PRI_STRIDE> {
	static constexpr Gens gens = SNB | IVB | KBL | PTL;
	static constexpr auto addresses = per<Pipe>(0x70188).stride(0x1000);

	// Stride in bytes, at most 32 KiB. It must be a multiple of 64 bytes for linear memory and of
	// 512 bytes for tiled memory.
	struct Stride : Field<uint16_t, bits(15, 6).in_place().on(SNB | IVB)> {};

	// Stride in units: 64 bytes for linear memory, the tile width for tiled memory (512 bytes for
	// X tiles, 128 bytes for legacy Y tiles; Yf tiles depend on the pixel format). At most 32 KiB
	// and 8K pixels; the PRM lists the maximum number of tiles per tiling and pixel format. On
	// PTL, linear memory allows up to 128 KiB and 64K pixels (Linux: skl_universal_plane.c,
	// adl_plane_max_stride()).
	struct StrideUnits : Field<uint16_t, bits(9, 0).on(KBL), bits(11, 0).on(PTL)> {};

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
// PTL: skl_universal_plane_regs.h, PLANE_SURF
struct PRI_SURF : Register<PRI_SURF> {
	static constexpr Gens gens = SNB | IVB | KBL | PTL;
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
// PTL: skl_universal_plane_regs.h, PLANE_OFFSET
struct PRI_TILEOFF : Register<PRI_TILEOFF> {
	static constexpr Gens gens = SNB | IVB | KBL | PTL;
	static constexpr auto addresses = per<Pipe>(0x701A4).stride(0x1000);

	// Vertical offset in lines. On KBL, it must be even for YUV 4:2:2 and 4:2:0 formats with 90
	// or 270 degree rotation.
	struct StartY
	: Field<uint16_t, bits(27, 16).on(SNB | IVB), bits(28, 16).on(KBL), bits(31, 16).on(PTL)> {};
	// Horizontal offset in pixels. On KBL, it must be even for YUV 4:2:2 and 4:2:0 formats with 0
	// or 180 degree rotation.
	struct StartX
	: Field<uint16_t, bits(11, 0).on(SNB | IVB), bits(12, 0).on(KBL), bits(15, 0).on(PTL)> {};

	using fields = FieldList<StartY, StartX>;
};

static_assert(check<PRI_CTL, PRI_LINOFF, PRI_STRIDE, PRI_SURF, PRI_TILEOFF>());

#pragma mark - Universal planes

// Plane control of the universal planes, of which lil uses plane 1 as the primary plane.
// PRI_STRIDE, PRI_SURF and PRI_TILEOFF describe plane 1's PLANE_STRIDE, PLANE_SURF and
// PLANE_OFFSET.
//
// PTL: skl_universal_plane_regs.h, PLANE_CTL
struct PLANE_CTL : Register<PLANE_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x70180).stride(0x1000);

	enum class PixelFormat : uint8_t {
		// 32 bits per pixel: X, R, G, B from the most significant byte; DRM's XRGB8888. RgbxOrder
		// swaps R and B.
		Xrgb8888 = 0b01000,
	};

	enum class Tiling : uint8_t {
		Linear = 0b000,
		X = 0b001,
		Y = 0b100,
		Tile4 = 0b101,
	};

	struct Enable : Field<bool, bit(31)> {};
	// Memory arbitration slots. Linux only programs them on display version 13, as a workaround
	// (skl_universal_plane.c, skl_plane_ctl(), Wa_22012358565), and leaves them 0 on PTL.
	struct ArbSlots : Field<uint8_t, bits(30, 28)> {};
	struct Format : Field<PixelFormat, bits(27, 23)> {};
	struct RgbxOrder : Field<bool, bit(20)> {};
	struct TiledSurface : Field<Tiling, bits(12, 10)> {};
	// In units of 90 degrees.
	struct Rotation : Field<uint8_t, bits(1, 0)> {};

	using fields = FieldList<Enable, ArbSlots, Format, RgbxOrder, TiledSurface, Rotation>;
};

// Plane color control
//
// PTL: skl_universal_plane_regs.h, PLANE_COLOR_CTL
struct PLANE_COLOR_CTL : Register<PLANE_COLOR_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x701CC).stride(0x1000);

	struct PlaneGammaDisable : Field<bool, bit(13)> {};

	using fields = FieldList<PlaneGammaDisable>;
};

// Plane position within the pipe
//
// PTL: skl_universal_plane_regs.h, PLANE_POS
struct PLANE_POS : Register<PLANE_POS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x7018C).stride(0x1000);

	struct Y : Field<uint16_t, bits(31, 16)> {};
	struct X : Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<Y, X>;
};

// Plane size, in pixels and lines minus 1.
//
// PTL: skl_universal_plane_regs.h, PLANE_SIZE
struct PLANE_SIZE : Register<PLANE_SIZE> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x70190).stride(0x1000);

	struct Height : Field<uint16_t, bits(31, 16)> {};
	struct Width : Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<Height, Width>;
};

// The surface address that plane 1 scans out, which follows PRI_SURF at the vertical blank after
// it was written.
//
// PTL: skl_universal_plane_regs.h, PLANE_SURFLIVE
struct PLANE_SURFLIVE : Register<PLANE_SURFLIVE> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x701AC).stride(0x1000);
	static constexpr Access access = Access::RO;

	struct BaseAddress : Field<uint32_t, bits(31, 12).in_place()> {};

	using fields = FieldList<BaseAddress>;
};

// PLANE_CTL of plane N (2 to 5) of a pipe, which lil leaves disabled.
//
// PTL: skl_universal_plane_regs.h, PLANE_CTL
template <unsigned N>
struct PLANE_CTL_N : Like<PLANE_CTL_N<N>, PLANE_CTL> {
	static constexpr auto addresses = per<Pipe>(0x70180 + (N - 1) * 0x100).stride(0x1000);
};

// PLANE_SURF of plane N (2 to 5) of a pipe; writing it arms the plane's other registers.
//
// PTL: skl_universal_plane_regs.h, PLANE_SURF
template <unsigned N>
struct PLANE_SURF_N : Register<PLANE_SURF_N<N>> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x7019C + (N - 1) * 0x100).stride(0x1000);

	struct BaseAddress
	: Register<PLANE_SURF_N<N>>::template Field<uint32_t, bits(31, 12).in_place()> {};

	using fields = FieldList<BaseAddress>;
};

static_assert(check<
              PLANE_CTL,
              PLANE_COLOR_CTL,
              PLANE_POS,
              PLANE_SIZE,
              PLANE_SURFLIVE,
              PRI_STRIDE,
              PRI_SURF,
              PRI_TILEOFF,
              PLANE_CTL_N<2>,
              PLANE_CTL_N<3>,
              PLANE_CTL_N<4>,
              PLANE_CTL_N<5>,
              PLANE_SURF_N<2>,
              PLANE_SURF_N<3>,
              PLANE_SURF_N<4>,
              PLANE_SURF_N<5>>());

#pragma mark - DDI ports

// The link rate that the DDI port's PHY is clocked for, in kHz; 0 while its PLL is off.
//
// PTL: intel_cx0_phy_regs.h, DDI_CLK_VALFREQ; intel_cx0_phy.c, intel_cx0pll_enable()
struct DDI_CLK_VALFREQ : Register<DDI_CLK_VALFREQ> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Port>({0x64030, 0x64330});

	struct Frequency : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Frequency>;
};

// DDI buffer control
//
// PTL: intel_display_regs.h, DDI_BUF_CTL; intel_ddi.c, intel_ddi_init_dp_buf_reg()
struct DDI_BUF_CTL : Register<DDI_BUF_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Port>({0x64000, 0x64300});

	enum class Width : uint8_t {
		X1 = 0,
		X2 = 1,
		X4 = 3,
	};

	struct Enable : Field<bool, bit(31)> {};
	// The die-to-die link to the PHY, which the port needs from display 20 on.
	struct D2dLinkEnable : Field<bool, bit(29)> {};
	struct D2dLinkState : RoField<bool, bit(28)> {};
	// The buffer translation entry, which the C10 PHY ignores; Linux writes 0.
	struct TransSelect : Field<uint8_t, bits(27, 24)> {};
	// 0 for 10-bit data, used for 8b/10b links.
	struct DataWidth : Field<uint8_t, bits(19, 18)> {};
	struct PortReversal : Field<bool, bit(16)> {};
	struct PortWidth : Field<Width, bits(3, 1)> {};

	using fields = FieldList<
	    Enable,
	    D2dLinkEnable,
	    D2dLinkState,
	    TransSelect,
	    DataWidth,
	    PortReversal,
	    PortWidth>;
};

static_assert(check<DDI_CLK_VALFREQ, DDI_BUF_CTL>());

#pragma mark - DisplayPort transport

// DisplayPort transport control of a transcoder: the training pattern or the stream it sends.
//
// PTL: intel_display_regs.h, TGL_DP_TP_CTL
struct DP_TP_CTL : Register<DP_TP_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60540).stride(0x1000);

	enum class Training : uint8_t {
		Pattern1 = 0,
		Pattern2 = 1,
		Idle = 2,
		Normal = 3,
		Pattern3 = 4,
		Pattern4 = 5,
	};

	struct Enable : Field<bool, bit(31)> {};
	struct FecEnable : Field<bool, bit(30)> {};
	// Set for MST and 128b/132b links.
	struct ModeMst : Field<bool, bit(27)> {};
	struct EnhancedFraming : Field<bool, bit(18)> {};
	struct LinkTraining : Field<Training, bits(10, 8)> {};

	using fields = FieldList<Enable, FecEnable, ModeMst, EnhancedFraming, LinkTraining>;
};

// DisplayPort transport status
//
// PTL: intel_display_regs.h, TGL_DP_TP_STATUS
struct DP_TP_STATUS : Register<DP_TP_STATUS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x60544).stride(0x1000);

	// Set once the minimum number of idle patterns has been sent.
	struct IdleDone : RoField<bool, bit(25)> {};

	using fields = FieldList<IdleDone>;
};

// Transcoder clock select: the port whose clock drives the transcoder. TRANS_CLK_SEL in
// src/regs.hpp describes the register of KBL.
//
// PTL: intel_display_regs.h, TRANS_CLK_SEL and TGL_TRANS_CLK_SEL_PORT
struct TRANSCODER_CLK_SEL : Register<TRANSCODER_CLK_SEL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Transcoder>(0x46140).stride(4);

	// The PHY's index plus 1 (PHY A is 1); 0 selects no clock.
	struct Phy : Field<uint8_t, bits(31, 28)> {};

	using fields = FieldList<Phy>;
};

static_assert(check<DP_TP_CTL, DP_TP_STATUS, TRANSCODER_CLK_SEL>());

#pragma mark - Display core clock

// CDCLK control. CDCLK_CTL in src/regs.hpp describes the register of KBL.
//
// PTL: intel_display_regs.h, CDCLK_CTL; intel_cdclk.c, bxt_get_cdclk()
struct CDCLK_CONTROL : Register<CDCLK_CONTROL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x46000);

	enum class Cd2xDivider : uint8_t {
		One = 0b00,
		OneAndHalf = 0b01,
		Two = 0b10,
		Four = 0b11,
	};

	// CDCLK is the CDCLK PLL's frequency divided by twice this divider.
	struct Cd2xDividerSelect : Field<Cd2xDivider, bits(23, 22)> {};

	using fields = FieldList<Cd2xDividerSelect>;
};

// CDCLK squashing: CDCLK passes only the cycles of the PLL's output whose bit is set in the
// waveform, of the window's size.
//
// PTL: intel_display_regs.h, CDCLK_SQUASH_CTL
struct CDCLK_SQUASH_CTL : Register<CDCLK_SQUASH_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x46008);

	struct Enable : Field<bool, bit(31)> {};
	// The window's size, minus 1.
	struct WindowSize : Field<uint8_t, bits(27, 24)> {};
	// The window's cycles from the most significant bit on.
	struct Waveform : Field<uint16_t, bits(15, 0)> {};

	using fields = FieldList<Enable, WindowSize, Waveform>;
};

// CDCLK PLL enable
//
// PTL: intel_display_regs.h, BXT_DE_PLL_ENABLE
struct BXT_DE_PLL_ENABLE : Register<BXT_DE_PLL_ENABLE> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x46070);

	struct Enable : Field<bool, bit(31)> {};
	struct Lock : RoField<bool, bit(30)> {};
	// The PLL's frequency as a multiple of its reference clock.
	struct Ratio : Field<uint8_t, bits(7, 0)> {};

	using fields = FieldList<Enable, Lock, Ratio>;
};

// Display strap state
//
// PTL: intel_display_regs.h, SKL_DSSM
struct SKL_DSSM : Register<SKL_DSSM> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x51004);
	static constexpr Access access = Access::RO;

	enum class RefClock : uint8_t {
		Mhz24 = 0,
		Mhz19_2 = 1,
		Mhz38_4 = 2,
	};

	// The CDCLK PLL's reference clock.
	struct CdclkPllRefClock : Field<RefClock, bits(31, 29)> {};

	using fields = FieldList<CdclkPllRefClock>;
};

static_assert(check<CDCLK_CONTROL, CDCLK_SQUASH_CTL, BXT_DE_PLL_ENABLE, SKL_DSSM>());

#pragma mark - Power management demand

// What the display demands of the SoC's power management, which PMDEMAND_REQUEST1 submits.
//
// PTL: intel_display_regs.h, XELPDP_INITIATE_PMDEMAND_REQUEST(0)
struct PMDEMAND_REQUEST0 : Register<PMDEMAND_REQUEST0> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x45230);

	// The memory bandwidth that the display needs, or a memory frequency (QGV point) by its index.
	struct QgvBandwidth : Field<uint16_t, bits(31, 16)> {};
	struct VoltageIndex : Field<uint8_t, bits(14, 12)> {};
	struct QgvIndex : Field<uint8_t, bits(11, 8)> {};
	// The number of active pipes, and of active PHYs outside of the Type-C subsystem.
	struct Pipes : Field<uint8_t, bits(7, 4)> {};
	struct Phys : Field<uint8_t, bits(2, 0)> {};

	using fields = FieldList<QgvBandwidth, VoltageIndex, QgvIndex, Pipes, Phys>;
};

// PTL: intel_display_regs.h, XELPDP_INITIATE_PMDEMAND_REQUEST(1)
struct PMDEMAND_REQUEST1 : Register<PMDEMAND_REQUEST1> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x45234);

	// Submits both registers, and reads 1 until the power management has answered.
	struct Request : Field<bool, bit(31)> {};
	// In MHz.
	struct Cdclk : Field<uint16_t, bits(30, 20)> {};
	// The highest link rate (symbol clock) of the ports, in MHz.
	struct DdiClock : Field<uint16_t, bits(18, 8)> {};
	// The number of active PLLs, including CDCLK's.
	struct Plls : Field<uint8_t, bits(2, 0)> {};

	using fields = FieldList<Request, Cdclk, DdiClock, Plls>;
};

// PTL: intel_display_regs.h, GEN12_DCPR_STATUS_1
struct DCPR_STATUS_1 : Register<DCPR_STATUS_1> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x46440);
	static constexpr Access access = Access::RO;

	struct PmDemandInFlight : Field<bool, bit(26)> {};

	using fields = FieldList<PmDemandInFlight>;
};

static_assert(check<PMDEMAND_REQUEST0, PMDEMAND_REQUEST1, DCPR_STATUS_1>());

#pragma mark - Plane watermarks and DBUF allocations

// Watermark level L (0 to 5) of plane 1: how much of the plane's DBUF allocation must be filled
// before the display engine lets memory enter the power state of the level's latency.
//
// PTL: skl_universal_plane_regs.h, PLANE_WM
template <unsigned L>
struct PLANE_WM : Register<PLANE_WM<L>> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x70240 + L * 4).stride(0x1000);

	template <FieldValueType T, Bits... Ps>
	using Field = typename Register<PLANE_WM<L>>::template Field<T, Ps...>;

	struct Enable : Field<bool, bit(31)> {};
	struct IgnoreLines : Field<bool, bit(30)> {};
	// Lets the hardware allocate the plane's minimum DBUF blocks on its own (PLANE_MIN_BUF_CFG).
	struct AutoMinAllocEnable : Field<bool, bit(29)> {};
	struct Lines : Field<uint16_t, bits(26, 14)> {};
	struct Blocks : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<Enable, IgnoreLines, AutoMinAllocEnable, Lines, Blocks>;
};

// Plane 1's transition watermark, with the layout of PLANE_WM.
//
// PTL: skl_universal_plane_regs.h, PLANE_WM_TRANS
struct PLANE_WM_TRANS : Like<PLANE_WM_TRANS, PLANE_WM<0>> {
	static constexpr auto addresses = per<Pipe>(0x70268).stride(0x1000);
};

// Plane 1's level 0 watermark while SAGV is enabled.
//
// PTL: skl_universal_plane_regs.h, PLANE_WM_SAGV
struct PLANE_WM_SAGV : Like<PLANE_WM_SAGV, PLANE_WM<0>> {
	static constexpr auto addresses = per<Pipe>(0x70258).stride(0x1000);
};

// Plane 1's transition watermark while SAGV is enabled.
//
// PTL: skl_universal_plane_regs.h, PLANE_WM_SAGV_TRANS
struct PLANE_WM_SAGV_TRANS : Like<PLANE_WM_SAGV_TRANS, PLANE_WM<0>> {
	static constexpr auto addresses = per<Pipe>(0x7025C).stride(0x1000);
};

// Plane 1's DBUF allocation, in blocks of 512 bytes.
//
// PTL: skl_universal_plane_regs.h, PLANE_BUF_CFG
struct PLANE_BUF_CFG : Register<PLANE_BUF_CFG> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x7027C).stride(0x1000);

	// The last block, inclusive.
	struct End : Field<uint16_t, bits(28, 16)> {};
	struct Start : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<End, Start>;
};

// PLANE_BUF_CFG of plane N (2 to 5) of a pipe.
//
// PTL: skl_universal_plane_regs.h, PLANE_BUF_CFG
template <unsigned N>
struct PLANE_BUF_CFG_N : Like<PLANE_BUF_CFG_N<N>, PLANE_BUF_CFG> {
	static constexpr auto addresses = per<Pipe>(0x7027C + (N - 1) * 0x100).stride(0x1000);
};

// The DBUF blocks that plane 1 needs at least, with and without SAGV, which the hardware
// allocates on its own if enabled.
//
// PTL: skl_universal_plane_regs.h, PLANE_MIN_BUF_CFG
struct PLANE_MIN_BUF_CFG : Register<PLANE_MIN_BUF_CFG> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x70274).stride(0x1000);

	struct AutoMinEnable : Field<bool, bit(31)> {};
	struct MinBlocks : Field<uint16_t, bits(28, 16)> {};
	struct InterimBlocks : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<AutoMinEnable, MinBlocks, InterimBlocks>;
};

// Watermark level L (0 to 5) of the cursor.
//
// PTL: intel_cursor_regs.h, CUR_WM
template <unsigned L>
struct CUR_WM : Register<CUR_WM<L>> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x70140 + L * 4).stride(0x1000);

	template <FieldValueType T, Bits... Ps>
	using Field = typename Register<CUR_WM<L>>::template Field<T, Ps...>;

	struct Enable : Field<bool, bit(31)> {};
	struct IgnoreLines : Field<bool, bit(30)> {};
	struct Lines : Field<uint16_t, bits(26, 14)> {};
	struct Blocks : Field<uint16_t, bits(11, 0)> {};

	using fields = FieldList<Enable, IgnoreLines, Lines, Blocks>;
};

// PTL: intel_cursor_regs.h, CUR_WM_TRANS
struct CUR_WM_TRANS : Like<CUR_WM_TRANS, CUR_WM<0>> {
	static constexpr auto addresses = per<Pipe>(0x70168).stride(0x1000);
};

// PTL: intel_cursor_regs.h, CUR_WM_SAGV
struct CUR_WM_SAGV : Like<CUR_WM_SAGV, CUR_WM<0>> {
	static constexpr auto addresses = per<Pipe>(0x70158).stride(0x1000);
};

// PTL: intel_cursor_regs.h, CUR_WM_SAGV_TRANS
struct CUR_WM_SAGV_TRANS : Like<CUR_WM_SAGV_TRANS, CUR_WM<0>> {
	static constexpr auto addresses = per<Pipe>(0x7015C).stride(0x1000);
};

// The cursor's DBUF allocation, which it keeps also while it is disabled.
//
// PTL: intel_cursor_regs.h, CUR_BUF_CFG
struct CUR_BUF_CFG : Register<CUR_BUF_CFG> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x7017C).stride(0x1000);

	// The last block, inclusive.
	struct End : Field<uint16_t, bits(27, 16)> {};
	struct Start : Field<uint16_t, bits(11, 0)> {};

	using fields = FieldList<End, Start>;
};

static_assert(check<
              PLANE_WM<0>,
              PLANE_WM<1>,
              PLANE_WM<2>,
              PLANE_WM<3>,
              PLANE_WM<4>,
              PLANE_WM<5>,
              PLANE_WM_TRANS,
              PLANE_WM_SAGV,
              PLANE_WM_SAGV_TRANS,
              PLANE_BUF_CFG,
              PLANE_BUF_CFG_N<2>,
              PLANE_BUF_CFG_N<3>,
              PLANE_BUF_CFG_N<4>,
              PLANE_BUF_CFG_N<5>,
              PLANE_MIN_BUF_CFG,
              CUR_WM<0>,
              CUR_WM<1>,
              CUR_WM<2>,
              CUR_WM<3>,
              CUR_WM<4>,
              CUR_WM<5>,
              CUR_WM_TRANS,
              CUR_WM_SAGV,
              CUR_WM_SAGV_TRANS,
              CUR_BUF_CFG>());

#pragma mark - DBUF slices and MBUS

// Power of a DBUF slice. DBUF_CTL in src/regs.hpp describes the register of KBL.
//
// PTL: skl_watermark_regs.h, DBUF_CTL_S
struct DBUF_SLICE_CTL : Register<DBUF_SLICE_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<DbufSlice>({0x45008, 0x44FE8, 0x44300, 0x44304});

	struct PowerRequest : Field<bool, bit(31)> {};
	struct PowerState : RoField<bool, bit(30)> {};
	struct TrackerStateService : Field<uint8_t, bits(23, 19)> {};
	struct MinTrackerStateService : Field<uint8_t, bits(18, 16)> {};

	using fields = FieldList<PowerRequest, PowerState, TrackerStateService, MinTrackerStateService>;
};

// The memory bus between the DBUF and the pipes: whether its two halves are joined for one pipe.
//
// PTL: skl_watermark_regs.h, MBUS_CTL
struct MBUS_CTL : Register<MBUS_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x4438C);

	struct Join : Field<bool, bit(31)> {};
	// 0 for 2x2, 1 for 1x4, which goes with Join.
	struct HashingMode : Field<uint8_t, bit(30)> {};
	// 7 selects none.
	struct JoinPipeSelect : Field<uint8_t, bits(28, 26)> {};
	struct TranslationThrottleMin : Field<uint8_t, bits(15, 13)> {};

	using fields = FieldList<Join, HashingMode, JoinPipeSelect, TranslationThrottleMin>;
};

// A pipe's credits on the memory bus
//
// PTL: skl_watermark_regs.h, PIPE_MBUS_DBOX_CTL
struct PIPE_MBUS_DBOX_CTL : Register<PIPE_MBUS_DBOX_CTL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x7003C).stride(0x1000);

	struct B2bTransactionsMax : Field<uint8_t, bits(24, 20)> {};
	struct B2bTransactionsDelay : Field<uint8_t, bits(19, 17)> {};
	struct RegulateB2bTransactions : Field<bool, bit(16)> {};
	struct BCredit : Field<uint8_t, bits(12, 8)> {};
	struct ICredit : Field<uint8_t, bits(7, 5)> {};
	struct ACredit : Field<uint8_t, bits(3, 0)> {};

	using fields = FieldList<
	    B2bTransactionsMax,
	    B2bTransactionsDelay,
	    RegulateB2bTransactions,
	    BCredit,
	    ICredit,
	    ACredit>;
};

static_assert(check<DBUF_SLICE_CTL, MBUS_CTL, PIPE_MBUS_DBOX_CTL>());

#pragma mark - Memory latencies

// The pipe's line time, in units of 0.125 us, which the watermark logic and package C-states use.
//
// PTL: intel_display_regs.h, WM_LINETIME
struct WM_LINETIME : Register<WM_LINETIME> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<Pipe>(0x45270).stride(4);

	struct IpsLinetime : Field<uint16_t, bits(24, 16)> {};
	struct Linetime : Field<uint16_t, bits(8, 0)> {};

	using fields = FieldList<IpsLinetime, Linetime>;
};

// The memory latencies of watermark levels 0 and 1, in us.
//
// PTL: skl_watermark_regs.h, MTL_LATENCY_LP0_LP1
struct MTL_LATENCY_LP0_LP1 : Register<MTL_LATENCY_LP0_LP1> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x45780);
	static constexpr Access access = Access::RO;

	struct Odd : Field<uint16_t, bits(28, 16)> {};
	struct Even : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<Odd, Even>;
};

// The memory latencies of watermark levels 2 and 3.
//
// PTL: skl_watermark_regs.h, MTL_LATENCY_LP2_LP3
struct MTL_LATENCY_LP2_LP3 : Like<MTL_LATENCY_LP2_LP3, MTL_LATENCY_LP0_LP1> {
	static constexpr auto addresses = at(0x45784);
};

// The memory latencies of watermark levels 4 and 5.
//
// PTL: skl_watermark_regs.h, MTL_LATENCY_LP4_LP5
struct MTL_LATENCY_LP4_LP5 : Like<MTL_LATENCY_LP4_LP5, MTL_LATENCY_LP0_LP1> {
	static constexpr auto addresses = at(0x45788);
};

// How long SAGV blocks memory access, in us.
//
// PTL: skl_watermark_regs.h, MTL_LATENCY_SAGV
struct MTL_LATENCY_SAGV : Register<MTL_LATENCY_SAGV> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x4578C);
	static constexpr Access access = Access::RO;

	struct QclkSagv : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<QclkSagv>;
};

// The latency, in us, that the display tolerates when the package enters a C-state.
//
// PTL: skl_watermark_regs.h, LNL_PKG_C_LATENCY
struct LNL_PKG_C_LATENCY : Register<LNL_PKG_C_LATENCY> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x46460);

	struct AddedWakeTime : Field<uint16_t, bits(28, 16)> {};
	struct Latency : Field<uint16_t, bits(12, 0)> {};

	using fields = FieldList<AddedWakeTime, Latency>;
};

// Display arbitration control 2
//
// PTL: intel_display_regs.h, DISP_ARB_CTL2
struct DISP_ARB_CTL2 : Register<DISP_ARB_CTL2> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x45004);

	// Isochronous priority control, which the transition watermarks are for.
	struct IpcEnable : Field<bool, bit(3)> {};

	using fields = FieldList<IpcEnable>;
};

static_assert(check<
              WM_LINETIME,
              MTL_LATENCY_LP0_LP1,
              MTL_LATENCY_LP2_LP3,
              MTL_LATENCY_LP4_LP5,
              MTL_LATENCY_SAGV,
              LNL_PKG_C_LATENCY,
              DISP_ARB_CTL2>());

} // namespace regs::cpu
