#pragma once

// GT and system agent registers.
//
// PTL: Linux v7.3, drivers/gpu/drm/xe/ (cited per register)

#include <array>
#include <stdint.h>

#include "regs/base.hpp"

namespace regs {

// The GTs of the GPU: the main one has the render, compute and copy engines, the media one the
// video engines. The registers of the media GT follow those of the main one at a distance of
// 0x380000.
//
// PTL: regs/xe_gt_regs.h, MEDIA_GT_GSI_OFFSET
enum class GtType : uint8_t { Main, Media };

template <>
struct IndexValues<GtType> {
	static constexpr IndexValue values[] = {{"main", PTL}, {"media", PTL}};
};

// The parts of the main GT that are woken up separately.
//
// PTL: xe_force_wake.c, xe_force_wake_init_gt() and xe_force_wake_init_engines()
enum class ForceWakeDomain : uint8_t { Gt, Render };

template <>
struct IndexValues<ForceWakeDomain> {
	static constexpr IndexValue values[] = {{"GT", PTL}, {"render", PTL}};
};

// The fuse registers of the dual subslices (DSS, Xe cores), each of which has 32 of them.
//
// PTL: xe_gt_topology.c, xe_gt_topology_init()
enum class DssFuse : uint8_t { Dss0, Dss32, Dss64 };

template <>
struct IndexValues<DssFuse> {
	static constexpr IndexValue values[] = {{"DSS 0", PTL}, {"DSS 32", PTL}, {"DSS 64", PTL}};
};

// The entries of the page attribute table (PAT), which page table entries select.
enum class PatIndex : uint8_t {};

template <>
struct IndexValues<PatIndex> {
	static constexpr std::array<IndexValue, 32> values{};
};

// The entries of the table of memory object control states (MOCS), which commands and surfaces
// select.
enum class MocsIndex : uint8_t {};

template <>
struct IndexValues<MocsIndex> {
	static constexpr std::array<IndexValue, 16> values{};
};

} // namespace regs

namespace regs::gt {

// Graphics flush control
//
// A write invalidates the system agent TLBs after GTT entries have changed, before the CPU or the
// display engine use the new pages.
//
// SNB: IHD-OS-V1 Pt3-05 11, 1.2.21 MI_UPDATE_GTT, p. 126
// IVB: IHD-OS-V1 Pt3-05 12, 1.2.21 MI_UPDATE_GTT, p. 191
struct GFX_FLSH_CNTL : Register<GFX_FLSH_CNTL> {
	static constexpr Gens gens = SNB | IVB;
	static constexpr auto addresses = at(0x101008);

	// Any value flushes; lil writes 1 here.
	struct Flush : Field<bool, bit(0)> {};

	using fields = FieldList<Flush>;
};

static_assert(check<GFX_FLSH_CNTL>());

#pragma mark - Identification and wake-up

// The version of a GT's IP, e.g. 30.00 for Xe3
//
// PTL: regs/xe_gt_regs.h, GMD_ID
struct GMD_ID : Register<GMD_ID> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = per<GtType>({0xD8C, 0x380D8C});

	struct Architecture : Field<uint16_t, bits(31, 22)> {};
	struct Release : Field<uint8_t, bits(21, 14)> {};
	// The stepping: A0 is 0, B0 is 4, with minor steppings in between.
	//
	// PTL: xe_step.c, xe_step_gmdid_get()
	struct Revision : Field<uint8_t, bits(5, 0)> {};

	using fields = FieldList<Architecture, Release, Revision>;
};

// Keeps a domain awake, so that its registers can be accessed, while any of the bits is set
//
// PTL: regs/xe_gt_regs.h, FORCEWAKE_GT and FORCEWAKE_RENDER
struct FORCEWAKE : Register<FORCEWAKE> {
	static constexpr Gens gens = PTL;
	static constexpr bool masked = true;
	static constexpr auto addresses = per<ForceWakeDomain>({0xA188, 0xA278});

	// The bit of the kernel's driver.
	struct Kernel : Field<bool, bit(0)> {};

	using fields = FieldList<Kernel>;
};

// The requests of FORCEWAKE that have taken effect
//
// PTL: regs/xe_gt_regs.h, FORCEWAKE_ACK_GT_MTL and FORCEWAKE_ACK_RENDER
struct FORCEWAKE_ACK : Register<FORCEWAKE_ACK> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = per<ForceWakeDomain>({0xDFC, 0xD84});

	struct Kernel : Field<bool, bit(0)> {};

	using fields = FieldList<Kernel>;
};

// The frequency of the GT's reference clock
//
// PTL: regs/xe_gt_regs.h, RPM_CONFIG0
struct RPM_CONFIG0 : Register<RPM_CONFIG0> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = at(0xD00);

	enum class Crystal : uint8_t {
		Mhz24 = 0,
		Mhz19_2 = 1,
		Mhz38_4 = 2,
		Mhz25 = 3,
	};

	struct CrystalClock : Field<Crystal, bits(5, 3)> {};
	// Timestamps count the crystal clock divided by 2^(3 - CtcShift).
	struct CtcShift : Field<uint8_t, bits(2, 1)> {};

	using fields = FieldList<CrystalClock, CtcShift>;
};

// Four writes of 0 make the writes before them reach the hardware
//
// PTL: xe_mmio.c, mmio_flush_pending_writes(), Wa_15015404425
struct WRITE_FLUSH : Register<WRITE_FLUSH> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::WO;
	static constexpr auto addresses = at(0x130030);
};

static_assert(check<GMD_ID, FORCEWAKE, FORCEWAKE_ACK, RPM_CONFIG0, WRITE_FLUSH>());

#pragma mark - Steering

// Some registers have several instances at the same address, e.g. one per DSS. Writes go to all of
// them and reads to the one that MCR_SELECTOR selects.
//
// PTL: xe_gt_mcr.c

// Guards MCR_SELECTOR against the firmware
//
// PTL: regs/xe_gt_regs.h, STEER_SEMAPHORE
struct STEER_SEMAPHORE : Register<STEER_SEMAPHORE> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0xFD0);

	// Reads as 1 if the read took the semaphore; writing 1 gives it back.
	struct Acquired : Field<bool, bit(0)> {};

	using fields = FieldList<Acquired>;
};

// PTL: regs/xe_gt_regs.h, MTL_MCR_SELECTOR
struct MCR_SELECTOR : Register<MCR_SELECTOR> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0xFD4);

	// Whether writes go to all instances.
	struct Multicast : Field<bool, bit(31)> {};
	struct Group : Field<uint8_t, bits(12, 8)> {};
	struct Instance : Field<uint8_t, bits(3, 0)> {};

	using fields = FieldList<Multicast, Group, Instance>;
};

static_assert(check<STEER_SEMAPHORE, MCR_SELECTOR>());

#pragma mark - Fuses

// PTL: regs/xe_gt_regs.h, MIRROR_FUSE3
struct MIRROR_FUSE3 : Register<MIRROR_FUSE3> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = at(0x9118);

	// A bit per L3 node.
	struct Nodes : Field<uint16_t, bits(31, 16)> {};

	using fields = FieldList<Nodes>;
};

// PTL: regs/xe_gt_regs.h, MIRROR_L3BANK_ENABLE
struct MIRROR_L3BANK_ENABLE : Register<MIRROR_L3BANK_ENABLE> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = at(0x9130);

	// A bit per L3 bank of each node.
	struct Banks : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Banks>;
};

// PTL: regs/xe_gt_regs.h, XELP_EU_ENABLE
struct EU_ENABLE : Register<EU_ENABLE> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = at(0x9134);

	// A bit per EU of each DSS.
	struct Eus : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Eus>;
};

// The DSS that the 3D pipeline can use
//
// PTL: regs/xe_gt_regs.h, XELP_GT_GEOMETRY_DSS_ENABLE, XE2_GT_GEOMETRY_DSS_1 and _2
struct GEOMETRY_DSS_ENABLE : Register<GEOMETRY_DSS_ENABLE> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = per<DssFuse>({0x913C, 0x9150, 0x9154});

	struct Dss : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Dss>;
};

// The DSS that compute shaders can use
//
// PTL: regs/xe_gt_regs.h, XEHP_GT_COMPUTE_DSS_ENABLE, XEHPC_GT_COMPUTE_DSS_ENABLE_EXT and
// XE2_GT_COMPUTE_DSS_2
struct COMPUTE_DSS_ENABLE : Register<COMPUTE_DSS_ENABLE> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = per<DssFuse>({0x9144, 0x9148, 0x914C});

	struct Dss : Field<uint32_t, bits(31, 0)> {};

	using fields = FieldList<Dss>;
};

// The memory that holds the metadata of compressed memory
//
// PTL: regs/xe_gt_regs.h, XE2_FLAT_CCS_BASE_RANGE_LOWER
struct FLAT_CCS_BASE_RANGE_LOWER : Register<FLAT_CCS_BASE_RANGE_LOWER> {
	static constexpr Gens gens = PTL;
	static constexpr Access access = Access::RO;
	static constexpr auto addresses = at(0x8800);

	// Whether the firmware has reserved it.
	struct Enable : Field<bool, bit(0)> {};

	using fields = FieldList<Enable>;
};

static_assert(check<
              MIRROR_FUSE3,
              MIRROR_L3BANK_ENABLE,
              EU_ENABLE,
              GEOMETRY_DSS_ENABLE,
              COMPUTE_DSS_ENABLE,
              FLAT_CCS_BASE_RANGE_LOWER>());

#pragma mark - Caching

// An entry of the PAT: how accesses to a page are cached
//
// PTL: xe_pat.c, _PAT_INDEX() and XE2_PAT()
struct PAT_INDEX : Register<PAT_INDEX> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = [] {
		Addresses<PatIndex, index_count<PatIndex>> out{};
		for (uint32_t i = 0; i < out.size(); i++)
			out.offsets[i] = i < 8 ? 0x4800 + 4 * i : 0x4848 + 4 * (i - 8);
		return out;
	}();

	enum class L3 : uint8_t {
		WriteBack = 0,
		// Written back at the latest when a frame is shown.
		TransientDisplay = 1,
		Uncached = 3,
	};
	enum class L4 : uint8_t {
		WriteBack = 0,
		WriteThrough = 1,
		Uncached = 3,
	};
	enum class Coherency : uint8_t {
		None = 0,
		// The GPU snoops the CPU's caches.
		OneWay = 2,
		// The CPU snoops the GPU's caches as well.
		TwoWay = 3,
	};

	struct NoPromote : Field<bool, bit(10)> {};
	struct Compressed : Field<bool, bit(9)> {};
	struct L3Class : Field<uint8_t, bits(7, 6)> {};
	struct L3Policy : Field<L3, bits(5, 4)> {};
	struct L4Policy : Field<L4, bits(3, 2)> {};
	struct CoherencyMode : Field<Coherency, bits(1, 0)> {};

	using fields = FieldList<NoPromote, Compressed, L3Class, L3Policy, L4Policy, CoherencyMode>;
};

// The PAT entry of accesses that the IOMMU translates by itself
//
// PTL: xe_pat.c, _PAT_ATS
struct PAT_ATS : Like<PAT_ATS, PAT_INDEX> {
	static constexpr auto addresses = at(0x47FC);
};

// An entry of the MOCS table
//
// PTL: regs/xe_gt_regs.h, XEHP_GLOBAL_MOCS(), and xe_mocs.c
struct GLOB_MOCS : Register<GLOB_MOCS> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = per<MocsIndex>(0x4000).stride(4);

	// Whether the entry applies instead of the page's PAT entry.
	struct IgnorePat : Field<bool, bit(8)> {};
	struct L3Class : Field<uint8_t, bits(7, 6)> {};
	struct L3Policy : Field<PAT_INDEX::L3, bits(5, 4)> {};
	struct L4Policy : Field<PAT_INDEX::L4, bits(3, 2)> {};

	using fields = FieldList<IgnorePat, L3Class, L3Policy, L4Policy>;
};

// PTL: regs/xe_gt_regs.h, XE2_GAMREQSTRM_CTRL
struct GAMREQSTRM_CTRL : Register<GAMREQSTRM_CTRL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x4194);

	// Lets compressed memory be one-way coherent.
	struct CompressedOneWay : Field<bool, bit(15)> {};

	using fields = FieldList<CompressedOneWay>;
};

// PTL: regs/xe_gt_regs.h, XE2_GAMWALK_CTRL_3D
struct GAMWALK_CTRL : Register<GAMWALK_CTRL> {
	static constexpr Gens gens = PTL;
	static constexpr auto addresses = at(0x47E4);

	// As GAMREQSTRM_CTRL::CompressedOneWay, which it has to match.
	struct CompressedOneWay : Field<bool, bit(14)> {};

	using fields = FieldList<CompressedOneWay>;
};

static_assert(check<PAT_INDEX, PAT_ATS, GLOB_MOCS, GAMREQSTRM_CTRL, GAMWALK_CTRL>());

} // namespace regs::gt
