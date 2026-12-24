#include <bit>
#include <lil/imports.h>

#include "src/gpu.hpp"
#include "src/panther_lake/gt.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::gt;
using regs::DssFuse;
using regs::ForceWakeDomain;
using regs::get;
using regs::GtType;
using regs::PatIndex;

namespace {

// Linux: xe_force_wake.c, XE_FORCE_WAKE_ACK_TIMEOUT_MS
constexpr uint64_t wake_timeout_us = 50'000;

// Linux waits for 10 us only (xe_gt_mcr.c, mcr_lock()).
constexpr uint64_t semaphore_timeout_us = 100;

// The first stepping without Wa_15015404425. Linux: xe_wa_oob.rules, 15015404425_disable
constexpr uint8_t revision_b0 = 4;

// How the DSS and L3 banks are numbered. Linux: xe_gt_mcr.c, dss_per_group(), which prefers what
// the GuC's hwconfig table says, and init_steering_l3bank()
constexpr unsigned dss_per_group = 4;
constexpr unsigned banks_per_node = 4;
// What MCR_SELECTOR::Group can hold; without any L3 node, the computed one is larger.
constexpr unsigned max_group = 31;

template <typename Index>
const char *name(Index index) {
	return regs::IndexValues<Index>::values[std::to_underlying(index)].name;
}

// Calls access() while lil owns MCR_SELECTOR.
template <Generation G, typename F>
auto with_steering(GpuImpl<G> *gpu, F access) {
	auto mmio = gpu->mmio();
	if (!regs::wait(mmio, STEER_SEMAPHORE::Acquired{true}, semaphore_timeout_us)
	    && !std::exchange(gpu->gt.semaphore_stuck, true))
		lil_log(WARNING, "gt: the firmware does not release the steering semaphore\n");
	struct Release {
		regs::Mmio<G> mmio;
		~Release() { regs::write<STEER_SEMAPHORE>(mmio, STEER_SEMAPHORE::Acquired{true}); }
	} release{mmio};
	return access(mmio);
}

template <Generation G>
ptl::gt::IpVersion read_version(regs::Mmio<G> mmio, GtType type) {
	auto id = regs::read<GMD_ID>(mmio, type);
	return {
	    .architecture = get<GMD_ID::Architecture>(id),
	    .release = get<GMD_ID::Release>(id),
	    .revision = get<GMD_ID::Revision>(id),
	};
}

// Linux: xe_gt_topology.c, xe_gt_topology_init()
template <Generation G>
ptl::gt::Topology read_topology(GpuImpl<G> *gpu) {
	ptl::gt::Topology topology{
	    .eus = get<EU_ENABLE::Eus>(ptl::gt::read<EU_ENABLE>(gpu)),
	    .l3_nodes = get<MIRROR_FUSE3::Nodes>(ptl::gt::read<MIRROR_FUSE3>(gpu)),
	    .l3_banks = get<MIRROR_L3BANK_ENABLE::Banks>(ptl::gt::read<MIRROR_L3BANK_ENABLE>(gpu)),
	};
	for (auto fuse : regs::all<DssFuse, G>) {
		auto i = std::to_underlying(fuse);
		topology.geometry_dss[i] =
		    get<GEOMETRY_DSS_ENABLE::Dss>(ptl::gt::read<GEOMETRY_DSS_ENABLE>(gpu, fuse));
		topology.compute_dss[i] =
		    get<COMPUTE_DSS_ENABLE::Dss>(ptl::gt::read<COMPUTE_DSS_ENABLE>(gpu, fuse));
	}
	return topology;
}

void log_topology(const ptl::gt::Topology &topology) {
	const auto &g = topology.geometry_dss;
	const auto &c = topology.compute_dss;
	lil_log(
	    INFO,
	    "gt: geometry DSS %08x %08x %08x, compute DSS %08x %08x %08x, EUs per DSS %08x, L3 nodes "
	    "%04x, L3 banks per node %08x\n",
	    g[0],
	    g[1],
	    g[2],
	    c[0],
	    c[1],
	    c[2],
	    topology.eus,
	    topology.l3_nodes,
	    topology.l3_banks
	);
}

// Selects instances that exist. Linux: xe_gt_mcr.c, init_steering_dss(), init_steering_l3bank() and
// init_steering_sqidi_psmi()
bool init_steering(ptl::gt::State &gt) {
	const auto &topology = gt.topology;

	unsigned dss = 0;
	for (size_t i = 0; i < topology.geometry_dss.size(); i++) {
		auto fuse = topology.geometry_dss[i] | topology.compute_dss[i];
		dss += std::countr_zero(fuse);
		if (fuse)
			break;
	}

	unsigned first_node = std::countr_zero(topology.l3_nodes);
	unsigned bank = 32 * first_node + std::countr_zero(topology.l3_banks);
	unsigned node = bank / banks_per_node;
	if (dss == 32 * topology.geometry_dss.size() || !topology.l3_banks || node > max_group)
		return false;

	auto set = [&](ptl::gt::Steering steering, unsigned group, unsigned instance) {
		gt.steering[std::to_underlying(steering)] = {
		    static_cast<uint8_t>(group), static_cast<uint8_t>(instance)
		};
	};
	set(ptl::gt::Steering::Dss, dss / dss_per_group, dss % dss_per_group);
	set(ptl::gt::Steering::L3Bank, node, bank % banks_per_node);
	set(ptl::gt::Steering::Node, node / 2, node % 2);
	set(ptl::gt::Steering::SqidiPsmi, first_node / 2, first_node % 2);
	return true;
}

// Linux: xe_gt_clock.c, xe_gt_clock_init()
template <Generation G>
uint32_t read_timestamp_khz(GpuImpl<G> *gpu) {
	auto config = ptl::gt::read<RPM_CONFIG0>(gpu);
	uint32_t crystal_khz = 0;
	switch (get<RPM_CONFIG0::CrystalClock>(config)) {
		case RPM_CONFIG0::Crystal::Mhz24:
			crystal_khz = 24'000;
			break;
		case RPM_CONFIG0::Crystal::Mhz19_2:
			crystal_khz = 19'200;
			break;
		case RPM_CONFIG0::Crystal::Mhz38_4:
			crystal_khz = 38'400;
			break;
		case RPM_CONFIG0::Crystal::Mhz25:
			crystal_khz = 25'000;
			break;
	}
	return crystal_khz >> (3 - get<RPM_CONFIG0::CtcShift>(config));
}

} // namespace

namespace ptl::gt {

template <Generation G>
    requires GenIn<G, regs::PTL>
uint32_t read_raw(GpuImpl<G> *gpu, uint32_t address) {
	auto read = [&](regs::Mmio<G> mmio) {
		if (gpu->gt.flush_writes) {
			for (int i = 0; i < 4; i++)
				regs::write<WRITE_FLUSH>(mmio, regs::Value<WRITE_FLUSH, G>{});
		}
		return regs::read_raw(mmio, address);
	};

	auto steering = steering_of(address);
	if (!steering)
		return read(gpu->mmio());

	// Linux: xe_gt_mcr.c, rw_with_mcr_steering()
	auto target = gpu->gt.steering[std::to_underlying(*steering)];
	return with_steering(gpu, [&](regs::Mmio<G> mmio) {
		regs::write<MCR_SELECTOR>(
		    mmio,
		    MCR_SELECTOR::Multicast{true},
		    MCR_SELECTOR::Group{target.group},
		    MCR_SELECTOR::Instance{target.instance}
		);
		return read(mmio);
	});
}

template <Generation G>
    requires GenIn<G, regs::PTL>
void write_raw(GpuImpl<G> *gpu, uint32_t address, uint32_t value) {
	if (!steering_of(address)) {
		regs::write_raw(gpu->mmio(), address, value);
		return;
	}

	// MCR_SELECTOR::Multicast is always set outside of with_steering(). Linux: xe_gt_mcr.c,
	// xe_gt_mcr_multicast_write()
	with_steering(gpu, [&](regs::Mmio<G> mmio) { regs::write_raw(mmio, address, value); });
}

template <Generation G>
    requires GenIn<G, regs::PTL>
ForceWake<G>::ForceWake(GpuImpl<G> *gpu) : gpu_{gpu} {
	// Linux: xe_force_wake.c, xe_force_wake_get()
	for (auto domain : regs::all<ForceWakeDomain, G>)
		regs::write_masked<FORCEWAKE>(gpu->mmio(), domain, FORCEWAKE::Kernel{true});
	for (auto domain : regs::all<ForceWakeDomain, G>) {
		uint32_t ack = 0;
		// All ones mean that the registers cannot be accessed at all.
		if (wait_for(wake_timeout_us, [&] {
			    auto value = read<FORCEWAKE_ACK>(gpu, domain);
			    ack = value.raw();
			    return get<FORCEWAKE_ACK::Kernel>(value) && ack != ~uint32_t{0};
		    }))
			continue;
		lil_log(ERROR, "gt: the %s domain does not wake up (%#x)\n", name(domain), ack);
		awake_ = false;
	}
}

template <Generation G>
    requires GenIn<G, regs::PTL>
ForceWake<G>::~ForceWake() {
	// Linux: xe_force_wake.c, xe_force_wake_put()
	for (auto domain : regs::all<ForceWakeDomain, G>)
		regs::write_masked<FORCEWAKE>(gpu_->mmio(), domain, FORCEWAKE::Kernel{false});
	for (auto domain : regs::all<ForceWakeDomain, G>) {
		if (!wait_for(wake_timeout_us, [&] {
			    return !get<FORCEWAKE_ACK::Kernel>(read<FORCEWAKE_ACK>(gpu_, domain));
		    }))
			lil_log(WARNING, "gt: the %s domain does not acknowledge its release\n", name(domain));
	}
}

template <Generation G>
    requires GenIn<G, regs::PTL>
bool init(GpuImpl<G> *gpu) {
	auto &gt = gpu->gt;
	gt.graphics = read_version(gpu->mmio(), GtType::Main);
	gt.media = read_version(gpu->mmio(), GtType::Media);
	gt.flush_writes = gt.media.revision < revision_b0;
	lil_log(
	    INFO,
	    "gt: graphics IP %u.%02u revision %u, media IP %u.%02u revision %u\n",
	    gt.graphics.architecture,
	    gt.graphics.release,
	    gt.graphics.revision,
	    gt.media.architecture,
	    gt.media.release,
	    gt.media.revision
	);
	// Linux: xe_pci.c, graphics_ips[], which has no 30.02
	auto version = gt.graphics.number();
	if (version < 3000 || version > 3005 || version == 3002) {
		lil_log(ERROR, "gt: this graphics IP is not supported\n");
		return false;
	}
	// The other versions have no workarounds for early steppings. Linux: xe_wa.c
	if (version == 3000 && gt.graphics.revision < revision_b0) {
		lil_log(ERROR, "gt: pre-production steppings are not supported\n");
		return false;
	}

	ForceWake<G> wake{gpu};
	if (!wake.awake())
		return false;

	gt.topology = read_topology(gpu);
	log_topology(gt.topology);
	if (!init_steering(gt)) {
		lil_log(ERROR, "gt: the fuses leave no DSS or no L3 bank\n");
		return false;
	}

	gt.timestamp_khz = read_timestamp_khz(gpu);
	// Linux: xe_device.c, probe_has_flat_ccs()
	gt.compression = get<FLAT_CCS_BASE_RANGE_LOWER::Enable>(read<FLAT_CCS_BASE_RANGE_LOWER>(gpu));
	lil_log(
	    INFO,
	    "gt: timestamps at %u kHz, compression %s\n",
	    gt.timestamp_khz,
	    gt.compression ? "available" : "disabled by the firmware"
	);

	auto pat = [&](uint8_t i) { return read<PAT_INDEX>(gpu, static_cast<PatIndex>(i)).raw(); };
	lil_log(
	    INFO, "gt: PAT entries before setup: %#x, %#x, %#x, %#x\n", pat(0), pat(1), pat(2), pat(3)
	);

	// Differences are only reported, as most settings do not keep the GT from working.
	apply_settings(gpu);
	verify_settings(gpu);
	return true;
}

template uint32_t read_raw(GpuImpl<Generation::PantherLake> *, uint32_t);
template void write_raw(GpuImpl<Generation::PantherLake> *, uint32_t, uint32_t);
template class ForceWake<Generation::PantherLake>;
template bool init(GpuImpl<Generation::PantherLake> *);

} // namespace ptl::gt
