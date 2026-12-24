#pragma once

#include <array>
#include <lil/imports.h>
#include <stdint.h>
#include <utility>

#include "regs/gt.hpp"
#include "regs/mmio.hpp"
#include "src/base.hpp"
#include "src/panther_lake/gt-steering.hpp"

// The GT, which renders and computes. The display works without it.

namespace ptl::gt {

struct IpVersion {
	uint16_t architecture = 0;
	uint8_t release = 0;
	uint8_t revision = 0;

	// As Linux counts versions: 3000 for 30.00.
	constexpr unsigned number() const { return architecture * 100u + release; }
};

// What the fuses leave of the main GT.
struct Topology {
	// A bit per DSS.
	std::array<uint32_t, 3> geometry_dss{};
	std::array<uint32_t, 3> compute_dss{};

	bool has_dss(unsigned dss) const {
		return (geometry_dss[dss / 32] | compute_dss[dss / 32]) >> (dss % 32) & 1;
	}

	// A bit per EU of each DSS.
	uint32_t eus = 0;
	// A bit per L3 node, and per L3 bank of each node.
	uint16_t l3_nodes = 0;
	uint32_t l3_banks = 0;
};

// The DSS of a group, which Steering::Dss selects together. Linux: xe_gt_mcr.c, dss_per_group(),
// which prefers what the GuC's hwconfig table says
inline constexpr unsigned dss_per_group = 4;

// The instance of the registers of a Steering that lil reads.
struct SteeringTarget {
	uint8_t group = 0;
	uint8_t instance = 0;
};

struct State {
	IpVersion graphics;
	IpVersion media;
	Topology topology;
	std::array<SteeringTarget, num_steerings> steering{};
	// The rate at which the GT's timestamps count.
	uint32_t timestamp_khz = 0;
	// Whether the firmware has reserved memory for the metadata of compressed memory.
	bool compression = false;
	// Whether reads have to flush the writes before them.
	bool flush_writes = false;
	// Whether lil has given up on STEER_SEMAPHORE and reported it.
	bool semaphore_stuck = false;
	// Whether the PAT has the entries that lil's users expect.
	bool pat_programmed = false;
};

// Accesses a register of the main GT, which has to be awake: a read returns the value of an
// instance that exists, and a write goes to all instances.
template <Generation G>
    requires GenIn<G, regs::PTL>
uint32_t read_raw(GpuImpl<G> *gpu, uint32_t address);

template <Generation G>
    requires GenIn<G, regs::PTL>
void write_raw(GpuImpl<G> *gpu, uint32_t address, uint32_t value);

template <regs::SingleRegister Reg, Generation G>
regs::Value<Reg, G> read(GpuImpl<G> *gpu) {
	return regs::Value<Reg, G>{read_raw(gpu, Reg::addresses[0])};
}

template <regs::IndexedRegister Reg, Generation G>
regs::Value<Reg, G> read(GpuImpl<G> *gpu, regs::detail::index_t<Reg> index) {
	return regs::Value<Reg, G>{read_raw(gpu, Reg::addresses[regs::detail::slot<Reg, G>(index)])};
}

template <regs::SingleRegister Reg, Generation G>
void write(GpuImpl<G> *gpu, regs::Value<Reg, G> value) {
	static_assert(!Reg::masked);
	write_raw(gpu, Reg::addresses[0], value.raw());
}

// Keeps the main GT awake for as long as it exists.
template <Generation G>
    requires GenIn<G, regs::PTL>
class ForceWake {
public:
	explicit ForceWake(GpuImpl<G> *gpu);
	~ForceWake();

	ForceWake(const ForceWake &) = delete;
	ForceWake &operator=(const ForceWake &) = delete;

	// Whether all domains have woken up.
	bool awake() const { return awake_; }

private:
	GpuImpl<G> *gpu_;
	bool awake_ = true;
};

// Programs the registers of the GT, which is awake, that do not depend on what runs on it.
template <Generation G>
    requires GenIn<G, regs::PTL>
void apply_settings(GpuImpl<G> *gpu);

// Reads back what apply_settings() programmed and logs every difference; true if there is none.
template <Generation G>
    requires GenIn<G, regs::PTL>
bool verify_settings(GpuImpl<G> *gpu);

// Sets the GT up; false if it cannot be used, which does not affect the display.
template <Generation G>
    requires GenIn<G, regs::PTL>
bool init(GpuImpl<G> *gpu);

} // namespace ptl::gt
