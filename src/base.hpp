#pragma once

#include <concepts>
#include <lil/imports.h>
#include <optional>
#include <stddef.h>
#include <stdint.h>
#include <utility>

#include "regs/base.hpp"
#include "src/pch.hpp"
#include "src/units.hpp"
#include "src/vbt/bdb.hpp"

struct Base {
	static void *operator new(size_t size) { return lil_malloc(size); }

	static void *operator new[](size_t size) { return lil_malloc(size); }

	static void operator delete(void *ptr) { lil_free(ptr); }

	static void operator delete[](void *ptr) { lil_free(ptr); }

	virtual ~Base() = default;
};

template <typename T>
concept PciAccessType =
    std::same_as<T, uint8_t> || std::same_as<T, uint16_t> || std::same_as<T, uint32_t>;

enum LilGpuVariant {
	H,
	ULT,
	ULX,
};

using regs::Generation;

// Constrains code to the generations in S: template <Generation G> requires GenIn<G, regs::KBL>
template <Generation G, regs::Gens S>
concept GenIn = S.has(G);

constexpr const char *generation_name(Generation g) {
	switch (g) {
		case Generation::SandyBridge:
			return "Sandy Bridge";
		case Generation::IvyBridge:
			return "Ivy Bridge";
		case Generation::Skylake:
			return "Skylake";
		case Generation::GeminiLake:
			return "Gemini Lake";
		case Generation::KabyLake:
			return "Kaby Lake";
		case Generation::CoffeeLake:
			return "Coffee Lake";
		case Generation::PantherLake:
			return "Panther Lake";
	}
	return "unknown";
}

// State common to every generation; GpuImpl<G> (src/gpu.hpp) is the type that is allocated.
struct Gpu : LilGpu, public Base {
	Gpu(void *dev, uint16_t pch_dev) : LilGpu{}, pch_dev{pch_dev} { this->dev = dev; }

	template <PciAccessType T>
	T pci_read(uint16_t offset) {
		if constexpr (std::same_as<T, uint8_t>) {
			return lil_pci_readb(dev, offset);
		} else if constexpr (std::same_as<T, uint16_t>) {
			return lil_pci_readw(dev, offset);
		} else if constexpr (std::same_as<T, uint32_t>) {
			return lil_pci_readd(dev, offset);
		}
	}

	template <PciAccessType T>
	void pci_write(uint16_t offset, T value) {
		if constexpr (std::same_as<T, uint8_t>) {
			lil_pci_writeb(dev, offset, value);
		} else if constexpr (std::same_as<T, uint16_t>) {
			lil_pci_writew(dev, offset, value);
		} else if constexpr (std::same_as<T, uint32_t>) {
			lil_pci_writed(dev, offset, value);
		}
	}

	virtual Generation generation() const = 0;

	// Whether this GPU is of one of the generations in gens: gpu->is(regs::KBL | regs::CFL)
	bool is(regs::Gens gens) const { return gens.has(generation()); }

	uint16_t pch_dev;
	// The BDB of the VBT, set by vbt::init() on generations that read the VBT.
	std::optional<vbt::Bdb> bdb;

	LilGpuVariant variant;
	LilPchGen pch_gen;

	// Kept in kHz, as some reference clocks are not a whole number of MHz.
	Hertz<Prefix::Kilo> ref_clock_freq;

	uint32_t mem_latency_first_set;
	uint32_t mem_latency_second_set;

	bool vco_8640;
	uint32_t boot_cdclk_freq;
	uint32_t cdclk_freq;
};

template <Generation G>
struct GpuImpl;

// Holds the members of GpuImpl<G> that differ between generations. It is specialised for each set
// of generations that share an implementation.
template <Generation G>
struct GpuOps;

// Likewise for Plane<G>.
template <Generation G>
struct PlaneOps;

// Likewise for Crtc<G>.
template <Generation G>
struct CrtcOps;

// Likewise for Connector<G>.
template <Generation G>
struct ConnectorOps;
