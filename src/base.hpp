#pragma once

#include <concepts>
#include <lil/imports.h>
#include <stddef.h>
#include <stdint.h>
#include <utility>

#include "regs/base.hpp"
#include "src/pch.hpp"

struct Base {
	static void *operator new(size_t size) { return lil_malloc(size); }

	static void *operator new[](size_t size) { return lil_malloc(size); }

	static void operator delete(void *ptr) { lil_free(ptr); }

	static void operator delete[](void *ptr) { lil_free(ptr); }

	virtual ~Base() = default;
};

enum class Prefix {
	None = 1,
	Kilo = 1'000,
	Mega = 1'000'000,
};

template <Prefix S = Prefix::None, typename T = uint64_t>
struct Hertz {
	// Stores the frequency in S * Hz.
	T frequency;

	template <Prefix N>
	operator Hertz<N>() const {
		return Hertz<N>{Hz() / std::to_underlying(N)};
	}

	template <typename C = T>
	inline C Hz() const {
		return C{frequency * std::to_underlying(S)};
	}

	template <typename C = T>
	inline C kHz() const {
		return C{Hz() / 1'000};
	}

	template <typename C = T>
	inline C MHz() const {
		return C{Hz() / 1'000'000};
	}
};

static_assert(std::is_standard_layout_v<Hertz<Prefix::None>>);
static_assert(std::is_trivial_v<Hertz<Prefix::None>>);

inline Hertz<Prefix::None> operator""_Hz(unsigned long long f) { return Hertz{f}; }

inline Hertz<Prefix::Kilo> operator""_kHz(unsigned long long f) { return Hertz<Prefix::Kilo>{f}; }

inline Hertz<Prefix::Mega> operator""_MHz(unsigned long long f) { return Hertz<Prefix::Mega>{f}; }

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
	}
	return "unknown";
}

// State common to every generation; GpuImpl<G> (src/gpu.hpp) is the type that is allocated.
struct Gpu : LilGpu, public Base {
	Gpu(void *dev, uint16_t pch_dev) : pch_dev{pch_dev} { this->dev = dev; }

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
	const struct vbt_header *vbt_header;

	LilGpuVariant variant;
	LilPchGen pch_gen;

	/* reference clock frequency in MHz */
	Hertz<Prefix::Mega> ref_clock_freq;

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
