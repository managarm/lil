#pragma once

// Register descriptions and register values.
//
// Registers are described in plain C++ (cpu_display.hpp, ...). A register is a struct deriving from
// Register<Self>; it lists the generations it exists on, its address (or one per pipe, transcoder,
// ...) and its fields as nested types.
//
// Everything about a description is checked at compile time: bit ranges, value types, overlapping
// fields, generations and addresses. Values of a register are held in Value<Reg, G>, which checks
// that a field belongs to Reg, exists on generation G and may be read or written; regs::get<F>()
// reads a field of one. The functions in mmio.hpp perform the actual accesses through an Mmio<G>;
// nothing reads hardware implicitly.

#include <array>
#include <concepts>
#include <stddef.h>
#include <stdint.h>
#include <type_traits>
#include <utility>

#include <lil/imports.h>

#include "src/units.hpp"

namespace regs {

#pragma mark - Generations

enum class Generation : uint8_t {
	SandyBridge,
	IvyBridge,
	Skylake,
	GeminiLake,
	KabyLake,
	CoffeeLake,
	PantherLake,
};

// A set of generations
struct Gens {
	uint32_t mask = 0;

	constexpr Gens() = default;
	constexpr Gens(Generation g) : mask{1u << std::to_underlying(g)} {}

	// Every generation; for field positions, every generation of the register.
	static constexpr Gens any() {
		Gens g;
		g.mask = ~0u;
		return g;
	}

	constexpr bool has(Generation g) const { return (mask & Gens{g}.mask) != 0; }
	constexpr bool contains(Gens other) const { return (other.mask & ~mask) == 0; }

	friend constexpr Gens operator~(Gens a) {
		a.mask = ~a.mask;
		return a;
	}

	friend constexpr Gens operator|(Gens a, Gens b) {
		a.mask |= b.mask;
		return a;
	}

	constexpr bool operator==(const Gens &) const = default;
};

inline constexpr Gens SNB = Generation::SandyBridge;
inline constexpr Gens IVB = Generation::IvyBridge;
inline constexpr Gens SKL = Generation::Skylake;
inline constexpr Gens GLK = Generation::GeminiLake;
inline constexpr Gens KBL = Generation::KabyLake;
inline constexpr Gens CFL = Generation::CoffeeLake;
inline constexpr Gens PTL = Generation::PantherLake;

#pragma mark - Index types

// Registers and fields that exist once per pipe, transcoder, PLL, ... are indexed by an enum
// whose values count up from 0. IndexValues<T> describes the values in order:
//
//	enum class Pipe : uint8_t { A, B, C };
//	template <>
//	struct IndexValues<Pipe> {
//		static constexpr IndexValue values[] = {{"A"}, {"B"}, {"C", ~SNB}};
//	};
//
// Index types that several definitions files share live below; the others live in namespace regs
// in the definitions file of the registers that use them. A generation whose instances differ only
// in which exist marks the missing ones in IndexValue::gens; one with a different set or numbering
// gets an index type of its own.
struct IndexValue {
	const char *name;
	// Generations the value exists on; registers and field arrays have no instance for it on
	// others.
	Gens gens = Gens::any();
};

template <typename T>
struct IndexValues;

template <typename T>
inline constexpr size_t index_count = std::size(IndexValues<T>::values);

template <typename T>
constexpr bool index_available(Generation g, T value) {
	auto i = static_cast<size_t>(std::to_underlying(value));
	return i < index_count<T> && IndexValues<T>::values[i].gens.has(g);
}

namespace detail {

template <typename T, Generation G>
consteval size_t count_available() {
	size_t n = 0;
	for (size_t i = 0; i < index_count<T>; ++i)
		n += index_available(G, static_cast<T>(i));
	return n;
}

template <typename T, Generation G>
consteval auto values_on() {
	std::array<T, count_available<T, G>()> out{};
	size_t n = 0;
	for (size_t i = 0; i < index_count<T>; ++i)
		if (index_available(G, static_cast<T>(i)))
			out[n++] = static_cast<T>(i);
	return out;
}

} // namespace detail

// The values of an index type that exist on generation G, in order:
// for (auto pipe : regs::all<Pipe, G>) ...
template <typename T, Generation G>
inline constexpr auto all = detail::values_on<T, G>();

#pragma mark - Indices

enum class Pipe : uint8_t { A, B, C, D };

template <>
struct IndexValues<Pipe> {
	static constexpr IndexValue values[] = {{"A"}, {"B"}, {"C", ~SNB}, {"D", PTL}};
};

#pragma mark - Addresses

// MMIO offsets of a register: one, or one per value of an index type.
template <typename Index, size_t N>
struct Addresses {
	using index_type = Index;

	std::array<uint32_t, N> offsets;

	constexpr uint32_t operator[](size_t i) const { return offsets[i]; }
	static constexpr size_t size() { return N; }
};

// A register that exists once: at(0x41000).
constexpr Addresses<void, 1> at(uint32_t offset) { return {{offset}}; }

template <typename Index>
struct PerBuilder {
	uint32_t first;

	// Instances at a fixed distance: per<Pipe>(0x70184).stride(0x1000).
	constexpr Addresses<Index, index_count<Index>> stride(uint32_t distance) const {
		Addresses<Index, index_count<Index>> out{};
		for (size_t i = 0; i < index_count<Index>; ++i)
			out.offsets[i] = first + static_cast<uint32_t>(i) * distance;
		return out;
	}
};

// One instance per value of Index: per<Pipe>(0x70184).stride(0x1000), or every offset in the
// order of the index values: per<PchDpll>({0xC6040, 0xC6048}). The list may stop before the last
// index values if none of the register's generations has them.
template <typename Index>
constexpr PerBuilder<Index> per(uint32_t first) {
	return {first};
}

template <typename Index, size_t N>
constexpr Addresses<Index, N> per(const uint32_t (&offsets)[N]) {
	static_assert(N <= index_count<Index>, "per<Index>({...}) has more offsets than index values");
	Addresses<Index, N> out{};
	for (size_t i = 0; i < N; ++i)
		out.offsets[i] = offsets[i];
	return out;
}

#pragma mark - Fields

enum class Access : uint8_t {
	// Read and write.
	RW,
	// Read only; writes are ignored by hardware.
	RO,
	// Write only; reads return nothing meaningful.
	WO,
	// Status bits that are cleared by writing 1.
	W1C,
	// Fields only: the access of the register the field is used with.
	AsRegister,
};

// Where a field lies: bit(31) or bits(28, 16). A field may lie elsewhere on some generations:
// Field<TrainingPattern, bits(29, 28).on(SNB), bits(9, 8).on(IVB)>. Field arrays give the
// distance between instances: FieldArray<PchTranscoder, bool, bit(3).stride(4)>.
//
// Fields holding the upper bits of an address or size keep their position with in_place():
// Field<uint32_t, bits(31, 12).in_place()> holds a 4 KiB aligned address, so the value's bits
// 31:12 are the field and its other bits must be 0.
struct Bits {
	unsigned hi = 0;
	unsigned lo = 0;
	// Generations this position applies to; by default every generation of the register.
	Gens gens = Gens::any();
	// Field arrays: distance in bits between instances.
	unsigned spacing = 0;
	// The value is not shifted: bits hi:lo of the value are bits hi:lo of the register.
	bool unshifted = false;

	constexpr Bits on(Gens g) const {
		Bits b = *this;
		b.gens = g;
		return b;
	}

	constexpr Bits stride(unsigned distance) const {
		Bits b = *this;
		b.spacing = distance;
		return b;
	}

	constexpr Bits in_place() const {
		Bits b = *this;
		b.unshifted = true;
		return b;
	}

	constexpr unsigned width() const { return hi - lo + 1; }
};

constexpr Bits bit(unsigned n) { return {n, n}; }

constexpr Bits bits(unsigned hi, unsigned lo) { return {hi, lo}; }

// Position of a field on one generation, as used at run time.
struct FieldLayout {
	unsigned hi = 0;
	unsigned lo = 0;
	bool present = false;
	// Field arrays: distance in bits between instances.
	unsigned stride = 0;
	// See Bits::in_place().
	bool unshifted = false;

	constexpr unsigned width() const { return hi - lo + 1; }

	constexpr uint32_t mask() const {
		uint32_t bits = width() == 32 ? ~0u : ((1u << width()) - 1u);
		return bits << lo;
	}
};

// A frequency field holds the count of its unit: Field<Hertz<Prefix::Mega, uint16_t>, bits(9, 0)>.
template <typename T>
concept FieldValueType =
    std::same_as<T, bool> || std::unsigned_integral<T> || std::is_enum_v<T> || units::Frequency<T>;

namespace detail {

// A field object carries a value (and for field arrays, the instance), so it can be passed to
// Value::set() and Mmio::write() / modify(): PRI_TILEOFF::StartX{0},
// PCH_DPLL_SEL::TransSelect{PchTranscoder::B, Dpll::A}.
template <typename Index, typename T>
struct FieldValue {
	Index index;
	T value;
};

template <typename T>
struct FieldValue<void, T> {
	T value;
};

template <size_t N>
consteval bool distinct_gens(const std::array<Bits, N> &positions) {
	for (size_t i = 0; i < N; ++i)
		for (size_t j = i + 1; j < N; ++j)
			if (positions[i].gens.mask & positions[j].gens.mask)
				return false;
	return true;
}

// Bits of the value type a position needs.
constexpr unsigned value_bits(const Bits &b) { return b.unshifted ? b.hi + 1 : b.width(); }

} // namespace detail

// A field of register Owner. Definitions use the aliases in Register (Field, RoField, FieldArray,
// ...) rather than this template.
template <typename Owner, Access A, typename Index, FieldValueType T, Bits... Ps>
struct BasicField : detail::FieldValue<Index, T> {
	using register_type = Owner;
	using value_type = T;
	// void, or the index type of a field array.
	using index_type = Index;
	static constexpr Access access = A;
	static constexpr std::array<Bits, sizeof...(Ps)> positions = {Ps...};

	static_assert(sizeof...(Ps) > 0, "a field needs a position: bit(n) or bits(hi, lo)");
	static_assert(
	    ((Ps.lo <= Ps.hi && Ps.hi < 32) && ...), "positions are bits(hi, lo), 31 >= hi >= lo"
	);
	static_assert(
	    ((detail::value_bits(Ps) <= 8 * sizeof(T)) && ...), "the field is wider than its value type"
	);
	static_assert(
	    !std::same_as<T, bool> || ((Ps.width() == 1) && ...), "bool fields are one bit wide"
	);
	static_assert(((Ps.gens.mask != 0) && ...), "on() needs at least one generation");
	static_assert(detail::distinct_gens(positions), "a generation has more than one position");
	static_assert(
	    std::is_void_v<Index> || ((Ps.spacing >= Ps.width()) && ...),
	    "field arrays need .stride(n), at least as large as the field is wide"
	);
	static_assert(
	    !std::is_void_v<Index> || ((Ps.spacing == 0) && ...), "stride() is for FieldArray"
	);
	static_assert(
	    ((!Ps.unshifted || (std::unsigned_integral<T> && !std::same_as<T, bool>)) && ...),
	    "in_place() needs an unsigned integer value type"
	);
	static_assert(
	    std::is_void_v<Index> || ((!Ps.unshifted) && ...), "in_place() is not for FieldArray"
	);
	static_assert(
	    ((Ps.unshifted == positions[0].unshifted) && ...),
	    "in_place() applies to all positions of a field or to none"
	);

	static constexpr FieldLayout layout(Generation g) {
		for (const Bits &b : positions) {
			if (b.gens.has(g))
				return {b.hi, b.lo, true, b.spacing, b.unshifted};
		}
		return {};
	}
};

#pragma mark - Registers

// The fields of a register, for the compile-time checks. Lists may be nested:
// FieldList<DEISR::fields, MasterEnable>.
template <typename... Fs>
struct FieldList {};

namespace detail {

struct RegisterDefaults {
	static constexpr Access access = Access::RW;
	// Whether a write only changes those of bits 15:0 whose counterparts in bits 31:16 it sets.
	// Such registers are written with write_masked().
	static constexpr bool masked = false;
	using fields = FieldList<>;
};

} // namespace detail

// Base of register descriptions. Base is another register whose fields, enums, generations,
// access and addresses this one starts from (see Like).
template <typename Self, typename Base = detail::RegisterDefaults>
struct Register : Base {
	// Fields take the access of the register they are used with ...
	template <FieldValueType T, Bits... Ps>
	using Field = BasicField<Self, Access::AsRegister, void, T, Ps...>;

	// ... unless they set their own.
	template <FieldValueType T, Bits... Ps>
	using RwField = BasicField<Self, Access::RW, void, T, Ps...>;
	template <FieldValueType T, Bits... Ps>
	using RoField = BasicField<Self, Access::RO, void, T, Ps...>;
	template <FieldValueType T, Bits... Ps>
	using WoField = BasicField<Self, Access::WO, void, T, Ps...>;
	template <FieldValueType T, Bits... Ps>
	using W1cField = BasicField<Self, Access::W1C, void, T, Ps...>;

	// One instance per value of Index that exists on a generation, stride() bits apart.
	template <typename Index, FieldValueType T, Bits... Ps>
	using FieldArray = BasicField<Self, Access::AsRegister, Index, T, Ps...>;
};

// A register with the layout of another: struct DEIMR : Like<DEIMR, DEISR> { ... }. It inherits
// everything it does not declare itself (gens, access, addresses, fields, enums); fields it adds
// go into its own `fields`: using fields = FieldList<DEISR::fields, MasterEnable>.
template <typename Self, typename Base>
using Like = Register<Self, Base>;

#pragma mark - Compile-time checks

// The checks below report errors by calling these functions, which are not constexpr; the
// compiler names the function in its error message, along with the register being checked.
namespace error {
void field_belongs_to_another_register();
void field_access_conflicts_with_register_access();
void field_generation_is_not_one_of_the_register_s();
void field_does_not_exist_on_any_generation_of_the_register();
void field_array_instance_lies_beyond_bit_31();
void fields_overlap();
void field_of_masked_register_lies_above_bit_15();
void register_has_no_generations();
void register_address_is_not_a_dword_aligned_mmio_offset();
void register_has_no_address_for_an_index_value_of_its_generations();
void registers_share_an_address();
} // namespace error

namespace detail {

template <typename Reg>
using index_t = typename decltype(Reg::addresses)::index_type;

template <typename T>
inline constexpr bool is_field_list = false;

template <typename... Fs>
inline constexpr bool is_field_list<FieldList<Fs...>> = true;

// Calls fn.template operator()<F>() for each field of a (nested) FieldList.
template <typename L, typename Fn>
constexpr void for_each_field(Fn &&fn) {
	if constexpr (is_field_list<L>) {
		[&]<typename... Fs>(FieldList<Fs...> *) {
			(for_each_field<Fs>(fn), ...);
		}(static_cast<L *>(nullptr));
	} else {
		fn.template operator()<L>();
	}
}

template <typename F, typename L>
consteval bool listed() {
	bool found = false;
	for_each_field<L>([&]<typename X>() { found = found || std::same_as<F, X>; });
	return found;
}

template <typename F, typename Reg>
inline constexpr Access access_of = F::access == Access::AsRegister ? Reg::access : F::access;

consteval bool access_compatible(Access reg, Access field) {
	switch (reg) {
		case Access::RW:
			return true;
		case Access::W1C:
			return field == Access::W1C || field == Access::RO;
		default:
			return field == reg;
	}
}

// Bits of field F on generation g, all instances of a field array included.
template <typename F>
consteval uint32_t field_mask(Generation g) {
	FieldLayout layout = F::layout(g);
	if (!layout.present)
		return 0;
	if constexpr (std::is_void_v<typename F::index_type>) {
		return layout.mask();
	} else {
		uint32_t mask = 0;
		for (size_t i = 0; i < index_count<typename F::index_type>; ++i) {
			if (!index_available(g, static_cast<typename F::index_type>(i)))
				continue;
			FieldLayout instance = layout;
			instance.hi += static_cast<unsigned>(i) * layout.stride;
			instance.lo += static_cast<unsigned>(i) * layout.stride;
			if (instance.hi > 31)
				error::field_array_instance_lies_beyond_bit_31();
			mask |= instance.mask();
		}
		return mask;
	}
}

template <typename Reg>
consteval bool check_register() {
	if (Reg::gens.mask == 0)
		error::register_has_no_generations();
	for (uint32_t offset : Reg::addresses.offsets) {
		if (offset % 4 != 0 || offset > 0xFFFFFF)
			error::register_address_is_not_a_dword_aligned_mmio_offset();
	}
	if constexpr (!std::is_void_v<index_t<Reg>>) {
		for (size_t i = Reg::addresses.size(); i < index_count<index_t<Reg>>; ++i) {
			if (IndexValues<index_t<Reg>>::values[i].gens.mask & Reg::gens.mask)
				error::register_has_no_address_for_an_index_value_of_its_generations();
		}
	}

	for_each_field<typename Reg::fields>([]<typename F>() {
		if (!std::derived_from<Reg, typename F::register_type>)
			error::field_belongs_to_another_register();
		if (!access_compatible(Reg::access, access_of<F, Reg>))
			error::field_access_conflicts_with_register_access();
		bool present = false;
		for (const Bits &b : F::positions) {
			if (b.gens != Gens::any() && !Reg::gens.contains(b.gens))
				error::field_generation_is_not_one_of_the_register_s();
			present = present || (b.gens.mask & Reg::gens.mask);
		}
		if (!present)
			error::field_does_not_exist_on_any_generation_of_the_register();
	});

	for (unsigned i = 0; i < 32; ++i) {
		if (!(Reg::gens.mask & (1u << i)))
			continue;
		auto g = static_cast<Generation>(i);
		uint32_t used = 0;
		for_each_field<typename Reg::fields>([&]<typename F>() {
			uint32_t mask = field_mask<F>(g);
			if (used & mask)
				error::fields_overlap();
			if (Reg::masked && (mask >> 16))
				error::field_of_masked_register_lies_above_bit_15();
			used |= mask;
		});
	}
	return true;
}

template <typename Reg>
consteval bool instance_exists(Generation g, size_t i) {
	if (!Reg::gens.has(g))
		return false;
	if constexpr (std::is_void_v<index_t<Reg>>)
		return true;
	else
		return index_available(g, static_cast<index_t<Reg>>(i));
}

// No two registers of the list may use the same address on one generation.
template <typename... Regs>
consteval bool check_addresses() {
	struct Entry {
		uint32_t offset;
		Gens gens;
	};
	constexpr size_t count = (Regs::addresses.size() + ... + 0);
	std::array<Entry, count> entries{};
	size_t n = 0;
	auto add = [&]<typename Reg>() {
		for (size_t i = 0; i < Reg::addresses.size(); ++i) {
			Gens gens;
			for (unsigned b = 0; b < 32; ++b) {
				if (instance_exists<Reg>(static_cast<Generation>(b), i))
					gens.mask |= 1u << b;
			}
			entries[n++] = {Reg::addresses[i], gens};
		}
	};
	(add.template operator()<Regs>(), ...);
	for (size_t i = 0; i < count; ++i)
		for (size_t j = i + 1; j < count; ++j)
			if (entries[i].offset == entries[j].offset
			    && (entries[i].gens.mask & entries[j].gens.mask))
				error::registers_share_an_address();
	return true;
}

} // namespace detail

// Checks every register of a definitions file, used ones or not:
// static_assert(regs::check<PRI_LINOFF, PRI_STRIDE, ...>());
// Value<Reg, G> checks the register it is used with in any case.
template <typename... Regs>
consteval bool check() {
	return (detail::check_register<Regs>() && ...) && detail::check_addresses<Regs...>();
}

#pragma mark - Values

// F is a field of Reg: declared in Reg, or in the register Reg is Like.
template <typename F, typename Reg>
concept FieldOf = requires {
	typename F::register_type;
	F::positions;
} && std::derived_from<Reg, typename F::register_type>;

template <typename F>
concept FieldArray =
    FieldOf<F, typename F::register_type> && !std::is_void_v<typename F::index_type>;

template <typename Reg>
concept IndexedRegister = !std::is_void_v<detail::index_t<Reg>>;

template <typename Reg>
concept SingleRegister = std::is_void_v<detail::index_t<Reg>>;

namespace detail {

template <typename T>
constexpr uint32_t to_raw(T v) {
	if constexpr (std::is_same_v<T, bool>)
		return v ? 1u : 0u;
	else if constexpr (std::is_enum_v<T>)
		return static_cast<uint32_t>(std::to_underlying(v));
	else if constexpr (units::Frequency<T>)
		return static_cast<uint32_t>(v.count);
	else
		return static_cast<uint32_t>(v);
}

template <typename T>
constexpr T from_raw(uint32_t raw) {
	if constexpr (std::is_same_v<T, bool>)
		return raw != 0;
	else if constexpr (units::Frequency<T>)
		return T{static_cast<typename T::rep>(raw)};
	else
		return static_cast<T>(raw);
}

// Position of field F of Reg on generation G; for field arrays, of the given instance.
template <typename F, typename Reg, Generation G>
constexpr FieldLayout layout_of() {
	static_assert(
	    listed<F, typename Reg::fields>(), "the field is not listed in the register's fields"
	);
	constexpr FieldLayout layout = F::layout(G);
	static_assert(layout.present, "the field does not exist on this generation");
	return layout;
}

template <typename F, typename Reg, Generation G>
    requires FieldArray<F>
constexpr FieldLayout layout_of(typename F::index_type index) {
	FieldLayout layout = layout_of<F, Reg, G>();
	lil_assert(index_available(G, index));
	auto shift = static_cast<unsigned>(std::to_underlying(index)) * layout.stride;
	layout.hi += shift;
	layout.lo += shift;
	return layout;
}

template <typename F, typename Reg, Generation G>
constexpr FieldLayout layout_of(const F &field) {
	if constexpr (FieldArray<F>)
		return layout_of<F, Reg, G>(field.index);
	else
		return layout_of<F, Reg, G>();
}

// The bits of Reg that the fields take on generation G.
template <typename Reg, Generation G, typename... Fs>
constexpr uint32_t mask_of(const Fs &...fields) {
	return (layout_of<Fs, Reg, G>(fields).mask() | ...);
}

// The value of field F of Reg at layout in the raw register value.
template <typename F, typename Reg>
constexpr typename F::value_type extract(uint32_t raw, FieldLayout layout) {
	static_assert(access_of<F, Reg> != Access::WO, "the field is write-only");
	raw &= layout.mask();
	return from_raw<typename F::value_type>(layout.unshifted ? raw : raw >> layout.lo);
}

} // namespace detail

// The value of register Reg as seen on generation G.
template <typename Reg, Generation G>
class Value {
	static_assert(Reg::gens.has(G), "the register does not exist on this generation");
	static_assert(detail::check_register<Reg>());

public:
	using register_type = Reg;

	constexpr Value() = default;
	constexpr explicit Value(uint32_t raw) : raw_{raw} {}

	constexpr uint32_t raw() const { return raw_; }

	// Whether the field (and for field arrays, the instance) holds the value of `field`.
	template <typename F>
	    requires FieldOf<F, Reg>
	constexpr bool holds(F field) const {
		return detail::extract<F, Reg>(raw_, detail::layout_of<F, Reg, G>(field)) == field.value;
	}

	template <typename... Fs>
	    requires(FieldOf<Fs, Reg> && ...)
	constexpr Value &set(Fs... fields) {
		(set_one(fields), ...);
		return *this;
	}

	template <typename... Fs>
	    requires(FieldOf<Fs, Reg> && ...)
	[[nodiscard]] constexpr Value with(Fs... fields) const {
		Value copy = *this;
		copy.set(fields...);
		return copy;
	}

	// Escape hatch for bits that are not described (yet).
	constexpr Value &update_raw(uint32_t clear, uint32_t set) {
		raw_ = (raw_ & ~clear) | set;
		return *this;
	}

private:
	template <typename F>
	constexpr void set_one(F field) {
		FieldLayout layout = detail::layout_of<F, Reg, G>(field);
		static_assert(detail::access_of<F, Reg> != Access::RO, "the field is read-only");

		uint32_t raw = detail::to_raw(field.value);
		if (layout.unshifted) {
			// Misaligned or too large.
			lil_assert((raw & ~layout.mask()) == 0);
		} else {
			if (layout.width() < 32)
				lil_assert((raw >> layout.width()) == 0);
			raw <<= layout.lo;
		}
		raw_ = (raw_ & ~layout.mask()) | raw;
	}

	uint32_t raw_ = 0;
};

// Field F of a register value: regs::get<PRI_TILEOFF::StartX>(value), and for field arrays,
// regs::get<F>(value, index).

template <typename F, typename Reg, Generation G>
    requires(FieldOf<F, Reg> && !FieldArray<F>)
constexpr typename F::value_type get(Value<Reg, G> value) {
	return detail::extract<F, Reg>(value.raw(), detail::layout_of<F, Reg, G>());
}

template <typename F, typename Reg, Generation G>
    requires(FieldOf<F, Reg> && FieldArray<F>)
constexpr typename F::value_type get(Value<Reg, G> value, typename F::index_type index) {
	return detail::extract<F, Reg>(value.raw(), detail::layout_of<F, Reg, G>(index));
}

} // namespace regs
