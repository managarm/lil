#pragma once

// Layouts of VBT data: the blocks of the BDB and the records inside them.
//
// Layouts are described in plain C++, like registers. A layout is a struct deriving from
// Block<Self, Id> or Record<Self>; it lists its fields as nested types, and every field states
// where it lies and on which BDB versions it exists:
//
//	struct GeneralFeatures : Block<GeneralFeatures, BlockId::GeneralFeatures> {
//		struct Rotate180 : Field<bool, at(2).bit(2).since(181)> {};
//		using fields = FieldList<Rotate180, ...>;
//	};
//
// Everything about a description is checked at compile time: positions, value types, overlapping
// fields and versions. The BDB version itself is only known at run time, so data is read through a
// View<L, R>, whose type carries the range R of BDB versions it may hold:
//
// - get<F>() only compiles if F exists on every version in R.
// - at_least<V>() and in<Lo, Hi>() check the version at run time and return a view on the narrower
//   range, or std::nullopt.
// - get_if<F>() returns std::nullopt on versions that F does not exist on.
//
// Reads beyond the end of the data return zero bits, as if blocks were padded with zeros to their
// full layout. Bdb::block() warns about blocks that are shorter than their layout on the VBT's BDB
// version.

#include <array>
#include <concepts>
#include <iterator>
#include <optional>
#include <stddef.h>
#include <stdint.h>
#include <type_traits>
#include <utility>

#include <lil/imports.h>

#include "src/units.hpp"

namespace vbt {

#pragma mark - Versions

// The version of the BDB, from its header. It covers every block of the BDB.
using Version = uint16_t;

// An inclusive range of BDB versions.
struct Versions {
	Version lo = 0;
	Version hi = 0xFFFF;

	constexpr bool empty() const { return lo > hi; }
	constexpr bool has(Version v) const { return lo <= v && v <= hi; }
	constexpr bool contains(Versions other) const {
		return other.empty() || (lo <= other.lo && other.hi <= hi);
	}
	constexpr bool overlaps(Versions other) const {
		return !empty() && !other.empty() && lo <= other.hi && other.lo <= hi;
	}

	constexpr bool operator==(const Versions &) const = default;
};

// Introduced in version v, and still valid.
constexpr Versions since(Version v) { return {v, 0xFFFF}; }

// Valid up to and including version v.
constexpr Versions until(Version v) { return {0, v}; }

// Introduced in version lo, obsolete after version hi.
constexpr Versions between(Version lo, Version hi) { return {lo, hi}; }

constexpr Versions intersect(Versions a, Versions b) {
	return {a.lo > b.lo ? a.lo : b.lo, a.hi < b.hi ? a.hi : b.hi};
}

// The oldest BDB version lil parses, the baseline of the VBT documentation; lil's oldest
// generation, Sandy Bridge, ships newer VBTs.
inline constexpr Version min_version = 155;

inline constexpr Versions supported = since(min_version);

#pragma mark - Positions

// Where a field lies: at(offset) for a value of the field's type at a byte offset, narrowed to
// some of its bits with bit(n) or bits(hi, lo). Bits are counted from bit 0 of the byte at the
// offset upwards, so bits(12, 11) of at(7) are bits 4:3 of byte 8.
//
// A field exists on every version of its layout unless its position says otherwise with since(),
// until() or between(). A field may lie elsewhere on other versions: give one position per range
// of versions, Field<uint8_t, at(4).until(199), at(6).since(200)>.
//
// Field arrays give the distance between instances: stride(bytes) or stride_bits(bits).
struct Pos {
	// Bytes from the start of the layout; for blocks, from the first byte after the block header.
	unsigned offset = 0;
	// First bit of the field, counted from bit 0 of the byte at offset.
	unsigned lo = 0;
	// Width in bits; 0 for every bit of the field's value type.
	unsigned width = 0;
	Versions versions = {};
	// Field arrays: bits from one instance to the next.
	unsigned spacing = 0;

	constexpr Pos bit(unsigned n) const { return bits(n, n); }

	constexpr Pos bits(unsigned hi, unsigned lo_) const {
		Pos p = *this;
		p.lo = lo_;
		p.width = hi >= lo_ ? hi - lo_ + 1 : 0;
		return p;
	}

	constexpr Pos since(Version v) const { return on(vbt::since(v)); }
	constexpr Pos until(Version v) const { return on(vbt::until(v)); }
	constexpr Pos between(Version lo_, Version hi) const { return on(vbt::between(lo_, hi)); }

	constexpr Pos stride(unsigned bytes) const { return stride_bits(8 * bytes); }

	constexpr Pos stride_bits(unsigned bits) const {
		Pos p = *this;
		p.spacing = bits;
		return p;
	}

private:
	constexpr Pos on(Versions v) const {
		Pos p = *this;
		p.versions = v;
		return p;
	}
};

constexpr Pos at(unsigned offset) { return Pos{.offset = offset}; }

#pragma mark - Index types

// Field arrays have one instance per value of an enum, counted from 0; index_count gives the
// number of values.
template <typename T>
inline constexpr size_t index_count = 0;

// One of the 16 panels that the LFP and eDP blocks describe; LfpOptions::PanelType selects the one
// in use.
enum class Panel : uint8_t {};

template <>
inline constexpr size_t index_count<Panel> = 16;

#pragma mark - Fields

// A frequency field holds the count of its unit: Field<Hertz<Prefix::None, uint16_t>, at(2)>.
template <typename T>
concept FieldValueType = std::unsigned_integral<T> || std::is_enum_v<T> || units::Frequency<T>;

namespace detail {

template <typename T>
constexpr unsigned value_bits() {
	if constexpr (std::is_enum_v<T>)
		return 8 * sizeof(std::underlying_type_t<T>);
	else if constexpr (units::Frequency<T>)
		return 8 * sizeof(typename T::rep);
	else
		return 8 * sizeof(T);
}

// Fills in the width of positions that do not give one. bool fields must give theirs.
template <typename T>
constexpr Pos resolve(Pos p) {
	if (!p.width && !std::same_as<T, bool>)
		p.width = value_bits<T>();
	return p;
}

template <typename Index>
constexpr size_t instances() {
	if constexpr (std::is_void_v<Index>)
		return 1;
	else
		return index_count<Index>;
}

// First bit of instance i, counted from the start of the layout.
constexpr size_t first_bit(const Pos &p, size_t i) {
	return 8 * size_t{p.offset} + p.lo + i * p.spacing;
}

// Bytes up to and including the last bit of every instance.
constexpr size_t end_byte(const Pos &p, size_t count) {
	return (first_bit(p, count - 1) + p.width + 7) / 8;
}

template <size_t N, typename Pred>
constexpr bool all_of(const std::array<Pos, N> &positions, Pred pred) {
	for (const Pos &p : positions) {
		if (!pred(p))
			return false;
	}
	return true;
}

template <size_t N>
constexpr bool distinct_versions(const std::array<Pos, N> &positions) {
	for (size_t i = 0; i < N; ++i)
		for (size_t j = i + 1; j < N; ++j)
			if (positions[i].versions.overlaps(positions[j].versions))
				return false;
	return true;
}

// Every instance is read from at most 8 consecutive bytes.
constexpr bool fits_window(const Pos &p, size_t count) {
	for (size_t i = 0; i < count; ++i) {
		if ((p.lo + i * p.spacing) % 8 + p.width > 64)
			return false;
	}
	return true;
}

// Bits lo .. lo + width - 1 of data, little-endian; bytes at or beyond size read as 0.
inline uint64_t read_bits(const uint8_t *data, size_t size, size_t lo, unsigned width) {
	size_t first = lo / 8;
	size_t last = (lo + width - 1) / 8;
	uint64_t raw = 0;
	for (size_t b = first; b <= last; ++b) {
		uint64_t byte = b < size ? data[b] : 0;
		raw |= byte << (8 * (b - first));
	}
	raw >>= lo % 8;
	if (width < 64)
		raw &= (uint64_t{1} << width) - 1;
	return raw;
}

template <typename T>
constexpr T from_raw(uint64_t raw) {
	if constexpr (std::same_as<T, bool>)
		return raw != 0;
	else if constexpr (units::Frequency<T>)
		return T{static_cast<typename T::rep>(raw)};
	else
		return static_cast<T>(raw);
}

} // namespace detail

// A field of layout Owner. Definitions use the aliases in Layout (Field, FieldArray) rather than
// this template.
template <typename Owner, typename Index, FieldValueType T, Pos... Ps>
struct BasicField {
	using layout_type = Owner;
	// void, or the index type of a field array.
	using index_type = Index;
	using value_type = T;

	static constexpr size_t count = detail::instances<Index>();
	static constexpr std::array<Pos, sizeof...(Ps)> positions = {detail::resolve<T>(Ps)...};

	static_assert(sizeof...(Ps) > 0, "a field needs a position: at(offset)");
	static_assert(
	    std::is_void_v<Index> || (std::is_enum_v<Index> && index_count<Index> > 0),
	    "field arrays are indexed by an enum with an index_count"
	);
	static_assert(
	    !std::same_as<T, bool>
	        || detail::all_of(positions, [](const Pos &p) { return p.width == 1; }),
	    "bool fields are one bit wide: bit(n)"
	);
	static_assert(
	    detail::all_of(
	        positions,
	        [](const Pos &p) { return p.width > 0 && p.width <= detail::value_bits<T>(); }
	    ),
	    "positions are bits(hi, lo) with hi >= lo, no wider than the value type"
	);
	static_assert(
	    detail::all_of(positions, [](const Pos &p) { return !p.versions.empty(); }),
	    "a position needs at least one version"
	);
	static_assert(detail::distinct_versions(positions), "a version has more than one position");
	static_assert(
	    std::is_void_v<Index>
	        || detail::all_of(positions, [](const Pos &p) { return p.spacing >= p.width; }),
	    "field arrays need .stride(bytes) or .stride_bits(bits), at least as large as the field"
	);
	static_assert(
	    !std::is_void_v<Index>
	        || detail::all_of(positions, [](const Pos &p) { return !p.spacing; }),
	    "stride() is for FieldArray"
	);
	static_assert(
	    detail::all_of(positions, [](const Pos &p) { return detail::fits_window(p, count); }),
	    "an instance of the field spans more than 8 bytes"
	);

	// The position of the field on version v, or nullptr if it does not exist there.
	static constexpr const Pos *position(Version v) {
		for (const Pos &p : positions) {
			if (p.versions.has(v))
				return &p;
		}
		return nullptr;
	}

	// The field exists on every version of r.
	static constexpr bool covers(Versions r) {
		uint32_t v = r.lo;
		while (v <= r.hi) {
			const Pos *p = position(static_cast<Version>(v));
			if (!p)
				return false;
			v = uint32_t{p->versions.hi} + 1;
		}
		return true;
	}

	// The field exists on some version of r.
	static constexpr bool touches(Versions r) {
		for (const Pos &p : positions) {
			if (p.versions.overlaps(r))
				return true;
		}
		return false;
	}
};

#pragma mark - Layouts

// The fields of a layout, for the compile-time checks and get<F>(). Lists may be nested.
template <typename... Fs>
struct FieldList {};

// IDs of the BDB blocks that lil reads.
enum class BlockId : uint8_t {
	GeneralFeatures = 1,
	GeneralDefinitions = 2,
	DriverFeatures = 12,
	OemCustom = 20,
	Edp = 27,
	LfpOptions = 40,
	LfpDataPtrs = 41,
	LfpData = 42,
	LfpBacklight = 43,
	FixedSetMode = 51,
	MipiSequence = 53,
	PrdTable = 253,
};

template <typename Self>
struct Layout {
	template <FieldValueType T, Pos... Ps>
	using Field = BasicField<Self, void, T, Ps...>;

	// One instance per value of Index, stride() bytes or stride_bits() bits apart.
	template <typename Index, FieldValueType T, Pos... Ps>
	using FieldArray = BasicField<Self, Index, T, Ps...>;

	// BDB versions the layout exists on; descriptions narrow it with their own `versions`.
	static constexpr Versions versions = {};

	using fields = FieldList<>;
};

// A block of the BDB, found by its ID.
template <typename Self, BlockId Id>
struct Block : Layout<Self> {
	static constexpr BlockId id = Id;
};

// A layout inside a block, such as a child device of the general definitions block.
template <typename Self>
struct Record : Layout<Self> {};

#pragma mark - Compile-time checks

// The checks below report errors by calling these functions, which are not constexpr; the compiler
// names the function in its error message, along with the layout being checked.
namespace error {
void field_belongs_to_another_layout();
void field_exists_on_no_version_of_the_layout();
void fields_overlap();
void layout_has_no_versions();
} // namespace error

namespace detail {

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

// Fields A and B share a bit on some version of `within`.
template <typename A, typename B>
constexpr bool overlap(Versions within) {
	for (const Pos &pa : A::positions) {
		for (const Pos &pb : B::positions) {
			if (intersect(intersect(pa.versions, pb.versions), within).empty())
				continue;
			// Skip fields whose instances all lie apart, so that comparing the instances of large
			// arrays stays cheap.
			size_t a_end = first_bit(pa, A::count - 1) + pa.width;
			size_t b_end = first_bit(pb, B::count - 1) + pb.width;
			if (a_end <= first_bit(pb, 0) || b_end <= first_bit(pa, 0))
				continue;
			for (size_t i = 0; i < A::count; ++i) {
				for (size_t j = 0; j < B::count; ++j) {
					size_t a = first_bit(pa, i);
					size_t b = first_bit(pb, j);
					if (a < b + pb.width && b < a + pa.width)
						return true;
				}
			}
		}
	}
	return false;
}

template <typename L>
consteval bool check_layout() {
	if (L::versions.empty())
		error::layout_has_no_versions();

	for_each_field<typename L::fields>([]<typename F>() {
		if (!std::same_as<typename F::layout_type, L>)
			error::field_belongs_to_another_layout();
		if (!F::touches(L::versions))
			error::field_exists_on_no_version_of_the_layout();
	});

	for_each_field<typename L::fields>([]<typename A>() {
		for_each_field<typename L::fields>([]<typename B>() {
			if (!std::same_as<A, B> && overlap<A, B>(L::versions))
				error::fields_overlap();
		});
	});
	return true;
}

} // namespace detail

// Checks the layouts of a definitions file, used ones or not:
// static_assert(vbt::check<GeneralFeatures, Edp, ...>());
// View<L, R> checks the layout it is used with in any case.
template <typename... Ls>
consteval bool check() {
	return (detail::check_layout<Ls>() && ...);
}

// Bytes that the fields of layout L need on version v. Data may be shorter; the missing bytes read
// as 0.
template <typename L>
constexpr size_t required_size(Version v) {
	size_t size = 0;
	detail::for_each_field<typename L::fields>([&]<typename F>() {
		const Pos *p = F::position(v);
		if (p && detail::end_byte(*p, F::count) > size)
			size = detail::end_byte(*p, F::count);
	});
	return size;
}

#pragma mark - Views

// F is a field of layout L.
template <typename F, typename L>
concept FieldOf = requires {
	typename F::layout_type;
	F::positions;
} && std::same_as<typename F::layout_type, L>;

template <typename F>
concept IndexedField = !std::is_void_v<typename F::index_type>;

// The data of layout L on a BDB version within R; see the top of this file.
template <typename L, Versions R>
class View {
	static_assert(check<L>());
	static_assert(!R.empty(), "the view holds no BDB version");
	static_assert(
	    L::versions.contains(R), "the layout does not exist on every version of the view"
	);

public:
	using layout_type = L;
	static constexpr Versions versions = R;

	// data holds size bytes of the layout, from a BDB of the given version.
	View(const uint8_t *data, size_t size, Version version)
	: data_{data},
	  size_{size},
	  version_{version} {
		lil_assert(R.has(version));
	}

	Version version() const { return version_; }
	const uint8_t *data() const { return data_; }
	size_t size() const { return size_; }

	// Field F, which exists on every version of the view.
	template <typename F>
	    requires(FieldOf<F, L> && !IndexedField<F>)
	typename F::value_type get() const {
		static_assert(
		    detail::listed<F, typename L::fields>(),
		    "the field is not listed in the layout's fields"
		);
		static_assert(
		    F::covers(R),
		    "the field does not exist on every BDB version of the view: narrow it with "
		    "at_least<V>() or in<Lo, Hi>(), or use get_if()"
		);
		return read<F>(*F::position(version_), 0);
	}

	template <typename F>
	    requires(FieldOf<F, L> && IndexedField<F>)
	typename F::value_type get(typename F::index_type index) const {
		static_assert(
		    detail::listed<F, typename L::fields>(),
		    "the field is not listed in the layout's fields"
		);
		static_assert(
		    F::covers(R),
		    "the field does not exist on every BDB version of the view: narrow it with "
		    "at_least<V>() or in<Lo, Hi>(), or use get_if()"
		);
		return read<F>(*F::position(version_), instance<F>(index));
	}

	// Field F, or std::nullopt on the versions it does not exist on.
	template <typename F>
	    requires(FieldOf<F, L> && !IndexedField<F>)
	std::optional<typename F::value_type> get_if() const {
		static_assert(
		    detail::listed<F, typename L::fields>(),
		    "the field is not listed in the layout's fields"
		);
		static_assert(F::touches(R), "the field exists on no BDB version of the view");
		const Pos *p = F::position(version_);
		if (!p)
			return std::nullopt;
		return read<F>(*p, 0);
	}

	template <typename F>
	    requires(FieldOf<F, L> && IndexedField<F>)
	std::optional<typename F::value_type> get_if(typename F::index_type index) const {
		static_assert(
		    detail::listed<F, typename L::fields>(),
		    "the field is not listed in the layout's fields"
		);
		static_assert(F::touches(R), "the field exists on no BDB version of the view");
		const Pos *p = F::position(version_);
		if (!p)
			return std::nullopt;
		return read<F>(*p, instance<F>(index));
	}

	// The view on BDB versions V and later, or std::nullopt on older versions.
	template <Version V>
	std::optional<View<L, intersect(R, since(V))>> at_least() const {
		return narrow<intersect(R, since(V))>();
	}

	// The view on BDB versions Lo to Hi, or std::nullopt on other versions.
	template <Version Lo, Version Hi>
	std::optional<View<L, intersect(R, between(Lo, Hi))>> in() const {
		return narrow<intersect(R, between(Lo, Hi))>();
	}

private:
	template <Versions N>
	std::optional<View<L, N>> narrow() const {
		if (!N.has(version_))
			return std::nullopt;
		return View<L, N>{data_, size_, version_};
	}

	template <typename F>
	static size_t instance(typename F::index_type index) {
		auto i = static_cast<size_t>(std::to_underlying(index));
		lil_assert(i < F::count);
		return i;
	}

	template <typename F>
	typename F::value_type read(const Pos &p, size_t i) const {
		return detail::from_raw<typename F::value_type>(
		    detail::read_bits(data_, size_, detail::first_bit(p, i), p.width)
		);
	}

	const uint8_t *data_;
	size_t size_;
	Version version_;
};

// Records of layout L that follow each other `stride` bytes apart, such as the child devices of
// the general definitions block. Records may be shorter or longer than their layout.
template <typename L, Versions R>
class Records {
public:
	class iterator {
	public:
		using iterator_concept = std::forward_iterator_tag;
		using value_type = View<L, R>;
		using difference_type = ptrdiff_t;

		iterator() = default;
		iterator(const uint8_t *ptr, size_t stride, Version version)
		: ptr_{ptr},
		  stride_{stride},
		  version_{version} {}

		value_type operator*() const { return value_type{ptr_, stride_, version_}; }

		iterator &operator++() {
			ptr_ += stride_;
			return *this;
		}

		iterator operator++(int) {
			iterator tmp = *this;
			ptr_ += stride_;
			return tmp;
		}

		friend bool operator==(const iterator &a, const iterator &b) { return a.ptr_ == b.ptr_; }

	private:
		const uint8_t *ptr_ = nullptr;
		size_t stride_ = 0;
		Version version_ = 0;
	};

	Records() = default;
	Records(const uint8_t *data, size_t stride, size_t count, Version version)
	: data_{data},
	  stride_{stride},
	  count_{count},
	  version_{version} {}

	size_t size() const { return count_; }

	View<L, R> operator[](size_t i) const {
		lil_assert(i < count_);
		return View<L, R>{data_ + i * stride_, stride_, version_};
	}

	iterator begin() const { return {data_, stride_, version_}; }
	iterator end() const { return {data_ + count_ * stride_, stride_, version_}; }

private:
	const uint8_t *data_ = nullptr;
	size_t stride_ = 0;
	size_t count_ = 0;
	Version version_ = 0;
};

// The view of block B that Bdb::block<B>() returns: on every supported version that B exists on.
// Functions that take a block can name its type with this, instead of being templates over the
// range of versions.
template <typename B>
using BlockView = View<B, intersect(supported, B::versions)>;

// Up to `count` records of layout L in block B, `stride` bytes apart from byte `offset` of the
// block; fewer if the block ends before. Warns if the records are shorter than L on the block's
// BDB version.
template <typename L, typename B, Versions R>
Records<L, R> records(const View<B, R> &block, size_t offset, size_t stride, size_t count) {
	if (!stride || block.size() <= offset)
		return {};

	size_t available = (block.size() - offset) / stride;
	if (count > available)
		count = available;

	size_t required = required_size<L>(block.version());
	if (count && stride < required) {
		lil_log(
		    WARNING,
		    "VBT: records in block %u have %zu bytes, %zu expected on BDB version %u; reading the "
		    "rest as 0\n",
		    static_cast<unsigned>(B::id),
		    stride,
		    required,
		    static_cast<unsigned>(block.version())
		);
	}

	return {block.data() + offset, stride, count, block.version()};
}

} // namespace vbt
