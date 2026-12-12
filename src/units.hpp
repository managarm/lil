#pragma once

// Hertz<P, T> holds a frequency as a count of Hz, kHz or MHz (P) in the unsigned integer T, which
// is also the value type of a register field that holds a frequency (see regs/base.hpp). Braces
// set the count, conversions keep the frequency:
//
//	Hertz<Prefix::Kilo> refclk = 120_MHz;  // count 120'000
//	Hertz<Prefix::Kilo> clock{mode.clock}; // count mode.clock
//
// Conversions to a finer or equal unit are implicit, also into a narrower integer type. None
// convert to a coarser unit: floor() truncates, and the accessors Hz(), kHz() and MHz() require
// the frequency to be a whole number of their unit. Dividing two frequencies gives their ratio.
//
// Every conversion and arithmetic operation checks that its result fits. A failed check is a
// compile error in constant expressions, and in optimized builds also where the compiler can tell
// that it fails from constant operands; otherwise, it panics.

#include <compare>
#include <concepts>
#include <stdint.h>
#include <type_traits>
#include <utility>

#include <lil/imports.h>

namespace units {

enum class Prefix : uint32_t {
	None = 1,
	Kilo = 1'000,
	Mega = 1'000'000,
};

// The integer types a frequency can be counted in.
template <typename T>
concept FrequencyRep = std::unsigned_integral<T> && !std::same_as<T, bool>;

template <Prefix P = Prefix::Kilo, FrequencyRep T = uint32_t>
struct Hertz;

template <typename T>
inline constexpr bool is_frequency = false;

template <Prefix P, FrequencyRep T>
inline constexpr bool is_frequency<Hertz<P, T>> = true;

template <typename T>
concept Frequency = is_frequency<std::remove_cv_t<T>>;

namespace detail {

// Never defined: a call that the optimizer cannot remove fails the build.
[[gnu::error("frequency check fails with constant operands")]] void check_fails_with_constants();

} // namespace detail

// lil_assert(cond), which outside of constant evaluation also fails the build if the optimizer can
// tell that cond is false. cond is evaluated more than once, so it must not have side effects.
#define UNITS_CHECK(cond)                                                                          \
	do {                                                                                           \
		if !consteval {                                                                            \
			if (__builtin_constant_p(cond) && !(cond))                                             \
				::units::detail::check_fails_with_constants();                                     \
		}                                                                                          \
		lil_assert(cond);                                                                          \
	} while (0)

namespace detail {

constexpr uint32_t factor(Prefix p) { return std::to_underlying(p); }

// The finer of two units.
constexpr Prefix finer(Prefix a, Prefix b) { return factor(a) < factor(b) ? a : b; }

template <std::integral To, std::integral From>
constexpr To checked_cast(From v) {
	// __builtin_constant_p() is false for any expression with a function call.
	bool fits = std::in_range<To>(v);
	UNITS_CHECK(fits);
	return static_cast<To>(v);
}

template <std::integral T>
constexpr T checked_mul(T a, T b) {
	T r;
	bool overflow = __builtin_mul_overflow(a, b, &r);
	UNITS_CHECK(!overflow);
	return r;
}

// The count of f in the finer or equal unit Q, as C.
template <Prefix Q, FrequencyRep C, Prefix P, FrequencyRep T>
    requires(factor(Q) <= factor(P))
constexpr C count_in(Hertz<P, T> f) {
	using Wide = std::common_type_t<T, uint64_t>;
	return checked_cast<C>(checked_mul<Wide>(f.count, factor(P) / factor(Q)));
}

} // namespace detail

template <Prefix P, FrequencyRep T>
struct Hertz {
	using rep = T;
	static constexpr Prefix prefix = P;

	// The frequency in units of P.
	T count;

	// To a finer or equal unit, in any integer type the frequency fits in.
	template <Prefix Q, FrequencyRep C>
	    requires(detail::factor(Q) <= detail::factor(P))
	constexpr operator Hertz<Q, C>() const {
		return {detail::count_in<Q, C>(*this)};
	}

	// The frequency as a count of Q, which it must be a whole number of.
	template <Prefix Q, FrequencyRep C = T>
	constexpr C in() const {
		if constexpr (detail::factor(Q) <= detail::factor(P)) {
			return detail::count_in<Q, C>(*this);
		} else {
			constexpr uint32_t divisor = detail::factor(Q) / detail::factor(P);
			UNITS_CHECK(count % divisor == 0);
			return detail::checked_cast<C>(count / divisor);
		}
	}

	template <FrequencyRep C = T>
	constexpr C Hz() const {
		return in<Prefix::None, C>();
	}

	template <FrequencyRep C = T>
	constexpr C kHz() const {
		return in<Prefix::Kilo, C>();
	}

	template <FrequencyRep C = T>
	constexpr C MHz() const {
		return in<Prefix::Mega, C>();
	}

	friend constexpr Hertz operator+(Hertz a, Hertz b) {
		T r;
		bool overflow = __builtin_add_overflow(a.count, b.count, &r);
		UNITS_CHECK(!overflow);
		return {r};
	}

	friend constexpr Hertz operator-(Hertz a, Hertz b) {
		UNITS_CHECK(a.count >= b.count);
		return {static_cast<T>(a.count - b.count)};
	}

	template <std::integral N>
	friend constexpr Hertz operator*(Hertz f, N n) {
		return {detail::checked_mul(f.count, detail::checked_cast<T>(n))};
	}

	template <std::integral N>
	friend constexpr Hertz operator*(N n, Hertz f) {
		return f * n;
	}

	template <std::integral N>
	friend constexpr Hertz operator/(Hertz f, N n) {
		return {static_cast<T>(f.count / detail::checked_cast<T>(n))};
	}
};

// The ratio of two frequencies, truncated.
template <Prefix P1, FrequencyRep T1, Prefix P2, FrequencyRep T2>
constexpr std::common_type_t<T1, T2> operator/(Hertz<P1, T1> a, Hertz<P2, T2> b) {
	constexpr Prefix unit = detail::finer(P1, P2);
	using Wide = std::common_type_t<T1, T2, uint64_t>;
	return detail::checked_cast<std::common_type_t<T1, T2>>(
	    detail::count_in<unit, Wide>(a) / detail::count_in<unit, Wide>(b)
	);
}

template <Prefix P1, FrequencyRep T1, Prefix P2, FrequencyRep T2>
constexpr bool operator==(Hertz<P1, T1> a, Hertz<P2, T2> b) {
	constexpr Prefix unit = detail::finer(P1, P2);
	using Wide = std::common_type_t<T1, T2, uint64_t>;
	return detail::count_in<unit, Wide>(a) == detail::count_in<unit, Wide>(b);
}

template <Prefix P1, FrequencyRep T1, Prefix P2, FrequencyRep T2>
constexpr std::strong_ordering operator<=>(Hertz<P1, T1> a, Hertz<P2, T2> b) {
	constexpr Prefix unit = detail::finer(P1, P2);
	using Wide = std::common_type_t<T1, T2, uint64_t>;
	return detail::count_in<unit, Wide>(a) <=> detail::count_in<unit, Wide>(b);
}

// f truncated to a whole number of the coarser or equal unit Q: floor<Prefix::Mega>(19'200_kHz)
// is 19 MHz.
template <Prefix Q, Prefix P, FrequencyRep T>
    requires(detail::factor(Q) >= detail::factor(P))
constexpr Hertz<Q, T> floor(Hertz<P, T> f) {
	return {static_cast<T>(f.count / (detail::factor(Q) / detail::factor(P)))};
}

// The distance between two frequencies, as operator- requires a >= b.
template <Prefix P, FrequencyRep T>
constexpr Hertz<P, T> abs_diff(Hertz<P, T> a, Hertz<P, T> b) {
	return a > b ? a - b : b - a;
}

namespace detail {

// Literals count in uint32_t, the width of a register.
template <Prefix P>
consteval Hertz<P> literal(unsigned long long count) {
	lil_assert(count <= UINT32_MAX);
	return {static_cast<uint32_t>(count)};
}

} // namespace detail

static_assert(std::is_trivially_copyable_v<Hertz<>> && std::is_aggregate_v<Hertz<>>);
static_assert(sizeof(Hertz<Prefix::Mega, uint16_t>) == sizeof(uint16_t));

} // namespace units

#undef UNITS_CHECK

using units::Hertz;
using units::Prefix;

consteval Hertz<Prefix::None> operator""_Hz(unsigned long long f) {
	return units::detail::literal<Prefix::None>(f);
}

consteval Hertz<Prefix::Kilo> operator""_kHz(unsigned long long f) {
	return units::detail::literal<Prefix::Kilo>(f);
}

consteval Hertz<Prefix::Mega> operator""_MHz(unsigned long long f) {
	return units::detail::literal<Prefix::Mega>(f);
}
