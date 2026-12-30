#pragma once

// Typed register accesses on one generation:
//
//	regs::Mmio<regs::Generation::IvyBridge> mmio{gpu->mmio_start};
//	regs::write<PRI_STRIDE>(mmio, Pipe::A, PRI_STRIDE::Stride{4096});
//	regs::write<PRI_SURF>(mmio, Pipe::A, PRI_SURF::BaseAddress{0x100000});
//	auto offset = regs::get<PRI_TILEOFF::StartX>(regs::read<PRI_TILEOFF>(mmio, Pipe::A));
//
// The accesses are free functions rather than members of Mmio<G>, so that code templated on the
// generation can name the register without writing mmio.template write<PRI_SURF>(...).

#include <concepts>
#include <expected>
#include <stddef.h>
#include <stdint.h>
#include <type_traits>
#include <utility>

#include <lil/imports.h>
#include <lil/intel.h>

#include "regs/base.hpp"

namespace regs {

// The MMIO registers of a GPU of generation G.
template <Generation G>
class Mmio {
public:
	explicit Mmio(uintptr_t base) : base_{base} {}

	uintptr_t base() const { return base_; }

private:
	uintptr_t base_;
};

namespace detail {

template <typename Reg, typename F>
using register_or_owner = std::conditional_t<std::is_void_v<Reg>, typename F::register_type, Reg>;

template <IndexedRegister Reg, Generation G>
size_t slot(index_t<Reg> index) {
	auto i = static_cast<size_t>(std::to_underlying(index));
	lil_assert(i < Reg::addresses.size());
	lil_assert(index_available(G, index));
	return i;
}

inline void trace(
    [[maybe_unused]] const char *op, [[maybe_unused]] uint32_t offset, [[maybe_unused]] uint32_t raw
) {
#ifdef LIL_TRACE_REGISTERS
	lil_log(DEBUG, "%s 0x%05x = 0x%08x\n", op, offset, raw);
#endif
}

template <Generation G>
volatile uint32_t *ptr(Mmio<G> mmio, uint32_t offset) {
	return reinterpret_cast<volatile uint32_t *>(mmio.base() + offset);
}

template <Generation G>
uint32_t load_raw(Mmio<G> mmio, uint32_t offset) {
	uint32_t raw = *ptr(mmio, offset);
	trace("read ", offset, raw);
	return raw;
}

template <Generation G>
void store_raw(Mmio<G> mmio, uint32_t offset, uint32_t raw) {
	trace("write", offset, raw);
	*ptr(mmio, offset) = raw;
}

template <typename Reg, Generation G>
uint32_t load(Mmio<G> mmio, size_t slot) {
	static_assert(Reg::gens.has(G), "the register does not exist on this generation");
	static_assert(Reg::access != Access::WO, "the register is write-only");
	return load_raw(mmio, Reg::addresses[slot]);
}

template <typename Reg, Generation G>
void store(Mmio<G> mmio, size_t slot, uint32_t raw) {
	static_assert(Reg::gens.has(G), "the register does not exist on this generation");
	static_assert(Reg::access != Access::RO, "the register is read-only");
	store_raw(mmio, Reg::addresses[slot], raw);
}

template <typename Reg, Generation G>
Value<Reg, G> read_for_modify(Mmio<G> mmio, size_t slot) {
	static_assert(Reg::access == Access::RW, "read-modify-write needs a read/write register");
	return Value<Reg, G>{load<Reg>(mmio, slot)};
}

template <typename Reg, Generation G, typename F>
std::expected<void, LilError> poll(Mmio<G> mmio, size_t slot, F expected, uint64_t timeout_us) {
	for (uint64_t waited = 0;; waited += 10) {
		if (Value<Reg, G>{load<Reg>(mmio, slot)}.holds(expected))
			return {};
		if (waited >= timeout_us)
			return std::unexpected(LIL_TIMEOUT);
		lil_usleep(10);
	}
}

} // namespace detail

// Reads

template <SingleRegister Reg, Generation G>
Value<Reg, G> read(Mmio<G> mmio) {
	return Value<Reg, G>{detail::load<Reg>(mmio, 0)};
}

template <IndexedRegister Reg, Generation G>
Value<Reg, G> read(Mmio<G> mmio, detail::index_t<Reg> index) {
	return Value<Reg, G>{detail::load<Reg>(mmio, detail::slot<Reg, G>(index))};
}

// Writes of a full value

template <SingleRegister Reg, Generation G>
void write(Mmio<G> mmio, Value<Reg, G> value) {
	static_assert(!Reg::masked, "masked registers are written with write_masked()");
	detail::store<Reg>(mmio, 0, value.raw());
}

template <IndexedRegister Reg, Generation G>
void write(Mmio<G> mmio, detail::index_t<Reg> index, Value<Reg, G> value) {
	static_assert(!Reg::masked, "masked registers are written with write_masked()");
	detail::store<Reg>(mmio, detail::slot<Reg, G>(index), value.raw());
}

// Writes of the given fields; all other bits are written as 0.

template <SingleRegister Reg, Generation G, typename... Fs>
    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
void write(Mmio<G> mmio, Fs... fields) {
	write(mmio, Value<Reg, G>{}.set(fields...));
}

template <IndexedRegister Reg, Generation G, typename... Fs>
    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
void write(Mmio<G> mmio, detail::index_t<Reg> index, Fs... fields) {
	write(mmio, index, Value<Reg, G>{}.set(fields...));
}

// Writes of the given fields of a masked register; all other bits keep their values.

template <SingleRegister Reg, Generation G, typename... Fs>
    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
void write_masked(Mmio<G> mmio, Fs... fields) {
	static_assert(Reg::masked, "the register is not masked");
	auto mask = detail::mask_of<Reg, G>(fields...);
	detail::store<Reg>(mmio, 0, mask << 16 | Value<Reg, G>{}.set(fields...).raw());
}

template <IndexedRegister Reg, Generation G, typename... Fs>
    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
void write_masked(Mmio<G> mmio, detail::index_t<Reg> index, Fs... fields) {
	static_assert(Reg::masked, "the register is not masked");
	auto mask = detail::mask_of<Reg, G>(fields...);
	detail::store<Reg>(
	    mmio, detail::slot<Reg, G>(index), mask << 16 | Value<Reg, G>{}.set(fields...).raw()
	);
}

// Read-modify-write, either of the given fields or through a callable taking Value &.

template <SingleRegister Reg, Generation G, typename... Fs>
    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
void modify(Mmio<G> mmio, Fs... fields) {
	auto value = detail::read_for_modify<Reg>(mmio, 0);
	write(mmio, value.set(fields...));
}

template <IndexedRegister Reg, Generation G, typename... Fs>
    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
void modify(Mmio<G> mmio, detail::index_t<Reg> index, Fs... fields) {
	auto value = detail::read_for_modify<Reg>(mmio, detail::slot<Reg, G>(index));
	write(mmio, index, value.set(fields...));
}

template <SingleRegister Reg, Generation G, std::invocable<Value<Reg, G> &> Fn>
void modify(Mmio<G> mmio, Fn &&fn) {
	auto value = detail::read_for_modify<Reg>(mmio, 0);
	std::forward<Fn>(fn)(value);
	write(mmio, value);
}

template <IndexedRegister Reg, Generation G, std::invocable<Value<Reg, G> &> Fn>
void modify(Mmio<G> mmio, detail::index_t<Reg> index, Fn &&fn) {
	auto value = detail::read_for_modify<Reg>(mmio, detail::slot<Reg, G>(index));
	std::forward<Fn>(fn)(value);
	write(mmio, index, value);
}

// Accesses by address, for lists of registers and values that are only known at run time.

template <Generation G>
uint32_t read_raw(Mmio<G> mmio, uint32_t address) {
	return detail::load_raw(mmio, address);
}

template <Generation G>
void write_raw(Mmio<G> mmio, uint32_t address, uint32_t raw) {
	detail::store_raw(mmio, address, raw);
}

// Reads a register only to flush preceding writes to the hardware.

template <SingleRegister Reg, Generation G>
void posting_read(Mmio<G> mmio) {
	(void)detail::load<Reg>(mmio, 0);
}

template <IndexedRegister Reg, Generation G>
void posting_read(Mmio<G> mmio, detail::index_t<Reg> index) {
	(void)detail::load<Reg>(mmio, detail::slot<Reg, G>(index));
}

// Polls until the field has the expected value, every 10 us for up to timeout_us. The register
// defaults to the one declaring the field; name it for fields shared through Like:
// regs::wait<DEIIR>(mmio, DEIIR::PipeVblank{...}, ...).

template <
    typename Reg = void,
    Generation G,
    typename F,
    typename R = detail::register_or_owner<Reg, F>>
    requires(SingleRegister<R> && FieldOf<F, R>)
[[nodiscard]] std::expected<void, LilError> wait(Mmio<G> mmio, F expected, uint64_t timeout_us) {
	return detail::poll<R>(mmio, 0, expected, timeout_us);
}

template <
    typename Reg = void,
    Generation G,
    typename F,
    typename R = detail::register_or_owner<Reg, F>>
    requires(IndexedRegister<R> && FieldOf<F, R>)
[[nodiscard]] std::expected<void, LilError>
wait(Mmio<G> mmio, detail::index_t<R> index, F expected, uint64_t timeout_us) {
	return detail::poll<R>(mmio, detail::slot<R, G>(index), expected, timeout_us);
}

} // namespace regs
