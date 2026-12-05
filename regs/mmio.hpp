#pragma once

// Typed register accesses on one generation:
//
//	regs::Mmio<regs::Generation::IvyBridge> mmio{gpu->mmio_start};
//	mmio.write<PRI_STRIDE>(Pipe::A, PRI_STRIDE::Stride{4096});
//	mmio.write<PRI_SURF>(Pipe::A, PRI_SURF::BaseAddress{0x100000});
//	auto offset = mmio.read<PRI_TILEOFF>(Pipe::A).get<PRI_TILEOFF::StartX>();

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

namespace detail {

template <typename Reg, typename F>
using register_or_owner = std::conditional_t<std::is_void_v<Reg>, typename F::register_type, Reg>;

} // namespace detail

// Register accesses on generation G.
template <Generation G>
class Mmio {
public:
	explicit Mmio(uintptr_t base) : base_{base} {}

	// Reads

	template <SingleRegister Reg>
	Value<Reg, G> read() const {
		return Value<Reg, G>{load<Reg>(0)};
	}

	template <IndexedRegister Reg>
	Value<Reg, G> read(detail::index_t<Reg> index) const {
		return Value<Reg, G>{load<Reg>(slot<Reg>(index))};
	}

	// Writes of a full value

	template <SingleRegister Reg>
	void write(Value<Reg, G> value) const {
		store<Reg>(0, value.raw());
	}

	template <IndexedRegister Reg>
	void write(detail::index_t<Reg> index, Value<Reg, G> value) const {
		store<Reg>(slot<Reg>(index), value.raw());
	}

	// Writes of the given fields; all other bits are written as 0.

	template <SingleRegister Reg, typename... Fs>
	    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
	void write(Fs... fields) const {
		write(Value<Reg, G>{}.set(fields...));
	}

	template <IndexedRegister Reg, typename... Fs>
	    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
	void write(detail::index_t<Reg> index, Fs... fields) const {
		write(index, Value<Reg, G>{}.set(fields...));
	}

	// Read-modify-write, either of the given fields or through a callable taking Value &.

	template <SingleRegister Reg, typename... Fs>
	    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
	void modify(Fs... fields) const {
		auto value = read_for_modify<Reg>(0);
		write(value.set(fields...));
	}

	template <IndexedRegister Reg, typename... Fs>
	    requires(sizeof...(Fs) > 0 && (FieldOf<Fs, Reg> && ...))
	void modify(detail::index_t<Reg> index, Fs... fields) const {
		auto value = read_for_modify<Reg>(slot<Reg>(index));
		write(index, value.set(fields...));
	}

	template <SingleRegister Reg, std::invocable<Value<Reg, G> &> Fn>
	void modify(Fn &&fn) const {
		auto value = read_for_modify<Reg>(0);
		std::forward<Fn>(fn)(value);
		write(value);
	}

	template <IndexedRegister Reg, std::invocable<Value<Reg, G> &> Fn>
	void modify(detail::index_t<Reg> index, Fn &&fn) const {
		auto value = read_for_modify<Reg>(slot<Reg>(index));
		std::forward<Fn>(fn)(value);
		write(index, value);
	}

	// Reads a register only to flush preceding writes to the hardware.

	template <SingleRegister Reg>
	void posting_read() const {
		(void)load<Reg>(0);
	}

	template <IndexedRegister Reg>
	void posting_read(detail::index_t<Reg> index) const {
		(void)load<Reg>(slot<Reg>(index));
	}

	// Polls until the field has the expected value, every 10 us for up to timeout_us. The
	// register defaults to the one declaring the field; name it for fields shared through Like:
	// mmio.wait<DEIIR>(DEIIR::PipeVblank{...}, ...).

	template <typename Reg = void, typename F, typename R = detail::register_or_owner<Reg, F>>
	    requires(SingleRegister<R> && FieldOf<F, R>)
	[[nodiscard]] std::expected<void, LilError> wait(F expected, uint64_t timeout_us) const {
		return poll<R>(0, expected, timeout_us);
	}

	template <typename Reg = void, typename F, typename R = detail::register_or_owner<Reg, F>>
	    requires(IndexedRegister<R> && FieldOf<F, R>)
	[[nodiscard]] std::expected<void, LilError>
	wait(detail::index_t<R> index, F expected, uint64_t timeout_us) const {
		return poll<R>(slot<R>(index), expected, timeout_us);
	}

private:
	template <IndexedRegister Reg>
	static size_t slot(detail::index_t<Reg> index) {
		auto i = static_cast<size_t>(std::to_underlying(index));
		lil_assert(i < Reg::addresses.size());
		lil_assert(index_available(G, index));
		return i;
	}

	template <typename Reg>
	Value<Reg, G> read_for_modify(size_t slot) const {
		static_assert(Reg::access == Access::RW, "read-modify-write needs a read/write register");
		return Value<Reg, G>{load<Reg>(slot)};
	}

	template <typename Reg>
	uint32_t load(size_t slot) const {
		static_assert(Reg::gens.has(G), "the register does not exist on this generation");
		static_assert(Reg::access != Access::WO, "the register is write-only");
		uint32_t raw = *ptr(Reg::addresses[slot]);
		trace("read ", Reg::addresses[slot], raw);
		return raw;
	}

	template <typename Reg>
	void store(size_t slot, uint32_t raw) const {
		static_assert(Reg::gens.has(G), "the register does not exist on this generation");
		static_assert(Reg::access != Access::RO, "the register is read-only");
		trace("write", Reg::addresses[slot], raw);
		*ptr(Reg::addresses[slot]) = raw;
	}

	template <typename Reg, typename F>
	std::expected<void, LilError> poll(size_t slot, F expected, uint64_t timeout_us) const {
		for (uint64_t waited = 0;; waited += 10) {
			if (Value<Reg, G>{load<Reg>(slot)}.holds(expected))
				return {};
			if (waited >= timeout_us)
				return std::unexpected(LIL_TIMEOUT);
			lil_usleep(10);
		}
	}

	static void trace(
	    [[maybe_unused]] const char *op,
	    [[maybe_unused]] uint32_t offset,
	    [[maybe_unused]] uint32_t raw
	) {
#ifdef LIL_TRACE_REGISTERS
		lil_log(DEBUG, "%s 0x%05x = 0x%08x\n", op, offset, raw);
#endif
	}

	volatile uint32_t *ptr(uint32_t offset) const {
		return reinterpret_cast<volatile uint32_t *>(base_ + offset);
	}

	uintptr_t base_;
};

} // namespace regs
