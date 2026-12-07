#pragma once

#include <concepts>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <type_traits>

#include <lil/intel.h>
#include <lil/vbt-types.h>

#include "src/vbt/vbt-types.hpp"

struct Gpu;

namespace vbt {

const struct bdb_header *get_bdb_header(const struct vbt_header *hdr);

inline size_t bdb_block_size(const void *hdr) {
	if (*(uint8_t *)hdr == BDB_MIPI_SEQUENCE && *(uint8_t *)(uintptr_t(hdr) + 3) >= 3)
		return *((const uint32_t *)(uintptr_t(hdr) + 4)) + 3;
	else
		return *((const uint16_t *)(uintptr_t(hdr) + 1)) + 3;
}

template <typename T>
    requires requires {
	    requires std::same_as<std::remove_cvref_t<decltype(T::blockId)>, bdb_block_id>;
	    typename std::integral_constant<bdb_block_id, T::blockId>;
	    requires std::derived_from<T, bdb_block_header>;
    }
const T *get_bdb_block(const struct vbt_header *hdr) {
	const struct bdb_header *bdb = get_bdb_header(hdr);
	auto block =
	    reinterpret_cast<const struct bdb_block_header *>(uintptr_t(bdb) + bdb->header_size);
	size_t index = 0;

	for (; index + 3 < bdb->bdb_size && index + bdb_block_size(block) <= bdb->bdb_size;
	     block = reinterpret_cast<const struct bdb_block_header *>(
	         uintptr_t(block) + bdb_block_size(block)
	     )) {
		if (T::blockId == block->id)
			return reinterpret_cast<const T *>(block);
	}

	return nullptr;
}

inline const bdb_block_header *
get_bdb_block_generic(const struct vbt_header *hdr, enum bdb_block_id id) {
	const struct bdb_header *bdb = get_bdb_header(hdr);
	auto block =
	    reinterpret_cast<const struct bdb_block_header *>(uintptr_t(bdb) + bdb->header_size);
	size_t index = 0;

	for (; index + 3 < bdb->bdb_size && index + bdb_block_size(block) <= bdb->bdb_size;
	     block = reinterpret_cast<const struct bdb_block_header *>(
	         uintptr_t(block) + bdb_block_size(block)
	     )) {
		if (id == block->id)
			return reinterpret_cast<const bdb_block_header *>(block);
	}

	return nullptr;
}

void init(Gpu *gpu);
void setup_children(Gpu *gpu);

LilDdiId dvo_to_ddi(uint8_t dvo_id);
const char *dvo_get_name(uint8_t dvo);

} // namespace vbt
