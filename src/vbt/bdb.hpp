#pragma once

#include <optional>
#include <stddef.h>
#include <stdint.h>

#include <lil/imports.h>
#include <lil/vbt-types.h>

#include "src/vbt/layout.hpp"

namespace vbt {

// The BIOS data block (BDB) of a VBT: a header with the BDB version, followed by blocks of a 1-byte
// ID and a 2-byte size each. Blocks are found by walking the BDB on every lookup.
class Bdb {
public:
	// A block as found in the BDB, without a layout.
	struct RawBlock {
		// The block's data, after its header.
		const uint8_t *data;
		size_t size;
	};

	// The BDB of a VBT; std::nullopt if it is invalid or older than min_version.
	static std::optional<Bdb> parse(const struct vbt_header *vbt);

	Version version() const { return version_; }

	// Block B, if the BDB has it and B exists on the BDB's version.
	template <typename B>
	std::optional<BlockView<B>> block() const {
		if (!BlockView<B>::versions.has(version_))
			return std::nullopt;
		auto raw = find(B::id);
		if (!raw)
			return std::nullopt;

		size_t required = required_size<B>(version_);
		if (raw->size < required) {
			lil_log(
			    WARNING,
			    "VBT: block %u has %zu bytes, %zu expected on BDB version %u; reading the rest as "
			    "0\n",
			    static_cast<unsigned>(B::id),
			    raw->size,
			    required,
			    static_cast<unsigned>(version_)
			);
		}

		return BlockView<B>{raw->data, raw->size, version_};
	}

	// The first block with the given ID.
	std::optional<RawBlock> find(BlockId id) const;

	// The offset of p, which points into the BDB, from the start of the BDB header.
	size_t offset_of(const uint8_t *p) const { return static_cast<size_t>(p - start_); }

private:
	// The size of the block whose header is at offset; std::nullopt if there is none or it runs
	// past the end of the BDB.
	std::optional<size_t> block_size(size_t offset) const;

	Bdb(const uint8_t *start, size_t header_size, size_t size, Version version)
	: start_{start},
	  blocks_{start + header_size},
	  size_{size},
	  version_{version} {}

	// The BDB header.
	const uint8_t *start_;
	// The first block header, after the BDB header.
	const uint8_t *blocks_;
	// Bytes from the first block header to the end of the BDB, or to the first block that runs
	// past it.
	size_t size_;
	Version version_;
};

} // namespace vbt
