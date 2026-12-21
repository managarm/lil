#include <lil/imports.h>
#include <lil/vbt-types.h>

#include "src/vbt/bdb.hpp"
#include "src/vbt/vbt-types.hpp"

namespace vbt {

namespace {

uint16_t le16(const uint8_t *p) { return uint16_t(p[0] | (p[1] << 8)); }

uint32_t le32(const uint8_t *p) {
	return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

} // namespace

std::optional<Bdb> Bdb::parse(const struct vbt_header *vbt) {
	size_t vbt_size = vbt->vbt_size;

	if (vbt->bdb_offset > vbt_size || vbt_size - vbt->bdb_offset < sizeof(struct bdb_header)) {
		lil_log(ERROR, "VBT: BDB header lies beyond the VBT\n");
		return std::nullopt;
	}

	auto bdb = reinterpret_cast<const uint8_t *>(vbt) + vbt->bdb_offset;
	auto header = reinterpret_cast<const struct bdb_header *>(bdb);

	if (memcmp(header->signature, BDB_HEADER_SIGNATURE.data(), BDB_HEADER_SIGNATURE.size())) {
		lil_log(ERROR, "VBT: BDB signature mismatch\n");
		return std::nullopt;
	}

	size_t header_size = header->header_size;
	size_t bdb_size = header->bdb_size;

	if (bdb_size > vbt_size - vbt->bdb_offset || header_size < sizeof(struct bdb_header)
	    || header_size > bdb_size) {
		lil_log(
		    ERROR,
		    "VBT: invalid BDB sizes (header %zu, BDB %zu, VBT %zu)\n",
		    header_size,
		    bdb_size,
		    vbt_size
		);
		return std::nullopt;
	}

	Version version = header->version;
	if (version < min_version) {
		lil_log(
		    ERROR,
		    "VBT: BDB version %u is older than %u, the oldest that lil supports\n",
		    static_cast<unsigned>(version),
		    static_cast<unsigned>(min_version)
		);
		return std::nullopt;
	}

	lil_log(VERBOSE, "VBT: BDB version %u\n", static_cast<unsigned>(version));

	// Blocks from one that runs past the end of the BDB on cannot be found.
	Bdb result{bdb, header_size, bdb_size - header_size, version};
	size_t offset = 0;
	while (auto size = result.block_size(offset)) {
		offset += 3 + *size;
	}
	if (offset + 3 <= result.size_) {
		lil_log(
		    WARNING,
		    "VBT: block %u at BDB offset %zu runs past the end of the BDB\n",
		    static_cast<unsigned>(result.blocks_[offset]),
		    offset
		);
		result.size_ = offset;
	}
	return result;
}

std::optional<size_t> Bdb::block_size(size_t offset) const {
	if (offset + 3 > size_)
		return std::nullopt;

	const uint8_t *header = blocks_ + offset;
	size_t size = le16(header + 1);

	// MIPI sequence blocks of sequence version 3 and later hold a 32-bit size after their
	// version byte; the 16-bit size in the block header is not used then.
	if (header[0] == static_cast<uint8_t>(BlockId::MipiSequence) && offset + 8 <= size_
	    && header[3] >= 3)
		size = le32(header + 4);

	if (size > size_ - offset - 3)
		return std::nullopt;
	return size;
}

std::optional<Bdb::RawBlock> Bdb::find(BlockId id) const {
	size_t offset = 0;
	while (auto size = block_size(offset)) {
		const uint8_t *header = blocks_ + offset;
		if (header[0] == static_cast<uint8_t>(id))
			return RawBlock{header + 3, *size};
		offset += 3 + *size;
	}
	return std::nullopt;
}

} // namespace vbt
