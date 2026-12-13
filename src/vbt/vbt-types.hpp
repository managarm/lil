#pragma once

#include <lil/vbt-types.h>
#include <stdint.h>
#include <string_view>

constexpr std::string_view VBT_HEADER_SIGNATURE = {"$VBT", 4};
constexpr std::string_view BDB_HEADER_SIGNATURE = {"BIOS_DATA_BLOCK ", 16};

struct bdb_header {
	uint8_t signature[16];
	uint16_t version;
	uint16_t header_size;
	uint16_t bdb_size;
} __attribute__((packed));
