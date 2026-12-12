#include <algorithm>
#include <vector>

#include <lil/imports.h>
#include <lil/vbt.h>

#include "src/vbt/bdb.hpp"
#include "src/vbt/blocks.hpp"

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

using vbt::ChildDevice;
using vbt::FixedSetMode;
using vbt::GeneralDefinitions;
using vbt::OemCustom;
using vbt::OemMode;
using vbt::PrdIndex;
using vbt::PrdTable;

static struct option longopts[] = {
    {"blocks", no_argument, 0, 'B'},
    {"block", required_argument, 0, 'b'},
    {"help", no_argument, 0, 'h'},
    {"all", no_argument, 0, 'a'},
    {0, 0, 0, 0},
};

static void dump_block(const vbt::Bdb &bdb, const struct vbt_header *hdr, unsigned id);

int main(int argc, char *argv[]) {
	opterr = 0;

	bool print_blocks = false;
	bool dump_all_blocks = false;
	std::vector<unsigned> dump_block_ids = {};

	while (1) {
		int option_index = 0;
		int c = getopt_long(argc, argv, "b:Bah", longopts, &option_index);

		if (c == -1) {
			break;
		}

		switch (c) {
			case 'B': {
				print_blocks = true;
				break;
			}
			case 'b': {
				int id = atoi(optarg);
				if (id < 0 || id > 255) {
					fprintf(stderr, "error: block IDs are 0-255, not '%s'\n", optarg);
					exit(1);
				}
				dump_block_ids.push_back(id);
				break;
			}
			case 'a': {
				dump_all_blocks = true;
				break;
			}
			case 'h': {
				printf("help: vbt [-B] [-b BLOCK] [-a] [-] input...");
				exit(0);
			}
			case '?': {
				fprintf(stderr, "error: unknown option '-%c'\n", optopt);
				exit(1);
			}
			default: {
				fprintf(stderr, "error: getopt_long returned '%c'\n", c);
				break;
			}
		}
	}

	if ((optind + 1) != argc) {
		fprintf(stderr, "no file given\n");
		exit(1);
	}

	const char *filepath = argv[optind];
	int fd = open(filepath, O_RDONLY);
	if (fd < 0) {
		fprintf(stderr, "could not open file '%s': %s\n", argv[1], strerror(errno));
		exit(1);
	}

	struct stat statbuf;
	int err = fstat(fd, &statbuf);
	assert(err >= 0);

	size_t vbt_len = 0;
	void *vbt;

	if (statbuf.st_size) {
		vbt = mmap(nullptr, statbuf.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
		assert(vbt != MAP_FAILED);
		close(fd);
		vbt_len = statbuf.st_size;
	} else {
		int ret;
		size_t len = 0;
		size_t size = 0x2000;
		vbt = malloc(size);

		while ((ret = read(fd, reinterpret_cast<void *>(uintptr_t(vbt) + len), size - len))) {
			if (ret < 0) {
				fprintf(stderr, "Failed to read \"%s\": %s\n", filepath, strerror(errno));
				return EXIT_FAILURE;
			}

			len += ret;
			if (len == size) {
				size *= 2;
				vbt = realloc(vbt, size);
			}
		}

		vbt_len = len;
	}

	const struct vbt_header *hdr = vbt_get_header(vbt, vbt_len);
	assert(hdr);

	// Bdb::parse() trusts the VBT size from the header.
	size_t hdr_offset = uintptr_t(hdr) - uintptr_t(vbt);
	if (hdr->vbt_size > vbt_len - hdr_offset) {
		fprintf(
		    stderr,
		    "VBT size %u runs past the end of the file (%zu bytes left)\n",
		    hdr->vbt_size,
		    vbt_len - hdr_offset
		);
		exit(1);
	}

	printf("VBT header version %u.%u\n", hdr->version / 100, hdr->version % 100);

	auto bdb = vbt::Bdb::parse(hdr);
	if (!bdb) {
		fprintf(stderr, "invalid or unsupported BDB\n");
		exit(1);
	}

	printf("BDB version %u\n", bdb->version());

	if (dump_all_blocks) {
		for (unsigned i = 0; i < 256; i++) {
			if (bdb->find(static_cast<vbt::BlockId>(i))) {
				dump_block_ids.push_back(i);
			}
		}
	}

	if (print_blocks) {
		printf("Blocks:");
		for (unsigned i = 0; i < 256; i++) {
			if (bdb->find(static_cast<vbt::BlockId>(i))) {
				printf(" %u", i);
			}
		}
		printf("\n");
	}

	std::sort(dump_block_ids.begin(), dump_block_ids.end());

	for (auto id : dump_block_ids) {
		dump_block(*bdb, hdr, id);
	}

	munmap(vbt, vbt_len);

	return 0;
}

static constexpr struct {
	uint16_t bit;
	const char *name;
} child_device_type_bits[] = {
    {ChildDevice::TypeAnalogOutput, "Analog output"},
    {ChildDevice::TypeDigitalOutput, "Digital output"},
    {ChildDevice::TypeDisplayPortOutput, "DisplayPort output"},
    {ChildDevice::TypeVideoSignaling, "Video signaling"},
    {ChildDevice::TypeTmdsDviSignaling, "TMDS DVI signaling"},
    {ChildDevice::TypeLvdsSignaling, "LVDS signaling"},
    {ChildDevice::TypeHighSpeedLink, "High speed link"},
    {ChildDevice::TypeContentProtection, "Content protection"},
    {ChildDevice::TypeDualChannel, "Dual channel"},
    {ChildDevice::TypeCompositeOutput, "Composite output"},
    {ChildDevice::TypeMipiOutput, "MIPI output"},
    {ChildDevice::TypeNotHdmiOutput, "Not HDMI output"},
    {ChildDevice::TypeInternalConnector, "Internal connector"},
    {ChildDevice::TypeHotplugSignaling, "Hotplug signaling"},
    {ChildDevice::TypePowerManagement, "Power management"},
    {ChildDevice::TypeClassExtension, "Class extension"},
};

static const char *aux_channel(uint8_t aux_ch) {
	switch (aux_ch) {
		case 0x00:
			return "n/a";
		case 0x40:
			return "AUX channel A";
		case 0x10:
			return "AUX channel B";
		case 0x20:
			return "AUX channel C";
		case 0x30:
			return "AUX channel D";
		case 0x50:
			return "AUX channel E";
		case 0x60:
			return "AUX channel F";
		case 0x70:
			return "AUX channel G";
		case 0x80:
			return "AUX channel H";
		case 0x90:
			return "AUX channel I";
		default:
			return "invalid";
	}
}

static const char *device_handle(uint16_t handle) {
	switch (handle) {
		case ChildDevice::HandleCrt:
			return "CRT";
		case ChildDevice::HandleEfp1:
			return "EFP 1 (HDMI/DVI/DP)";
		case ChildDevice::HandleEfp2:
			return "EFP 2 (HDMI/DVI/DP)";
		case ChildDevice::HandleEfp3:
			return "EFP 3 (HDMI/DVI/DP)";
		case ChildDevice::HandleEfp4:
			return "EFP 4 (HDMI/DVI/DP)";
		case ChildDevice::HandleLfp1:
			return "LFP 1 (eDP)";
		case ChildDevice::HandleLfp2:
			return "LFP 2 (eDP)";
		default:
			return "<invalid>";
	}
}

static const char *i2c_speed(uint8_t speed) {
	switch (speed) {
		case 0:
			return "100 kHz";
		case 1:
			return "50 kHz";
		case 2:
			return "400 kHz";
		case 3:
			return "1 MHz";
		default:
			return "<invalid>";
	}
}

static const char *parse_prd_pipe(uint8_t pipe) {
	if (pipe == 0x04)
		return "Port A";
	if (pipe == 0x40)
		return "Port B";
	if (pipe == 0x20)
		return "Port C";
	if (pipe == 0x10)
		return "Port D";
	if (pipe == 8)
		return "Port EDP";
	return "<invalid port>";
}

static void dump_general_definitions(const vbt::BlockView<GeneralDefinitions> &defs) {
	auto children = vbt::child_devices(defs);
	printf("\tChild dev count %zu\n", children.size());
	printf("\tChild dev size %u\n", defs.get<GeneralDefinitions::ChildDevSize>());

	for (size_t child = 0; child < children.size(); child++) {
		auto dev = children[child];
		uint16_t device_type = dev.get<ChildDevice::DeviceType>();

		if (!device_type)
			continue;

		uint16_t handle = dev.get<ChildDevice::Handle>();
		uint8_t aux_ch = dev.get<ChildDevice::AuxChannel>();
		uint8_t speed = dev.get<ChildDevice::I2cSpeed>();

		printf("\tChild %zu:\n", child);
		printf("\t\tDevice handle: %s (0x%04x)\n", device_handle(handle), handle);
		printf("\t\tDevice type: 0x%04x\n", device_type);

		for (auto [bit, name] : child_device_type_bits) {
			if (device_type & bit) {
				printf("\t\t\t%s\n", name);
			}
		}

		printf("\t\tAUX channel: %s (0x%02x)\n", aux_channel(aux_ch), aux_ch);
		printf("\t\tDDC pin: 0x%02x\n", dev.get<ChildDevice::DdcPin>());
		printf("\t\tI2C speed: %s (0x%02x)\n", i2c_speed(speed), speed);
	}
}

static void dump_oem_custom(const vbt::BlockView<OemCustom> &oem) {
	auto modes = vbt::oem_modes(oem);
	printf(
	    "\tOEM mode entries: %u (%u bytes each)\n",
	    oem.get<OemCustom::NumEntries>(),
	    oem.get<OemCustom::EntrySize>()
	);

	for (size_t i = 0; i < modes.size(); i++) {
		auto mode = modes[i];
		unsigned x_res = mode.get<OemMode::XRes>();
		unsigned y_res = mode.get<OemMode::YRes>();

		if (!x_res && !y_res)
			continue;

		uint8_t color_depth = mode.get<OemMode::ColorDepth>();
		unsigned bpp = (color_depth & 7) ? (8 << __builtin_ctz(color_depth & 7)) : 0;
		printf(
		    "\t\t[%02zu] %ux%u %u bpp @ %u Hz\n",
		    i,
		    x_res,
		    y_res,
		    bpp,
		    mode.get<OemMode::RefreshRate>()
		);

		bool vbios = mode.get<OemMode::EnableInVbios>();
		bool driver = mode.get<OemMode::EnableInOs>();
		bool gop = mode.get_if<OemMode::EnableInGop>().value_or(false);

		printf("\t\t[%02zu] mode flags:", i);
		if (vbios || driver || gop) {
			if (vbios)
				printf(" VBIOS");
			if (driver)
				printf(" Driver");
			if (gop)
				printf(" GOP");
		} else {
			printf(" <none>");
		}
		printf("\n");
	}
}

static void dump_fixed_set_mode(const vbt::BlockView<FixedSetMode> &f) {
	if (f.get<FixedSetMode::Enable>()) {
		printf(
		    "\tfixed mode set: %ux%u\n", f.get<FixedSetMode::XRes>(), f.get<FixedSetMode::YRes>()
		);
	} else {
		printf("\tfixed mode set: disabled\n");
	}
}

static void dump_prd_table(const vbt::BlockView<PrdTable> &prd) {
	unsigned num = prd.get<PrdTable::NumEntries>();
	size_t max = vbt::index_count<PrdIndex>;
	size_t count = std::min<size_t>(num, max);

	printf("\tPRD entries: %u (max %zu)\n", num, max);

	if (auto old_table = prd.in<vbt::min_version, 216>()) {
		for (size_t i = 0; i < count; i++) {
			auto entry = static_cast<PrdIndex>(i);
			uint8_t attach_bits = old_table->get<PrdTable::DisplaysAttached>(entry);
			uint8_t pipe_a = old_table->get<PrdTable::DisplayInPipeA>(entry);
			uint8_t pipe_b = old_table->get<PrdTable::DisplayInPipeB>(entry);

			if (!attach_bits && !pipe_a && !pipe_b)
				continue;

			printf("\t\tentry %zu\n", i);
			printf("\t\t\tattach bits 0x%02x\n", attach_bits);
			printf("\t\t\tpipe A is mapped to %s (0x%02x)\n", parse_prd_pipe(pipe_a), pipe_a);
			printf("\t\t\tpipe B is mapped to %s (0x%02x)\n", parse_prd_pipe(pipe_b), pipe_b);
		}
	} else if (auto new_table = prd.at_least<217>()) {
		for (size_t i = 0; i < count; i++) {
			auto entry = static_cast<PrdIndex>(i);
			uint16_t primary = new_table->get<PrdTable::PrimaryDisplay>(entry);
			uint16_t secondary = new_table->get<PrdTable::SecondaryDisplay>(entry);

			if (!primary && !secondary)
				continue;

			printf("\t\tentry %zu\n", i);
			printf("\t\t\tprimary display 0x%04x\n", primary);
			printf("\t\t\tsecondary display 0x%04x\n", secondary);
		}
	}
}

// Decodes block B with `dump`, if B's layout covers the BDB's version.
template <typename B>
static void decode(const vbt::Bdb &bdb, void (*dump)(const vbt::BlockView<B> &)) {
	auto block = bdb.block<B>();
	if (!block) {
		constexpr vbt::Versions versions = vbt::BlockView<B>::versions;
		if (versions.hi == 0xFFFF)
			printf(
			    "\t<not decoded on BDB version %u: the block exists from version %u>\n",
			    bdb.version(),
			    versions.lo
			);
		else
			printf(
			    "\t<not decoded on BDB version %u: the block exists on versions %u-%u>\n",
			    bdb.version(),
			    versions.lo,
			    versions.hi
			);
		return;
	}

	dump(*block);
}

static void dump_block(const vbt::Bdb &bdb, const struct vbt_header *hdr, unsigned id) {
	auto b = bdb.find(static_cast<vbt::BlockId>(id));
	// Offset of the block header from the VBT header.
	ptrdiff_t offset = b ? (b->data - 3 - reinterpret_cast<const uint8_t *>(hdr)) : 0;
	printf("Dumping Block %u (offset 0x%tx):\n", id, offset);

	if (!b) {
		puts("\t<block not present>");
		return;
	}

	switch (static_cast<vbt::BlockId>(id)) {
		case vbt::BlockId::GeneralDefinitions:
			decode<GeneralDefinitions>(bdb, dump_general_definitions);
			break;
		case vbt::BlockId::OemCustom:
			decode<OemCustom>(bdb, dump_oem_custom);
			break;
		case vbt::BlockId::FixedSetMode:
			decode<FixedSetMode>(bdb, dump_fixed_set_mode);
			break;
		case vbt::BlockId::PrdTable:
			decode<PrdTable>(bdb, dump_prd_table);
			break;
		default:
			puts("\t<decoding unavailable>");
			break;
	}

	printf("\n");
}
