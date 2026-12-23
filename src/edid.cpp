#include <algorithm>
#include <lil/imports.h>
#include <span>

#include "src/edid.hpp"

namespace edid {

void detail_timing_to_mode(const DetailTiming &timing, LilModeInfo *mode) {
	mode->clock = timing.pixelClock * 10;

	uint32_t horz_active = timing.horzActive | ((uint32_t)(timing.horzActiveBlankMsb >> 4) << 8);
	uint32_t horz_blank = timing.horzBlank | ((uint32_t)(timing.horzActiveBlankMsb & 0xF) << 8);
	uint32_t horz_sync_offset = timing.horzSyncOffset | ((uint32_t)(timing.syncMsb >> 6) << 8);
	uint32_t horz_sync_pulse =
	    timing.horzSyncPulse | (((uint32_t)(timing.syncMsb >> 4) & 0x3) << 8);
	mode->hactive = horz_active;
	mode->hsyncStart = horz_active + horz_sync_offset;
	mode->hsyncEnd = horz_active + horz_sync_offset + horz_sync_pulse;
	mode->htotal = horz_active + horz_blank;

	uint32_t vert_active = timing.vertActive | ((uint32_t)(timing.vertActiveBlankMsb >> 4) << 8);
	uint32_t vert_blank = timing.vertBlank | ((uint32_t)(timing.vertActiveBlankMsb & 0xF) << 8);
	uint32_t vert_sync_offset =
	    (timing.vertSync >> 4) | (((uint32_t)(timing.syncMsb >> 2) & 0x3) << 4);
	uint32_t vert_sync_pulse = (timing.vertSync & 0xF) | ((uint32_t)(timing.syncMsb & 0x3) << 4);
	mode->vactive = vert_active;
	mode->vsyncStart = vert_active + vert_sync_offset;
	mode->vsyncEnd = vert_active + vert_sync_offset + vert_sync_pulse;
	mode->vtotal = vert_active + vert_blank;

	mode->hsyncPolarity = 0;
	mode->vsyncPolarity = 0;

	if ((timing.features & 0x10) && (timing.features & 8)) {
		mode->hsyncPolarity = 1;
		mode->vsyncPolarity = 1;

		if (timing.features & 2)
			mode->hsyncPolarity = 2;

		if (timing.features & 4)
			mode->vsyncPolarity = 2;
	}

	mode->verticalMm = timing.dimensionHeight | ((timing.dimensionMsb & 0x0F) << 8);
	mode->horizontalMm = timing.dimensionWidth | ((timing.dimensionMsb & 0xF0) << 4);
}

void timing_to_mode(DisplayData *edid, DetailTiming timing, LilModeInfo *mode) {
	detail_timing_to_mode(timing, mode);

	if (edid->structRevision < 4 || !(edid->inputParameters & (1 << 7))
	    || (((edid->inputParameters >> 4) & 0x7) == 0)
	    || (((edid->inputParameters >> 4) & 0x7) == 7))
		mode->bpc = 5;
	else
		mode->bpc = 4 + 2 * ((edid->inputParameters >> 4) & 0x7);

	if (edid->structRevision >= 4 && (edid->inputParameters & 0x80) != 0) {
		uint32_t edid_bpp_val = (edid->inputParameters >> 4) & 7;
		uint32_t bpp = 0;

		switch (edid_bpp_val) {
			case 0: // undefined, as is common on HDMI sinks
				bpp = 24;
				break;
			case 1:
				bpp = 18;
				break;
			case 2:
				bpp = 24;
				break;
			case 3:
				bpp = 30;
				break;
			case 4:
				bpp = 36;
				break;
			case 5:
				bpp = 42;
				break;
			case 6:
				bpp = 48;
				break;
		}

		mode->bpp = bpp;
	} else {
		mode->bpp = 24;
	}
}

namespace {

static_assert(sizeof(DisplayData) == block_size);
static_assert(sizeof(DetailTiming) == 18);

// EDID sync polarity, as in LilModeInfo
constexpr int negative = 1;
constexpr int positive = 2;

// Whether a detailed timing is interlaced, in which case it only describes a field.
bool interlaced(const DetailTiming &timing) { return timing.features & 0x80; }

struct KnownMode {
	// The CTA-861 video identification code, or 0 if the mode has none.
	uint8_t vic;
	LilModeInfo mode;
};

constexpr KnownMode known_mode(
    uint8_t vic,
    Hertz<Prefix::Kilo> clock,
    int hactive,
    int hsync_start,
    int hsync_end,
    int htotal,
    int hpolarity,
    int vactive,
    int vsync_start,
    int vsync_end,
    int vtotal,
    int vpolarity
) {
	return {
	    .vic = vic,
	    .mode = {
	        .clock = clock.kHz(),
	        .vactive = vactive,
	        .vsyncStart = vsync_start,
	        .vsyncEnd = vsync_end,
	        .vtotal = vtotal,
	        .hactive = hactive,
	        .hsyncStart = hsync_start,
	        .hsyncEnd = hsync_end,
	        .htotal = htotal,
	        .bpc = 8,
	        .bpp = 24,
	        .hsyncPolarity = hpolarity,
	        .vsyncPolarity = vpolarity,
	        .horizontalMm = 0,
	        .verticalMm = 0,
	    },
	};
}

// 60 Hz modes of the VESA DMT, which standard and established timings refer to; the CTA-861 modes
// among them have the same timings. 1600x900 and 1920x1200 use reduced blanking, which digital
// sinks support.
constexpr KnownMode known_modes[] = {
    known_mode(1, 25'175_kHz, 640, 656, 752, 800, negative, 480, 490, 492, 525, negative),
    known_mode(0, 40'000_kHz, 800, 840, 968, 1056, positive, 600, 601, 605, 628, positive),
    known_mode(0, 65'000_kHz, 1024, 1048, 1184, 1344, negative, 768, 771, 777, 806, negative),
    known_mode(4, 74'250_kHz, 1280, 1390, 1430, 1650, positive, 720, 725, 730, 750, positive),
    known_mode(0, 83'500_kHz, 1280, 1352, 1480, 1680, negative, 800, 803, 809, 831, positive),
    known_mode(0, 108'000_kHz, 1280, 1328, 1440, 1688, positive, 1024, 1025, 1028, 1066, positive),
    known_mode(0, 106'500_kHz, 1440, 1520, 1672, 1904, negative, 900, 903, 909, 934, positive),
    known_mode(0, 108'000_kHz, 1600, 1624, 1704, 1800, positive, 900, 901, 904, 1000, positive),
    known_mode(0, 146'250_kHz, 1680, 1784, 1960, 2240, negative, 1050, 1053, 1059, 1089, positive),
    known_mode(16, 148'500_kHz, 1920, 2008, 2052, 2200, positive, 1080, 1084, 1089, 1125, positive),
    known_mode(0, 154'000_kHz, 1920, 1968, 2000, 2080, positive, 1200, 1203, 1209, 1235, negative),
};

const LilModeInfo *find_known_mode(int hactive, int vactive) {
	for (auto &known : known_modes) {
		if (known.mode.hactive == hactive && known.mode.vactive == vactive)
			return &known.mode;
	}
	return nullptr;
}

const LilModeInfo *find_known_mode(uint8_t vic) {
	for (auto &known : known_modes) {
		if (known.vic && known.vic == vic)
			return &known.mode;
	}
	return nullptr;
}

// Rounded to the nearest Hz.
Hertz<Prefix::None> refresh_rate(const LilModeInfo &mode) {
	uint64_t pixels = uint64_t(mode.htotal) * mode.vtotal;
	if (!pixels)
		return 0_Hz;
	uint64_t clock = Hertz<Prefix::Kilo>{mode.clock}.Hz<uint64_t>();
	return Hertz<Prefix::None, uint64_t>{(clock + pixels / 2) / pixels};
}

// The tags of the CTA-861 extension's data blocks.
constexpr uint8_t video_data_block = 2;
constexpr uint8_t vendor_data_block = 3;
// Its first byte is an extended tag.
constexpr uint8_t extended_data_block = 7;
constexpr uint8_t video_capability_extended_tag = 0;

// Calls fn with the tag and the data of each block of the extension's data block collection, which
// lies between its header and its detailed timings.
template <typename F>
void for_each_data_block(const uint8_t *cta, F fn) {
	size_t end = std::min<size_t>(cta[2], block_size);
	for (size_t off = 4; off < end;) {
		uint8_t tag = cta[off] >> 5;
		size_t len = cta[off] & 0x1F;
		fn(tag, std::span{cta + off + 1, std::min(len, block_size - off - 1)});
		off += 1 + len;
	}
}

struct ModeList {
	LilModeInfo *out;
	size_t max;
	Hertz<Prefix::Kilo> min_clock;
	Hertz<Prefix::Kilo> max_clock;
	size_t count = 0;

	bool full() const { return count == max; }

	// Adds the mode unless it is out of range or a mode of the same size and refresh rate was
	// added already.
	void add(const LilModeInfo &mode) {
		Hertz<Prefix::Kilo> clock{mode.clock};
		if (full() || clock < min_clock || clock > max_clock)
			return;
		for (size_t i = 0; i < count; i++) {
			if (out[i].hactive == mode.hactive && out[i].vactive == mode.vactive
			    && refresh_rate(out[i]) == refresh_rate(mode))
				return;
		}
		out[count++] = mode;
	}

	void add(const LilModeInfo *mode) {
		if (mode)
			add(*mode);
	}
};

} // namespace

CtaInfo parse_cta(const uint8_t *cta) {
	CtaInfo info;
	for_each_data_block(cta, [&](uint8_t tag, std::span<const uint8_t> data) {
		// HDMI Licensing's OUI, 00-0C-03, followed by at least the sink's physical address. Linux:
		// drm_edid.c, cea_db_is_hdmi_vsdb() and drm_parse_vcdb()
		if (tag == vendor_data_block && data.size() >= 5 && data[0] == 0x03 && data[1] == 0x0C
		    && data[2] == 0x00)
			info.hdmi = true;
		if (tag == extended_data_block && data.size() >= 2
		    && data[0] == video_capability_extended_tag)
			info.rgb_range_selectable = data[1] & (1 << 6);
	});
	return info;
}

uint8_t video_code(const LilModeInfo &mode) {
	for (const auto &known : known_modes) {
		const auto &m = known.mode;
		// Codes also cover the mode at 1000/1001 of its refresh rate, which rounds to the same one.
		if (known.vic && m.hactive == mode.hactive && m.hsyncStart == mode.hsyncStart
		    && m.hsyncEnd == mode.hsyncEnd && m.htotal == mode.htotal && m.vactive == mode.vactive
		    && m.vsyncStart == mode.vsyncStart && m.vsyncEnd == mode.vsyncEnd
		    && m.vtotal == mode.vtotal && m.hsyncPolarity == mode.hsyncPolarity
		    && m.vsyncPolarity == mode.vsyncPolarity && refresh_rate(m) == refresh_rate(mode))
			return known.vic;
	}
	return 0;
}

size_t collect_modes(
    DisplayData *edid,
    const uint8_t *cta,
    Hertz<Prefix::Kilo> min_clock,
    Hertz<Prefix::Kilo> max_clock,
    LilModeInfo *out,
    size_t max
) {
	ModeList list{.out = out, .max = max, .min_clock = min_clock, .max_clock = max_clock};

	// Detailed timings; descriptors with a pixel clock of 0 hold other data.
	for (auto &timing : edid->detailTimings) {
		if (!timing.pixelClock || interlaced(timing))
			continue;
		LilModeInfo mode = {};
		timing_to_mode(edid, timing, &mode);
		list.add(mode);
	}

	if (cta) {
		// Byte 2 is the offset of the detailed timings, which follow the data block collection.
		size_t dtd_offset = cta[2];
		if (dtd_offset >= 4) {
			for (size_t off = dtd_offset; off + sizeof(DetailTiming) < block_size;
			     off += sizeof(DetailTiming)) {
				DetailTiming timing;
				memcpy(&timing, cta + off, sizeof(timing));
				if (!timing.pixelClock)
					break;
				if (interlaced(timing))
					continue;
				LilModeInfo mode = {};
				timing_to_mode(edid, timing, &mode);
				list.add(mode);
			}
		}

		for_each_data_block(cta, [&](uint8_t tag, std::span<const uint8_t> data) {
			if (tag != video_data_block)
				return;
			// Short video descriptors
			for (uint8_t svd : data) {
				// VICs 1 to 64 use bit 7 to mark the sink's native modes.
				list.add(find_known_mode((svd & 0x7F) <= 64 ? svd & 0x7F : svd));
			}
		});
	}

	// Standard timings: (hactive / 8 - 31, aspect ratio and refresh rate - 60); 0x0101 is unused.
	for (auto &timing : edid->standardTimings) {
		if (timing.resolution <= 1 || (timing.frequency & 0x3F) != 0)
			continue; // unused, or not 60 Hz
		int hactive = (timing.resolution + 31) * 8;
		int vactive = 0;
		switch (timing.frequency >> 6) {
			case 0: // 16:10, or 1:1 before EDID 1.3
				vactive = edid->structRevision < 3 ? hactive : hactive * 10 / 16;
				break;
			case 1:
				vactive = hactive * 3 / 4;
				break;
			case 2:
				vactive = hactive * 4 / 5;
				break;
			case 3:
				vactive = hactive * 9 / 16;
				break;
		}
		list.add(find_known_mode(hactive, vactive));
	}

	// Established timings at 60 Hz
	if (edid->estTimings1 & (1 << 5))
		list.add(find_known_mode(640, 480));
	if (edid->estTimings1 & (1 << 0))
		list.add(find_known_mode(800, 600));
	if (edid->estTimings2 & (1 << 3))
		list.add(find_known_mode(1024, 768));

	return list.count;
}

} // namespace edid
