#pragma once

#include <lil/intel.h>
#include <stddef.h>
#include <stdint.h>

#include "src/units.hpp"

typedef struct EdidTiming {
	uint8_t resolution;
	uint8_t frequency;
} EdidTiming;

typedef struct DetailTiming {
	uint16_t pixelClock;
	uint8_t horzActive;
	uint8_t horzBlank;
	uint8_t horzActiveBlankMsb;
	uint8_t vertActive;
	uint8_t vertBlank;
	uint8_t vertActiveBlankMsb;
	uint8_t horzSyncOffset;
	uint8_t horzSyncPulse;
	uint8_t vertSync;
	uint8_t syncMsb;
	uint8_t dimensionWidth;
	uint8_t dimensionHeight;
	uint8_t dimensionMsb;
	uint8_t horzBorder;
	uint8_t vertBorder;
	uint8_t features;
} DetailTiming;

typedef struct DisplayData {
	uint8_t magic[8];
	uint16_t vendorId;
	uint16_t productId;
	uint32_t serialNumber;
	uint8_t manufactureWeek;
	uint8_t manufactureYear;
	uint8_t structVersion;
	uint8_t structRevision;
	uint8_t inputParameters;
	uint8_t screenWidth;
	uint8_t screenHeight;
	uint8_t gamma;
	uint8_t features;
	uint8_t colorCoordinates[10];
	uint8_t estTimings1;
	uint8_t estTimings2;
	uint8_t vendorTimings;
	EdidTiming standardTimings[8];
	DetailTiming detailTimings[4];
	uint8_t numExtensions;
	uint8_t checksum;
} DisplayData;

namespace edid {

// The size of an EDID block, and the tag of a CTA-861 extension block.
constexpr size_t block_size = 128;
constexpr uint8_t cta_extension_tag = 0x02;

// The timings, sync polarities and size of a detailed timing descriptor, which also describes the
// panel mode of the VBT. Leaves bpc and bpp alone, as they come from the rest of the EDID.
void detail_timing_to_mode(const DetailTiming &timing, LilModeInfo *mode);

void timing_to_mode(DisplayData *edid, DetailTiming timing, LilModeInfo *mode);

// Fills out with up to max modes whose pixel clock is within [min_clock, max_clock], in order
// of preference: the detailed timings of the base block, then those of the CTA-861 extension block
// cta (if not nullptr), then the modes of its short video descriptors and of the standard and
// established timings that lil knows the timings of. Returns the number of modes.
size_t collect_modes(
    DisplayData *edid,
    const uint8_t *cta,
    Hertz<Prefix::Kilo> min_clock,
    Hertz<Prefix::Kilo> max_clock,
    LilModeInfo *out,
    size_t max
);

// What the CTA-861 extension block says about the sink besides its modes.
struct CtaInfo {
	// Whether the sink takes HDMI signals; others only take DVI ones.
	bool hdmi = false;
	// Whether the sink follows the RGB quantization range that the source declares.
	bool rgb_range_selectable = false;
};

CtaInfo parse_cta(const uint8_t *cta);

// The CTA-861 video identification code of the mode, or 0 if lil knows none.
uint8_t video_code(const LilModeInfo &mode);

} // namespace edid
