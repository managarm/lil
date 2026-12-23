#pragma once

// The AVI infoframe, which describes the picture to an HDMI sink, for RGB. Linux: drm_edid.c,
// drm_hdmi_avi_infoframe_from_display_mode() and drm_hdmi_avi_infoframe_quant_range()

#include <array>
#include <stddef.h>
#include <stdint.h>

namespace ptl::avi {

// The infoframe as TRANSCODER_DIP_AVI_DATA takes it.
using Infoframe = std::array<uint32_t, 8>;

// The part of the first dword that does not belong to the ECC of the header.
inline constexpr uint32_t dword0_mask = 0xFF'FFFF;

enum class PictureAspect : uint8_t {
	None = 0,
	FourToThree = 1,
	SixteenToNine = 2,
};

// Without full_range, the sink takes the default RGB quantization range of the mode.
constexpr Infoframe infoframe(uint8_t video_code, PictureAspect aspect, bool full_range) {
	// The type, version and payload length, a hole for the header's ECC, the checksum and the
	// payload.
	constexpr size_t checksum = 4;
	std::array<uint8_t, 4 * std::tuple_size_v<Infoframe>> bytes{0x82, 0x02, 0x0D};
	uint8_t *payload = &bytes[checksum + 1];
	// Underscanned RGB, with a valid active format.
	payload[0] = 0b10 | 1 << 4;
	// The active format is that of the picture.
	payload[1] = static_cast<uint8_t>(static_cast<unsigned>(aspect) << 4 | 0b1000);
	payload[2] = full_range ? 0b10 << 2 : 0;
	payload[3] = video_code;

	uint8_t sum = 0;
	for (uint8_t byte : bytes)
		sum += byte;
	bytes[checksum] = static_cast<uint8_t>(-sum);

	Infoframe dwords{};
	for (size_t i = 0; i < bytes.size(); i++)
		dwords[i / 4] |= uint32_t{bytes[i]} << (i % 4 * 8);
	return dwords;
}

// 1080p at 60 Hz
static_assert(
    infoframe(16, PictureAspect::SixteenToNine, false)
    == Infoframe{0x000D'0282, 0x0028'1225, 0x0000'0010}
);
static_assert(
    infoframe(16, PictureAspect::SixteenToNine, true)
    == Infoframe{0x000D'0282, 0x0828'121D, 0x0000'0010}
);

} // namespace ptl::avi
