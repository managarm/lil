#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::transcoder {

/**
 * Return the base address for the given transcoder.
 *
 * This corresponds to the `TRANS_HTOTAL` register for the transcoder.
 */
uint32_t base(LilTranscoder id);

void enable(Gpu *gpu, LilCrtc *crtc);
void disable(Gpu *gpu, LilTranscoder transcoder);
void ddi_disable(Gpu *gpu, LilTranscoder transcoder);
void clock_disable(Gpu *gpu, LilCrtc *crtc);
void clock_disable_by_id(Gpu *gpu, LilTranscoder transcoder);
void configure_clock(Gpu *gpu, LilCrtc *crtc);
void timings_configure(Gpu *gpu, LilCrtc *crtc);
void bpp_set(Gpu *gpu, LilCrtc *crtc, uint8_t bpp);
void set_dp_msa_misc(Gpu *gpu, LilCrtc *crtc, uint8_t bpp);
void ddi_polarity_setup(Gpu *gpu, LilCrtc *crtc);
void ddi_setup(Gpu *gpu, LilCrtc *crtc, uint32_t lanes);
void configure_m_n(
    Gpu *gpu,
    LilCrtc *crtc,
    uint32_t pixel_clock,
    uint32_t link_rate,
    uint32_t max_lanes,
    uint32_t bits_per_pixel
);

} // namespace kbl::transcoder
