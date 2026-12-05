#include <lil/imports.h>

#include "src/gtt.hpp"
#include "src/ivy_bridge/gtt.hpp"

// Flushes GTT updates so the display engine sees the new PTEs.
static void flush_gtt(LilGpu* gpu) {
    volatile uint32_t* gfx_flsh_cntl = (uint32_t*)(gpu->mmio_start + 0x101008);
    *gfx_flsh_cntl = 1;
    (void)*gfx_flsh_cntl;
}

void lil_ivb_vmem_clear(LilGpu* gpu) {
    for (size_t i = 0; i < (gpu->gtt_size >> 12); i++) {
        GTT32_ENTRY(gpu, i << 12) = 0;
    }
    flush_gtt(gpu);
}

void lil_ivb_vmem_map(LilGpu* gpu, uint64_t host, GpuAddr gpu_addr) {
    if ((host & ~0xFFFFFFFFFF) != 0)
        lil_panic("Ivy Bridge GPU only supports 40-bit host addresses");

    GTT32_ENTRY(gpu, gpu_addr) = host | (((host >> 32) & 0xFF) << 4) | GTT_IVB_CACHE_UNCACHED | GTT_PAGE_PRESENT;
    flush_gtt(gpu);
}
