#pragma once

#include <lil/intel.h>

struct Gpu;

namespace kbl::pcode {

enum class Mailbox : uint32_t {
	GEN9_READ_MEM_LATENCY = 0x6,
	SKL_CDCLK_CONTROL = 0x7,
	HSW_PCODE_DE_WRITE_FREQ_REQ = 0x17,
#define SKL_CDCLK_PREPARE_FOR_CHANGE 0x3
#define SKL_CDCLK_READY_FOR_CHANGE 0x1
};

bool rw(Gpu *gpu, uint32_t *data0, uint32_t *data1, Mailbox mbox, uint32_t *timeout);

} // namespace kbl::pcode
