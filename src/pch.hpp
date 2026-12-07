#pragma once

#include <lil/intel.h>

struct Gpu;

enum LilPchGen {
	INVALID_PCH_GEN,
	NO_PCH,
	WPT,
	LPT,
	LPT_LP,
	SPT,
	SPT_LP,
	KBP,
};

namespace pch {

void get_gen(Gpu *gpu);

} // namespace pch
