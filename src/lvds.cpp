#include "src/lvds.hpp"
#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/base.hpp"
#include "src/gmbus.hpp"

#include <lil/imports.h>

using regs::pch::LVDS_CTL;

namespace {

// Calls fn with the MMIO registers of the GPU, which is SNB or IVB.
template <typename Fn>
auto with_mmio(Gpu *gpu, Fn &&fn) {
	if (gpu->is(regs::SNB))
		return fn(regs::Mmio<regs::Generation::SandyBridge>{gpu->mmio_start});
	return fn(regs::Mmio<regs::Generation::IvyBridge>{gpu->mmio_start});
}

} // namespace

namespace lvds {

bool is_connected(Gpu *gpu, LilConnector *connector) {
	(void)connector;
	return with_mmio(gpu, [](auto mmio) {
		return regs::get<LVDS_CTL::PortDetected>(regs::read<LVDS_CTL>(mmio));
	});
}

LilConnectorInfo
get_connector_info(Gpu *gpu, LilConnector *connector, const std::optional<LilModeInfo> &vbt_mode) {
	LilConnectorInfo ret = {};
	auto info = reinterpret_cast<LilModeInfo *>(lil_malloc(sizeof(LilModeInfo) * 4));
	ret.num_modes = gmbus::get_mode_info(gpu, connector, info);
	if (!ret.num_modes && vbt_mode) {
		info[0] = *vbt_mode;
		ret.num_modes = 1;
	}
	ret.modes = info;
	return ret;
}

void set_state(Gpu *gpu, LilConnector *connector, uint32_t state) {
	(void)connector;
	with_mmio(gpu, [state]<regs::Generation G>(regs::Mmio<G> mmio) {
		regs::write<LVDS_CTL>(mmio, regs::Value<LVDS_CTL, G>{state});
	});
}

uint32_t get_state(Gpu *gpu, LilConnector *connector) {
	(void)connector;
	return with_mmio(gpu, [](auto mmio) { return regs::read<LVDS_CTL>(mmio).raw(); });
}

} // namespace lvds
