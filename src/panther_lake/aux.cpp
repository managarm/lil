#include <lil/imports.h>

#include "regs/mmio.hpp"
#include "regs/pica.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using regs::AuxChannel;
using regs::pica::DP_AUX_CH_CTL;

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void power_up_edp_aux(GpuImpl<G> *gpu) {
	regs::modify<DP_AUX_CH_CTL>(gpu->mmio(), AuxChannel::A, DP_AUX_CH_CTL::PowerRequest{true});
	lil_usleep(600);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
dp_aux::Channel edp_aux() {
	// 18 fast wake sync pulses (the hardware's default) and 32 others, with the power request
	// kept set. Linux: intel_dp_aux.c, skl_get_aux_send_ctl()
	auto bits = regs::Value<DP_AUX_CH_CTL, G>{}.set(
	    DP_AUX_CH_CTL::TimeoutTimer{DP_AUX_CH_CTL::Timeout::Max},
	    DP_AUX_CH_CTL::PowerRequest{true},
	    DP_AUX_CH_CTL::FastWakeSyncPulses{18 - 1},
	    DP_AUX_CH_CTL::SyncPulses{32 - 1}
	);
	return {
	    .ctl = DP_AUX_CH_CTL::addresses[std::to_underlying(AuxChannel::A)],
	    .ctl_bits = bits.raw(),
	};
}

template void power_up_edp_aux(GpuImpl<Generation::PantherLake> *);
template dp_aux::Channel edp_aux<Generation::PantherLake>();

} // namespace ptl
