#include <lil/imports.h>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;
using regs::Cmtg;
using regs::get;
using regs::Transcoder;

namespace {

// Linux: intel_psr.c, intel_psr_wait_exit_locked()
constexpr uint64_t psr_exit_timeout_us = 2'000'000;

template <typename Index>
const char *name(Index index) {
	return regs::IndexValues<Index>::values[std::to_underlying(index)].name;
}

template <unsigned N, Generation G>
void disable_plane_n(regs::Mmio<G> mmio, regs::Pipe pipe) {
	if (!get<typename PLANE_CTL_N<N>::Enable>(regs::read<PLANE_CTL_N<N>>(mmio, pipe)))
		return;
	lil_log(INFO, "ptl: disabling plane %u of pipe %s\n", N, name(pipe));
	regs::write<PLANE_CTL_N<N>>(mmio, pipe, regs::Value<PLANE_CTL_N<N>, G>{});
	regs::write<PLANE_SURF_N<N>>(mmio, pipe, regs::Value<PLANE_SURF_N<N>, G>{});
}

template <unsigned N, Generation G>
void disable_scaler(regs::Mmio<G> mmio, regs::Pipe pipe) {
	if (!get<typename PS_CTRL<N>::Enable>(regs::read<PS_CTRL<N>>(mmio, pipe)))
		return;
	lil_log(INFO, "ptl: disabling scaler %u of pipe %s\n", N, name(pipe));
	regs::write<PS_CTRL<N>>(mmio, pipe, regs::Value<PS_CTRL<N>, G>{});
	regs::write<PS_WIN_SZ<N>>(mmio, pipe, regs::Value<PS_WIN_SZ<N>, G>{});
}

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
void quiesce(GpuImpl<G> *gpu) {
	auto mmio = gpu->mmio();

	// Without the DMC firmware, the display cannot leave DC5 and deeper states, which power down
	// the registers below, so they go first. Linux: intel_display_power_well.c,
	// gen9_set_dc_state()
	auto dc_state = regs::read<DC_STATE_EN>(mmio);
	if (get<DC_STATE_EN::Dc9>(dc_state) || get<DC_STATE_EN::UpTo>(dc_state)) {
		lil_log(INFO, "ptl: disabling display C-states (DC_STATE_EN %#x)\n", dc_state.raw());
		regs::modify<DC_STATE_EN>(mmio, DC_STATE_EN::Dc9{false}, DC_STATE_EN::UpTo{0});
	}

	// Linux disables them; lil does not yet, as transcoders that are their secondaries need more
	// than clearing the enable bit. Linux: intel_cmtg.c, intel_cmtg_disable_all()
	for (auto cmtg : regs::all<Cmtg, G>) {
		if (get<TRANS_CMTG_CTL::Enable>(regs::read<TRANS_CMTG_CTL>(mmio, cmtg)))
			lil_log(WARNING, "ptl: the firmware left CMTG %s enabled\n", name(cmtg));
	}

	// Linux: intel_psr.c, intel_psr_exit() and intel_psr_wait_exit_locked()
	for (auto transcoder : regs::all<Transcoder, G>) {
		bool psr2 = false;
		if (get<TRANSCODER_DP2_CTL::PanelReplayEnable>(
		        regs::read<TRANSCODER_DP2_CTL>(mmio, transcoder)
		    )) {
			lil_log(INFO, "ptl: disabling panel replay on transcoder %s\n", name(transcoder));
			regs::modify<TRANSCODER_DP2_CTL>(
			    mmio, transcoder, TRANSCODER_DP2_CTL::PanelReplayEnable{false}
			);
			psr2 = true;
		}
		if (get<EDP_PSR2_CTL::Enable>(regs::read<EDP_PSR2_CTL>(mmio, transcoder))) {
			lil_log(INFO, "ptl: disabling PSR2 on transcoder %s\n", name(transcoder));
			regs::modify<EDP_PSR2_CTL>(mmio, transcoder, EDP_PSR2_CTL::Enable{false});
			psr2 = true;
		}
		if (psr2
		    && !regs::wait<EDP_PSR2_STATUS>(
		        mmio, transcoder, EDP_PSR2_STATUS::State{0}, psr_exit_timeout_us
		    ))
			lil_log(WARNING, "ptl: transcoder %s does not leave PSR2\n", name(transcoder));

		if (get<EDP_PSR_CTL::Enable>(regs::read<EDP_PSR_CTL>(mmio, transcoder))) {
			lil_log(INFO, "ptl: disabling PSR on transcoder %s\n", name(transcoder));
			regs::modify<EDP_PSR_CTL>(mmio, transcoder, EDP_PSR_CTL::Enable{false});
			if (!regs::wait<EDP_PSR_STATUS>(
			        mmio, transcoder, EDP_PSR_STATUS::State{0}, psr_exit_timeout_us
			    ))
				lil_log(WARNING, "ptl: transcoder %s does not leave PSR\n", name(transcoder));
		}
	}

	for (auto pipe : regs::all<regs::Pipe, G>) {
		if (get<DPFC_CONTROL::Enable>(regs::read<DPFC_CONTROL>(mmio, pipe))) {
			lil_log(INFO, "ptl: disabling frame buffer compression of pipe %s\n", name(pipe));
			regs::modify<DPFC_CONTROL>(mmio, pipe, DPFC_CONTROL::Enable{false});
		}

		disable_scaler<1>(mmio, pipe);
		disable_scaler<2>(mmio, pipe);

		disable_plane_n<2>(mmio, pipe);
		disable_plane_n<3>(mmio, pipe);
		disable_plane_n<4>(mmio, pipe);
		disable_plane_n<5>(mmio, pipe);

		auto cursor = regs::read<CUR_CTL>(mmio, pipe);
		if (get<CUR_CTL::ModeSelectHigh>(cursor) || get<CUR_CTL::ModeSelect>(cursor)) {
			lil_log(INFO, "ptl: disabling the cursor of pipe %s\n", name(pipe));
			regs::write<CUR_CTL>(mmio, pipe, regs::Value<CUR_CTL, G>{});
			regs::write<CUR_BASE>(mmio, pipe, regs::Value<CUR_BASE, G>{});
		}
	}
}

template void quiesce(GpuImpl<Generation::PantherLake> *);

} // namespace ptl
