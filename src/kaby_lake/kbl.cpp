#include <lil/imports.h>
#include <lil/intel.h>

#include <array>

#include "src/connector.hpp"
#include "src/debug.hpp"
#include "src/gpu.hpp"
#include "src/kaby_lake/cdclk.hpp"
#include "src/kaby_lake/dp.hpp"
#include "src/kaby_lake/edp.hpp"
#include "src/kaby_lake/hdmi.hpp"
#include "src/kaby_lake/kbl.hpp"
#include "src/kaby_lake/pci.hpp"
#include "src/kaby_lake/pcode.hpp"
#include "src/kaby_lake/setup.hpp"
#include "src/kaby_lake/transcoder.hpp"
#include "src/regs.hpp"
#include "src/vbt/blocks.hpp"
#include "src/vbt/vbt.hpp"

namespace {

void wm_latency_setup(Gpu *gpu) {
	uint32_t data0 = 0;
	uint32_t data1 = 0;
	uint32_t timeout = 100;
	if (kbl::pcode::rw(gpu, &data0, &data1, kbl::pcode::Mailbox::GEN9_READ_MEM_LATENCY, &timeout)) {
		gpu->mem_latency_first_set = data0;

		data0 = 1;
		data1 = 0;
		timeout = 100;

		if (kbl::pcode::rw(
		        gpu, &data0, &data1, kbl::pcode::Mailbox::GEN9_READ_MEM_LATENCY, &timeout
		    )) {
			gpu->mem_latency_second_set = data0;
		}
	}
}

void kbl_crtc_init(Gpu *gpu, LilCrtc *crtc) {
	enum LilPllId pll_id = INVALID_PLL;

	if (crtc->connector->type != EDP) {
		uint32_t pll_choice =
		    (REG(DPLL_CTRL2) & DPLL_CTRL2_DDI_CLOCK_SELECT_MASK(crtc->connector->ddi_id))
		    >> DPLL_CTRL2_DDI_CLOCK_SELECT_SHIFT(crtc->connector->ddi_id);

		switch (pll_choice) {
			case 0: {
				if (REG(LCPLL1_CTL) & (1 << 31))
					pll_id = LCPLL1;
				break;
			}
			case 1: {
				if (REG(LCPLL2_CTL) & (1 << 31))
					pll_id = LCPLL2;
				break;
			}
			case 2: {
				if (REG(WRPLL_CTL1) & (1 << 31))
					pll_id = WRPLL1;
				break;
			}
			case 3: {
				if (REG(WRPLL_CTL2) & (1 << 31))
					pll_id = WRPLL2;
				break;
			}
			default:
				lil_panic("unsound PLL choice");
		}
	}

	crtc->pll_id = pll_id;

	if (auto f = gpu->bdb->block<vbt::FixedSetMode>()) {
		/* TODO: handle the VBT bdb block for fixed mode set */
		lil_assert(!f->get<vbt::FixedSetMode::Enable>());
	}
}

} // namespace

namespace kbl {

template <Generation G>
    requires GenIn<G, regs::KBL | regs::GLK>
void init_gpu(GpuImpl<G> *gpu) {
	gpu->max_connectors = 4;
	gpu->connectors = Connector<G>::allocate(gpu->max_connectors);

	kbl::pci::detect(gpu);

	lil_log(VERBOSE, "\tGPU generation: %s\n", generation_name(gpu->generation()));

	switch (gpu->variant) {
		case H: {
			lil_log(VERBOSE, "\tGPU variant: H\n");
			break;
		}
		case ULT: {
			lil_log(VERBOSE, "\tGPU variant: ULT\n");
			break;
		}
		case ULX: {
			lil_log(VERBOSE, "\tGPU variant: ULX\n");
			break;
		}
	}

	kbl::setup::setup(gpu);
	kbl::setup::initialize_display(gpu);

	kbl::setup::hotplug_enable(gpu);
	kbl::setup::psr_disable(gpu);

	/* TODO: on cold boot, perform the display init sequence */
	std::array transcoders = {TRANSCODER_A, TRANSCODER_B, TRANSCODER_C, TRANSCODER_EDP};

	// Disable every transcoder, eDP's included
	for (auto transcoder : transcoders) {
		kbl::transcoder::disable(gpu, transcoder);
		kbl::transcoder::ddi_disable(gpu, transcoder);
		kbl::transcoder::clock_disable_by_id(gpu, transcoder);
	}

	if (gpu->is(regs::GLK)) {
		// GLK has no DPLL_CTRL1/2. The transcoders are off by now, so the DE PLL and CDCLK can
		// come up, and only then the DBUF
		kbl::cdclk::set_bxt_freq(gpu, 316800);
		if (!gpu->boot_cdclk_freq)
			gpu->boot_cdclk_freq = gpu->cdclk_freq;
		gpu->vco_8640 = false;

		REG(DBUF_CTL) |= DBUF_CTL_POWER_ENABLE;
		wait_for_bit_set(REG_PTR(DBUF_CTL), DBUF_CTL_POWER_STATE, 10, 2);
	} else {
		REG(DPLL_CTRL2) |= (1 << 16);

		if (gpu->is(regs::KBL | regs::CFL)) {
			/* Display WA #1142:kbl,cfl,cml */
			REG(CHICKEN_MISC2) = (REG(CHICKEN_MISC2) & ~CHICKEN_MISC2_KBL_ARB_FILL_SPARE_13)
			                     | CHICKEN_MISC2_KBL_ARB_FILL_SPARE_14;
			REG(CHICKEN_PAR1_1) |= CHICKEN_PAR1_1_KBL_ARB_FILL_SPARE_22;

			/* Display WA #0828:skl,bxt,kbl,cfl */
			REG(CHICKEN_PAR1_1) |= CHICKEN_PAR1_1_SKL_EDP_PSR_FIX_RDWRAP;

			REG(GEN8_CHICKEN_DCPR_1) |= GEN8_CHICKEN_DCPR_1_MASK_WAKEMEM;

			REG(DISP_ARB_CTL) |= DISP_ARB_CTL_FBC_MEMORY_WAKE;
		}

		uint8_t dpll0_link_rate = (REG(DPLL_CTRL1) & DPLL_CTRL1_LINK_RATE_MASK(0)) >> 1;
		gpu->vco_8640 = dpll0_link_rate == 4 || dpll0_link_rate == 5;
		gpu->boot_cdclk_freq = kbl::cdclk::dec_to_int(REG(SWF_6) & CDCLK_CTL_DECIMAL_MASK);
		gpu->cdclk_freq = kbl::cdclk::dec_to_int(REG(CDCLK_CTL) & CDCLK_CTL_DECIMAL_MASK);

		if (!gpu->boot_cdclk_freq)
			gpu->boot_cdclk_freq = gpu->cdclk_freq;
	}

	wm_latency_setup(gpu);

	vbt::setup_children(gpu);

	for (size_t i = 0; i < gpu->num_connectors; i++) {
		lil_log(INFO, "pre-enabling connector %lu\n", i);

		switch (gpu->connectors[i].type) {
			case EDP: {
				if (!kbl::edp::pre_enable(gpu, &gpu->connectors[i]))
					lil_panic("eDP pre-enable failed");
				else if (restrictMultipleOutputs) {
					gpu->num_connectors = 1;
					gpu->connectors = &gpu->connectors[i];
				}
				break;
			}
			case DISPLAYPORT: {
				if (!kbl::dp::pre_enable(gpu, &gpu->connectors[i]))
					lil_log(INFO, "DP pre-enable for connector %lu failed\n", i);
				else if (restrictMultipleOutputs) {
					gpu->num_connectors = 1;
					gpu->connectors = &gpu->connectors[i];
				}
				break;
			}
			case HDMI: {
				if (!kbl::hdmi::pre_enable(gpu, &gpu->connectors[i]))
					lil_log(INFO, "HDMI pre-enable for connector %lu failed\n", i);
				else if (restrictMultipleOutputs) {
					gpu->num_connectors = 1;
					gpu->connectors = &gpu->connectors[i];
				}
				break;
			}
			default: {
				lil_log(WARNING, "unhandled pre-enable for type %u\n", gpu->connectors[i].type);
				break;
			}
		}
	}

	for (size_t i = 0; i < gpu->num_connectors; i++) {
		kbl_crtc_init(gpu, gpu->connectors[i].crtc);
	}
}

template void init_gpu(GpuImpl<Generation::KabyLake> *);
template void init_gpu(GpuImpl<Generation::GeminiLake> *);

} // namespace kbl
