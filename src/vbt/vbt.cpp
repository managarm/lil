#include <lil/imports.h>
#include <lil/intel.h>
#include <lil/vbt.h>

#include "src/base.hpp"
#include "src/crtc.hpp"
#include "src/debug.hpp"
#include "src/kaby_lake/encoder.hpp"
#include "src/kaby_lake/hdmi.hpp"
#include "src/kaby_lake/kbl.hpp"
#include "src/pci.hpp"
#include "src/vbt/blocks.hpp"
#include "src/vbt/opregion.hpp"
#include "src/vbt/vbt.hpp"

//
// TODO: vbt parsing should be generation independent
//

const struct vbt_header *lil_vbt_locate(LilGpu *lil_gpu) {
	auto gpu = static_cast<Gpu *>(lil_gpu);

	auto asls_phys = gpu->pci_read<uint32_t>(PCI_ASLS);
	if (!asls_phys) {
		lil_panic("ACPI OpRegion not supported");
	}

	auto opregion = reinterpret_cast<struct opregion_header *>(lil_map(asls_phys, 0x2000));
	if (memcmp(opregion, OPREGION_SIGNATURE, 16)) {
		lil_panic("ACPI OpRegion signature mismatch");
	}

	lil_log(
	    VERBOSE,
	    "ACPI OpRegion %u.%u.%u\n",
	    opregion->over.major,
	    opregion->over.minor,
	    opregion->over.revision
	);
	opregion_asle *asle = nullptr;

	if (opregion->mbox & MBOX_ASLE)
		asle = reinterpret_cast<opregion_asle *>(uintptr_t(opregion) + OPREGION_ASLE_OFFSET);

	if (opregion->over.major >= 2 && asle && asle->rvda && asle->rvds) {
		uint64_t rvda = asle->rvda;
		lil_log(VERBOSE, "Raw RVDA in asle->rvda: 0x%lx\n", asle->rvda);

		// In OpRegion v2.1+, rvda was changed to a relative offset
		if (opregion->over.major > 2 || (opregion->over.major == 2 && opregion->over.minor >= 1)) {
			if (rvda < OPREGION_SIZE) {
				lil_log(WARNING, "VBT base shouldn't be within OpRegion, but it is!\n");
			}

			rvda += asls_phys;
		}

		lil_log(INFO, "VBT RVDA: 0x%lx\n", rvda);

		/* OpRegion 2.0: rvda is a physical address */
		void *vbt = lil_map(rvda, asle->rvds);

		const struct vbt_header *vbt_header = vbt_get_header(vbt, asle->rvds);
		if (!vbt_header) {
			lil_log(WARNING, "VBT header from ACPI OpRegion ASLE is invalid!\n");
			lil_unmap(vbt, asle->rvds);
		} else {
			return vbt_header;
		}
	}

	if (!(opregion->mbox & MBOX_VBT)) {
		lil_log(ERROR, "ACPI OpRegion does not support VBT mailbox when it should!\n");
		lil_panic("Invalid ACPI OpRegion");
	}

	size_t vbt_size = ((opregion->mbox & MBOX_ASLE_EXT) ? OPREGION_ASLE_EXT_OFFSET : OPREGION_SIZE)
	                  - OPREGION_VBT_OFFSET;
	void *vbt = lil_map(asls_phys + OPREGION_VBT_OFFSET, vbt_size);

	const struct vbt_header *vbt_header = vbt_get_header(vbt, vbt_size);

	if (!vbt_header) {
		lil_log(ERROR, "Reading VBT from ACPI OpRegion mailbox 4 failed!\n");
		lil_panic("No supported method to obtain VBT left");
	}

	return vbt_header;
}

namespace vbt {

bool parse(Gpu *gpu) {
	const struct vbt_header *header = lil_vbt_locate(gpu);
	if (!header) {
		lil_log(WARNING, "lil: no VBT found\n");
		return false;
	}
	lil_log(VERBOSE, "lil: VBT header addr 0x%lx\n", (uintptr_t)header);

	gpu->bdb = Bdb::parse(header);
	return gpu->bdb.has_value();
}

void init(Gpu *gpu) {
	if (!parse(gpu))
		lil_panic("no usable BDB in the VBT");

	if (!gpu->bdb->block<DriverFeatures>())
		lil_panic("BDB driver features not found");

	if (!gpu->bdb->block<GeneralDefinitions>())
		lil_panic("BDB general definitions not found");
}

namespace {

uint32_t handle_to_port(uint32_t handle) {
	switch (handle) {
		case 4:
			return 0;
		case 0x10:
			return 3;
		case 0x20:
			return 2;
		case 0x40:
			return 1;
		default: {
			lil_log(ERROR, "unexpected VBT child handle %#x\n", handle);
			lil_panic("unhandled VBT child handle");
		}
	}
}

enum LilAuxChannel parse_aux_channel(uint8_t aux_ch) {
	switch (aux_ch) {
		case 0x40:
			return AUX_CH_A;
		case 0x10:
			return AUX_CH_B;
		case 0x20:
			return AUX_CH_C;
		case 0x30:
			return AUX_CH_D;
		case 0x50:
			return AUX_CH_E;
		case 0x60:
			return AUX_CH_F;
		case 0x70:
			return AUX_CH_G;
		case 0x80:
			return AUX_CH_H;
		case 0x90:
			return AUX_CH_I;
		default: {
			lil_log(
			    WARNING,
			    "Unhandled VBT child AUX channel %#x; falling back to AUX channel A\n",
			    aux_ch
			);
			return AUX_CH_A;
		}
	}
}

LilCrtc *create_crtc(
    Gpu *gpu, LilConnector *con, uint32_t pipe_id, LilTranscoder transcoder, bool plane_enabled
) {
	if (gpu->is(regs::GLK))
		return Crtc<Generation::GeminiLake>::create(con, pipe_id, transcoder, plane_enabled);
	return Crtc<Generation::KabyLake>::create(con, pipe_id, transcoder, plane_enabled);
}

} // namespace

void setup_children(Gpu *gpu) {
	size_t con_id = 0;

	auto driver_features = gpu->bdb->block<DriverFeatures>();
	auto general_defs = gpu->bdb->block<GeneralDefinitions>();
	auto children = child_devices(*general_defs);

	if (driver_features->get<DriverFeatures::Lvds>() != DriverFeatures::LvdsConfig::None
	    && !skipEmbeddedDisplayPort) {
		lil_assert(children.size());
		auto dev = children[0];
		LilConnector *con = &gpu->connectors[0];

		lil_assert(
		    dev.get<ChildDevice::DeviceType>()
		    & (ChildDevice::TypeDisplayPortOutput | ChildDevice::TypeInternalConnector)
		);

		con->id = 0;
		con->type = EDP;
		con->on_pch = true;
		con->ddi_id = dvo_to_ddi(dev.get<ChildDevice::DvoPort>());
		lil_assert(con->ddi_id == 0 || con->ddi_id == 3);
		con->aux_ch = parse_aux_channel(dev.get<ChildDevice::AuxChannel>());

		con->encoder = reinterpret_cast<LilEncoder *>(lil_malloc(sizeof(LilEncoder)));

		con->crtc =
		    create_crtc(gpu, con, 0, (con->ddi_id == DDI_A) ? TRANSCODER_EDP : TRANSCODER_A, false);

		kbl::encoder::edp_init(gpu, con->encoder);

		con_id++;
	}

	for (size_t child = con_id; child < children.size(); child++) {
		auto dev = children[child];
		uint16_t device_type = dev.get<ChildDevice::DeviceType>();

		switch (device_type) {
			case 0: {
				continue;
			}
			case ChildDevice::TypeDp: {
				LilConnector *con = &gpu->connectors[con_id];

				con->id = handle_to_port(dev.get<ChildDevice::Handle>());
				con->type = DISPLAYPORT;
				con->ddi_id = dvo_to_ddi(dev.get<ChildDevice::DvoPort>());
				con->aux_ch = parse_aux_channel(dev.get<ChildDevice::AuxChannel>());

				con->encoder = reinterpret_cast<LilEncoder *>(lil_malloc(sizeof(LilEncoder)));

				// TODO(CLEAN):	not optimal
				// 				on gemini lake this seems to always be 0
				con->crtc = create_crtc(gpu, con, 0, TRANSCODER_A, true);

				kbl::encoder::dp_init(gpu, con->encoder, dev);

				con_id++;
				break;
			}

			case ChildDevice::TypeHdmi: {
				LilConnector *con = &gpu->connectors[con_id];

				con->id = handle_to_port(dev.get<ChildDevice::Handle>());
				con->type = HDMI;
				con->ddi_id = dvo_to_ddi(dev.get<ChildDevice::DvoPort>());
				con->aux_ch = parse_aux_channel(dev.get<ChildDevice::AuxChannel>());

				con->encoder = reinterpret_cast<LilEncoder *>(lil_malloc(sizeof(LilEncoder)));

				con->crtc = create_crtc(gpu, con, 1, TRANSCODER_B, true);

				kbl::encoder::hdmi_init(gpu, con->encoder, dev);

				con_id++;
				break;
			}

			case ChildDevice::TypeDpDualMode: {
				LilConnector *con = &gpu->connectors[con_id];

				con->id = handle_to_port(dev.get<ChildDevice::Handle>());
				// TODO: don't hardcode this to HDMI
				con->type = HDMI;
				con->ddi_id = dvo_to_ddi(dev.get<ChildDevice::DvoPort>());
				con->aux_ch = parse_aux_channel(dev.get<ChildDevice::AuxChannel>());

				con->encoder = reinterpret_cast<LilEncoder *>(lil_malloc(sizeof(LilEncoder)));

				con->crtc = create_crtc(gpu, con, 1, TRANSCODER_B, true);

				kbl::encoder::hdmi_init(gpu, con->encoder, dev);

				con_id++;
				break;
			}
			default: {
				lil_log(WARNING, "VBT: found unknown device type %#x\n", device_type);
				break;
			}
		}
	}

	gpu->num_connectors = con_id;
}

} // namespace vbt
