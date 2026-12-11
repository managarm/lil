#include <array>
#include <lil/imports.h>
#include <lil/intel.h>

#include "regs/pch_display.hpp"
#include "src/connector.hpp"
#include "src/crtc.hpp"
#include "src/gpu.hpp"
#include "src/ivy_bridge/hdmi.hpp"
#include "src/ivy_bridge/ivb.hpp"
#include "src/lvds.hpp"

#include "src/pci.hpp"

#define PCI_MGGC0 0x50

static uint32_t get_gtt_size(Gpu *gpu) {
	uint16_t mggc0 = gpu->pci_read<uint16_t>(PCI_MGGC0);
	uint8_t size = ((mggc0 >> 8) & 0b11);
	if (size == 3)
		lil_panic("Reserved GTT Size");

	return size * 1024 * 1024;
}

PllLilLimits ivb_limits_single_lvds = {
    .dot = {.min = 25000, .max = 350000},
    .vco = {.min = 1760000, .max = 3510000},
    .n = {.min = 1, .max = 3},
    .m = {.min = 79, .max = 118},
    .m1 = {.min = 12, .max = 22},
    .m2 = {.min = 5, .max = 9},
    .p = {.min = 28, .max = 112},
    .p1 = {.min = 2, .max = 8},
    .p2 = {.dot_limit = 225000, .slow = 14, .fast = 14},
};

namespace ivb {

template <Generation G>
    requires GenIn<G, regs::SNB | regs::IVB>
void init_gpu(GpuImpl<G> *ret) {
	ret->gpio_start = 0xC0000;
	uintptr_t base = 0;
	uintptr_t len = 0;
	lil_get_bar(ret->dev, 0, &base, &len);
	ret->mmio_start = base;

	// the GTT follows the 2 MiB of registers in BAR 0
	ret->gtt_address = ret->mmio_start + 0x200000;
	ret->gtt_size = get_gtt_size(ret);

	base = 0;
	len = 0;
	lil_get_bar(ret->dev, 2, &base, &len);
	ret->vram = base;

	// The firmware records which ports have a display wired up at boot.
	auto mmio = ret->mmio();
	bool has_lvds = lvds::is_connected(ret, nullptr);
	std::array<regs::DigitalPort, regs::index_count<regs::DigitalPort>> hdmi_ports{};
	size_t num_hdmi = 0;
	for (auto port : regs::all<regs::DigitalPort, G>) {
		auto ctl = regs::read<regs::pch::HDMI_CTL>(mmio, port);
		if (regs::get<regs::pch::HDMI_CTL::PortDetected>(ctl))
			hdmi_ports[num_hdmi++] = port;
	}

	ret->num_connectors = has_lvds + num_hdmi;
	ret->connectors = Connector<G>::allocate(ret->num_connectors);

	uint32_t i = 0;
	if (has_lvds) {
		auto &con = ret->connectors[i];
		con.id = i++;
		con.type = LVDS;
		con.limits = ivb_limits_single_lvds;
		con.on_pch = true;
		con.crtc = Crtc<G>::create(&con, 0, TRANSCODER_A, false);
	}

	for (size_t j = 0; j < num_hdmi; j++) {
		auto &con = ret->connectors[i];
		con.id = i++;
		con.type = HDMI;
		con.on_pch = true;
		con.ddi_id = hdmi::ddi_id(hdmi_ports[j]);
		con.encoder = hdmi::create_encoder(hdmi_ports[j]);
		// TODO: allocate pipes on modeset. Until then, HDMI uses pipe B to leave LVDS on pipe A
		// alone.
		con.crtc = Crtc<G>::create(&con, 1, TRANSCODER_B, false);
	}

	init_display(ret);
}

template void init_gpu(GpuImpl<Generation::SandyBridge> *);
template void init_gpu(GpuImpl<Generation::IvyBridge> *);

} // namespace ivb
