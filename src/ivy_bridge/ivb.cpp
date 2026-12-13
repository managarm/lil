#include <array>
#include <lil/imports.h>
#include <lil/intel.h>

#include "regs/pch_display.hpp"
#include "src/connector.hpp"
#include "src/crtc.hpp"
#include "src/gpu.hpp"
#include "src/ivy_bridge/digital-port.hpp"
#include "src/ivy_bridge/dp.hpp"
#include "src/ivy_bridge/hdmi.hpp"
#include "src/ivy_bridge/ivb.hpp"
#include "src/lvds.hpp"
#include "src/vbt/bdb.hpp"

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

// Two channels halve the clock of each, which p2 = 7 gives.
PllLilLimits ivb_limits_dual_lvds = {
    .dot = {.min = 25000, .max = 350000},
    .vco = {.min = 1760000, .max = 3510000},
    .n = {.min = 1, .max = 3},
    .m = {.min = 79, .max = 127},
    .m1 = {.min = 12, .max = 22},
    .m2 = {.min = 5, .max = 9},
    .p = {.min = 14, .max = 56},
    .p1 = {.min = 2, .max = 8},
    .p2 = {.dot_limit = 225000, .slow = 7, .fast = 7},
};

// The PCH DPLL in non-LVDS mode, up to the 225 MHz that HDMI supports.
//
// SNB: IHD-OS-V3 Pt3-05 11, 2.3 Display Clock Control Registers, pp. 32-33
PllLilLimits ivb_limits_hdmi = {
    .dot = {.min = 25000, .max = 225000},
    .vco = {.min = 1760000, .max = 3510000},
    .n = {.min = 1, .max = 6},
    .m = {.min = 79, .max = 127},
    .m1 = {.min = 12, .max = 22},
    .m2 = {.min = 5, .max = 9},
    .p = {.min = 5, .max = 80},
    .p1 = {.min = 1, .max = 8},
    .p2 = {.dot_limit = 225000, .slow = 10, .fast = 5},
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

	// The port straps record which ports have a display wired up at boot. HDMI_CTL and DP_CTL read
	// the same detect pin of a digital port, which carries either HDMI or DisplayPort; the VBT's
	// child devices say which. A port that the VBT does not describe gets a connector of both
	// types.
	auto mmio = ret->mmio();
	const vbt::Bdb *bdb = ret->bdb ? &*ret->bdb : nullptr;
	auto outputs = bdb ? ivb::vbt_outputs(*bdb) : std::nullopt;

	// The VBT also says whether a wired up LVDS panel is in use; one that the firmware lit is.
	auto lvds_ctl = regs::read<regs::pch::LVDS_CTL>(mmio);
	bool has_lvds =
	    lvds::is_connected(ret, nullptr)
	    && (!outputs || outputs->lvds || regs::get<regs::pch::LVDS_CTL::PortEnable>(lvds_ctl));
	if (has_lvds) {
		ret->lvds_panel = ivb::lvds_panel(lvds_ctl, bdb);
		lil_log(
		    INFO,
		    "ivb: LVDS panel with %s, %u bpc, %s reference\n",
		    ret->lvds_panel.dual_channel ? "two channels" : "one channel",
		    ret->lvds_panel.bpc,
		    ret->lvds_panel.ssc ? "SSC" : "non-spread"
		);
	}

	std::array<regs::DigitalPort, regs::index_count<regs::DigitalPort>> hdmi_ports{};
	std::array<regs::DigitalPort, regs::index_count<regs::DigitalPort>> dp_ports{};
	size_t num_hdmi = 0;
	size_t num_dp = 0;
	for (auto port : regs::all<regs::DigitalPort, G>) {
		auto signals = outputs ? outputs->ports[std::to_underlying(port)] : std::nullopt;
		auto hdmi_ctl = regs::read<regs::pch::HDMI_CTL>(mmio, port);
		if (regs::get<regs::pch::HDMI_CTL::PortDetected>(hdmi_ctl) && (!signals || signals->dvi))
			hdmi_ports[num_hdmi++] = port;
		auto dp_ctl = regs::read<regs::pch::DP_CTL>(mmio, port);
		if (regs::get<regs::pch::DP_CTL::PortDetected>(dp_ctl) && (!signals || signals->dp))
			dp_ports[num_dp++] = port;
	}

	ret->num_connectors = has_lvds + num_hdmi + num_dp;
	ret->connectors = Connector<G>::allocate(ret->num_connectors);

	// CRTCs get a pipe and transcoder on commit_modeset().
	uint32_t i = 0;
	if (has_lvds) {
		auto &con = ret->connectors[i];
		con.id = i++;
		con.type = LVDS;
		con.limits = ret->lvds_panel.dual_channel ? ivb_limits_dual_lvds : ivb_limits_single_lvds;
		con.on_pch = true;
		con.crtc = Crtc<G>::create(&con, no_pipe, INVALID_TRANSCODER, false);
	}

	for (size_t j = 0; j < num_hdmi; j++) {
		auto &con = ret->connectors[i];
		con.id = i++;
		con.type = HDMI;
		con.limits = ivb_limits_hdmi;
		con.on_pch = true;
		con.ddi_id = ivb::ddi_id(hdmi_ports[j]);
		con.encoder = hdmi::create_encoder(hdmi_ports[j]);
		con.crtc = Crtc<G>::create(&con, no_pipe, INVALID_TRANSCODER, false);
	}

	for (size_t j = 0; j < num_dp; j++) {
		auto &con = ret->connectors[i];
		con.id = i++;
		con.type = DISPLAYPORT;
		con.on_pch = true;
		con.ddi_id = ivb::ddi_id(dp_ports[j]);
		con.aux_ch = static_cast<LilAuxChannel>(AUX_CH_B + std::to_underlying(dp_ports[j]));
		con.encoder = dp::create_encoder(dp_ports[j]);
		con.crtc = Crtc<G>::create(&con, no_pipe, INVALID_TRANSCODER, false);
	}

	init_display(ret);
}

template void init_gpu(GpuImpl<Generation::SandyBridge> *);
template void init_gpu(GpuImpl<Generation::IvyBridge> *);

} // namespace ivb
