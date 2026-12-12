#pragma once

#include <lil/intel.h>
#include <optional>

#include "regs/pch_display.hpp"
#include "src/base.hpp"
#include "src/dp-aux.hpp"

// DisplayPort on the digital ports B to D of the PCH.
namespace ivb::dp {

// Allocates the encoder of a DisplayPort connector on the port.
LilEncoder *create_encoder(regs::DigitalPort port);

// The AUX channel of the connector's port.
dp_aux::Channel aux_channel(Gpu *gpu, const LilConnector *connector);

// What the sink supports, from the start of its DPCD.
struct SinkCaps {
	uint8_t dpcd_rev;
	// The highest link rate as the symbol clock, limited to what the port supports.
	Hertz<Prefix::Kilo> link_clock;
	// The most lanes, limited to what the port supports.
	uint32_t lanes;
	bool enhanced_framing;
	// TRAINING_AUX_RD_INTERVAL, which sets the wait during channel equalization.
	uint8_t training_aux_rd_interval;
};

// Reads the sink's capabilities, and keeps the link limits in the connector's encoder.
LilError read_sink_caps(Gpu *gpu, const LilConnector *connector, SinkCaps *caps);

// The link limits that read_sink_caps() kept, as lowered by lower_link_limits(), or read them if
// there are none.
LilError sink_caps(Gpu *gpu, const LilConnector *connector, SinkCaps *caps);

// A link configuration: the symbol clock, the lane count and whether enhanced framing is used.
struct Link {
	Hertz<Prefix::Kilo> link_clock;
	uint32_t lanes;
	bool enhanced_framing;
};

// The slowest link within the sink's capabilities that carries pixel_clock at bpp, preferring the
// lower link rate as Linux does.
std::optional<Link>
choose_link(const SinkCaps &caps, Hertz<Prefix::Kilo> pixel_clock, uint32_t bpp);

// Lowers the kept link limits below a link that failed to train, as Linux does: first the link
// rate, then the lane count, with the link rate back at its highest. Returns false if there is no
// slower link. The limits hold until the connector is probed again.
bool lower_link_limits(Gpu *gpu, const LilConnector *connector, const Link &failed);

// Wakes the sink up to D0, or puts it into D3.
void set_sink_power(Gpu *gpu, const LilConnector *connector, bool on);

// Enables the port and trains the link, after which the port sends the pixels of its PCH
// transcoder. The port is left enabled if training fails.
template <Generation G>
LilError enable_port(GpuImpl<G> *gpu, LilConnector *connector, const Link &link);

// Sends the idle pattern and disables the port.
template <Generation G>
void disable_port(GpuImpl<G> *gpu, LilConnector *connector);

bool is_connected(Gpu *gpu, LilConnector *connector);
LilConnectorInfo get_connector_info(Gpu *gpu, LilConnector *connector);

} // namespace ivb::dp
