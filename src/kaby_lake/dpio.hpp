#pragma once

#include <lil/intel.h>
#include <stdint.h>

struct Gpu;

namespace kbl::dpio {

// The connector's port PLL, for a port clock in kHz (a DP link rate, or the HDMI pixel clock)
void port_pll_enable(Gpu *gpu, LilCrtc *crtc, uint32_t port_clock_khz);
void port_pll_disable(Gpu *gpu, LilCrtc *crtc);

// Power the connector's PHY, copy the RCOMP calibration into it and enable its DDI IO and AUX power
// wells
LilError phy_power_enable(Gpu *gpu, LilConnector *con);

// Program the TX signal levels of a DP/eDP (from the voltage swing and pre-emphasis) or HDMI (from
// the VBT level shift) connector
void set_dp_signal_levels(Gpu *gpu, LilConnector *con, uint8_t vswing, uint8_t preemph);
void set_hdmi_signal_levels(Gpu *gpu, LilConnector *con);

} // namespace kbl::dpio
