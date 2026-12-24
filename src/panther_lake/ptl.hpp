#pragma once

#include <array>
#include <expected>
#include <lil/imports.h>
#include <lil/intel.h>
#include <optional>
#include <span>
#include <stdint.h>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "regs/pica.hpp"
#include "src/base.hpp"
#include "src/dp-aux.hpp"
#include "src/dp-link-training.hpp"
#include "src/edid.hpp"
#include "src/panther_lake/gt.hpp"

namespace ptl {

// The port as TRANSCODER_DDI_FUNC_CTL selects it, and its PHY as TRANSCODER_CLK_SEL does. Linux:
// intel_ddi.c, intel_ddi_transcoder_func_reg_val_get() and intel_ddi_enable_transcoder_clock()
constexpr uint8_t trans_ddi_port(regs::Port port) { return port == regs::Port::A ? 1 : 4; }
constexpr uint8_t trans_clock_phy(regs::Port port) { return port == regs::Port::A ? 1 : 6; }

// The transcoder and pipe that lil drives the port from, as each connector has a CRTC of its own.
constexpr regs::Transcoder port_transcoder(regs::Port port) {
	return port == regs::Port::A ? regs::Transcoder::A : regs::Transcoder::B;
}

// The port of a connector: the eDP panel is on port A, HDMI on the first Type-C port.
constexpr regs::Port connector_port(const LilConnector &connector) {
	return connector.type == HDMI ? regs::Port::Tc1 : regs::Port::A;
}

// MAX_LINK_RATE and LINK_BW_SET count the link rate in 0.27 Gbps, i.e. the symbol clock in 27 MHz.
inline constexpr uint32_t link_bw_unit = 27'000;

// EDP_DPCD_REV of eDP 1.4, from which sinks list SUPPORTED_LINK_RATES. Linux: intel_dp.c,
// intel_edp_set_sink_rates()
inline constexpr uint8_t edp_rev_14 = 0x03;

// The timings of a transcoder, in pixels and lines (not minus 1).
struct Timings {
	uint16_t htotal = 0;
	uint16_t hactive = 0;
	uint16_t hblank_start = 0;
	uint16_t hblank_end = 0;
	uint16_t hsync_start = 0;
	uint16_t hsync_end = 0;
	uint16_t vtotal = 0;
	uint16_t vactive = 0;
	// Vertical blank starts TRANS_SET_CONTEXT_LATENCY lines after vactive.
	uint16_t vblank_end = 0;
	uint16_t vsync_start = 0;
	uint16_t vsync_end = 0;

	bool operator==(const Timings &) const = default;
};

// The primary plane (plane 1) of a pipe, without its surface.
struct PlaneConfig {
	bool enabled = false;
	uint8_t arb_slots = 0;
	regs::cpu::PLANE_CTL::PixelFormat format{};
	bool rgbx_order = false;
	regs::cpu::PLANE_CTL::Tiling tiling{};
	uint8_t rotation = 0;
	uint16_t width = 0;
	uint16_t height = 0;
	uint16_t x = 0;
	uint16_t y = 0;
	uint16_t offset_x = 0;
	uint16_t offset_y = 0;
};

// The backlight PWM of a panel controller.
struct BacklightConfig {
	regs::PanelController controller{};
	bool pwm_enabled = false;
	bool polarity = false;
	// In raw clock cycles.
	uint32_t period = 0;

	bool operator==(const BacklightConfig &) const = default;
};

// The delays of the eDP panel's power sequence, in units of 100 us.
struct PanelDelays {
	// T1 + T3, from powering the panel up to its AUX channel and link.
	uint16_t power_up = 0;
	// T8, from a valid picture to the backlight.
	uint16_t backlight_on = 0;
	// T9, from turning the backlight off to the end of the picture.
	uint16_t backlight_off = 0;
	// T10, from the end of the picture to powering the panel down.
	uint16_t power_down = 0;
	// T11 + T12, from powering the panel down to powering it up again.
	uint16_t power_cycle = 0;

	bool operator==(const PanelDelays &) const = default;
};

// The panel power sequencer of a panel controller.
struct PanelPowerConfig {
	regs::PanelController controller{};
	// Whether the panel has power, and whether the sequencer is to give it power.
	bool on = false;
	bool target_on = false;
	bool force_vdd = false;
	bool power_down_on_reset = false;
	// Lets the backlight turn on, whatever controls its brightness.
	bool backlight = false;
	// As the sequencer applies them.
	PanelDelays delays;

	bool operator==(const PanelPowerConfig &) const = default;
};

// The ratios of a transcoder's pixel stream to its DisplayPort link: data M/N is the share of the
// link's bandwidth that the pixel data takes, link M/N the ratio of the pixel clock to the link's
// symbol clock.
struct LinkMN {
	// The transfer unit size, in symbols.
	uint8_t tu = 0;
	uint32_t data_m = 0;
	uint32_t data_n = 0;
	uint32_t link_m = 0;
	uint32_t link_n = 0;

	bool operator==(const LinkMN &) const = default;
};

// The VRR timing generator of a transcoder, in lines (not minus 1). lil runs it at a fixed refresh
// rate, as Linux does on display 30.
struct VrrConfig {
	bool enabled = false;
	bool flipline_enabled = false;
	// Vertical blank starts this many lines before the end of the frame.
	uint16_t guardband = 0;
	uint32_t vmin = 0;
	uint32_t vmax = 0;
	uint32_t flipline = 0;
	bool push_enabled = false;
	bool push_psr_enabled = false;
	// The vertical sync pulse, in lines before the end of the frame.
	uint16_t vsync_start = 0;
	uint16_t vsync_end = 0;
	// The line before the end of the frame at which the adaptive sync SDP goes out.
	uint16_t sdp_line = 0;

	bool operator==(const VrrConfig &) const = default;
};

// The transcoder and pipe configuration beyond the timings: what layer 3 programs.
struct PipeConfig {
	// In lines.
	uint16_t set_context_latency = 0;
	uint8_t frame_start_delay = 0;
	uint8_t pixel_multiplier = 0;
	uint32_t min_hblank = 0;
	VrrConfig vrr;
	bool dithering = false;
	uint8_t dithering_type = 0;
	bool output_yuv = false;
	bool hdr_precision = false;
	bool pixel_rounding_truncate = false;
	bool fb_passthrough = false;
	bool alpha_bypass = false;
	bool pre_csc_gamma = false;
	bool post_csc_gamma = false;
	uint8_t gamma_mode = 0;
	bool csc = false;
	bool output_csc = false;

	bool operator==(const PipeConfig &) const = default;
};

// The watermark levels that the display engine has on PTL.
inline constexpr size_t num_wm_levels = 6;

// A watermark of a plane. Linux: skl_watermark.h, struct skl_wm_level
struct WmLevel {
	bool enabled = false;
	bool ignore_lines = false;
	bool auto_min_alloc = false;
	uint16_t blocks = 0;
	uint16_t lines = 0;

	bool operator==(const WmLevel &) const = default;
};

// A range of DBUF blocks, without its end.
struct DdbRange {
	uint16_t start = 0;
	uint16_t end = 0;

	uint16_t size() const { return end - start; }

	bool operator==(const DdbRange &) const = default;
};

// The watermarks and DBUF allocation of a plane or a cursor.
struct PlaneWm {
	std::array<WmLevel, num_wm_levels> levels{};
	WmLevel trans;
	WmLevel sagv;
	WmLevel sagv_trans;
	DdbRange ddb;
	// The blocks that the plane needs at least, without and with SAGV; 0 for cursors.
	uint16_t min_ddb = 0;
	uint16_t interim_ddb = 0;

	bool operator==(const PlaneWm &) const = default;
};

// The value of LNL_PKG_C_LATENCY's latency that leaves package C-states unrestricted.
inline constexpr uint16_t pkgc_latency_max = 0x1FFF;

// The watermarks of a pipe.
struct Watermarks {
	PlaneWm plane;
	PlaneWm cursor;
	// In units of 0.125 us.
	uint16_t linetime = 0;

	bool operator==(const Watermarks &) const = default;
};

// Registers that the C10 and the C20 PHY have on their message bus. Linux: intel_cx0_phy_regs.h
namespace cx0 {

// PHY_CX0_TX_CONTROL(tx, 2) of the port's transmitter ln, on the PHY lane ln / 2.
constexpr uint16_t tx_control2(unsigned ln) { return 0x400 + (ln % 2) * 0x200 + 2; }
inline constexpr uint8_t control2_disable_tx = 1 << 6;

// PHY_C10_VDR_CUSTOM_WIDTH and PHY_C20_VDR_CUSTOM_WIDTH, which is 0 for the 10-bit symbols of
// 8b/10b links.
inline constexpr uint16_t vdr_custom_width = 0xD02;
inline constexpr uint8_t custom_width_mask = 0b11;

// PHY_C10_VDR_OVRD: the override enables of the levels below, for TX1 and TX2 of a lane.
inline constexpr uint16_t vdr_ovrd = 0xD71;
inline constexpr uint8_t ovrd_tx1 = 1 << 0;
inline constexpr uint8_t ovrd_tx2 = 1 << 2;
inline constexpr uint8_t override_level_mask = 0b11'1111;

// PHY_CX0_VDROVRD_CTL: the pre-cursor (control 0), swing (1) and post-cursor (2) level of the
// port's transmitter ln, on the PHY lane ln / 2.
constexpr uint16_t vdr_override(unsigned ln, unsigned control) {
	return 0xD80 + ((ln / 2) ^ (ln % 2)) * 0x10 + control;
}

// The drive levels of a transmitter.
struct TxLevels {
	uint8_t vswing;
	uint8_t pre_cursor;
	uint8_t post_cursor;
};

} // namespace cx0

// Registers of the C10 PHY on its message bus. Linux: intel_cx0_phy_regs.h
namespace c10 {

// PHY_C10_VDR_CONTROL(1): message bus access to the PHY's other registers, and the update of
// their configuration.
inline constexpr uint16_t vdr_control1 = 0xC70;
inline constexpr uint8_t control_msgbus_access = 1 << 2;
inline constexpr uint8_t control_master_lane = 1 << 1;
inline constexpr uint8_t control_update_cfg = 1 << 0;
// PHY_C10_VDR_CMN(3) and PHY_C10_VDR_TX(1), whose bits 7:5 hold the transmitters' voltage boost
// and termination.
inline constexpr uint16_t vdr_cmn3 = 0xC23;
inline constexpr uint16_t vdr_tx1 = 0xC31;
inline constexpr unsigned level3_shift = 5;
inline constexpr uint8_t level3_mask = 0b111 << level3_shift;

// PHY_C10_VDR_PLL(0), PHY_C10_VDR_CMN(0) and PHY_C10_VDR_TX(0)
inline constexpr uint16_t vdr_pll0 = 0xC00;
inline constexpr uint16_t vdr_cmn0 = 0xC20;
inline constexpr uint16_t vdr_tx0 = 0xC30;

// The registers that set up the PHY's PLL.
struct Pll {
	uint8_t tx = 0;
	uint8_t cmn = 0;
	std::array<uint8_t, 20> pll{};

	bool operator==(const Pll &) const = default;
};

} // namespace c10

// Registers of the C20 PHY on its message bus. Linux: intel_cx0_phy_regs.h
namespace c20 {

// RAWLANEAONX_DIG_TX_MPLLB_CAL_DONE_BANK: SRAM words that mark PLL B's calibration as done.
inline constexpr uint16_t mpllb_cal_done_bank = 0x303D;
inline constexpr unsigned num_cal_done_banks = 4;

// The registers through which the PHY's SRAM is accessed, a 16-bit word at a time.
inline constexpr uint16_t sram_write_address_low = 0xC02;
inline constexpr uint16_t sram_write_address_high = 0xC03;
inline constexpr uint16_t sram_write_data_low = 0xC04;
inline constexpr uint16_t sram_write_data_high = 0xC05;
inline constexpr uint16_t sram_read_address_low = 0xC06;
inline constexpr uint16_t sram_read_address_high = 0xC07;
inline constexpr uint16_t sram_read_data_low = 0xC08;
inline constexpr uint16_t sram_read_data_high = 0xC09;

// PHY_C20_VDR_CUSTOM_SERDES_RATE: the protocol (HDMI FRL, DisplayPort) and the DisplayPort rate,
// all 0 for TMDS, and the context that the PHY uses, B if set.
inline constexpr uint16_t vdr_serdes_rate = 0xD00;
inline constexpr uint8_t serdes_rate_mask = 1 << 7 | 1 << 6 | 0b1111 << 1;
inline constexpr uint8_t serdes_context_b = 1 << 0;
// PHY_C20_VDR_HDMI_RATE, which is 0 for TMDS.
inline constexpr uint16_t vdr_hdmi_rate = 0xD01;
inline constexpr uint8_t hdmi_rate_mask = 0b11;

// The SRAM addresses of a context, i.e. of one of the two configurations that the PHY holds. Word i
// of a block lies at the block's address minus i.
struct Context {
	uint16_t tx;
	uint16_t cmn;
	uint16_t mpllb;
};
inline constexpr Context context_a{.tx = 0xCF2E, .cmn = 0xCDAA, .mpllb = 0xCB5A};
inline constexpr Context context_b{.tx = 0xCF2A, .cmn = 0xCDA5, .mpllb = 0xCB4E};

// The SRAM words that set up the PHY's PLL B, and the rate registers.
struct Pll {
	std::array<uint16_t, 3> tx{};
	std::array<uint16_t, 4> cmn{};
	std::array<uint16_t, 11> mpllb{};
	uint8_t custom_width = 0;
	uint8_t serdes_rate = 0;
	uint8_t hdmi_rate = 0;

	bool operator==(const Pll &) const = default;
};

} // namespace c20

// The transmitter settings of port A's C10 PHY.
struct PhyTx {
	uint8_t vboost = 0;
	uint8_t termctl = 0;
	// PHY_C10_VDR_OVRD of PHY lane 0.
	uint8_t overrides = 0;
	// The pre-cursor, swing and post-cursor levels of each of the port's transmitters.
	std::array<std::array<uint8_t, 3>, 4> levels{};
};

// A port's PLL and the power states of its PHY: what layer 6 programs. The masks have a bit per
// PHY lane, except for disabled_tx, which has one per transmitter of the port.
struct PllConfig {
	uint8_t pll_requests = 0;
	uint8_t pll_acks = 0;
	uint8_t refclk_requests = 0;
	uint8_t refclk_acks = 0;
	regs::pica::PORT_CLOCK_CTL::DdiClock ddi_clock{};
	bool forward_clock = false;
	bool lane1_clock = false;
	bool ssc = false;
	uint8_t ready_state = 0;
	uint8_t active_state = 0;
	uint8_t staggering_delay = 0;
	uint8_t disabled_tx = 0;
	// Has a value for port A, but is only read back while the PLL is requested.
	std::optional<c10::Pll> c10;
	// Likewise for port TC1.
	std::optional<c20::Pll> c20;

	bool operator==(const PllConfig &) const = default;
};

// What the display demands of the SoC's power management.
struct PmDemand {
	uint8_t voltage_index = 0;
	uint8_t pipes = 0;
	uint8_t phys = 0;
	uint8_t plls = 0;
	// In MHz.
	uint16_t cdclk = 0;
	uint16_t ddi_clock = 0;

	bool operator==(const PmDemand &) const = default;
};

// A link of port A.
struct Link {
	// The symbol clock in kHz.
	uint32_t rate = 0;
	uint8_t lanes = 0;
	uint8_t bpc = 0;
};

// A port's buffer: what layer 4 programs, along with TransportConfig.
struct BufferConfig {
	// DDI_BUF_CTL
	bool enabled = false;
	bool d2d = false;
	uint8_t lanes = 0;
	bool reversal = false;
	uint8_t data_width = 0;
	// PORT_BUF_CTL1
	uint8_t phy_lanes = 0;
	bool phy_reversal = false;
	uint8_t phy_data_width = 0;
	bool tbt_io = false;

	bool operator==(const BufferConfig &) const = default;
};

// The DisplayPort transport of a transcoder: DP_TP_CTL.
struct TransportConfig {
	bool enabled = false;
	bool mst = false;
	bool enhanced_framing = false;
	regs::cpu::DP_TP_CTL::Training training{};

	bool operator==(const TransportConfig &) const = default;
};

// The eDP panel's DisplayPort capabilities, which are read once, as the panel cannot change.
struct SinkCaps {
	uint8_t dpcd_rev = 0;
	uint8_t edp_rev = 0;
	// The fastest link rate of MAX_LINK_RATE, as the symbol clock in kHz.
	uint32_t max_rate = 0;
	uint8_t max_lanes = 0;
	bool enhanced_framing = false;
	bool tps3 = false;
	// Whether the sink takes a link with spread-spectrum clocking.
	bool ssc = false;
	uint8_t training_aux_rd_interval = 0;
	// The link rates that eDP 1.4 sinks list, as symbol clocks in kHz; LINK_RATE_SET selects one
	// of them by its index.
	std::array<uint32_t, 8> rates{};
	size_t num_rates = 0;
};

// A pipe's credits on the memory bus to its DBUF slices.
struct MbusCredits {
	uint8_t a = 0;
	uint8_t b = 0;
	uint8_t i = 0;
	bool regulate_b2b = false;
	uint8_t b2b_max = 0;
	uint8_t b2b_delay = 0;

	bool operator==(const MbusCredits &) const = default;
};

// The part of a ModeConfig that only the eDP panel has.
struct EdpConfig {
	// The sink's LINK_BW_SET, or 0 and its LINK_RATE_SET.
	uint8_t link_bw = 0;
	uint8_t rate_select = 0;
	LinkMN m_n;
	TransportConfig transport;
	PanelPowerConfig panel_power;
	// Without a value if the display engine's PWM does not drive the backlight.
	std::optional<BacklightConfig> backlight;
};

// The type of HDMI's signal and the packets that it carries: in a ModeConfig as computed, in a
// HwState as read back.
struct HdmiConfig {
	// Hdmi, or Dvi for sinks that only take DVI signals, which carry no packets.
	regs::cpu::TRANSCODER_DDI_FUNC_CTL::Mode mode{};
	bool gcp_enabled = false;
	// TRANSCODER_DIP_GCP, which is 0 for 8 bits per color.
	uint32_t gcp = 0;
	bool avi_enabled = false;
	// TRANSCODER_DIP_AVI_DATA
	std::array<uint32_t, 8> avi{};
	// Whether there are packets that lil does not send.
	bool other_packets = false;
};

// The display hardware's state that a CRTC's mode determines, as compute_config() computes it.
struct ModeConfig {
	regs::Port port{};
	// Also the index of the pipe.
	regs::Transcoder transcoder{};
	// The PHY that clocks the transcoder, as TRANSCODER_CLK_SEL selects it.
	uint8_t clock_phy = 0;
	Timings timings;
	uint16_t pipe_width = 0;
	uint16_t pipe_height = 0;
	bool hsync_high = false;
	bool vsync_high = false;
	uint8_t bpc = 0;
	// In kHz.
	uint32_t pixel_clock = 0;
	uint8_t lanes = 0;
	// The clock of the port's PHY in kHz: the symbol clock of a DisplayPort link, or HDMI's TMDS
	// character clock.
	uint32_t port_clock = 0;
	PllConfig pll;
	BufferConfig buffer;
	PipeConfig pipe;
	// Which the firmware has programmed.
	MbusCredits mbus;
	Watermarks wm;
	PlaneConfig plane;
	// Has a value for port A.
	std::optional<EdpConfig> edp;
	// Has a value for port TC1.
	std::optional<HdmiConfig> hdmi;
};

// The configurations of the active pipes, or nullptr.
using ActiveConfigs = std::array<const ModeConfig *, regs::index_count<regs::Pipe>>;

// What lil programs of the display as a whole, which the active pipes determine together.
struct DisplayConfig {
	PmDemand pm_demand;
	// The latency that package C-states may have, in us.
	uint16_t pkgc_latency = 0;
};

// What lil has programmed into a pipe.
struct PipeState {
	// The configuration of the CRTC that holds the pipe, while it is enabled.
	std::optional<ModeConfig> config;
	// Whether plane 1 is enabled, which takes a CRTC and a surface.
	bool plane_enabled = false;
	GpuAddr surface = 0;
	GpuAddr stride = 0;
};

// What is enabled of a port, by lil or by the firmware.
struct PortState {
	// Whether the display has the PHY of port TC1, or at least asks the Type-C subsystem for it.
	bool typec_connected = false;
	bool pll_enabled = false;
	// Whether the buffer is enabled, on port A together with the link.
	bool buffer_enabled = false;
	// The transcoder that drives the port, which is only valid while the buffer or the transcoder
	// is enabled. The firmware may have chosen another one than port_transcoder().
	regs::Transcoder transcoder{};
	// Whether the transcoder is enabled, together with its pipe.
	bool transcoder_enabled = false;
};

// The power that the pipes and ports have, which lil leaves as the firmware set it up.
struct PowerState {
	// Whether the power well of the Type-C ports is on, and that of their part of the PICA block.
	bool pg2 = false;
	bool tc_pica = false;
	// With a bit per pipe and per DBUF slice.
	uint8_t pipes = 0;
	uint8_t dbuf_slices = 0;
	// Whether a single pipe has all DBUF slices.
	bool mbus_joined = false;
};

// The state of the display as a whole, as read_display_state() reads it back.
struct DisplayState {
	PowerState power;
	// In kHz.
	uint32_t cdclk = 0;
	// The memory latency of each watermark level, in us, as the hardware reports it.
	std::array<uint16_t, num_wm_levels> wm_latency{};
	// In us.
	uint16_t sagv_block_time = 0;
	bool ipc_enabled = false;
	// The latency that package C-states may have, in us.
	uint16_t pkgc_latency = 0;
	PmDemand pm_demand;
	// The memory bandwidth or frequency that the firmware demands, which lil leaves as it is.
	uint16_t qgv_bandwidth = 0;
	uint8_t qgv_index = 0;
	// The transcoders that run without driving the eDP panel, with a bit per transcoder. In
	// boot_display, those that the firmware lit and that lil has not turned off.
	uint8_t other_transcoders = 0;
};

// Who has the PHY of port TC1, and the power of the Type-C subsystem.
struct TypecState {
	// Whether the display may take the PHY.
	bool ready = false;
	bool power_requested = false;
	bool powered = false;
	bool owned = false;
};

// The part of a HwState that only the eDP panel has.
struct EdpState {
	LinkMN m_n;
	TransportConfig transport;
	// Of the panel controller that the VBT selects for the eDP panel.
	PanelPowerConfig panel_power;
	BacklightConfig backlight;
	uint32_t backlight_duty = 0;
};

// The state of a port and of what drives it, as read_hw_state() reads it back.
struct HwState {
	regs::Port port{};
	// The transcoder that drives the port, on port A in DisplayPort SST mode. Without one, the
	// members that describe a transcoder, its pipe or that pipe's plane are 0, except for clock_phy
	// and those of edp, which describe port_transcoder() then.
	std::optional<regs::Transcoder> transcoder;
	bool transcoder_enabled = false;
	// The PHY that clocks the transcoder, as TRANSCODER_CLK_SEL selects it.
	uint8_t clock_phy = 0;
	Timings timings;
	uint16_t pipe_width = 0;
	uint16_t pipe_height = 0;
	bool hsync_high = false;
	bool vsync_high = false;
	// From TRANS_DDI_FUNC_CTL and PIPE_MISC.
	uint8_t bpc = 0;
	uint8_t pipe_bpc = 0;
	uint8_t lanes = 0;
	// The clock that the port's PHY is set up for, in kHz.
	uint32_t port_clock = 0;
	PllConfig pll;
	BufferConfig buffer;
	PipeConfig pipe;
	MbusCredits mbus;
	Watermarks wm;
	// The DBUF blocks of the transcoder's pipe: the union of its planes' allocations.
	DdbRange pipe_ddb;
	PlaneConfig plane;
	bool plane_gamma_disabled = false;
	// In bytes.
	uint32_t plane_stride = 0;
	GpuAddr plane_surface = 0;
	// Has a value for port A.
	std::optional<EdpState> edp;
	// Has a value for port TC1.
	std::optional<TypecState> typec;
	// Has a value for port TC1 if a transcoder drives it.
	std::optional<HdmiConfig> hdmi;
};

// The most modes that lil takes from a sink's EDID.
inline constexpr size_t max_edid_modes = 8;

// The bits per color of HDMI, which every sink takes.
inline constexpr uint8_t hdmi_bpc = 8;

// What the last probe of the HDMI connector found.
struct HdmiSink {
	bool hotplug_pin = false;
	bool hotplug_detection = false;
	bool connected = false;
	// The base block and the first extension block, or 0 where nothing was read.
	std::array<uint8_t, 2 * edid::block_size> edid_blocks{};
	edid::CtaInfo cta;
	std::array<LilModeInfo, max_edid_modes> modes{};
	size_t num_modes = 0;
};

// The eDP panel's backlight, as the VBT's backlight entry of the panel describes it. Linux:
// intel_bios.c, parse_lfp_backlight()
struct VbtBacklight {
	// The entry's type: 2 for a PWM.
	uint8_t type = 0;
	// How the backlight is controlled: 2 through the display engine's PWM, 5 through the eDP
	// panel's DPCD registers. Linux: intel_bios.h, enum intel_backlight_type
	uint8_t control_method = 0;
	regs::PanelController controller{};
	uint16_t pwm_hz = 0;
	bool active_low = false;
	// The initial level and the lowest one, of 255.
	uint16_t level = 0;
	uint16_t min_level = 0;

	// Whether the display engine's PWM drives the backlight.
	bool display_pwm() const { return type == 2 && control_method == 2; }
};

// The port of the eDP panel, as the VBT's child device describes it. Only port A is supported, the
// one port with a C10 PHY.
struct EdpPort {
	bool lane_reversal = false;
	// The lanes that are wired up, if the VBT says.
	std::optional<uint8_t> max_lanes;
	// The highest link rate as the symbol clock in kHz, or 0 if the VBT does not limit it.
	uint32_t max_rate = 0;
	// ChildDevice::EdpRejectedRates
	uint16_t rejected_rates = 0;
	// Whether the link may use spread-spectrum clocking.
	bool ssc = true;
};

// The port of the HDMI connector, as the VBT's child device describes it. Only TC1 is supported.
struct HdmiPort {
	bool lane_reversal = false;
	// The GMBUS pin pair of the sink's EDID.
	uint8_t ddc_pin = 0;
};

// The ports that the VBT describes and that lil supports.
struct VbtPorts {
	std::optional<EdpPort> edp;
	std::optional<HdmiPort> hdmi;
};

} // namespace ptl

template <Generation G>
    requires GenIn<G, regs::PTL>
struct GpuOps<G> : Gpu {
	using Gpu::Gpu;

	// Valid if the GPU has an eDP connector.
	ptl::EdpPort edp{};
	// Valid if the GPU has an eDP connector and dpcd_rev is not 0.
	ptl::SinkCaps edp_sink{};
	// The modes of the eDP panel's EDID, which are read once, as the panel cannot change. Linux:
	// intel_dp.c, intel_edp_init_connector()
	std::array<LilModeInfo, ptl::max_edid_modes> edp_modes{};
	size_t num_edp_modes = 0;
	vbt::Panel panel{};
	ptl::VbtBacklight backlight{};
	// The delays that lil keeps to, of which the sequencer only applies some.
	ptl::PanelDelays panel_delays{};
	// Whether the panel has power, which it has while a CRTC on it is enabled.
	bool panel_powered = false;
	// Whether the panel gets the fastest link instead of the slowest one that carries the mode.
	bool use_fastest_link = false;
	// Whether the backlight is on, which it is while a CRTC on the eDP panel is.
	bool backlight_enabled = false;

	// Valid if the GPU has an HDMI connector.
	ptl::HdmiPort hdmi{};
	// Without a value until the connector is probed.
	std::optional<ptl::HdmiSink> hdmi_sink;

	// The state that the firmware left the hardware in, boot_state that of port A.
	ptl::DisplayState boot_display{};
	ptl::HwState boot_state{};
	// The last PM demand that was submitted, at first by the firmware.
	ptl::PmDemand pm_demand{};

	std::array<ptl::PipeState, regs::all<regs::Pipe, G>.size()> pipes{};
	std::array<ptl::PortState, regs::all<regs::Port, G>.size()> ports{};

	ptl::gt::State gt;

	ptl::PortState &port_state(regs::Port port) { return ports[std::to_underlying(port)]; }

	void gtt_clear();
	void gtt_map(uint64_t host, GpuAddr gpu_addr, uint8_t pat_index);

	// Implements LilGpu::check_modeset().
	LilError check_crtc_modes(size_t count, LilCrtc *const *crtcs, const LilModeInfo *modes);
};

template <Generation G>
    requires GenIn<G, regs::PTL>
struct PlaneOps<G> : LilPlane {
	static std::span<uint32_t> formats();

	bool set_surface(GpuImpl<G> *gpu, GpuAddr address, GpuAddr line_stride);
	// Whether the plane has yet to latch the surface of the last set_surface().
	bool surface_pending(GpuImpl<G> *gpu);
};

template <Generation G>
    requires GenIn<G, regs::PTL>
struct CrtcOps<G> : LilCrtc {
	LilError modeset(GpuImpl<G> *gpu);
	void disable(GpuImpl<G> *gpu);
};

template <Generation G>
    requires GenIn<G, regs::PTL>
struct ConnectorOps<G> : LilConnector {
	bool connected(GpuImpl<G> *gpu);
	LilConnectorInfo info(GpuImpl<G> *gpu);
};

namespace ptl {

inline const char *port_name(regs::Port port) {
	return regs::IndexValues<regs::Port>::values[std::to_underlying(port)].name;
}

// Polls until done() holds, every 10 us; false on a timeout.
template <typename F>
bool wait_for(uint64_t timeout_us, F done) {
	for (uint64_t waited = 0; waited < timeout_us; waited += 10) {
		if (done())
			return true;
		lil_usleep(10);
	}
	return done();
}

// Sets up the message buses of the port's PHY for transactions.
template <Generation G>
    requires GenIn<G, regs::PTL>
void program_msgbus_timer(GpuImpl<G> *gpu, regs::Port port);

// A read, write or read-modify-write of a register of a lane of the port's PHY, tried three times.
template <Generation G>
    requires GenIn<G, regs::PTL>
std::expected<uint8_t, LilError>
phy_read(GpuImpl<G> *gpu, regs::Port port, regs::PhyLane lane, uint16_t address);

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError phy_write(
    GpuImpl<G> *gpu,
    regs::Port port,
    regs::PhyLane lane,
    uint16_t address,
    uint8_t data,
    bool committed
);

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError phy_modify(
    GpuImpl<G> *gpu,
    regs::Port port,
    regs::PhyLane lane,
    uint16_t address,
    uint8_t clear,
    uint8_t set,
    bool committed
);

// Accesses a word of the SRAM of the port's C20 PHY.
template <Generation G>
    requires GenIn<G, regs::PTL>
std::expected<uint16_t, LilError> c20_sram_read(GpuImpl<G> *gpu, regs::Port port, uint16_t address);

template <Generation G>
    requires GenIn<G, regs::PTL>
LilError c20_sram_write(GpuImpl<G> *gpu, regs::Port port, uint16_t address, uint16_t data);

// Changes the power state of both lanes of the port's PHY.
template <Generation G>
    requires GenIn<G, regs::PTL>
void change_phy_power(GpuImpl<G> *gpu, regs::Port port, uint8_t power_state);

// Sets up the message buses of the port's C10 PHY and opens the PHY's registers to them on both
// lanes.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError begin_phy_access(GpuImpl<G> *gpu, regs::Port port);

template <Generation G>
    requires GenIn<G, regs::PTL>
std::expected<PhyTx, LilError> read_phy_tx(GpuImpl<G> *gpu, regs::Port port);

void log_phy_tx(const PhyTx &tx);

// Programs the transmitters of the link's lanes for the levels of link training.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError
set_signal_levels(GpuImpl<G> *gpu, regs::Port port, uint8_t lanes, dp_training::Drive drive);

// Programs the transmitters of the port's C20 PHY for TMDS.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError set_hdmi_signal_levels(GpuImpl<G> *gpu, regs::Port port, uint8_t lanes);

template <Generation G>
    requires GenIn<G, regs::PTL>
PllConfig read_pll(GpuImpl<G> *gpu, regs::Port port);

void log_pll(regs::Port port, const PllConfig &pll);

// The PLL's configuration for a link of rate kHz as select_link() returns it.
PllConfig compute_edp_pll(uint32_t rate, uint8_t lanes, bool reversal, bool ssc);

// The PLL's configuration for a TMDS clock of rate kHz.
PllConfig compute_hdmi_pll(uint32_t rate, bool reversal);

// Logs every field in which state differs from config; true if there is none.
bool verify_pll(const PllConfig &config, const PllConfig &state);

// Brings the port's PHY out of reset and starts its PLL for a link of rate kHz.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError enable_pll(GpuImpl<G> *gpu, regs::Port port, const PllConfig &config, uint32_t rate);

// Stops the PLL of the port, which is disabled, and powers its PHY down.
template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_pll(GpuImpl<G> *gpu, regs::Port port);

template <Generation G>
    requires GenIn<G, regs::PTL>
TypecState read_typec(regs::Mmio<G> mmio);

void log_typec(const TypecState &state);

// Logs what a connected PHY lacks; true if there is nothing.
bool verify_typec(const TypecState &state);

// Takes the PHY of port TC1 from the Type-C subsystem.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError connect_typec(GpuImpl<G> *gpu);

// Gives the PHY of port TC1 back, whose PLL is off.
template <Generation G>
    requires GenIn<G, regs::PTL>
void disconnect_typec(GpuImpl<G> *gpu);

// The slowest or fastest link that carries pixel_clock kHz at up to max_bpc bits per color, which
// are lowered down to 6 before giving up; std::nullopt if there is none.
std::optional<Link> select_link(
    const EdpPort &port, const SinkCaps &sink, uint32_t pixel_clock, uint8_t max_bpc, bool fastest
);

// Reads what the display demands of the SoC's power management into state.
template <Generation G>
    requires GenIn<G, regs::PTL>
void read_pm_demand(regs::Mmio<G> mmio, DisplayState &state);

// The demand of the active pipes. If the firmware left other transcoders running, as boot has them,
// it does not fall below the firmware's demand.
PmDemand compute_pm_demand(const DisplayState &boot, const ActiveConfigs &active);

// The demand that meets both.
PmDemand max_pm_demand(const PmDemand &a, const PmDemand &b);

// Submits demand to the SoC's power management, unless it is the last one, and waits until it is
// met.
template <Generation G>
    requires GenIn<G, regs::PTL>
void request_pm_demand(GpuImpl<G> *gpu, const PmDemand &demand);

// Reads the eDP panel's capabilities; std::nullopt if it does not answer.
template <Generation G>
    requires GenIn<G, regs::PTL>
std::optional<SinkCaps> read_sink_caps(GpuImpl<G> *gpu);

void log_sink_caps(const SinkCaps &caps);

// Logs the link that the eDP panel was trained for and the panel's view of it.
template <Generation G>
    requires GenIn<G, regs::PTL>
void log_sink_link(GpuImpl<G> *gpu);

VbtPorts vbt_ports(const vbt::Bdb &bdb);

// The highest link rate of the panel as the symbol clock in kHz, or 0 if the VBT does not limit it.
uint32_t vbt_panel_max_rate(const vbt::Bdb &bdb, vbt::Panel panel);

// Powers up the eDP panel's AUX channel, which stays on from then on.
template <Generation G>
    requires GenIn<G, regs::PTL>
void power_up_edp_aux(GpuImpl<G> *gpu);

// The eDP panel's AUX channel, once it is powered up.
template <Generation G>
    requires GenIn<G, regs::PTL>
dp_aux::Channel edp_aux();

template <Generation G>
    requires GenIn<G, regs::PTL>
PowerState read_power(regs::Mmio<G> mmio);

void log_power(const PowerState &power);

// What the port or the pipe that lil drives it from lacks, or nullptr.
const char *missing_power(const PowerState &power, regs::Port port);

template <Generation G>
    requires GenIn<G, regs::PTL>
DisplayState read_display_state(GpuImpl<G> *gpu);

void log_display_state(const DisplayState &state);

template <Generation G>
    requires GenIn<G, regs::PTL>
HwState read_hw_state(GpuImpl<G> *gpu, regs::Port port);

void log_hw_state(const HwState &state);

// Reads the watermarks and DBUF allocations of the pipe's plane 1 and cursor into state.wm, and the
// pipe's DBUF blocks into state.pipe_ddb.
template <Generation G>
    requires GenIn<G, regs::PTL>
void read_watermarks(regs::Mmio<G> mmio, regs::Pipe pipe, HwState &state);

void log_watermarks(const HwState &state);

// Programs the watermarks and DBUF allocations of the pipe's plane 1 and cursor.
template <Generation G>
    requires GenIn<G, regs::PTL>
void write_watermarks(regs::Mmio<G> mmio, regs::Pipe pipe, const Watermarks &wm);

// Logs every watermark in which state differs from config; true if there is none.
bool verify_watermarks(const Watermarks &config, const Watermarks &state);

// The memory latency of each watermark level, adjusted as Linux does; 0 for unusable levels.
std::array<uint16_t, num_wm_levels> wm_latencies(const DisplayState &state);

// The watermarks of plane 1 and the cursor for config's timings and plane, within the DBUF blocks
// pipe_ddb; std::nullopt if plane 1 does not fit.
std::optional<Watermarks>
compute_watermarks(const ModeConfig &config, const DisplayState &display, DdbRange pipe_ddb);

// The latency that package C-states may have while a pipe with this line time, in units of
// 0.125 us, is active, or without an active pipe if it is 0.
uint16_t compute_pkgc_latency(const DisplayState &display, uint16_t linetime);

// The configuration of the port's CRTC for mode.
template <Generation G>
    requires GenIn<G, regs::PTL>
std::expected<ModeConfig, LilError>
compute_config(GpuImpl<G> *gpu, regs::Port port, const LilModeInfo &mode);

// The configurations of the pipes that lil runs.
template <Generation G>
    requires GenIn<G, regs::PTL>
ActiveConfigs active_configs(const GpuImpl<G> *gpu);

DisplayConfig compute_display_config(const DisplayState &boot, const ActiveConfigs &active);

// Logs every field in which the hardware's state differs from config; true if there is none.
bool verify(const ModeConfig &config, const HwState &state);
bool verify_display(const DisplayConfig &config, const DisplayState &state);

// Reads the state of the active pipe with config and of the display back, and verifies them.
template <Generation G>
    requires GenIn<G, regs::PTL>
void verify_modeset(GpuImpl<G> *gpu, const ModeConfig &config);

// Writes TRANS_DDI_FUNC_CTL for config, which enables the transcoder's DDI function if enable.
template <Generation G>
    requires GenIn<G, regs::PTL>
void write_ddi_func(regs::Mmio<G> mmio, const ModeConfig &config, bool enable);

// Brings up the link between the display and the port's PHY.
template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_d2d_link(GpuImpl<G> *gpu, regs::Port port);

// Enables the port's buffer, whose D2D link is up, and waits until its PHY is active.
template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_port_buffer(GpuImpl<G> *gpu, regs::Port port, const BufferConfig &config);

// Disables the port's buffer, waits until its PHY is idle and takes the D2D link down.
template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_port_buffer(GpuImpl<G> *gpu, regs::Port port);

// Enables port A for the transcoder of config and trains its link, whose PLL runs.
template <Generation G>
    requires GenIn<G, regs::PTL>
LilError enable_port(GpuImpl<G> *gpu, const ModeConfig &config);

// Disables port A, whose transcoder is disabled, and puts the eDP panel into its power-down state.
template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_port(GpuImpl<G> *gpu, regs::Transcoder transcoder);

// Connects the disabled transcoder of config to its port, whose PLL runs, and sets up its packets.
template <Generation G>
    requires GenIn<G, regs::PTL>
void prepare_hdmi_transcoder(GpuImpl<G> *gpu, const ModeConfig &config);

// Enables the HDMI port, whose transcoder runs.
template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_hdmi_port(GpuImpl<G> *gpu, const ModeConfig &config);

// Disables the HDMI port and undoes prepare_hdmi_transcoder() for the transcoder, which is
// disabled.
template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_hdmi_port(GpuImpl<G> *gpu, regs::Transcoder transcoder);

// Enables the transcoder and pipe of config, without planes, on port A's trained link or after
// prepare_hdmi_transcoder().
template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_pipe(GpuImpl<G> *gpu, const ModeConfig &config);

// Lets package C-states have the latency that the active pipes allow.
template <Generation G>
    requires GenIn<G, regs::PTL>
void write_pkgc_latency(GpuImpl<G> *gpu);

// Disables the transcoder and pipe, whose planes are already disabled, and deselects its port.
template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_pipe(GpuImpl<G> *gpu, regs::Transcoder transcoder);

// Enables plane 1 of the pipe, which takes effect at the next vertical blank.
template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_plane(
    GpuImpl<G> *gpu, regs::Pipe pipe, const PlaneConfig &plane, GpuAddr surface, GpuAddr stride
);

// Points the enabled plane 1 of the pipe at another surface from the next vertical blank on.
template <Generation G>
    requires GenIn<G, regs::PTL>
void flip_plane(GpuImpl<G> *gpu, regs::Pipe pipe, GpuAddr surface, GpuAddr stride);

// Starts the backlight's PWM at duty cycles of its period.
template <Generation G>
    requires GenIn<G, regs::PTL>
void enable_backlight_pwm(GpuImpl<G> *gpu, const BacklightConfig &config, uint32_t duty);

// Stops the backlight's PWM, after disable_panel_backlight().
template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_backlight_pwm(GpuImpl<G> *gpu, regs::PanelController controller);

// Disables plane 1 of the pipe and waits until it has stopped fetching.
template <Generation G>
    requires GenIn<G, regs::PTL>
void disable_plane(GpuImpl<G> *gpu, regs::Pipe pipe);

// Reads the modes of the eDP panel's EDID into out and returns their number; stores the EDID's PnP
// ID (vbt::LfpPanelData::pnp_id_size bytes) into pnp_id.
template <Generation G>
    requires GenIn<G, regs::PTL>
size_t read_edid_modes(GpuImpl<G> *gpu, LilModeInfo *out, size_t max, uint8_t *pnp_id);

// Reads the EDID of the HDMI connector's sink into gpu->hdmi_sink; false if there is no sink.
template <Generation G>
    requires GenIn<G, regs::PTL>
bool probe_hdmi(GpuImpl<G> *gpu, LilConnector *connector);

// Computes the signal for mode, whose pixel clock config has, and the packets for the sink.
LilError compute_hdmi_config(
    ModeConfig &config, const LilModeInfo &mode, const edid::CtaInfo &sink, bool reversal
);

template <Generation G>
    requires GenIn<G, regs::PTL>
HdmiConfig read_hdmi(regs::Mmio<G> mmio, regs::Transcoder transcoder);

void log_hdmi(const HdmiConfig &hdmi);

// Logs every field in which state differs from config; true if there is none.
bool verify_hdmi(const HdmiConfig &config, const HdmiConfig &state);

// The panel's backlight; its controller is fallback if the VBT does not select a valid one.
VbtBacklight vbt_backlight(const vbt::Bdb &bdb, vbt::Panel panel, regs::PanelController fallback);

// The delays of the VBT's eDP block, which are 0 without one.
PanelDelays vbt_panel_delays(const vbt::Bdb &bdb, vbt::Panel panel);

template <Generation G>
    requires GenIn<G, regs::PTL>
PanelPowerConfig read_panel_power(regs::Mmio<G> mmio, regs::PanelController controller);

// The controller whose sequencer the firmware uses for a panel, or the first one without any.
template <Generation G>
    requires GenIn<G, regs::PTL>
regs::PanelController active_panel_controller(regs::Mmio<G> mmio);

// The delays to keep to for a panel whose sequencer the firmware set up with boot.
PanelDelays compute_panel_delays(const PanelDelays &boot, const PanelDelays &vbt);

// The sequencer's configuration for a powered panel with the delays that lil keeps to.
PanelPowerConfig compute_panel_power(regs::PanelController controller, const PanelDelays &delays);

template <Generation G>
    requires GenIn<G, regs::PTL>
void write_panel_delays(GpuImpl<G> *gpu, const PanelPowerConfig &config);

// Powers the panel up, which has no power, and waits until its AUX channel can be used.
template <Generation G>
    requires GenIn<G, regs::PTL>
void power_up_panel(GpuImpl<G> *gpu, const PanelPowerConfig &config);

// Turns the backlight on, on_delay_us after the panel shows a picture.
template <Generation G>
    requires GenIn<G, regs::PTL>
void
enable_panel_backlight(GpuImpl<G> *gpu, regs::PanelController controller, uint32_t on_delay_us);

// Turns the backlight off and waits until the picture may go away, off_delay_us later.
template <Generation G>
    requires GenIn<G, regs::PTL>
void
disable_panel_backlight(GpuImpl<G> *gpu, regs::PanelController controller, uint32_t off_delay_us);

// Powers the panel down, whose port is disabled, and waits until its power is off. The next
// power_up_panel() waits for the rest of the power cycle.
template <Generation G>
    requires GenIn<G, regs::PTL>
void power_down_panel(GpuImpl<G> *gpu, regs::PanelController controller);

// Turns off what the firmware may have left enabled that lil does not program: PSR, FBC, the
// scalers, planes 2 to 5, the cursors and the display C-states.
template <Generation G>
    requires GenIn<G, regs::PTL>
void quiesce(GpuImpl<G> *gpu);

// Fails if the GPU's BARs or its VBT cannot be used.
template <Generation G>
    requires GenIn<G, regs::PTL>
bool init_gpu(GpuImpl<G> *gpu);

} // namespace ptl
