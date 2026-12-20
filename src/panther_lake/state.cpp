#include <lil/imports.h>
#include <utility>

#include "regs/cpu_display.hpp"
#include "regs/mmio.hpp"
#include "regs/pch_display.hpp"
#include "src/gpu.hpp"
#include "src/panther_lake/ptl.hpp"

using namespace regs::cpu;
using namespace regs::pch;
using regs::get;
using regs::Transcoder;

namespace {

// Port A as TRANSCODER_DDI_FUNC_CTL selects it.
constexpr uint8_t trans_ddi_port_a = 1;

// The bits per color of TRANSCODER_DDI_FUNC_CTL and PIPE_MISC; 0 for reserved values.
uint8_t trans_ddi_bpc(TRANSCODER_DDI_FUNC_CTL::BitsPerColor bpc) {
	switch (bpc) {
		case TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Six:
			return 6;
		case TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Eight:
			return 8;
		case TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Ten:
			return 10;
		case TRANSCODER_DDI_FUNC_CTL::BitsPerColor::Twelve:
			return 12;
	}
	return 0;
}

uint8_t pipe_misc_bpc(PIPE_MISC::BitsPerColor bpc) {
	switch (bpc) {
		case PIPE_MISC::BitsPerColor::Six:
			return 6;
		case PIPE_MISC::BitsPerColor::Eight:
			return 8;
		case PIPE_MISC::BitsPerColor::Ten:
			return 10;
		case PIPE_MISC::BitsPerColor::Twelve:
			return 12;
	}
	return 0;
}

// lil's sync polarity of a positive pulse; 1 is negative, 0 unspecified.
constexpr int sync_positive = 2;

// Linux: intel_cdclk.c, intel_read_rawclk()
constexpr uint32_t rawclk_hz = 38'400'000;

// The backlight's PWM frequency if the VBT has none. Linux: intel_backlight.c, get_vbt_pwm_freq()
constexpr uint32_t default_pwm_hz = 200;

} // namespace

namespace ptl {

template <Generation G>
    requires GenIn<G, regs::PTL>
HwState read_hw_state(GpuImpl<G> *gpu) {
	auto mmio = gpu->mmio();
	HwState state;

	for (auto transcoder : regs::all<Transcoder, G>) {
		auto ctl = regs::read<TRANSCODER_DDI_FUNC_CTL>(mmio, transcoder);
		if (!get<TRANSCODER_DDI_FUNC_CTL::Enable>(ctl)
		    || get<TRANSCODER_DDI_FUNC_CTL::ModeSelect>(ctl) != TRANSCODER_DDI_FUNC_CTL::Mode::DpSst
		    || get<TRANSCODER_DDI_FUNC_CTL::Port>(ctl) != trans_ddi_port_a)
			continue;
		if (state.transcoder) {
			lil_log(
			    WARNING,
			    "ptl: transcoders %s and %s both drive port A\n",
			    regs::IndexValues<Transcoder>::values[std::to_underlying(*state.transcoder)].name,
			    regs::IndexValues<Transcoder>::values[std::to_underlying(transcoder)].name
			);
			continue;
		}

		state.transcoder = transcoder;
		state.bpc = trans_ddi_bpc(get<TRANSCODER_DDI_FUNC_CTL::Bpc>(ctl));
		state.hsync_high = get<TRANSCODER_DDI_FUNC_CTL::HsyncHigh>(ctl);
		state.vsync_high = get<TRANSCODER_DDI_FUNC_CTL::VsyncHigh>(ctl);
		state.lanes = get<TRANSCODER_DDI_FUNC_CTL::PortWidth>(ctl) + 1;
	}
	auto controller = gpu->backlight.controller;
	auto pwm_ctl = regs::read<BXT_BLC_PWM_CTL>(mmio, controller);
	state.backlight = {
	    .controller = controller,
	    .pwm_enabled = get<BXT_BLC_PWM_CTL::Enable>(pwm_ctl),
	    .polarity = get<BXT_BLC_PWM_CTL::Polarity>(pwm_ctl),
	    .period = get<BXT_BLC_PWM_FREQ::Period>(regs::read<BXT_BLC_PWM_FREQ>(mmio, controller)),
	    .enabled = get<PPS_CONTROL::BacklightEnable>(regs::read<PPS_CONTROL>(mmio, controller)),
	};
	state.backlight_duty =
	    get<BXT_BLC_PWM_DUTY::DutyCycle>(regs::read<BXT_BLC_PWM_DUTY>(mmio, controller));

	if (!state.transcoder)
		return state;

	auto transcoder = *state.transcoder;
	auto pipe = static_cast<regs::Pipe>(std::to_underlying(transcoder));

	state.transcoder_enabled =
	    get<TRANSCODER_CONF::Enable>(regs::read<TRANSCODER_CONF>(mmio, transcoder));

	auto htotal = regs::read<TRANSCODER_HTOTAL>(mmio, transcoder);
	auto hblank = regs::read<TRANSCODER_HBLANK>(mmio, transcoder);
	auto hsync = regs::read<TRANSCODER_HSYNC>(mmio, transcoder);
	auto vtotal = regs::read<TRANSCODER_VTOTAL>(mmio, transcoder);
	auto vblank = regs::read<TRANSCODER_VBLANK>(mmio, transcoder);
	auto vsync = regs::read<TRANSCODER_VSYNC>(mmio, transcoder);
	state.timings = {
	    .htotal = static_cast<uint16_t>(get<TRANSCODER_HTOTAL::Total>(htotal) + 1),
	    .hactive = static_cast<uint16_t>(get<TRANSCODER_HTOTAL::Active>(htotal) + 1),
	    .hblank_start = static_cast<uint16_t>(get<TRANSCODER_HBLANK::Start>(hblank) + 1),
	    .hblank_end = static_cast<uint16_t>(get<TRANSCODER_HBLANK::End>(hblank) + 1),
	    .hsync_start = static_cast<uint16_t>(get<TRANSCODER_HSYNC::Start>(hsync) + 1),
	    .hsync_end = static_cast<uint16_t>(get<TRANSCODER_HSYNC::End>(hsync) + 1),
	    .vtotal = static_cast<uint16_t>(get<TRANSCODER_VTOTAL::Total>(vtotal) + 1),
	    .vactive = static_cast<uint16_t>(get<TRANSCODER_VTOTAL::Active>(vtotal) + 1),
	    .vblank_end = static_cast<uint16_t>(get<TRANSCODER_VBLANK::End>(vblank) + 1),
	    .vsync_start = static_cast<uint16_t>(get<TRANSCODER_VSYNC::Start>(vsync) + 1),
	    .vsync_end = static_cast<uint16_t>(get<TRANSCODER_VSYNC::End>(vsync) + 1),
	};

	auto srcsz = regs::read<SRCSZ>(mmio, pipe);
	state.pipe_width = get<SRCSZ::Width>(srcsz) + 1;
	state.pipe_height = get<SRCSZ::Height>(srcsz) + 1;
	state.pipe_bpc = pipe_misc_bpc(get<PIPE_MISC::Bpc>(regs::read<PIPE_MISC>(mmio, pipe)));

	auto ctl = regs::read<PLANE_CTL>(mmio, pipe);
	auto pos = regs::read<PLANE_POS>(mmio, pipe);
	auto size = regs::read<PLANE_SIZE>(mmio, pipe);
	auto offset = regs::read<PRI_TILEOFF>(mmio, pipe);
	state.plane = {
	    .enabled = get<PLANE_CTL::Enable>(ctl),
	    .arb_slots = get<PLANE_CTL::ArbSlots>(ctl),
	    .format = get<PLANE_CTL::Format>(ctl),
	    .rgbx_order = get<PLANE_CTL::RgbxOrder>(ctl),
	    .tiling = get<PLANE_CTL::TiledSurface>(ctl),
	    .rotation = get<PLANE_CTL::Rotation>(ctl),
	    .width = static_cast<uint16_t>(get<PLANE_SIZE::Width>(size) + 1),
	    .height = static_cast<uint16_t>(get<PLANE_SIZE::Height>(size) + 1),
	    .x = get<PLANE_POS::X>(pos),
	    .y = get<PLANE_POS::Y>(pos),
	    .offset_x = get<PRI_TILEOFF::StartX>(offset),
	    .offset_y = get<PRI_TILEOFF::StartY>(offset),
	};
	state.plane_gamma_disabled =
	    get<PLANE_COLOR_CTL::PlaneGammaDisable>(regs::read<PLANE_COLOR_CTL>(mmio, pipe));
	// Linear surfaces count the stride in 64 bytes.
	state.plane_stride =
	    uint32_t{get<PRI_STRIDE::StrideUnits>(regs::read<PRI_STRIDE>(mmio, pipe))} * 64;
	state.plane_surface = get<PRI_SURF::BaseAddress>(regs::read<PRI_SURF>(mmio, pipe));

	return state;
}

template HwState read_hw_state(GpuImpl<Generation::PantherLake> *);

void log_hw_state(const HwState &state) {
	const auto &b = state.backlight;
	lil_log(
	    INFO,
	    "ptl: backlight controller %u: PWM %s%s, duty %u of %u, backlight %s\n",
	    static_cast<unsigned>(std::to_underlying(b.controller)),
	    b.pwm_enabled ? "enabled" : "disabled",
	    b.polarity ? " (inverted)" : "",
	    state.backlight_duty,
	    b.period,
	    b.enabled ? "enabled" : "disabled"
	);

	if (!state.transcoder) {
		lil_log(INFO, "ptl: no transcoder drives port A\n");
		return;
	}

	const auto &t = state.timings;
	lil_log(
	    INFO,
	    "ptl: transcoder %s (%s) drives port A over %u lanes at %u bpc (pipe %u bpc), "
	    "%s hsync, %s vsync\n",
	    regs::IndexValues<Transcoder>::values[std::to_underlying(*state.transcoder)].name,
	    state.transcoder_enabled ? "enabled" : "disabled",
	    state.lanes,
	    state.bpc,
	    state.pipe_bpc,
	    state.hsync_high ? "positive" : "negative",
	    state.vsync_high ? "positive" : "negative"
	);
	lil_log(
	    INFO,
	    "ptl: horizontal %u active, %u total, blank %u-%u, sync %u-%u\n",
	    t.hactive,
	    t.htotal,
	    t.hblank_start,
	    t.hblank_end,
	    t.hsync_start,
	    t.hsync_end
	);
	lil_log(
	    INFO,
	    "ptl: vertical %u active, %u total, blank until %u, sync %u-%u\n",
	    t.vactive,
	    t.vtotal,
	    t.vblank_end,
	    t.vsync_start,
	    t.vsync_end
	);
	lil_log(INFO, "ptl: pipe source %ux%u\n", state.pipe_width, state.pipe_height);

	const auto &p = state.plane;
	lil_log(
	    INFO,
	    "ptl: plane 1 %s, %u arbitration slots, format %#x%s, tiling %u, rotation %u, %ux%u at "
	    "%u,%u, offset %u,%u, plane gamma %s\n",
	    p.enabled ? "enabled" : "disabled",
	    p.arb_slots,
	    std::to_underlying(p.format),
	    p.rgbx_order ? " (RGBX order)" : "",
	    std::to_underlying(p.tiling),
	    p.rotation,
	    p.width,
	    p.height,
	    p.x,
	    p.y,
	    p.offset_x,
	    p.offset_y,
	    state.plane_gamma_disabled ? "disabled" : "enabled"
	);
	lil_log(
	    INFO,
	    "ptl: plane 1 surface at %#x, stride %u bytes\n",
	    state.plane_surface,
	    state.plane_stride
	);
}

template <Generation G>
    requires GenIn<G, regs::PTL>
std::expected<ModeConfig, LilError> compute_config(GpuImpl<G> *gpu, const LilModeInfo &mode) {
	auto fits = [](int value) { return value > 0 && value <= UINT16_MAX; };
	if (!fits(mode.hactive) || !fits(mode.htotal) || !fits(mode.hsyncStart) || !fits(mode.hsyncEnd)
	    || !fits(mode.vactive) || !fits(mode.vtotal) || !fits(mode.vsyncStart)
	    || !fits(mode.vsyncEnd))
		return std::unexpected(LIL_UNSUPPORTED);

	auto u16 = [](int value) { return static_cast<uint16_t>(value); };
	ModeConfig config;
	config.transcoder = Transcoder::A;
	// No borders: blanking spans everything past the active area.
	config.timings = {
	    .htotal = u16(mode.htotal),
	    .hactive = u16(mode.hactive),
	    .hblank_start = u16(mode.hactive),
	    .hblank_end = u16(mode.htotal),
	    .hsync_start = u16(mode.hsyncStart),
	    .hsync_end = u16(mode.hsyncEnd),
	    .vtotal = u16(mode.vtotal),
	    .vactive = u16(mode.vactive),
	    .vblank_end = u16(mode.vtotal),
	    .vsync_start = u16(mode.vsyncStart),
	    .vsync_end = u16(mode.vsyncEnd),
	};
	config.pipe_width = u16(mode.hactive);
	config.pipe_height = u16(mode.vactive);
	config.hsync_high = mode.hsyncPolarity == sync_positive;
	config.vsync_high = mode.vsyncPolarity == sync_positive;
	config.bpc = static_cast<uint8_t>(mode.bpc);
	config.plane = {
	    .enabled = true,
	    .arb_slots = 0,
	    .format = PLANE_CTL::PixelFormat::Xrgb8888,
	    .rgbx_order = false,
	    .tiling = PLANE_CTL::Tiling::Linear,
	    .rotation = 0,
	    .width = u16(mode.hactive),
	    .height = u16(mode.vactive),
	};

	// Keep the PWM's period and polarity as the firmware programmed them. Without a period, take
	// both from the VBT; Linux keeps the polarity even then. Linux: intel_backlight.c,
	// cnp_setup_backlight()
	const auto &vbt = gpu->backlight;
	if (vbt.display_pwm()) {
		const auto &boot = gpu->boot_state.backlight;
		uint32_t period = boot.period;
		bool polarity = boot.polarity;
		if (!period) {
			uint32_t pwm_hz = vbt.pwm_hz ? vbt.pwm_hz : default_pwm_hz;
			period = (rawclk_hz + pwm_hz / 2) / pwm_hz;
			polarity = vbt.active_low;
		}
		config.backlight = BacklightConfig{
		    .controller = vbt.controller,
		    .pwm_enabled = true,
		    .polarity = polarity,
		    .period = period,
		    .enabled = true,
		};
	}
	return config;
}

template std::expected<ModeConfig, LilError>
compute_config(GpuImpl<Generation::PantherLake> *, const LilModeInfo &);

bool verify(const ModeConfig &config, const HwState &state) {
	if (!state.transcoder) {
		lil_log(WARNING, "ptl: verify: no transcoder drives port A\n");
		return false;
	}

	bool same = true;
	auto check = [&](const char *name, unsigned computed, unsigned actual) {
		if (computed == actual)
			return;
		lil_log(WARNING, "ptl: verify: %s is %u instead of %u\n", name, actual, computed);
		same = false;
	};

	check(
	    "transcoder", std::to_underlying(config.transcoder), std::to_underlying(*state.transcoder)
	);
	check("transcoder enable", true, state.transcoder_enabled);

	const auto &c = config.timings;
	const auto &t = state.timings;
	check("htotal", c.htotal, t.htotal);
	check("hactive", c.hactive, t.hactive);
	check("hblank start", c.hblank_start, t.hblank_start);
	check("hblank end", c.hblank_end, t.hblank_end);
	check("hsync start", c.hsync_start, t.hsync_start);
	check("hsync end", c.hsync_end, t.hsync_end);
	check("vtotal", c.vtotal, t.vtotal);
	check("vactive", c.vactive, t.vactive);
	check("vblank end", c.vblank_end, t.vblank_end);
	check("vsync start", c.vsync_start, t.vsync_start);
	check("vsync end", c.vsync_end, t.vsync_end);
	check("pipe width", config.pipe_width, state.pipe_width);
	check("pipe height", config.pipe_height, state.pipe_height);
	check("hsync high", config.hsync_high, state.hsync_high);
	check("vsync high", config.vsync_high, state.vsync_high);
	check("port bpc", config.bpc, state.bpc);
	check("pipe bpc", config.bpc, state.pipe_bpc);

	const auto &cp = config.plane;
	const auto &sp = state.plane;
	check("plane enable", cp.enabled, sp.enabled);
	check("plane arbitration slots", cp.arb_slots, sp.arb_slots);
	check("plane format", std::to_underlying(cp.format), std::to_underlying(sp.format));
	check("plane RGBX order", cp.rgbx_order, sp.rgbx_order);
	check("plane tiling", std::to_underlying(cp.tiling), std::to_underlying(sp.tiling));
	check("plane rotation", cp.rotation, sp.rotation);
	check("plane width", cp.width, sp.width);
	check("plane height", cp.height, sp.height);
	check("plane x", cp.x, sp.x);
	check("plane y", cp.y, sp.y);
	check("plane offset x", cp.offset_x, sp.offset_x);
	check("plane offset y", cp.offset_y, sp.offset_y);

	if (config.backlight) {
		const auto &cb = *config.backlight;
		const auto &sb = state.backlight;
		check(
		    "backlight controller",
		    std::to_underlying(cb.controller),
		    std::to_underlying(sb.controller)
		);
		check("backlight PWM enable", cb.pwm_enabled, sb.pwm_enabled);
		check("backlight PWM polarity", cb.polarity, sb.polarity);
		check("backlight PWM period", cb.period, sb.period);
		check("backlight enable", cb.enabled, sb.enabled);
	}
	return same;
}

bool matches_unprogrammed_layers(const ModeConfig &config, const HwState &state) {
	return state.transcoder == config.transcoder && state.transcoder_enabled
	       && state.timings == config.timings && state.pipe_width == config.pipe_width
	       && state.pipe_height == config.pipe_height && state.hsync_high == config.hsync_high
	       && state.vsync_high == config.vsync_high && state.bpc == config.bpc
	       && state.pipe_bpc == config.bpc
	       && (!config.backlight || *config.backlight == state.backlight);
}

} // namespace ptl
