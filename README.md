# lil

`lil` is a library for modesetting Intel integrated GPUs.

## State

> **TL;DR: don't expect this to work yet, APIs are absolutely not stable yet**

Currently, `lil` is in active development. It might or might not work on your hardware, and hardware `lil` supports might not operate correctly in all cases. All APIs, public-facing or not, are not yet stable. They can and will change without notice, at least until we start tagging releases.

## Hardware support

| Family | Platform | Display version | VGA | LVDS | SDVO | eDP | DP | HDMI | DSI | Type-C |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **PCH split (ILK-style)** | Ironlake | 5 | 🔴 | 🔴 | 🔴 | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| | Sandy Bridge | 6 | 🔴 | ✅ | 🔴 | 🔴 | ✅ | ✅ | ➖ | ➖ |
| | Ivy Bridge | 7 | 🔴 | ✅ | 🔴 | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| **DDI (HSW-style)** | Haswell | 7 | 🔴¹ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| | Broadwell | 8 | 🔴¹ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| **Gen9 (SKL-style)** | Skylake | 9 | ➖ | ➖ | ➖ | ✅² | 🔴 | 🔴 | ➖ | ➖ |
| | Kaby Lake | 9 | ➖ | ➖ | ➖ | ✅ | 🔴 | 🔴 | ➖ | ➖ |
| | Coffee Lake | 9 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| | Comet Lake | 9 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| | Broxton / Apollo Lake | 9 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | 🔴 | ➖ |
| | Gemini Lake | 10 | ➖ | ➖ | ➖ | 🟡 | 🔴 | 🔴 | 🔴 | ➖ |
| **Gen11 (ICL-style)** | Ice Lake | 11 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | 🔴 | 🔴 |
| | Elkhart Lake / Jasper Lake | 11 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | 🔴 | ➖ |
| **Xe-LPD (TGL-style)** | Tiger Lake | 12 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | 🔴 | 🔴 |
| | Rocket Lake | 12 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| | DG1 | 12 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| | Alder Lake-S / Raptor Lake-S | 12 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| | Alder Lake-P / Raptor Lake-P | 13 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | 🔴 | 🔴 |
| | DG2 (Alchemist) | 13 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ➖ | ➖ |
| **CX0 PHY (MTL-style)** | Meteor Lake / Arrow Lake | 14 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ❔ | 🔴 |
| | Battlemage | 14 | ➖ | ➖ | ➖ | ❔ | 🔴 | 🔴 | ➖ | ➖ |
| | Lunar Lake | 20 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ❔ | 🔴 |
| | Panther Lake / Wildcat Lake | 30 | ➖ | ➖ | ➖ | 🔴 | 🔴 | 🔴 | ❔ | 🔴 |

✅ = supported by `lil`

🟡 = partially implemented in `lil`

🔴 = provided by the hardware but not yet implemented in `lil`

➖ = not provided by the hardware

❔ = hardware support unclear

1. Only with the desktop PCH (Lynx Point-H / Wildcat Point-H). The ULT/ULX parts have no analog output.
2. Expected to work, but untested.

Notes:

- DVI is not listed separately. Every HDMI-capable port can drive DVI, as can DP++ ports through a passive adapter.
- *Type-C* means native Type-C/Thunderbolt PHYs driven by the display engine. Older platforms can still have Type-C ports through external muxes or retimers, which look like plain DP to the driver.
- Within the Gen9 family, Broxton/Apollo Lake and Gemini Lake use their own DDI PHY and PLLs.
- Cannon Lake (display ver. 10) is omitted: it only ever shipped with graphics disabled.
