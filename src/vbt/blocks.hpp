#pragma once

// Layouts of the BDB blocks that lil reads.
//
// Fields without a version exist on every version that lil supports (min_version and later).

#include <stddef.h>
#include <stdint.h>

#include <lil/imports.h>

#include "src/units.hpp"
#include "src/vbt/layout.hpp"

namespace vbt {

class Bdb;

using units::Hertz;
using units::Prefix;

#pragma mark - Block 1: general features

struct GeneralFeatures : Block<GeneralFeatures, BlockId::GeneralFeatures> {
	struct PanelFitting : Field<uint8_t, at(0).bits(1, 0)> {};
	struct Flexaim : Field<bool, at(0).bit(2)> {};
	struct MsgEnable : Field<bool, at(0).bit(3)> {};
	struct ClearScreen : Field<uint8_t, at(0).bits(6, 4)> {};
	struct ColorFlip : Field<bool, at(0).bit(7)> {};

	struct DownloadExtVbt : Field<bool, at(1).bit(0)> {};
	struct EnableSsc : Field<bool, at(1).bit(1)> {};
	struct SscFreq : Field<bool, at(1).bit(2)> {};
	struct EnableLfpOnOverride : Field<bool, at(1).bit(3)> {};
	struct DisableSscDdt : Field<bool, at(1).bit(4)> {};
	struct UnderscanVgaTimings : Field<bool, at(1).bit(5)> {};
	struct DisplayClockMode : Field<bool, at(1).bit(6)> {};
	struct VbiosHotplugSupport : Field<bool, at(1).bit(7)> {};

	struct DisableSmoothVision : Field<bool, at(2).bit(0)> {};
	struct SingleDvi : Field<bool, at(2).bit(1)> {};
	struct Rotate180 : Field<bool, at(2).bit(2).since(181)> {};
	struct FdiRxPolarityInverted : Field<bool, at(2).bit(3)> {};
	struct VbiosExtendedMode : Field<bool, at(2).bit(4).since(160)> {};
	struct CopyIlfpDtdToSdvoLvdsDtd : Field<bool, at(2).bit(5).since(160)> {};
	struct PanelBestFitTiming : Field<bool, at(2).bit(6).since(160)> {};
	struct IgnoreStrapState : Field<bool, at(2).bit(7).since(160)> {};

	struct LegacyMonitorDetect : Field<uint8_t, at(3)> {};

	struct IntCrtSupport : Field<bool, at(4).bit(0)> {};
	struct IntTvSupport : Field<bool, at(4).bit(1)> {};
	struct IntEfpSupport : Field<bool, at(4).bit(2)> {};
	// SSC of eDP on the PCH
	struct DpSscEnable : Field<bool, at(4).bit(3)> {};
	struct DpSscFreq : Field<bool, at(4).bit(4)> {};
	struct DpSscDongleSupported : Field<bool, at(4).bit(5)> {};

	struct TcHpdRetryTimeout : Field<uint8_t, at(5).bits(6, 0).since(242)> {};

	struct AfcStartupConfig : Field<uint8_t, at(6).bits(1, 0).since(249)> {};

	using fields = FieldList<
	    PanelFitting,
	    Flexaim,
	    MsgEnable,
	    ClearScreen,
	    ColorFlip,
	    DownloadExtVbt,
	    EnableSsc,
	    SscFreq,
	    EnableLfpOnOverride,
	    DisableSscDdt,
	    UnderscanVgaTimings,
	    DisplayClockMode,
	    VbiosHotplugSupport,
	    DisableSmoothVision,
	    SingleDvi,
	    Rotate180,
	    FdiRxPolarityInverted,
	    VbiosExtendedMode,
	    CopyIlfpDtdToSdvoLvdsDtd,
	    PanelBestFitTiming,
	    IgnoreStrapState,
	    LegacyMonitorDetect,
	    IntCrtSupport,
	    IntTvSupport,
	    IntEfpSupport,
	    DpSscEnable,
	    DpSscFreq,
	    DpSscDongleSupported,
	    TcHpdRetryTimeout,
	    AfcStartupConfig>;
};

#pragma mark - Block 2: general definitions

// A child device: the description of a port and its configuration. Its size has grown over the
// versions; records shorter than the layout read as 0 beyond their end.
//
// Not described, as they alias described fields: the ASCII device ID in bytes 4-13, and the second
// DVO port of SDVO devices (dvo2_port, i2c2_pin, target2_addr, ddc2_pin and dvo2_wiring).
struct ChildDevice : Record<ChildDevice> {
	// Values of Handle.
	static constexpr uint16_t HandleCrt = 0x0001;
	static constexpr uint16_t HandleEfp1 = 0x0004;
	static constexpr uint16_t HandleEfp2 = 0x0040;
	static constexpr uint16_t HandleEfp3 = 0x0020;
	static constexpr uint16_t HandleEfp4 = 0x0010;
	static constexpr uint16_t HandleLfp1 = 0x0008;
	static constexpr uint16_t HandleLfp2 = 0x0080;

	// Values of DeviceType.
	static constexpr uint16_t TypeHdmi = 0x60D2;
	static constexpr uint16_t TypeDp = 0x68C6;
	static constexpr uint16_t TypeDpDualMode = 0x60D6;
	static constexpr uint16_t TypeEdp = 0x78C6;
	// LVDS panels; VBTs use either.
	static constexpr uint16_t TypeLfp = 0x0022;
	static constexpr uint16_t TypeIntLfp = 0x1022;

	// Bits of DeviceType.
	static constexpr uint16_t TypeAnalogOutput = 1 << 0;
	static constexpr uint16_t TypeDigitalOutput = 1 << 1;
	static constexpr uint16_t TypeDisplayPortOutput = 1 << 2;
	static constexpr uint16_t TypeVideoSignaling = 1 << 3;
	static constexpr uint16_t TypeTmdsDviSignaling = 1 << 4;
	static constexpr uint16_t TypeLvdsSignaling = 1 << 5;
	static constexpr uint16_t TypeHighSpeedLink = 1 << 6;
	// Set in the HDCP DVI type (0x60D2, the same value as TypeHdmi).
	static constexpr uint16_t TypeContentProtection = 1 << 7;
	static constexpr uint16_t TypeDualChannel = 1 << 8;
	static constexpr uint16_t TypeCompositeOutput = 1 << 9;
	static constexpr uint16_t TypeMipiOutput = 1 << 10;
	static constexpr uint16_t TypeNotHdmiOutput = 1 << 11;
	static constexpr uint16_t TypeInternalConnector = 1 << 12;
	static constexpr uint16_t TypeHotplugSignaling = 1 << 13;
	static constexpr uint16_t TypePowerManagement = 1 << 14;
	static constexpr uint16_t TypeClassExtension = 1 << 15;

	struct Handle : Field<uint16_t, at(0)> {};
	struct DeviceType : Field<uint16_t, at(2)> {};

	struct I2cSpeed : Field<uint8_t, at(4)> {};
	struct DpOnboardRedriverPreemph : Field<uint8_t, at(5).bits(2, 0).since(158)> {};
	struct DpOnboardRedriverVswing : Field<uint8_t, at(5).bits(5, 3).since(158)> {};
	struct DpOnboardRedriverPresent : Field<bool, at(5).bit(6).since(158)> {};
	struct DpOndockRedriverPreemph : Field<uint8_t, at(6).bits(2, 0).since(158)> {};
	struct DpOndockRedriverVswing : Field<uint8_t, at(6).bits(5, 3).since(158)> {};
	struct DpOndockRedriverPresent : Field<bool, at(6).bit(6).since(158)> {};
	struct HdmiLevelShifterValue : Field<uint8_t, at(7).bits(4, 0).since(158)> {};
	struct HdmiMaxDataRate : Field<uint8_t, at(7).bits(7, 5).since(204)> {};
	struct DtdBufPtr : Field<uint16_t, at(8).since(161)> {};
	struct EdidlessEfp : Field<bool, at(10).bit(0).since(161)> {};
	struct CompressionEnable : Field<bool, at(10).bit(1).since(198)> {};
	struct CompressionMethodCps : Field<bool, at(10).bit(2).since(198)> {};
	struct GangedEdp : Field<bool, at(10).bit(3).since(202)> {};
	struct LttprNonTransparent : Field<bool, at(10).bit(4).since(235)> {};
	struct DisableCompressionForExtDisp : Field<bool, at(10).bit(5).since(251)> {};
	struct CompressionStructureIndex : Field<uint8_t, at(11).bits(3, 0).since(198)> {};
	struct HdmiMaxFrlRate : Field<uint8_t, at(12).bits(3, 0).since(237)> {};
	struct HdmiMaxFrlRateValid : Field<bool, at(12).bit(4).since(237)> {};

	struct AddinOffset : Field<uint16_t, at(14)> {};
	struct DvoPort : Field<uint8_t, at(16)> {};
	struct I2cPin : Field<uint8_t, at(17)> {};
	struct TargetAddr : Field<uint8_t, at(18)> {};
	struct DdcPin : Field<uint8_t, at(19)> {};
	struct EdidPtr : Field<uint16_t, at(20)> {};
	struct DvoCfg : Field<uint8_t, at(22)> {};

	struct EfpRouted : Field<bool, at(23).bit(0).since(158)> {};
	struct LaneReversal : Field<bool, at(23).bit(1).since(184)> {};
	struct Lspcon : Field<bool, at(23).bit(2).since(192)> {};
	struct Iboost : Field<bool, at(23).bit(3).since(196)> {};
	struct HpdInvert : Field<bool, at(23).bit(4).since(196)> {};
	struct UseVbtVswing : Field<bool, at(23).bit(5).since(218)> {};
	struct DpMaxLaneCount : Field<uint8_t, at(23).bits(7, 6).since(244)> {};
	struct HdmiSupport : Field<bool, at(24).bit(0).since(158)> {};
	struct DpSupport : Field<bool, at(24).bit(1).since(158)> {};
	struct TmdsSupport : Field<bool, at(24).bit(2).since(158)> {};
	// DP_AUX_A (0x40), DP_AUX_B (0x10), ...
	struct AuxChannel : Field<uint8_t, at(25)> {};
	struct DongleDetect : Field<uint8_t, at(26)> {};

	struct PipeCap : Field<uint8_t, at(27).bits(1, 0)> {};
	struct SdvoStall : Field<bool, at(27).bit(2).since(158)> {};
	struct HpdStatus : Field<uint8_t, at(27).bits(4, 3)> {};
	struct IntegratedEncoder : Field<bool, at(27).bit(5)> {};
	struct DvoWiring : Field<uint8_t, at(28)> {};
	struct MipiBridgeType : Field<uint8_t, at(29).since(171)> {};
	struct ExtendedType : Field<uint16_t, at(30)> {};
	struct DvoFunction : Field<uint8_t, at(32)> {};

	struct DpUsbTypeC : Field<bool, at(33).bit(0).since(195)> {};
	struct Tbt : Field<bool, at(33).bit(1).since(209)> {};
	// The port's PHY lies outside of the Type-C subsystem; the two bits above are void then.
	struct DedicatedExternal : Field<bool, at(33).bit(2).since(264)> {};
	struct DynPortOverTc : Field<bool, at(33).bit(3).since(264)> {};
	struct DpPortTraceLength : Field<uint8_t, at(33).bits(7, 4).since(209)> {};
	struct DpGpioIndex : Field<uint8_t, at(34).since(195)> {};
	struct DpGpioPinNum : Field<uint16_t, at(35).since(195)> {};
	struct DpIboostLevel : Field<uint8_t, at(37).bits(3, 0).since(196)> {};
	struct HdmiIboostLevel : Field<uint8_t, at(37).bits(7, 4).since(196)> {};
	// The encoding of the maximum link rate changed in version 230: HBR3, HBR2, HBR and LBR
	// before; a default value, then LBR up to UHBR20 since.
	struct DpMaxLinkRateLegacy : Field<uint8_t, at(38).bits(2, 0).between(216, 229)> {};
	struct DpMaxLinkRate : Field<uint8_t, at(38).bits(2, 0).since(230)> {};
	struct EfpIndex : Field<uint8_t, at(39).since(256)> {};
	// The link rates that an eDP port must not use, from 1.62 GHz (bit 0) over 2.16, 2.43, 2.7,
	// 3.24, 4.32, 5.4, 6.75, 8.1, 10 and 13.5 up to 20 GHz (bit 11); void if all bits are set.
	struct EdpRejectedRates : Field<uint16_t, at(40).bits(11, 0).since(263)> {};

	using fields = FieldList<
	    Handle,
	    DeviceType,
	    I2cSpeed,
	    DpOnboardRedriverPreemph,
	    DpOnboardRedriverVswing,
	    DpOnboardRedriverPresent,
	    DpOndockRedriverPreemph,
	    DpOndockRedriverVswing,
	    DpOndockRedriverPresent,
	    HdmiLevelShifterValue,
	    HdmiMaxDataRate,
	    DtdBufPtr,
	    EdidlessEfp,
	    CompressionEnable,
	    CompressionMethodCps,
	    GangedEdp,
	    LttprNonTransparent,
	    DisableCompressionForExtDisp,
	    CompressionStructureIndex,
	    HdmiMaxFrlRate,
	    HdmiMaxFrlRateValid,
	    AddinOffset,
	    DvoPort,
	    I2cPin,
	    TargetAddr,
	    DdcPin,
	    EdidPtr,
	    DvoCfg,
	    EfpRouted,
	    LaneReversal,
	    Lspcon,
	    Iboost,
	    HpdInvert,
	    UseVbtVswing,
	    DpMaxLaneCount,
	    HdmiSupport,
	    DpSupport,
	    TmdsSupport,
	    AuxChannel,
	    DongleDetect,
	    PipeCap,
	    SdvoStall,
	    HpdStatus,
	    IntegratedEncoder,
	    DvoWiring,
	    MipiBridgeType,
	    ExtendedType,
	    DvoFunction,
	    DpUsbTypeC,
	    Tbt,
	    DedicatedExternal,
	    DynPortOverTc,
	    DpPortTraceLength,
	    DpGpioIndex,
	    DpGpioPinNum,
	    DpIboostLevel,
	    HdmiIboostLevel,
	    DpMaxLinkRateLegacy,
	    DpMaxLinkRate,
	    EfpIndex,
	    EdpRejectedRates>;
};

struct GeneralDefinitions : Block<GeneralDefinitions, BlockId::GeneralDefinitions> {
	// The child devices follow the fields, ChildDevSize bytes apart; see child_devices().
	static constexpr size_t child_devices_offset = 5;

	struct CrtDdcGmbusPin : Field<uint8_t, at(0)> {};
	struct DpmsNonAcpi : Field<bool, at(1).bit(0)> {};
	struct SkipBootCrtDetect : Field<bool, at(1).bit(1)> {};
	struct DpmsAim : Field<bool, at(1).bit(2)> {};
	struct BootDisplay : Field<uint16_t, at(2)> {};
	struct ChildDevSize : Field<uint8_t, at(4)> {};

	using fields = FieldList<
	    CrtDdcGmbusPin,
	    DpmsNonAcpi,
	    SkipBootCrtDetect,
	    DpmsAim,
	    BootDisplay,
	    ChildDevSize>;
};

// A child device as child_devices() returns it for Bdb::block<GeneralDefinitions>().
using ChildDeviceView = View<ChildDevice, BlockView<GeneralDefinitions>::versions>;

// The child devices of the general definitions block. Entries with a DeviceType of 0 are unused.
template <Versions R>
Records<ChildDevice, R> child_devices(const View<GeneralDefinitions, R> &defs) {
	return records<ChildDevice>(
	    defs,
	    GeneralDefinitions::child_devices_offset,
	    defs.template get<GeneralDefinitions::ChildDevSize>(),
	    SIZE_MAX
	);
}

#pragma mark - Block 20: OEM customizable modes

// The fields after RefreshRate are an 18-byte EDID detailed timing descriptor, not described here,
// and DisplayFlags2.
struct OemMode : Record<OemMode> {
	struct EnableInVbios : Field<bool, at(0).bit(0)> {};
	struct EnableInOs : Field<bool, at(0).bit(1)> {};
	struct EnableInGop : Field<bool, at(0).bit(2).since(207)> {};
	struct DisplayFlags : Field<uint8_t, at(1).until(216)> {};
	struct XRes : Field<uint16_t, at(2)> {};
	struct YRes : Field<uint16_t, at(4)> {};
	// Bits 0-2: 8, 16 or 32 bpp
	struct ColorDepth : Field<uint8_t, at(6)> {};
	struct RefreshRate : Field<uint8_t, at(7)> {};
	struct DisplayFlags2 : Field<uint16_t, at(26).since(217)> {};

	using fields = FieldList<
	    EnableInVbios,
	    EnableInOs,
	    EnableInGop,
	    DisplayFlags,
	    XRes,
	    YRes,
	    ColorDepth,
	    RefreshRate,
	    DisplayFlags2>;
};

struct OemCustom : Block<OemCustom, BlockId::OemCustom> {
	// The modes follow the fields, EntrySize bytes apart; see oem_modes().
	static constexpr size_t modes_offset = 2;

	struct NumEntries : Field<uint8_t, at(0)> {};
	struct EntrySize : Field<uint8_t, at(1)> {};

	using fields = FieldList<NumEntries, EntrySize>;
};

// The modes of the OEM customizable modes block.
template <Versions R>
Records<OemMode, R> oem_modes(const View<OemCustom, R> &oem) {
	return records<OemMode>(
	    oem,
	    OemCustom::modes_offset,
	    oem.template get<OemCustom::EntrySize>(),
	    oem.template get<OemCustom::NumEntries>()
	);
}

#pragma mark - Block 12: driver features

struct DriverFeatures : Block<DriverFeatures, BlockId::DriverFeatures> {
	enum class LvdsConfig : uint8_t {
		None = 0,
		Integrated = 1,
		Sdvo = 2,
		Edp = 3,
	};

	struct BootDevAlgorithm : Field<bool, at(0).bit(0)> {};
	struct AllowDisplaySwitchDvd : Field<bool, at(0).bit(1)> {};
	struct AllowDisplaySwitchDos : Field<bool, at(0).bit(2)> {};
	struct HotplugDvo : Field<bool, at(0).bit(3)> {};
	struct DualViewZoom : Field<bool, at(0).bit(4)> {};
	struct Int15hHook : Field<bool, at(0).bit(5)> {};
	struct SpriteInClone : Field<bool, at(0).bit(6)> {};
	struct PrimaryLfpId : Field<bool, at(0).bit(7)> {};

	struct BootModeX : Field<uint16_t, at(1)> {};
	struct BootModeY : Field<uint16_t, at(3)> {};
	struct BootModeBpp : Field<uint8_t, at(5)> {};
	struct BootModeRefresh : Field<uint8_t, at(6)> {};

	struct EnableLfpPrimary : Field<bool, at(7).bit(0)> {};
	struct SelectiveModePruning : Field<bool, at(7).bit(1)> {};
	struct DualFrequency : Field<bool, at(7).bit(2)> {};
	// 0: high frequency, 1: low frequency
	struct RenderClockFreq : Field<bool, at(7).bit(3)> {};
	struct NtCloneSupport : Field<bool, at(7).bit(4)> {};
	// 0: CUI, 1: third party
	struct PowerSchemeUi : Field<bool, at(7).bit(5)> {};
	// 0: secondary, 1: primary
	struct SpriteDisplayAssign : Field<bool, at(7).bit(6)> {};
	struct CuiAspectScaling : Field<bool, at(7).bit(7)> {};
	struct PreserveAspectRatio : Field<bool, at(7).bit(8)> {};
	struct SdvoDevicePowerDown : Field<bool, at(7).bit(9)> {};
	struct CrtHotplug : Field<bool, at(7).bit(10)> {};
	struct Lvds : Field<LvdsConfig, at(7).bits(12, 11)> {};
	struct TvHotplug : Field<bool, at(7).bit(13)> {};
	struct HdmiConfig : Field<uint8_t, at(7).bits(15, 14)> {};

	struct StaticDisplay : Field<bool, at(9).bit(0).since(163)> {};
	struct EmbeddedPlatform : Field<bool, at(9).bit(1).since(163)> {};
	struct DisplaySubsystemEnable : Field<bool, at(9).bit(2).since(163)> {};

	struct LegacyCrtMaxX : Field<uint16_t, at(10)> {};
	struct LegacyCrtMaxY : Field<uint16_t, at(12)> {};
	struct LegacyCrtMaxRefresh : Field<uint8_t, at(14)> {};

	struct HdmiTermination : Field<bool, at(15).bit(0)> {};
	struct Cea861dHdmiSupport : Field<bool, at(15).bit(1)> {};
	struct SelfRefreshEnable : Field<bool, at(15).bit(2)> {};

	struct CustomVbtVersion : Field<uint8_t, at(16)> {};

	struct RmpmEnabled : Field<bool, at(17).bit(0).since(159)> {};
	struct S2ddtEnabled : Field<bool, at(17).bit(1).since(159)> {};
	struct DpstEnabled : Field<bool, at(17).bit(2).between(159, 227)> {};
	struct BltcltEnabled : Field<bool, at(17).bit(3).since(159)> {};
	struct AdbEnabled : Field<bool, at(17).bit(4).between(159, 227)> {};
	struct DrrsEnabled : Field<bool, at(17).bit(5).between(159, 227)> {};
	struct GrsEnabled : Field<bool, at(17).bit(6).since(159)> {};
	struct GpmtEnabled : Field<bool, at(17).bit(7).since(159)> {};
	struct TbtEnabled : Field<bool, at(17).bit(8).since(159)> {};
	struct PsrEnabled : Field<bool, at(17).bit(9).between(165, 227)> {};
	struct IpsEnabled : Field<bool, at(17).bit(10).since(165)> {};
	struct DfpsEnabled : Field<bool, at(17).bit(11).since(165)> {};
	struct DmrrsEnabled : Field<bool, at(17).bit(12).between(174, 227)> {};
	struct AdtEnabled : Field<bool, at(17).bit(13).until(228)> {};
	struct HpdWake : Field<bool, at(17).bit(14).between(201, 240)> {};
	struct PcFeatureValid : Field<bool, at(17).bit(15).since(159)> {};

	using fields = FieldList<
	    BootDevAlgorithm,
	    AllowDisplaySwitchDvd,
	    AllowDisplaySwitchDos,
	    HotplugDvo,
	    DualViewZoom,
	    Int15hHook,
	    SpriteInClone,
	    PrimaryLfpId,
	    BootModeX,
	    BootModeY,
	    BootModeBpp,
	    BootModeRefresh,
	    EnableLfpPrimary,
	    SelectiveModePruning,
	    DualFrequency,
	    RenderClockFreq,
	    NtCloneSupport,
	    PowerSchemeUi,
	    SpriteDisplayAssign,
	    CuiAspectScaling,
	    PreserveAspectRatio,
	    SdvoDevicePowerDown,
	    CrtHotplug,
	    Lvds,
	    TvHotplug,
	    HdmiConfig,
	    StaticDisplay,
	    EmbeddedPlatform,
	    DisplaySubsystemEnable,
	    LegacyCrtMaxX,
	    LegacyCrtMaxY,
	    LegacyCrtMaxRefresh,
	    HdmiTermination,
	    Cea861dHdmiSupport,
	    SelfRefreshEnable,
	    CustomVbtVersion,
	    RmpmEnabled,
	    S2ddtEnabled,
	    DpstEnabled,
	    BltcltEnabled,
	    AdbEnabled,
	    DrrsEnabled,
	    GrsEnabled,
	    GpmtEnabled,
	    TbtEnabled,
	    PsrEnabled,
	    IpsEnabled,
	    DfpsEnabled,
	    DmrrsEnabled,
	    AdtEnabled,
	    HpdWake,
	    PcFeatureValid>;
};

#pragma mark - Block 27: eDP

// Fields per panel are indexed by the panel type (LfpOptions::PanelType).
struct Edp : Block<Edp, BlockId::Edp> {
	// Panel power sequencing delays, in units of 100 us.
	struct PowerSeqT1T3 : FieldArray<Panel, uint16_t, at(0).stride(10)> {};
	struct PowerSeqT8 : FieldArray<Panel, uint16_t, at(2).stride(10)> {};
	struct PowerSeqT9 : FieldArray<Panel, uint16_t, at(4).stride(10)> {};
	struct PowerSeqT10 : FieldArray<Panel, uint16_t, at(6).stride(10)> {};
	struct PowerSeqT11T12 : FieldArray<Panel, uint16_t, at(8).stride(10)> {};

	// 0: 18 bpp, 1: 24 bpp, 2: 30 bpp
	struct ColorDepth : FieldArray<Panel, uint8_t, at(160).bits(1, 0).stride_bits(2)> {};

	// 0: 1.62 GHz, 1: 2.7 GHz, 2: 5.4 GHz
	struct FastLinkRate : FieldArray<Panel, uint8_t, at(164).bits(3, 0).stride(2).until(223)> {};
	// 0: 1 lane, 1: 2 lanes, 3: 4 lanes
	struct FastLinkLanes : FieldArray<Panel, uint8_t, at(164).bits(7, 4).stride(2)> {};
	struct FastLinkPreemphasis : FieldArray<Panel, uint8_t, at(165).bits(3, 0).stride(2)> {};
	struct FastLinkVswing : FieldArray<Panel, uint8_t, at(165).bits(7, 4).stride(2)> {};

	struct SdrrsMsaTimingDelay : FieldArray<Panel, uint8_t, at(196).bits(1, 0).stride_bits(2)> {};

	struct S3dFeature : FieldArray<Panel, bool, at(200).bit(0).stride_bits(1).since(162)> {};
	struct T3Optimization : FieldArray<Panel, bool, at(202).bit(0).stride_bits(1).since(165)> {};
	struct VswingPreemph
	: FieldArray<Panel, uint8_t, at(204).bits(3, 0).stride_bits(4).since(173)> {};
	struct FastLinkTraining : FieldArray<Panel, bool, at(212).bit(0).stride_bits(1).since(182)> {};
	struct Dpcd600hWriteRequired
	: FieldArray<Panel, bool, at(214).bit(0).stride_bits(1).since(185)> {};

	struct PwmOnToBacklightEnable : FieldArray<Panel, uint16_t, at(216).stride(4).since(186)> {};
	struct BacklightDisableToPwmOff : FieldArray<Panel, uint16_t, at(218).stride(4).since(186)> {};

	struct FullLinkParamsProvided
	: FieldArray<Panel, bool, at(280).bit(0).stride_bits(1).since(199)> {};
	struct FullLinkPreemphasis
	: FieldArray<Panel, uint8_t, at(282).bits(3, 0).stride(1).since(199)> {};
	struct FullLinkVswing : FieldArray<Panel, uint8_t, at(282).bits(7, 4).stride(1).since(199)> {};

	struct ApicalEnable : Field<uint16_t, at(298).since(203)> {};
	struct ApicalPanelOui : FieldArray<Panel, uint32_t, at(300).stride(28).since(203)> {};
	struct ApicalDpcdBaseAddress : FieldArray<Panel, uint32_t, at(304).stride(28).since(203)> {};
	struct ApicalDpcdIdridixControl0 : FieldArray<Panel, uint32_t, at(308).stride(28).since(203)> {
	};
	struct ApicalDpcdOptionSelect : FieldArray<Panel, uint32_t, at(312).stride(28).since(203)> {};
	struct ApicalDpcdBacklight : FieldArray<Panel, uint32_t, at(316).stride(28).since(203)> {};
	struct ApicalAmbientLight : FieldArray<Panel, uint32_t, at(320).stride(28).since(203)> {};
	struct ApicalBacklightScale : FieldArray<Panel, uint32_t, at(324).stride(28).since(203)> {};

	// Link rates in units of 20 kHz, as in 8100 for 1.62 GHz.
	struct FastLinkTrainingRate : FieldArray<Panel, uint16_t, at(748).stride(2).since(224)> {};
	struct MaxPortLinkRate : FieldArray<Panel, uint16_t, at(780).stride(2).since(244)> {};

	struct DscDisable : FieldArray<Panel, bool, at(812).bit(0).stride_bits(1).since(251)> {};
	struct T6DelaySupport : Field<uint16_t, at(814).since(260)> {};
	struct LinkIdleTime : FieldArray<Panel, uint16_t, at(816).stride(2).since(260)> {};

	using fields = FieldList<
	    PowerSeqT1T3,
	    PowerSeqT8,
	    PowerSeqT9,
	    PowerSeqT10,
	    PowerSeqT11T12,
	    ColorDepth,
	    FastLinkRate,
	    FastLinkLanes,
	    FastLinkPreemphasis,
	    FastLinkVswing,
	    SdrrsMsaTimingDelay,
	    S3dFeature,
	    T3Optimization,
	    VswingPreemph,
	    FastLinkTraining,
	    Dpcd600hWriteRequired,
	    PwmOnToBacklightEnable,
	    BacklightDisableToPwmOff,
	    FullLinkParamsProvided,
	    FullLinkPreemphasis,
	    FullLinkVswing,
	    ApicalEnable,
	    ApicalPanelOui,
	    ApicalDpcdBaseAddress,
	    ApicalDpcdIdridixControl0,
	    ApicalDpcdOptionSelect,
	    ApicalDpcdBacklight,
	    ApicalAmbientLight,
	    ApicalBacklightScale,
	    FastLinkTrainingRate,
	    MaxPortLinkRate,
	    DscDisable,
	    T6DelaySupport,
	    LinkIdleTime>;
};

#pragma mark - Block 40: LFP options

struct LfpOptions : Block<LfpOptions, BlockId::LfpOptions> {
	// The panel in use; values above 15 select none (0xFF: take it from elsewhere, such as the
	// OpRegion or the PnP ID of the panel).
	struct PanelType : Field<Panel, at(0)> {};
	struct PanelType2 : Field<Panel, at(1).since(212)> {};

	struct PfitMode : Field<uint8_t, at(2).bits(1, 0)> {};
	struct PfitTextModeEnhanced : Field<bool, at(2).bit(2)> {};
	struct PfitGfxModeEnhanced : Field<bool, at(2).bit(3)> {};
	struct PfitRatioAuto : Field<bool, at(2).bit(4)> {};
	struct PixelDither : Field<bool, at(2).bit(5)> {};
	struct LvdsEdid : Field<bool, at(2).bit(6).until(240)> {};

	struct LvdsPanelChannelBits : Field<uint32_t, at(4)> {};
	struct Ssc : FieldArray<Panel, bool, at(8).bit(0).stride_bits(1)> {};
	struct SscFreq : Field<uint16_t, at(10)> {};
	struct SscDdt : Field<uint16_t, at(12)> {};
	struct PanelColorDepth : Field<uint16_t, at(14)> {};
	struct DpsPanelType : FieldArray<Panel, uint8_t, at(16).bits(1, 0).stride_bits(2)> {};
	struct BltControlTypeBits : Field<uint32_t, at(20).until(240)> {};
	struct LcdvccS0Enable : Field<uint16_t, at(24).since(200)> {};
	struct Rotation : Field<uint32_t, at(26).since(228)> {};
	struct Position : Field<uint32_t, at(30).since(240)> {};

	using fields = FieldList<
	    PanelType,
	    PanelType2,
	    PfitMode,
	    PfitTextModeEnhanced,
	    PfitGfxModeEnhanced,
	    PfitRatioAuto,
	    PixelDither,
	    LvdsEdid,
	    LvdsPanelChannelBits,
	    Ssc,
	    SscFreq,
	    SscDdt,
	    PanelColorDepth,
	    DpsPanelType,
	    BltControlTypeBits,
	    LcdvccS0Enable,
	    Rotation,
	    Position>;
};

#pragma mark - Block 41: LFP data table pointers

// Where the LFP data block holds the tables of each panel: their offsets, counted from the start of
// the BDB header, and their sizes. See lfp_panel_data().
struct LfpDataPtrs : Block<LfpDataPtrs, BlockId::LfpDataPtrs> {
	// The number of tables per panel: 3, for the FP timing, the DTD and the PnP ID.
	struct NumEntries : Field<uint8_t, at(0)> {};

	struct FpTimingOffset : FieldArray<Panel, uint16_t, at(1).stride(9)> {};
	struct FpTimingSize : FieldArray<Panel, uint8_t, at(3).stride(9)> {};
	struct DtdOffset : FieldArray<Panel, uint16_t, at(4).stride(9)> {};
	struct DtdSize : FieldArray<Panel, uint8_t, at(6).stride(9)> {};
	struct PnpIdOffset : FieldArray<Panel, uint16_t, at(7).stride(9)> {};
	struct PnpIdSize : FieldArray<Panel, uint8_t, at(9).stride(9)> {};

	using fields = FieldList<
	    NumEntries,
	    FpTimingOffset,
	    FpTimingSize,
	    DtdOffset,
	    DtdSize,
	    PnpIdOffset,
	    PnpIdSize>;
};

#pragma mark - Block 42: LFP data

// The tables of each panel, wherever LfpDataPtrs says they are; see lfp_panel_data().
struct LfpData : Block<LfpData, BlockId::LfpData> {
	using fields = FieldList<>;
};

// The FP timing table of a panel: its resolution, and the values that the firmware programs into
// the LVDS port and the panel power sequencer, each after the MMIO offset of its register.
//
// The value of the power cycle register and a 0xFFFF terminator follow, beyond the size that
// LfpDataPtrs::FpTimingSize gives.
struct FpTiming : Record<FpTiming> {
	struct XRes : Field<uint16_t, at(0)> {};
	struct YRes : Field<uint16_t, at(2)> {};
	struct LvdsReg : Field<uint32_t, at(4)> {};
	struct LvdsRegVal : Field<uint32_t, at(8)> {};
	struct PpOnReg : Field<uint32_t, at(12)> {};
	struct PpOnRegVal : Field<uint32_t, at(16)> {};
	struct PpOffReg : Field<uint32_t, at(20)> {};
	struct PpOffRegVal : Field<uint32_t, at(24)> {};
	struct PpCycleReg : Field<uint32_t, at(28)> {};

	using fields = FieldList<
	    XRes,
	    YRes,
	    LvdsReg,
	    LvdsRegVal,
	    PpOnReg,
	    PpOnRegVal,
	    PpOffReg,
	    PpOffRegVal,
	    PpCycleReg>;
};

// The tables of a panel in the LFP data block.
struct LfpPanelData {
	// The size of an EDID detailed timing descriptor.
	static constexpr size_t dtd_size = 18;

	// The size of the panel's PnP ID: the EDID's manufacturer, product code, serial number and
	// week and year of manufacture.
	static constexpr size_t pnp_id_size = 10;

	View<FpTiming, BlockView<LfpData>::versions> fp_timing;
	// The panel's mode, as an EDID detailed timing descriptor of dtd_size bytes.
	const uint8_t *dtd;
	// The panel's PnP ID of pnp_id_size bytes, laid out like bytes 8 to 17 of an EDID; nullptr if
	// the table has another size or lies outside the block.
	const uint8_t *pnp_id;
};

// The tables of a panel, if the LFP data table pointers place them inside the LFP data block.
std::optional<LfpPanelData> lfp_panel_data(const Bdb &bdb, Panel panel);

// The panel that describes the internal panel, in Linux's order (intel_bios.c, get_panel_type()):
// LfpOptions::PanelType, unless it is 0xFF, which selects the panel whose PnP ID is that of the
// EDID (edid_pnp_id, bytes 8 to 17 of the EDID; nullptr without an EDID); panel 0 if neither
// gives one. Linux prefers the OpRegion's panel type to both, which lil does not read.
Panel resolve_panel_type(const Bdb &bdb, const uint8_t *edid_pnp_id);

#pragma mark - Block 43: LFP backlight

// The backlight entries are EntrySize bytes apart, and the fields after them assume that this is
// 6; the block cannot be read otherwise.
struct LfpBacklight : Block<LfpBacklight, BlockId::LfpBacklight> {
	static constexpr uint8_t entry_size = 6;

	struct EntrySize : Field<uint8_t, at(0)> {};

	struct Type : FieldArray<Panel, uint8_t, at(1).bits(1, 0).stride(6)> {};
	struct ActiveLowPwm : FieldArray<Panel, bool, at(1).bit(2).stride(6)> {};
	struct I2cPin : FieldArray<Panel, uint8_t, at(1).bits(5, 3).stride(6)> {};
	struct I2cSpeed : FieldArray<Panel, uint8_t, at(1).bits(7, 6).stride(6)> {};
	struct PwmFreq : FieldArray<Panel, Hertz<Prefix::None, uint16_t>, at(2).stride(6)> {};
	struct MinBrightness : FieldArray<Panel, uint8_t, at(4).stride(6).until(233)> {};
	struct I2cAddress : FieldArray<Panel, uint8_t, at(5).stride(6)> {};
	struct I2cCommand : FieldArray<Panel, uint8_t, at(6).stride(6)> {};

	struct Level : FieldArray<Panel, uint8_t, at(97).stride(1).between(162, 233)> {};

	struct ControlType : FieldArray<Panel, uint8_t, at(113).bits(3, 0).stride(1).since(191)> {};
	struct Controller : FieldArray<Panel, uint8_t, at(113).bits(7, 4).stride(1).since(191)> {};

	struct BrightnessLevel : FieldArray<Panel, uint16_t, at(129).stride(4).since(234)> {};
	struct BrightnessMinLevel : FieldArray<Panel, uint16_t, at(193).stride(4).since(234)> {};
	struct BrightnessPrecisionBits : FieldArray<Panel, uint8_t, at(257).stride(1).since(236)> {};
	struct HdrDpcdRefreshTimeout : FieldArray<Panel, uint16_t, at(273).stride(2).since(239)> {};

	using fields = FieldList<
	    EntrySize,
	    Type,
	    ActiveLowPwm,
	    I2cPin,
	    I2cSpeed,
	    PwmFreq,
	    MinBrightness,
	    I2cAddress,
	    I2cCommand,
	    Level,
	    ControlType,
	    Controller,
	    BrightnessLevel,
	    BrightnessMinLevel,
	    BrightnessPrecisionBits,
	    HdrDpcdRefreshTimeout>;
};

#pragma mark - Block 51: fixed set mode

struct FixedSetMode : Block<FixedSetMode, BlockId::FixedSetMode> {
	static constexpr Versions versions = since(172);

	struct Enable : Field<uint8_t, at(0)> {};
	struct XRes : Field<uint32_t, at(1)> {};
	struct YRes : Field<uint32_t, at(5)> {};

	using fields = FieldList<Enable, XRes, YRes>;
};

#pragma mark - Block 253: PRD table

// An entry of the PRD table.
enum class PrdIndex : uint8_t {};

template <>
inline constexpr size_t index_count<PrdIndex> = 16;

// The layout of the table changed in version 217. In the old table, NumEntries follows the entries,
// so its offset depends on their number; lil assumes 16 entries, as seen in SNB VBTs.
struct PrdTable : Block<PrdTable, BlockId::PrdTable> {
	struct NumEntries : Field<uint16_t, at(48).until(216), at(0).since(217)> {};

	// Up to version 216
	struct DisplaysAttached : FieldArray<PrdIndex, uint8_t, at(0).stride(3).until(216)> {};
	struct DisplayInPipeA : FieldArray<PrdIndex, uint8_t, at(1).stride(3).until(216)> {};
	struct DisplayInPipeB : FieldArray<PrdIndex, uint8_t, at(2).stride(3).until(216)> {};

	// Since version 217
	struct PrimaryDisplay : FieldArray<PrdIndex, uint16_t, at(2).stride(4).since(217)> {};
	struct SecondaryDisplay : FieldArray<PrdIndex, uint16_t, at(4).stride(4).since(217)> {};

	using fields = FieldList<
	    NumEntries,
	    DisplaysAttached,
	    DisplayInPipeA,
	    DisplayInPipeB,
	    PrimaryDisplay,
	    SecondaryDisplay>;
};

static_assert(check<
              GeneralFeatures,
              ChildDevice,
              GeneralDefinitions,
              DriverFeatures,
              OemMode,
              OemCustom,
              Edp,
              LfpOptions,
              LfpDataPtrs,
              LfpData,
              FpTiming,
              LfpBacklight,
              FixedSetMode,
              PrdTable>());

} // namespace vbt
