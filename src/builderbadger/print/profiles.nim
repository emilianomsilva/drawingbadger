## Verified FDM, MSLA, and SLS printer profiles, material/filament profiles,
## and CNC Kitchen / Voron M2-M5 heat-set insert specifications.
##
## Port of `drawingbadger-print/src/profiles.rs`. Tables are built lazily once;
## lookup normalizes keys exactly like the Rust `normalize_key`
## (trim, lowercase, `-`/` `/`/` -> `_`) plus the alias maps.

import std/[json, options, strutils]

import ./errors

type
  Tech* = enum
    techFdm, techMsla, techSls

  Kinematics* = enum
    kinBedslinger, kinCoreXy, kinFlyingGantryCoreXy, kinCoreXyToolchanger,
    kinDualNozzleCoreXy, kinTiltReleaseLcd, kinMaskedSla, kinLaserPowderBed

  ExclusionZone* = object
    name*: string
    ## Coordinates in physical bed space `[0..physicalBedMm[0], 0..physicalBedMm[1]]`
    xMinMm*: float
    yMinMm*: float
    xMaxMm*: float
    yMaxMm*: float
    zMinMm*: float
    zMaxMm*: Option[float]
    reason*: string

  PurgeModel* = object
    supported*: bool
    purgeVolumeMm3PerSwap*: float
    purgeMassGPerSwap*: float
    swapTimeS*: float

  PrinterProfile* = object
    id*: string
    name*: string
    manufacturer*: string
    tech*: Tech
    kinematics*: Kinematics
    ## Usable build volume `[X, Y, Z]` in mm
    buildVolumeMm*: array[3, float]
    ## Physical bed footprint `[X, Y]` in mm
    physicalBedMm*: array[2, float]
    ## Origin offset of usable XY box inside physical bed `[X, Y]` in mm
    usableOriginOffsetMm*: array[2, float]
    exclusionZones*: seq[ExclusionZone]
    ## Supported nozzle diameters in mm (empty for MSLA/SLS)
    nozzleDiametersMm*: seq[float]
    ## Default nozzle diameter (FDM) or effective beam/feature size in mm
    defaultNozzleMm*: float
    ## XY resolution `[x_mm, y_mm]`
    xyResolutionMm*: array[2, float]
    ## `[min_layer_mm, max_layer_mm]`
    layerHeightRangeMm*: array[2, float]
    defaultLayerHeightMm*: float
    enclosed*: bool
    heatedChamberC*: Option[int]
    maxNozzleTempC*: Option[int]
    maxBedTempC*: Option[int]
    hardenedNozzle*: bool
    multiMaterialSlots*: int
    toolheads*: int
    purge*: PurgeModel
    ## Max printable overhang angle from vertical in degrees (90.0 = no limit / SLS)
    defaultOverhangDeg*: float
    minWallMm*: float
    minClearanceMm*: float
    maxBridgeMm*: float
    notes*: string

  MaterialProfile* = object
    id*: string
    name*: string
    tech*: Tech
    densityGCm3*: float
    nozzleTempC*: Option[array[2, int]]
    bedTempC*: Option[array[2, int]]
    chamberTempC*: Option[int]
    requiresEnclosure*: bool
    requiresHardenedNozzle*: bool
    shrinkagePct*: float
    maxBridgeMm*: float
    ## Max safe overhang angle from vertical in degrees
    maxOverhangDeg*: float
    minWallMm*: float
    minClearanceMm*: float
    ## Maximum volumetric flow in mm^3/s (0.0 for non-extrusion MSLA/SLS)
    maxVolumetricFlowMm3S*: float

  HeatInsertSpec* = object
    id*: string
    thread*: string
    insertOdMm*: float
    insertLengthMm*: float
    pilotHoleMm*: float
    blindDepthMm*: float
    minBossOdMm*: float
    chamferMm*: float
    chamferDeg*: float

func techName*(t: Tech): string =
  ## serde lowercase rename.
  case t
  of techFdm: "fdm"
  of techMsla: "msla"
  of techSls: "sls"

func techDebugName*(t: Tech): string =
  ## Rust `{:?}` debug name, used in CLI text and DFM messages.
  case t
  of techFdm: "Fdm"
  of techMsla: "Msla"
  of techSls: "Sls"

func kinematicsName*(k: Kinematics): string =
  ## serde snake_case rename.
  case k
  of kinBedslinger: "bedslinger"
  of kinCoreXy: "core_xy"
  of kinFlyingGantryCoreXy: "flying_gantry_core_xy"
  of kinCoreXyToolchanger: "core_xy_toolchanger"
  of kinDualNozzleCoreXy: "dual_nozzle_core_xy"
  of kinTiltReleaseLcd: "tilt_release_lcd"
  of kinMaskedSla: "masked_sla"
  of kinLaserPowderBed: "laser_powder_bed"

func kinematicsDebugName*(k: Kinematics): string =
  ## Rust `{:?}` debug name.
  case k
  of kinBedslinger: "Bedslinger"
  of kinCoreXy: "CoreXy"
  of kinFlyingGantryCoreXy: "FlyingGantryCoreXy"
  of kinCoreXyToolchanger: "CoreXyToolchanger"
  of kinDualNozzleCoreXy: "DualNozzleCoreXy"
  of kinTiltReleaseLcd: "TiltReleaseLcd"
  of kinMaskedSla: "MaskedSla"
  of kinLaserPowderBed: "LaserPowderBed"

proc parseTech*(s: string): Tech {.raises: [InvalidUnitError].} =
  ## Port of `parse_tech` in `lib.rs`.
  case s.strip().toLowerAscii()
  of "fdm": techFdm
  of "sla", "msla": techMsla
  of "sls": techSls
  else:
    invalidUnit("unknown tech '" & s.strip().toLowerAscii() &
      "' (use fdm, sla, msla, or sls)")

func bambuCutterZone(): ExclusionZone =
  ExclusionZone(
    name: "front_left_cutter", xMinMm: 0.0, yMinMm: 0.0, xMaxMm: 18.0,
    yMaxMm: 28.0, zMinMm: 0.0, zMaxMm: none(float),
    reason: "AMS filament cutter lever & stopper (18x28 mm front-left corner)")

func h2dRightRestricted(): ExclusionZone =
  ExclusionZone(
    name: "right_nozzle_only_zone", xMinMm: 325.0, yMinMm: 0.0, xMaxMm: 350.0,
    yMaxMm: 320.0, zMinMm: 0.0, zMaxMm: none(float),
    reason: "Right 25 mm strip unreachable by left nozzle")

func h2dLeftRestricted(): ExclusionZone =
  ExclusionZone(
    name: "left_nozzle_only_zone", xMinMm: 0.0, yMinMm: 0.0, xMaxMm: 25.0,
    yMaxMm: 320.0, zMinMm: 0.0, zMaxMm: none(float),
    reason: "Left 25 mm strip unreachable by right nozzle")

func bambuP1sExclusions(): seq[ExclusionZone] =
  @[bambuCutterZone()]

func h2dSingleExclusions(): seq[ExclusionZone] =
  @[h2dRightRestricted()]

func h2dDualExclusions(): seq[ExclusionZone] =
  @[h2dLeftRestricted(), h2dRightRestricted()]

func bambuNozzles(): seq[float] = @[0.2, 0.4, 0.6, 0.8]
func prusaNozzles(): seq[float] = @[0.25, 0.4, 0.6, 0.8]
func voronNozzles(): seq[float] = @[0.4, 0.6]
func k1cNozzles(): seq[float] = @[0.4]
func k2Nozzles(): seq[float] = @[0.4, 0.6, 0.8]

func purgeBambuAms(): PurgeModel =
  PurgeModel(supported: true, purgeVolumeMm3PerSwap: 450.0,
    purgeMassGPerSwap: 0.56, swapTimeS: 55.0)

func purgeH2dDual(): PurgeModel =
  PurgeModel(supported: true, purgeVolumeMm3PerSwap: 50.0,
    purgeMassGPerSwap: 0.06, swapTimeS: 5.0)

func purgePrusaMmu3(): PurgeModel =
  PurgeModel(supported: true, purgeVolumeMm3PerSwap: 380.0,
    purgeMassGPerSwap: 0.47, swapTimeS: 60.0)

func purgePrusaXl(): PurgeModel =
  PurgeModel(supported: true, purgeVolumeMm3PerSwap: 40.0,
    purgeMassGPerSwap: 0.05, swapTimeS: 8.0)

func purgeVoronMmu(): PurgeModel =
  PurgeModel(supported: true, purgeVolumeMm3PerSwap: 400.0,
    purgeMassGPerSwap: 0.50, swapTimeS: 60.0)

func purgeNone(): PurgeModel =
  PurgeModel(supported: false, purgeVolumeMm3PerSwap: 0.0,
    purgeMassGPerSwap: 0.0, swapTimeS: 0.0)

proc buildPrinters(): seq[PrinterProfile] =
  result = @[
    PrinterProfile(
      id: "bambu_a1_mini", name: "Bambu Lab A1 mini", manufacturer: "Bambu Lab",
      tech: techFdm, kinematics: kinBedslinger,
      buildVolumeMm: [180.0, 180.0, 180.0], physicalBedMm: [180.0, 180.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: bambuNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.04, 0.28], defaultLayerHeightMm: 0.20,
      enclosed: false, heatedChamberC: none(int), maxNozzleTempC: some(300), maxBedTempC: some(80),
      hardenedNozzle: false, multiMaterialSlots: 4, toolheads: 1, purge: purgeBambuAms(),
      defaultOverhangDeg: 45.0, minWallMm: 0.84, minClearanceMm: 0.20, maxBridgeMm: 20.0,
      notes: "Compact bedslinger with AMS lite (4 slots) and stainless nozzle stock."),
    PrinterProfile(
      id: "bambu_a1", name: "Bambu Lab A1", manufacturer: "Bambu Lab",
      tech: techFdm, kinematics: kinBedslinger,
      buildVolumeMm: [256.0, 256.0, 256.0], physicalBedMm: [256.0, 256.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: bambuNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.04, 0.28], defaultLayerHeightMm: 0.20,
      enclosed: false, heatedChamberC: none(int), maxNozzleTempC: some(300), maxBedTempC: some(100),
      hardenedNozzle: false, multiMaterialSlots: 4, toolheads: 1, purge: purgeBambuAms(),
      defaultOverhangDeg: 45.0, minWallMm: 0.84, minClearanceMm: 0.20, maxBridgeMm: 20.0,
      notes: "256 mm open-frame bedslinger with AMS lite (4 slots)."),
    PrinterProfile(
      id: "bambu_p1s", name: "Bambu Lab P1S", manufacturer: "Bambu Lab",
      tech: techFdm, kinematics: kinCoreXy,
      buildVolumeMm: [256.0, 256.0, 256.0], physicalBedMm: [256.0, 256.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: bambuP1sExclusions(), nozzleDiametersMm: bambuNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.04, 0.28], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: some(300), maxBedTempC: some(100),
      hardenedNozzle: false, multiMaterialSlots: 16, toolheads: 1, purge: purgeBambuAms(),
      defaultOverhangDeg: 50.0, minWallMm: 0.84, minClearanceMm: 0.20, maxBridgeMm: 22.0,
      notes: "Enclosed CoreXY with 18x28 mm front-left cutter exclusion zone."),
    PrinterProfile(
      id: "bambu_x1c", name: "Bambu Lab X1 Carbon", manufacturer: "Bambu Lab",
      tech: techFdm, kinematics: kinCoreXy,
      buildVolumeMm: [256.0, 256.0, 256.0], physicalBedMm: [256.0, 256.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: bambuP1sExclusions(), nozzleDiametersMm: bambuNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.04, 0.28], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: some(300), maxBedTempC: some(110),
      hardenedNozzle: true, multiMaterialSlots: 16, toolheads: 1, purge: purgeBambuAms(),
      defaultOverhangDeg: 55.0, minWallMm: 0.84, minClearanceMm: 0.15, maxBridgeMm: 25.0,
      notes: "Enclosed CoreXY with hardened nozzle, LiDAR, and 18x28 mm cutter exclusion zone."),
    PrinterProfile(
      id: "bambu_h2d_single", name: "Bambu Lab H2D (Single Nozzle)", manufacturer: "Bambu Lab",
      tech: techFdm, kinematics: kinDualNozzleCoreXy,
      buildVolumeMm: [325.0, 320.0, 325.0], physicalBedMm: [350.0, 320.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: h2dSingleExclusions(), nozzleDiametersMm: bambuNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.04, 0.28], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: some(65), maxNozzleTempC: some(350), maxBedTempC: some(120),
      hardenedNozzle: true, multiMaterialSlots: 16, toolheads: 1, purge: purgeBambuAms(),
      defaultOverhangDeg: 55.0, minWallMm: 0.84, minClearanceMm: 0.15, maxBridgeMm: 25.0,
      notes: "H2D single-nozzle envelope (325x320x325 mm on 350x320 mm physical bed)."),
    PrinterProfile(
      id: "bambu_h2d_dual", name: "Bambu Lab H2D (Dual Nozzle)", manufacturer: "Bambu Lab",
      tech: techFdm, kinematics: kinDualNozzleCoreXy,
      buildVolumeMm: [300.0, 320.0, 320.0], physicalBedMm: [350.0, 320.0], usableOriginOffsetMm: [25.0, 0.0],
      exclusionZones: h2dDualExclusions(), nozzleDiametersMm: bambuNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.04, 0.28], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: some(65), maxNozzleTempC: some(350), maxBedTempC: some(120),
      hardenedNozzle: true, multiMaterialSlots: 16, toolheads: 2, purge: purgeH2dDual(),
      defaultOverhangDeg: 55.0, minWallMm: 0.84, minClearanceMm: 0.15, maxBridgeMm: 25.0,
      notes: "H2D dual-nozzle overlap envelope (300x320x320 mm, 25 mm restricted edge strips)."),
    PrinterProfile(
      id: "prusa_mk4s", name: "Prusa MK4S", manufacturer: "Prusa Research",
      tech: techFdm, kinematics: kinBedslinger,
      buildVolumeMm: [250.0, 210.0, 220.0], physicalBedMm: [250.0, 210.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: prusaNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.05, 0.30], defaultLayerHeightMm: 0.20,
      enclosed: false, heatedChamberC: none(int), maxNozzleTempC: some(290), maxBedTempC: some(120),
      hardenedNozzle: false, multiMaterialSlots: 5, toolheads: 1, purge: purgePrusaMmu3(),
      defaultOverhangDeg: 55.0, minWallMm: 0.84, minClearanceMm: 0.15, maxBridgeMm: 25.0,
      notes: "High-flow Nextruder with 360-deg cooling and optional MMU3 (5 slots)."),
    PrinterProfile(
      id: "prusa_core_one", name: "Prusa CORE One", manufacturer: "Prusa Research",
      tech: techFdm, kinematics: kinCoreXy,
      buildVolumeMm: [250.0, 220.0, 270.0], physicalBedMm: [250.0, 220.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: prusaNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.05, 0.30], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: some(55), maxNozzleTempC: some(290), maxBedTempC: some(120),
      hardenedNozzle: false, multiMaterialSlots: 5, toolheads: 1, purge: purgePrusaMmu3(),
      defaultOverhangDeg: 55.0, minWallMm: 0.84, minClearanceMm: 0.15, maxBridgeMm: 25.0,
      notes: "Enclosed CoreXY with active chamber temperature control (55 C) and MMU3 support."),
    PrinterProfile(
      id: "prusa_xl", name: "Prusa XL (5-Toolhead)", manufacturer: "Prusa Research",
      tech: techFdm, kinematics: kinCoreXyToolchanger,
      buildVolumeMm: [360.0, 360.0, 360.0], physicalBedMm: [360.0, 360.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: prusaNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.05, 0.30], defaultLayerHeightMm: 0.20,
      enclosed: false, heatedChamberC: none(int), maxNozzleTempC: some(290), maxBedTempC: some(120),
      hardenedNozzle: false, multiMaterialSlots: 5, toolheads: 5, purge: purgePrusaXl(),
      defaultOverhangDeg: 50.0, minWallMm: 0.84, minClearanceMm: 0.20, maxBridgeMm: 22.0,
      notes: "Large-format 5-toolhead CoreXY toolchanger with minimal prime-tower waste."),
    PrinterProfile(
      id: "voron_24_250", name: "Voron 2.4 (250)", manufacturer: "Voron Design",
      tech: techFdm, kinematics: kinFlyingGantryCoreXy,
      buildVolumeMm: [250.0, 250.0, 250.0], physicalBedMm: [250.0, 250.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: voronNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.08, 0.30], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: some(300), maxBedTempC: some(110),
      hardenedNozzle: true, multiMaterialSlots: 8, toolheads: 1, purge: purgeVoronMmu(),
      defaultOverhangDeg: 45.0, minWallMm: 0.84, minClearanceMm: 0.20, maxBridgeMm: 20.0,
      notes: "Enclosed flying-gantry CoreXY (250 mm spec), ERCF/BoxTurtle compatible."),
    PrinterProfile(
      id: "voron_24_300", name: "Voron 2.4 (300)", manufacturer: "Voron Design",
      tech: techFdm, kinematics: kinFlyingGantryCoreXy,
      buildVolumeMm: [300.0, 300.0, 300.0], physicalBedMm: [300.0, 300.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: voronNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.08, 0.30], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: some(300), maxBedTempC: some(110),
      hardenedNozzle: true, multiMaterialSlots: 8, toolheads: 1, purge: purgeVoronMmu(),
      defaultOverhangDeg: 45.0, minWallMm: 0.84, minClearanceMm: 0.20, maxBridgeMm: 20.0,
      notes: "Enclosed flying-gantry CoreXY (300 mm spec)."),
    PrinterProfile(
      id: "voron_24_350", name: "Voron 2.4 (350)", manufacturer: "Voron Design",
      tech: techFdm, kinematics: kinFlyingGantryCoreXy,
      buildVolumeMm: [350.0, 350.0, 350.0], physicalBedMm: [350.0, 350.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: voronNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.08, 0.30], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: some(300), maxBedTempC: some(110),
      hardenedNozzle: true, multiMaterialSlots: 8, toolheads: 1, purge: purgeVoronMmu(),
      defaultOverhangDeg: 45.0, minWallMm: 0.84, minClearanceMm: 0.20, maxBridgeMm: 20.0,
      notes: "Enclosed flying-gantry CoreXY (350 mm spec)."),
    PrinterProfile(
      id: "creality_k1c", name: "Creality K1C", manufacturer: "Creality",
      tech: techFdm, kinematics: kinCoreXy,
      buildVolumeMm: [220.0, 220.0, 250.0], physicalBedMm: [220.0, 220.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: k1cNozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.10, 0.35], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: some(300), maxBedTempC: some(100),
      hardenedNozzle: true, multiMaterialSlots: 1, toolheads: 1, purge: purgeNone(),
      defaultOverhangDeg: 45.0, minWallMm: 0.84, minClearanceMm: 0.20, maxBridgeMm: 20.0,
      notes: "Enclosed single-spool CoreXY with tri-metal Unicorn hardened nozzle."),
    PrinterProfile(
      id: "creality_k2_plus", name: "Creality K2 Plus", manufacturer: "Creality",
      tech: techFdm, kinematics: kinCoreXy,
      buildVolumeMm: [350.0, 350.0, 350.0], physicalBedMm: [350.0, 350.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: k2Nozzles(), defaultNozzleMm: 0.4,
      xyResolutionMm: [0.05, 0.05], layerHeightRangeMm: [0.05, 0.30], defaultLayerHeightMm: 0.20,
      enclosed: true, heatedChamberC: some(60), maxNozzleTempC: some(350), maxBedTempC: some(120),
      hardenedNozzle: true, multiMaterialSlots: 16, toolheads: 1, purge: purgeBambuAms(),
      defaultOverhangDeg: 50.0, minWallMm: 0.84, minClearanceMm: 0.20, maxBridgeMm: 20.0,
      notes: "Large-format CoreXY with 60 C heated chamber and 16-slot CFS."),
    PrinterProfile(
      id: "elegoo_mars_5_ultra", name: "Elegoo Mars 5 Ultra", manufacturer: "Elegoo",
      tech: techMsla, kinematics: kinTiltReleaseLcd,
      buildVolumeMm: [153.36, 77.76, 165.0], physicalBedMm: [153.36, 77.76], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: newSeq[float](), defaultNozzleMm: 0.05,
      xyResolutionMm: [0.018, 0.018], layerHeightRangeMm: [0.01, 0.20], defaultLayerHeightMm: 0.05,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: none(int), maxBedTempC: none(int),
      hardenedNozzle: false, multiMaterialSlots: 1, toolheads: 1, purge: purgeNone(),
      defaultOverhangDeg: 30.0, minWallMm: 1.00, minClearanceMm: 0.15, maxBridgeMm: 2.5,
      notes: "9K tilt-release MSLA resin printer (18 um XY pixel pitch)."),
    PrinterProfile(
      id: "elegoo_saturn_4_ultra", name: "Elegoo Saturn 4 Ultra", manufacturer: "Elegoo",
      tech: techMsla, kinematics: kinTiltReleaseLcd,
      buildVolumeMm: [218.88, 122.88, 220.0], physicalBedMm: [218.88, 122.88], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: newSeq[float](), defaultNozzleMm: 0.05,
      xyResolutionMm: [0.019, 0.024], layerHeightRangeMm: [0.01, 0.20], defaultLayerHeightMm: 0.05,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: none(int), maxBedTempC: none(int),
      hardenedNozzle: false, multiMaterialSlots: 1, toolheads: 1, purge: purgeNone(),
      defaultOverhangDeg: 30.0, minWallMm: 1.00, minClearanceMm: 0.15, maxBridgeMm: 2.5,
      notes: "12K tilt-release MSLA resin printer (19x24 um XY pixel pitch)."),
    PrinterProfile(
      id: "formlabs_form_4", name: "Formlabs Form 4", manufacturer: "Formlabs",
      tech: techMsla, kinematics: kinMaskedSla,
      buildVolumeMm: [200.0, 125.0, 210.0], physicalBedMm: [200.0, 125.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: newSeq[float](), defaultNozzleMm: 0.05,
      xyResolutionMm: [0.050, 0.050], layerHeightRangeMm: [0.025, 0.20], defaultLayerHeightMm: 0.05,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: none(int), maxBedTempC: none(int),
      hardenedNozzle: false, multiMaterialSlots: 1, toolheads: 1, purge: purgeNone(),
      defaultOverhangDeg: 30.0, minWallMm: 1.00, minClearanceMm: 0.10, maxBridgeMm: 3.0,
      notes: "Low Force Display (LFD) masked SLA resin printer (50 um XY)."),
    PrinterProfile(
      id: "formlabs_fuse_1p", name: "Formlabs Fuse 1+", manufacturer: "Formlabs",
      tech: techSls, kinematics: kinLaserPowderBed,
      buildVolumeMm: [165.0, 165.0, 300.0], physicalBedMm: [165.0, 165.0], usableOriginOffsetMm: [0.0, 0.0],
      exclusionZones: newSeq[ExclusionZone](), nozzleDiametersMm: newSeq[float](), defaultNozzleMm: 0.11,
      xyResolutionMm: [0.110, 0.110], layerHeightRangeMm: [0.11, 0.11], defaultLayerHeightMm: 0.11,
      enclosed: true, heatedChamberC: none(int), maxNozzleTempC: none(int), maxBedTempC: none(int),
      hardenedNozzle: false, multiMaterialSlots: 1, toolheads: 1, purge: purgeNone(),
      defaultOverhangDeg: 90.0, minWallMm: 0.80, minClearanceMm: 0.50, maxBridgeMm: 165.0,
      notes: "Powder-bed SLS PA12 printer; self-supporting powder bed (no overhang/island limits)."),
  ]

proc buildMaterials(): seq[MaterialProfile] =
  result = @[
    MaterialProfile(
      id: "PLA", name: "PLA", tech: techFdm, densityGCm3: 1.24,
      nozzleTempC: some([195, 225]), bedTempC: some([55, 65]), chamberTempC: none(int),
      requiresEnclosure: false, requiresHardenedNozzle: false, shrinkagePct: 0.30, maxBridgeMm: 25.0,
      maxOverhangDeg: 50.0, minWallMm: 0.84, minClearanceMm: 0.20, maxVolumetricFlowMm3S: 21.0),
    MaterialProfile(
      id: "PETG", name: "PETG", tech: techFdm, densityGCm3: 1.27,
      nozzleTempC: some([225, 255]), bedTempC: some([70, 85]), chamberTempC: none(int),
      requiresEnclosure: false, requiresHardenedNozzle: false, shrinkagePct: 0.40, maxBridgeMm: 18.0,
      maxOverhangDeg: 45.0, minWallMm: 0.84, minClearanceMm: 0.25, maxVolumetricFlowMm3S: 16.0),
    MaterialProfile(
      id: "ABS", name: "ABS", tech: techFdm, densityGCm3: 1.05,
      nozzleTempC: some([240, 270]), bedTempC: some([95, 110]), chamberTempC: some(45),
      requiresEnclosure: true, requiresHardenedNozzle: false, shrinkagePct: 0.60, maxBridgeMm: 12.0,
      maxOverhangDeg: 45.0, minWallMm: 0.90, minClearanceMm: 0.25, maxVolumetricFlowMm3S: 18.0),
    MaterialProfile(
      id: "ASA", name: "ASA", tech: techFdm, densityGCm3: 1.07,
      nozzleTempC: some([245, 275]), bedTempC: some([95, 110]), chamberTempC: some(50),
      requiresEnclosure: true, requiresHardenedNozzle: false, shrinkagePct: 0.55, maxBridgeMm: 12.0,
      maxOverhangDeg: 45.0, minWallMm: 0.90, minClearanceMm: 0.25, maxVolumetricFlowMm3S: 18.0),
    MaterialProfile(
      id: "TPU", name: "TPU 95A", tech: techFdm, densityGCm3: 1.21,
      nozzleTempC: some([215, 240]), bedTempC: some([40, 60]), chamberTempC: none(int),
      requiresEnclosure: false, requiresHardenedNozzle: false, shrinkagePct: 0.80, maxBridgeMm: 8.0,
      maxOverhangDeg: 40.0, minWallMm: 1.20, minClearanceMm: 0.35, maxVolumetricFlowMm3S: 4.5),
    MaterialProfile(
      id: "PA_CF", name: "PA-CF (Carbon Fiber Nylon)", tech: techFdm, densityGCm3: 1.18,
      nozzleTempC: some([270, 300]), bedTempC: some([85, 100]), chamberTempC: some(60),
      requiresEnclosure: true, requiresHardenedNozzle: true, shrinkagePct: 0.30, maxBridgeMm: 15.0,
      maxOverhangDeg: 45.0, minWallMm: 1.00, minClearanceMm: 0.25, maxVolumetricFlowMm3S: 12.0),
    MaterialProfile(
      id: "RESIN_STD", name: "Standard Photopolymer Resin", tech: techMsla, densityGCm3: 1.15,
      nozzleTempC: none(array[2, int]), bedTempC: none(array[2, int]), chamberTempC: some(25),
      requiresEnclosure: true, requiresHardenedNozzle: false, shrinkagePct: 1.20, maxBridgeMm: 2.5,
      maxOverhangDeg: 30.0, minWallMm: 1.00, minClearanceMm: 0.15, maxVolumetricFlowMm3S: 0.0),
    MaterialProfile(
      id: "RESIN_TOUGH", name: "Tough / Engineering Resin", tech: techMsla, densityGCm3: 1.18,
      nozzleTempC: none(array[2, int]), bedTempC: none(array[2, int]), chamberTempC: some(25),
      requiresEnclosure: true, requiresHardenedNozzle: false, shrinkagePct: 1.00, maxBridgeMm: 3.0,
      maxOverhangDeg: 30.0, minWallMm: 0.80, minClearanceMm: 0.15, maxVolumetricFlowMm3S: 0.0),
    MaterialProfile(
      id: "SLS_PA12", name: "SLS Nylon 12 (PA12)", tech: techSls, densityGCm3: 1.01,
      nozzleTempC: none(array[2, int]), bedTempC: none(array[2, int]), chamberTempC: some(170),
      requiresEnclosure: true, requiresHardenedNozzle: false, shrinkagePct: 1.50, maxBridgeMm: 165.0,
      maxOverhangDeg: 90.0, minWallMm: 0.80, minClearanceMm: 0.50, maxVolumetricFlowMm3S: 0.0),
  ]

proc buildHeatInserts(): seq[HeatInsertSpec] =
  result = @[
    HeatInsertSpec(id: "M2", thread: "M2", insertOdMm: 3.2, insertLengthMm: 3.0, pilotHoleMm: 3.2, blindDepthMm: 4.0, minBossOdMm: 6.4, chamferMm: 0.4, chamferDeg: 45.0),
    HeatInsertSpec(id: "M2.5", thread: "M2.5", insertOdMm: 3.6, insertLengthMm: 4.0, pilotHoleMm: 3.6, blindDepthMm: 5.0, minBossOdMm: 7.2, chamferMm: 0.4, chamferDeg: 45.0),
    HeatInsertSpec(id: "M3_voron", thread: "M3", insertOdMm: 5.0, insertLengthMm: 4.0, pilotHoleMm: 4.0, blindDepthMm: 5.0, minBossOdMm: 8.5, chamferMm: 0.5, chamferDeg: 45.0),
    HeatInsertSpec(id: "M3_std", thread: "M3", insertOdMm: 4.6, insertLengthMm: 5.7, pilotHoleMm: 4.0, blindDepthMm: 6.7, minBossOdMm: 8.5, chamferMm: 0.5, chamferDeg: 45.0),
    HeatInsertSpec(id: "M4", thread: "M4", insertOdMm: 6.3, insertLengthMm: 8.1, pilotHoleMm: 5.6, blindDepthMm: 9.1, minBossOdMm: 11.0, chamferMm: 0.6, chamferDeg: 45.0),
    HeatInsertSpec(id: "M5", thread: "M5", insertOdMm: 7.5, insertLengthMm: 9.5, pilotHoleMm: 6.4, blindDepthMm: 10.5, minBossOdMm: 13.0, chamferMm: 0.7, chamferDeg: 45.0),
  ]

var printersCache: seq[PrinterProfile]
var materialsCache: seq[MaterialProfile]
var heatInsertsCache: seq[HeatInsertSpec]

proc printersTable*(): seq[PrinterProfile] =
  if printersCache.len == 0:
    printersCache = buildPrinters()
  printersCache

proc materialsTable*(): seq[MaterialProfile] =
  if materialsCache.len == 0:
    materialsCache = buildMaterials()
  materialsCache

proc heatInsertsTable*(): seq[HeatInsertSpec] =
  if heatInsertsCache.len == 0:
    heatInsertsCache = buildHeatInserts()
  heatInsertsCache

func normalizeKey(s: string): string =
  result = s.strip().toLowerAscii()
  for i in 0..<result.len:
    if result[i] in {'-', ' ', '/'}:
      result[i] = '_'

proc getPrinter*(id: string): Option[PrinterProfile] =
  let key = normalizeKey(id)
  let canonical =
    case key
    of "a1_mini", "a1mini": "bambu_a1_mini"
    of "a1": "bambu_a1"
    of "p1s": "bambu_p1s"
    of "x1c", "x1_carbon", "bambu_x1_carbon": "bambu_x1c"
    of "h2d", "h2d_single": "bambu_h2d_single"
    of "h2d_dual": "bambu_h2d_dual"
    of "mk4s": "prusa_mk4s"
    of "core_one", "coreone": "prusa_core_one"
    of "xl": "prusa_xl"
    of "voron_2.4_250", "voron_2_4_250", "voron24_250", "voron_24_250mm":
      "voron_24_250"
    of "voron_2.4_300", "voron_2_4_300", "voron24_300", "voron_24_300mm":
      "voron_24_300"
    of "voron_2.4_350", "voron_2_4_350", "voron24_350", "voron_24_350mm":
      "voron_24_350"
    of "k1c": "creality_k1c"
    of "k2_plus", "k2plus": "creality_k2_plus"
    of "mars_5_ultra", "mars5_ultra", "mars5ultra": "elegoo_mars_5_ultra"
    of "saturn_4_ultra", "saturn4_ultra", "saturn4ultra":
      "elegoo_saturn_4_ultra"
    of "form_4", "form4": "formlabs_form_4"
    of "fuse_1p", "fuse_1+", "fuse1p", "fuse_1_plus", "formlabs_fuse_1+":
      "formlabs_fuse_1p"
    else: key
  for p in printersTable():
    if p.id == canonical:
      return some(p)
  none(PrinterProfile)

proc listPrinters*(tech: Option[Tech] = none(Tech)): seq[PrinterProfile] =
  for p in printersTable():
    if tech.isNone or p.tech == tech.get:
      result.add(p)

proc getMaterial*(id: string): Option[MaterialProfile] =
  let key = normalizeKey(id)
  let canonical =
    case key
    of "pla": "PLA"
    of "petg": "PETG"
    of "abs": "ABS"
    of "asa": "ASA"
    of "tpu", "tpu_95a": "TPU"
    of "pa_cf", "pacf": "PA_CF"
    of "resin", "resin_std", "std_resin": "RESIN_STD"
    of "tough_resin", "resin_tough": "RESIN_TOUGH"
    of "pa12", "sls_pa12": "SLS_PA12"
    else: ""
  if canonical.len == 0:
    for m in materialsTable():
      if normalizeKey(m.id) == key:
        return some(m)
    return none(MaterialProfile)
  for m in materialsTable():
    if m.id == canonical:
      return some(m)
  none(MaterialProfile)

proc listMaterials*(tech: Option[Tech] = none(Tech)): seq[MaterialProfile] =
  for m in materialsTable():
    if tech.isNone or m.tech == tech.get:
      result.add(m)

proc getHeatInsert*(id: string): Option[HeatInsertSpec] =
  let key = normalizeKey(id)
  let canonical =
    case key
    of "m2": "M2"
    of "m2.5", "m2_5": "M2.5"
    of "m3", "m3_voron", "m3x5x4": "M3_voron"
    of "m3_std", "m3_standard": "M3_std"
    of "m4": "M4"
    of "m5": "M5"
    else: ""
  if canonical.len == 0:
    for h in heatInsertsTable():
      if normalizeKey(h.id) == key:
        return some(h)
    return none(HeatInsertSpec)
  for h in heatInsertsTable():
    if h.id == canonical:
      return some(h)
  none(HeatInsertSpec)

proc listHeatInserts*(): seq[HeatInsertSpec] =
  heatInsertsTable()

proc defaultMaterialForPrinter*(printer: PrinterProfile): MaterialProfile =
  case printer.tech
  of techFdm: getMaterial("PLA").get
  of techMsla: getMaterial("RESIN_STD").get
  of techSls: getMaterial("SLS_PA12").get

# ---------------------------------------------------------------------------
# JSON (serde field order as declared in Rust)
# ---------------------------------------------------------------------------

func jsonNum(x: float): JsonNode =
  if x != x or x == Inf or x == NegInf: newJNull() else: %x

func optIntJson(v: Option[int]): JsonNode =
  if v.isSome: %v.get else: newJNull()

func optFloatJson(v: Option[float]): JsonNode =
  if v.isSome: jsonNum(v.get) else: newJNull()

func optPairJson(v: Option[array[2, int]]): JsonNode =
  if v.isSome: %*[v.get[0], v.get[1]] else: newJNull()

proc toJson*(ez: ExclusionZone): JsonNode =
  %*{
    "name": ez.name,
    "x_min_mm": jsonNum(ez.xMinMm),
    "y_min_mm": jsonNum(ez.yMinMm),
    "x_max_mm": jsonNum(ez.xMaxMm),
    "y_max_mm": jsonNum(ez.yMaxMm),
    "z_min_mm": jsonNum(ez.zMinMm),
    "z_max_mm": optFloatJson(ez.zMaxMm),
    "reason": ez.reason,
  }

proc toJson*(p: PurgeModel): JsonNode =
  %*{
    "supported": p.supported,
    "purge_volume_mm3_per_swap": jsonNum(p.purgeVolumeMm3PerSwap),
    "purge_mass_g_per_swap": jsonNum(p.purgeMassGPerSwap),
    "swap_time_s": jsonNum(p.swapTimeS),
  }

proc toJson*(p: PrinterProfile): JsonNode =
  var ezs = newJArray()
  for ez in p.exclusionZones:
    ezs.add(toJson(ez))
  var nozzles = newJArray()
  for n in p.nozzleDiametersMm:
    nozzles.add(jsonNum(n))
  %*{
    "id": p.id,
    "name": p.name,
    "manufacturer": p.manufacturer,
    "tech": p.tech.techName,
    "kinematics": p.kinematics.kinematicsName,
    "build_volume_mm": %*[jsonNum(p.buildVolumeMm[0]), jsonNum(p.buildVolumeMm[1]), jsonNum(p.buildVolumeMm[2])],
    "physical_bed_mm": %*[jsonNum(p.physicalBedMm[0]), jsonNum(p.physicalBedMm[1])],
    "usable_origin_offset_mm": %*[jsonNum(p.usableOriginOffsetMm[0]), jsonNum(p.usableOriginOffsetMm[1])],
    "exclusion_zones": ezs,
    "nozzle_diameters_mm": nozzles,
    "default_nozzle_mm": jsonNum(p.defaultNozzleMm),
    "xy_resolution_mm": %*[jsonNum(p.xyResolutionMm[0]), jsonNum(p.xyResolutionMm[1])],
    "layer_height_range_mm": %*[jsonNum(p.layerHeightRangeMm[0]), jsonNum(p.layerHeightRangeMm[1])],
    "default_layer_height_mm": jsonNum(p.defaultLayerHeightMm),
    "enclosed": p.enclosed,
    "heated_chamber_c": optIntJson(p.heatedChamberC),
    "max_nozzle_temp_c": optIntJson(p.maxNozzleTempC),
    "max_bed_temp_c": optIntJson(p.maxBedTempC),
    "hardened_nozzle": p.hardenedNozzle,
    "multi_material_slots": p.multiMaterialSlots,
    "toolheads": p.toolheads,
    "purge": toJson(p.purge),
    "default_overhang_deg": jsonNum(p.defaultOverhangDeg),
    "min_wall_mm": jsonNum(p.minWallMm),
    "min_clearance_mm": jsonNum(p.minClearanceMm),
    "max_bridge_mm": jsonNum(p.maxBridgeMm),
    "notes": p.notes,
  }

proc toJson*(m: MaterialProfile): JsonNode =
  %*{
    "id": m.id,
    "name": m.name,
    "tech": m.tech.techName,
    "density_g_cm3": jsonNum(m.densityGCm3),
    "nozzle_temp_c": optPairJson(m.nozzleTempC),
    "bed_temp_c": optPairJson(m.bedTempC),
    "chamber_temp_c": optIntJson(m.chamberTempC),
    "requires_enclosure": m.requiresEnclosure,
    "requires_hardened_nozzle": m.requiresHardenedNozzle,
    "shrinkage_pct": jsonNum(m.shrinkagePct),
    "max_bridge_mm": jsonNum(m.maxBridgeMm),
    "max_overhang_deg": jsonNum(m.maxOverhangDeg),
    "min_wall_mm": jsonNum(m.minWallMm),
    "min_clearance_mm": jsonNum(m.minClearanceMm),
    "max_volumetric_flow_mm3_s": jsonNum(m.maxVolumetricFlowMm3S),
  }

proc toJson*(h: HeatInsertSpec): JsonNode =
  %*{
    "id": h.id,
    "thread": h.thread,
    "insert_od_mm": jsonNum(h.insertOdMm),
    "insert_length_mm": jsonNum(h.insertLengthMm),
    "pilot_hole_mm": jsonNum(h.pilotHoleMm),
    "blind_depth_mm": jsonNum(h.blindDepthMm),
    "min_boss_od_mm": jsonNum(h.minBossOdMm),
    "chamfer_mm": jsonNum(h.chamferMm),
    "chamfer_deg": jsonNum(h.chamferDeg),
  }
