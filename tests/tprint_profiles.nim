## Printer/material/heat-insert profile tables and alias normalization.
##
## Ported from `drawingbadger-print/src/profiles.rs` tests.

import std/[options, unittest]

import builderbadger/print/profiles
import builderbadger/print/errors

suite "profiles":
  test "counts and unique IDs":
    check printersTable().len == 18
    check materialsTable().len == 9
    check heatInsertsTable().len == 6
    check listPrinters().len == 18
    check listPrinters(some(techFdm)).len == 14
    check listPrinters(some(techMsla)).len == 3
    check listPrinters(some(techSls)).len == 1
    check listMaterials(some(techFdm)).len == 6
    check listMaterials(some(techMsla)).len == 2
    check listMaterials(some(techSls)).len == 1

  test "aliases and normalization":
    check getPrinter("P1S").get.id == "bambu_p1s"
    check getPrinter("bambu-p1s").get.id == "bambu_p1s"
    check getPrinter("voron 2.4 350").get.id == "voron_24_350"
    check getPrinter("fuse 1+").get.id == "formlabs_fuse_1p"
    check getPrinter("h2d").get.id == "bambu_h2d_single"
    check getPrinter("h2d_dual").get.id == "bambu_h2d_dual"
    check getPrinter("voron_2_4_250").get.id == "voron_24_250"
    check getPrinter("voron_2_4_300").get.id == "voron_24_300"
    check getPrinter("voron_2_4_350").get.id == "voron_24_350"
    check getPrinter("nonexistent").isNone
    check getMaterial("pa-cf").get.id == "PA_CF"
    check getMaterial("PA_CF").get.requiresEnclosure
    check getMaterial("PA_CF").get.requiresHardenedNozzle
    check getMaterial("pa12").get.id == "SLS_PA12"
    check getMaterial("resin").get.id == "RESIN_STD"
    check getMaterial("PLA").get.densityGCm3 == 1.24
    check getHeatInsert("m3").get.id == "M3_voron"
    check getHeatInsert("M3-std").get.id == "M3_std"
    check getHeatInsert("m2_5").get.id == "M2.5"
    check listHeatInserts().len == 6

  test "exclusion zones and defaults":
    let p1s = getPrinter("bambu_p1s").get
    check p1s.exclusionZones.len == 1
    check p1s.exclusionZones[0].xMaxMm == 18.0
    check p1s.exclusionZones[0].yMaxMm == 28.0
    let h2dDual = getPrinter("bambu_h2d_dual").get
    check h2dDual.buildVolumeMm == [300.0, 320.0, 320.0]
    check h2dDual.physicalBedMm == [350.0, 320.0]
    check h2dDual.usableOriginOffsetMm == [25.0, 0.0]
    check h2dDual.exclusionZones.len == 2
    check h2dDual.exclusionZones[0].name == "left_nozzle_only_zone"
    check defaultMaterialForPrinter(
      getPrinter("formlabs_form_4").get).id == "RESIN_STD"
    check defaultMaterialForPrinter(
      getPrinter("formlabs_fuse_1p").get).id == "SLS_PA12"
    check defaultMaterialForPrinter(p1s).id == "PLA"

  test "parseTech":
    check parseTech("fdm") == techFdm
    check parseTech("sla") == techMsla
    check parseTech("MSLA") == techMsla
    check parseTech("sls") == techSls
    expect InvalidUnitError:
      discard parseTech("binder_jet")

  test "heat insert dimensions":
    let m3 = getHeatInsert("M3_voron").get
    check m3.pilotHoleMm == 4.0
    check m3.blindDepthMm == 5.0
    check m3.minBossOdMm == 8.5
    let m5 = getHeatInsert("m5").get
    check m5.insertOdMm == 7.5
    check m5.insertLengthMm == 9.5
