## CNC machinability DFM audit.
##
## Golden summaries captured from the Rust reference
## `drawingbadger-cad cnc-check <script>.drawingbadger --json` for the same geometry built
## here with core primitives + CSG.

import std/[math, options, strutils, unittest]
import builderbadger/cad/[cnc_dfm, errors]
import builderbadger/core/[boolean, mesh, primitives, scene, units, vecmath]

proc plate(sx, sy, sz, boreR, boreH: float): PolyMesh =
  let a = makeBox(sx, sy, sz, 0'u32)
  let b = makeCylinder(boreR, boreH, 32, 1'u32)
  booleanOp(a, b, boDifference, some("bore"), 1'u32)

proc sceneOf(name: string, m: PolyMesh): Scene =
  result = newScene()
  discard result.setPart(name, m)

proc checkById(r: CncReport, id: string): CncCheck =
  for c in r.checks:
    if c.id == id:
      return c
  raise newException(ValueError, "missing check " & id)

suite "CNC DFM audit":
  test "clean flange passes all six checks":
    let r = auditCncMesh("plate", plate(60, 40, 10, 5.0, 20), defaultCncOptions())
    check r.checks.len == 6
    check r.overall == ccsPass
    check r.boreCount == 1
    check r.estimatedSetups == 1
    check r.sizeMm == [60.0, 40.0, 10.0]
    check r.partName == "plate"
    check r.machine == cmThreeAxis
    check r.material == cmAlu6061
    check checkById(r, "watertight_solid").status == ccsPass
    check checkById(r, "watertight_solid").summary == "closed manifold solid (V=72, F=144)"
    check checkById(r, "bore_depth_ratio").summary ==
      "1 bore(s), max L/D=1.00 (Ø10.00mm × 10.00mm deep (L/D=1.0))"
    check checkById(r, "internal_corner_radius").summary ==
      "smallest internal concave fillet R=5.00mm >= min tool R=1.00mm"
    check checkById(r, "thin_wall_chatter").summary ==
      "wall_p01=10.00mm (med=10.00mm) >= Alu6061 floor 0.80mm"
    check checkById(r, "standard_drill_size").summary ==
      "all 1 bore(s) match standard metric drill/ream sizes"
    check checkById(r, "setup_accessibility").summary ==
      "1 estimated setup(s) on 3-axis VMC (1 bore axis/axes)"

  test "deep narrow bore fails the L/D check":
    let r = auditCncMesh("block", plate(30, 30, 40, 1.5, 50), defaultCncOptions())
    let bore = checkById(r, "bore_depth_ratio")
    check bore.status == ccsFail
    check bore.summary == "excessive bore aspect ratio: Ø3.00mm × 40.00mm deep (L/D=13.3)"
    check bore.hint == some("widen bore diameter, reduce depth, or drill from both sides")
    check r.overall == ccsFail
    check checkById(r, "thin_wall_chatter").summary ==
      "wall_p01=13.57mm (med=23.98mm) >= Alu6061 floor 0.80mm"

  test "warn threshold for L/D between 4 and 8":
    # Ø2 bore 10 mm deep -> L/D = 5.
    let r = auditCncMesh("warn", plate(30, 30, 10, 1.0, 30), defaultCncOptions())
    let bore = checkById(r, "bore_depth_ratio")
    check bore.status == ccsWarn
    check bore.summary.startsWith("deep bore detected:")
    check r.overall == ccsWarn

  test "sharp untagged concave corners warn on mills and pass on lathes":
    # A blind pocket has genuine concave plane-plane edges (unlike a
    # through-hole rim, which is convex).
    let a = makeBox(40, 40, 10, 0'u32)
    var b = makeBox(10, 10, 6, 1'u32)
    b.translate(vec3(0, 0, 2))
    var m = booleanOp(a, b, boDifference, some("pocket"), 1'u32)
    m.clearSurfaces()
    let mill = auditCncMesh("mill", m, defaultCncOptions())
    let corner = checkById(mill, "internal_corner_radius")
    check corner.status == ccsWarn
    check corner.summary.endsWith("sharp internal concave edge(s) with R=0mm detected")
    let lathe = auditCncMesh(
      "lathe", m, CncOptions(
        machine: cmLathe, material: cmAlu6061,
        minEndmillRadiusMm: 1.0, scaleToMm: 1.0))
    check checkById(lathe, "internal_corner_radius").status == ccsPass
    check checkById(lathe, "internal_corner_radius").summary ==
      "no tight or sharp internal pocket corners detected"

  test "tight fillet warns when below the target endmill radius":
    let opts = CncOptions(
      machine: cmThreeAxis, material: cmAlu6061,
      minEndmillRadiusMm: 10.0, scaleToMm: 1.0)
    let r = auditCncMesh("tight", plate(60, 40, 10, 5.0, 20), opts)
    let corner = checkById(r, "internal_corner_radius")
    check corner.status == ccsWarn
    check corner.summary == "tight internal fillet R=5.00mm < target endmill R=10.00mm"

  test "non-standard bore diameter warns":
    # 4.77 mm bore is not a 0.5 mm increment nor a tap drill.
    let r = auditCncMesh("odd", plate(60, 40, 10, 2.385, 20), defaultCncOptions())
    let drill = checkById(r, "standard_drill_size")
    check drill.status == ccsWarn
    check drill.summary == "non-standard bore diameter(s): Ø4.770mm"

  test "material wall floors":
    check cmSteel304.minWallMm == 0.5
    check cmAlu6061.minWallMm == 0.8
    check cmBrass360.minWallMm == 0.8
    check cmDelrin.minWallMm == 1.5

  test "delrin thin wall fails":
    # A thin plate has p01 wall ~= its thickness (1 mm < 1.5 * 0.7).
    let thin = makeBox(40, 40, 1.0, 0'u32)
    let opts = CncOptions(
      machine: cmThreeAxis, material: cmDelrin,
      minEndmillRadiusMm: 1.0, scaleToMm: 1.0)
    let r = auditCncMesh("thin", thin, opts)
    check checkById(r, "thin_wall_chatter").status == ccsFail

  test "empty mesh is rejected":
    expect InvalidGeometryError:
      discard auditCncMesh("empty", newPolyMesh(), defaultCncOptions())

  test "machine and material parsing":
    check parseMachine("3axis") == cmThreeAxis
    check parseMachine("5-axis") == cmFiveAxis
    check parseMachine("lathe") == cmLathe
    check parseMachine("VMC") == cmThreeAxis
    expect InvalidOptionError:
      discard parseMachine("6axis")
    check parseMaterial("alu6061") == cmAlu6061
    check parseMaterial("SS304") == cmSteel304
    check parseMaterial("brass") == cmBrass360
    check parseMaterial("pom") == cmDelrin
    expect InvalidOptionError:
      discard parseMaterial("unobtainium")
    check cmThreeAxis.label == "3-axis VMC"
    check cmFiveAxis.label == "5-axis Mill"
    check cmLathe.label == "CNC Lathe"
    check ccsPass.asStr == "pass"
    check ccsWarn.asStr == "warn"
    check ccsFail.asStr == "fail"

  test "scene audit scales from the scene unit to millimetres":
    var s = newScene()
    s.setUnit(Unit.Inch)
    discard s.setPart("box", makeBox(2, 1, 0.5, 0'u32))
    let reports = auditCncScene(s, defaultCncOptions())
    check reports.len == 1
    check abs(reports[0].sizeMm[0] - 50.8) < 1e-9
    check abs(reports[0].sizeMm[1] - 25.4) < 1e-9
    check abs(reports[0].sizeMm[2] - 12.7) < 1e-9

  test "scene audit rejects an empty scene":
    expect InvalidGeometryError:
      discard auditCncScene(newScene(), defaultCncOptions())

  test "scene audit skips empty parts":
    var s = newScene()
    discard s.setPart("solid", makeBox(10, 10, 10, 0'u32))
    discard s.setPart("empty", newPolyMesh())
    let reports = auditCncScene(s, defaultCncOptions())
    check reports.len == 1
    check reports[0].partName == "solid"
