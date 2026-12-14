## DFM audit: all 9 checks, scene clearance, AMS swaps, bed adhesion.
##
## Ported/adapted from `drawingbadger-print/src/dfm.rs` tests and
## `tests/library_pipeline.rs::test_all_9_dfm_checks_pass_and_fail_e2e`.

import std/[json, math, options, sets, strutils, tables, unittest]

import builderbadger/core/[boolean, curves, mesh, ops, primitives, vecmath]
import builderbadger/print/[dfm, profiles, units]

proc boxAt(sx: float, sy: float, sz: float, tx: float, ty: float,
    tz: float, opId: uint32): PolyMesh =
  result = makeBox(sx, sy, sz, opId)
  result.translate(vec3(tx, ty, tz))

proc part(name: string, mesh: PolyMesh): PrintPart =
  PrintPart(name: name, mesh: mesh, group: none(string))

suite "dfm":
  test "clean box passes all checks":
    var boxM = boxAt(40.0, 40.0, 20.0, 0.0, 0.0, 10.0, 1)
    discard boxM
    let rep = auditMesh(boxM, getPrinter("bambu_p1s").get,
      getMaterial("PLA").get, defaultDfmOptions())
    check rep.printable
    check rep.faceSeverities.len == boxM.faces.len
    check rep.checks["watertight"] == dcsPass
    check rep.checks["build_volume"] == dcsPass
    check rep.checks["overhangs"] == dcsPass
    check rep.checks["floating_islands"] == dcsPass
    check rep.checks["bridges"] == dcsPass
    check rep.checks["wall_thickness"] == dcsPass
    check rep.checks["bed_adhesion"] == dcsPass
    check rep.checks["clearance"] == dcsPass
    check rep.checks["material_and_swaps"] == dcsPass
    check rep.stats.thinWallFaceCount == 0
    check abs(rep.stats.bedContactAreaMm2 - 1600.0) < 1e-4
    check fsBedContact in rep.faceSeverities.toHashSet

  test "open mesh fails watertight only on boundary faces":
    var m = makeBox(30.0, 30.0, 20.0, 1)
    discard m.faces.pop()
    let rep = auditMesh(m, getPrinter("bambu_p1s").get,
      getMaterial("PLA").get, defaultDfmOptions())
    check not rep.printable
    check rep.checks["watertight"] == dcsFail
    var okCount = 0
    for s in rep.faceSeverities:
      if s != fsCritical:
        inc okCount
    check okCount >= 1

  test "build volume and exclusion zones":
    let p1s = getPrinter("bambu_p1s").get
    let mini = getPrinter("bambu_a1_mini").get
    let h2dDual = getPrinter("bambu_h2d_dual").get
    let pla = getMaterial("PLA").get
    let big = makeBox(300.0, 300.0, 50.0, 1)
    check not auditMesh(big, mini, pla,
      defaultDfmOptions()).printable
    check auditMesh(big, mini, pla,
      defaultDfmOptions()).checks["build_volume"] == dcsFail
    let hitCutter = makeBox(250.0, 250.0, 20.0, 1)
    let repCutter = auditMesh(hitCutter, p1s, pla, defaultDfmOptions())
    check repCutter.checks["build_volume"] == dcsFail
    var hasExclusion = false
    for iss in repCutter.issues:
      if iss.message.contains("exclusion zone"):
        hasExclusion = true
    check hasExclusion
    let okH2d = makeBox(280.0, 280.0, 20.0, 1)
    check auditMesh(okH2d, h2dDual, pla,
      defaultDfmOptions()).checks["build_volume"] == dcsPass
    let badH2d = makeBox(310.0, 280.0, 20.0, 1)
    check auditMesh(badH2d, h2dDual, pla,
      defaultDfmOptions()).checks["build_volume"] == dcsFail

  test "overhangs sine convention and SLS skip":
    let a1 = getPrinter("bambu_a1").get
    let mk4s = getPrinter("prusa_mk4s").get
    let fuse = getPrinter("formlabs_fuse_1p").get
    let pla = getMaterial("PLA").get
    let pa12 = getMaterial("SLS_PA12").get
    let h = 20.0
    let rBot = 10.0
    let steep = makeCone(rBot,
      rBot + h * tan(toRadians(70.0)), h, 32, 1)
    let repA1 = auditMesh(steep, a1, pla, defaultDfmOptions())
    check repA1.checks["overhangs"] == dcsFail
    check repA1.stats.overhangAreaMm2 > 100.0
    let gentle = makeCone(rBot,
      rBot + h * tan(toRadians(35.0)), h, 32, 1)
    check auditMesh(gentle, a1, pla,
      defaultDfmOptions()).checks["overhangs"] == dcsPass
    let midCone = makeCone(rBot,
      rBot + h * tan(toRadians(48.0)), h, 32, 1)
    var opts55 = defaultDfmOptions()
    opts55.overhangDeg = some(55.0)
    check auditMesh(midCone, mk4s, pla,
      opts55).checks["overhangs"] == dcsPass
    check auditMesh(steep, fuse, pa12,
      defaultDfmOptions()).checks["overhangs"] == dcsPass

  test "floating islands disconnected box and cone tip":
    let p1s = getPrinter("bambu_p1s").get
    let pla = getMaterial("PLA").get
    var grounded = boxAt(40.0, 40.0, 20.0, 0.0, 0.0, 10.0, 1)
    var floating = boxAt(12.0, 12.0, 10.0, 0.0, 0.0, 30.0, 2)
    var combined = grounded
    combined.appendMesh(floating)
    let rep1 = auditMesh(combined, p1s, pla, defaultDfmOptions())
    check not rep1.printable
    check rep1.checks["floating_islands"] == dcsFail
    check rep1.stats.floatingIslandCount >= 1
    var base = boxAt(40.0, 40.0, 5.0, 0.0, 0.0, 2.5, 1)
    var invCone = makeCone(0.0, 8.0, 10.0, 16, 2)
    invCone.translate(vec3(0.0, 0.0, 15.0))
    var withTip = base
    withTip.appendMesh(invCone)
    check auditMesh(withTip, p1s, pla,
      defaultDfmOptions()).checks["floating_islands"] == dcsFail

  test "floating cylinder inside hollow bore is detected":
    let p1s = getPrinter("bambu_p1s").get
    let pla = getMaterial("PLA").get
    let outerTube = makeExtrude2dWithHoles(
      @[(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)],
      @[@[(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)]],
      0.0, 30.0, 1)
    var innerFloat = makeCylinder(4.0, 10.0, 16, 2)
    innerFloat.translate(vec3(0.0, 0.0, 20.0))
    var nested = outerTube
    nested.appendMesh(innerFloat)
    check auditMesh(nested, p1s, pla,
      defaultDfmOptions()).checks["floating_islands"] == dcsFail

  test "bridge vs unsupported ceiling and cantilever":
    let p1s = getPrinter("bambu_p1s").get
    let pla = getMaterial("PLA").get
    let form4 = getPrinter("formlabs_form_4").get
    let resin = getMaterial("RESIN_STD").get
    proc makeUArch(gap: float): PolyMesh =
      let pw = 6.0
      let pd = 10.0
      let ph = 15.0
      var p1 = boxAt(pw, pd, ph, -(gap * 0.5 + pw * 0.5), 0.0, ph * 0.5, 1)
      var p2 = boxAt(pw, pd, ph, gap * 0.5 + pw * 0.5, 0.0, ph * 0.5, 2)
      var top = boxAt(gap + 2.0 * pw, pd, 5.0, 0.0, 0.0, ph + 2.5, 3)
      let u1 = booleanOp(p1, p2, boUnion, none(string), 4)
      booleanOp(u1, top, boUnion, none(string), 5)
    let arch12 = makeUArch(12.0)
    let rep12 = auditMesh(arch12, p1s, pla, defaultDfmOptions())
    check rep12.printable
    check rep12.checks["bridges"] == dcsPass
    check rep12.stats.bridgeFaceCount > 0
    check auditMesh(arch12, form4, resin,
      defaultDfmOptions()).checks["bridges"] == dcsFail
    let arch40 = makeUArch(40.0)
    check auditMesh(arch40, p1s, pla,
      defaultDfmOptions()).checks["bridges"] == dcsFail
    let col = boxAt(15.0, 20.0, 25.0, 0.0, 0.0, 12.5, 1)
    let lip = boxAt(12.0, 20.0, 4.0, 13.5, 0.0, 23.0, 2)
    let canti = booleanOp(col, lip, boUnion, none(string), 3)
    let repCanti = auditMesh(canti, p1s, pla, defaultDfmOptions())
    check repCanti.checks["bridges"] == dcsFail
    check repCanti.stats.unsupportedCeilingCount > 0

  test "wall thickness and skip":
    let p1s = getPrinter("bambu_p1s").get
    let pla = getMaterial("PLA").get
    var b = boxAt(20.0, 20.0, 20.0, 0.0, 0.0, 10.0, 1)
    let shelled = shellSolid(b, 0.35, true, 2)
    let repThin = auditMesh(shelled, p1s, pla, defaultDfmOptions())
    check repThin.checks["wall_thickness"] == dcsFail
    check repThin.checks["floating_islands"] == dcsPass
    check repThin.stats.thinWallFaceCount > 0
    check repThin.stats.minWallMeasuredMm.get < 0.5
    var opts = defaultDfmOptions()
    opts.skipWallThickness = true
    check auditMesh(shelled, p1s, pla,
      opts).checks["wall_thickness"] == dcsSkipped

  test "bed adhesion slender tower and tipping COM":
    let a1 = getPrinter("bambu_a1").get
    let pla = getMaterial("PLA").get
    let tower = boxAt(10.0, 10.0, 80.0, 0.0, 0.0, 40.0, 1)
    let repTower = auditMesh(tower, a1, pla, defaultDfmOptions())
    check repTower.checks["bed_adhesion"] == dcsWarn
    check abs(repTower.stats.heightToWidthRatio - 8.0) < 1e-3
    let foot = boxAt(10.0, 10.0, 10.0, 0.0, 0.0, 5.0, 1)
    let arm = boxAt(60.0, 10.0, 10.0, 25.0, 0.0, 15.0, 2)
    let tipL = booleanOp(foot, arm, boUnion, none(string), 3)
    let repTip = auditMesh(tipL, a1, pla, defaultDfmOptions())
    check not repTip.printable
    check repTip.checks["bed_adhesion"] == dcsFail

  test "audit scene multi-part clearance":
    let fuse = getPrinter("formlabs_fuse_1p").get
    let pa12 = getMaterial("SLS_PA12").get
    let a = boxAt(20.0, 20.0, 20.0, -10.05, 0.0, 10.0, 1)
    let b = boxAt(20.0, 20.0, 20.0, 10.05, 0.0, 10.0, 2)
    let repTight = auditScene(@[part("left", a), part("right", b)],
      fuse, pa12, defaultDfmOptions())
    check not repTight.printable
    check repTight.checks["clearance"] == dcsFail
    check abs(repTight.stats.minPartClearanceMm.get - 0.10) < 1e-3
    let a2 = boxAt(20.0, 20.0, 20.0, -10.4, 0.0, 10.0, 1)
    let b2 = boxAt(20.0, 20.0, 20.0, 10.4, 0.0, 10.0, 2)
    let repOk = auditScene(@[part("left", a2), part("right", b2)],
      fuse, pa12, defaultDfmOptions())
    check repOk.printable
    check repOk.checks["clearance"] == dcsPass
    check abs(repOk.stats.minPartClearanceMm.get - 0.80) < 1e-3

  test "AMS swaps and purge mass comparison":
    let p1s = getPrinter("bambu_p1s").get
    let xl = getPrinter("prusa_xl").get
    let pla = getMaterial("PLA").get
    var m = boxAt(20.0, 20.0, 5.0, 0.0, 0.0, 2.5, 1)
    for band in 1..5:
      var b = boxAt(20.0, 20.0, 5.0, 0.0, 0.0,
        2.5 + float(band) * 5.0, uint32(band + 1))
      let matId = uint16(band mod 2)
      for f in mitems(b.faces):
        f.matId = matId
      m.appendMesh(b)
    while m.materials.len < 2:
      m.materials.add(defaultMaterial())
    let repP1s = auditMesh(m, p1s, pla, defaultDfmOptions())
    let repXl = auditMesh(m, xl, pla, defaultDfmOptions())
    check repP1s.stats.uniqueMaterials == 2
    check repP1s.stats.amsSwapCount >= 5
    check repP1s.stats.purgeMassG > repXl.stats.purgeMassG * 5.0
    let mars = getPrinter("elegoo_mars_5_ultra").get
    let repBad = auditMesh(m, mars, pla, defaultDfmOptions())
    check not repBad.printable
    check repBad.checks["material_and_swaps"] == dcsFail

  test "collinear bed hull safety":
    var m = newPolyMesh()
    let v0 = m.addVert(vec3(-10.0, 0.0, 0.0))
    let v1 = m.addVert(vec3(10.0, 0.0, 0.0))
    let v2 = m.addVert(vec3(-10.0, -5.0, 20.0))
    let v3 = m.addVert(vec3(10.0, -5.0, 20.0))
    let v4 = m.addVert(vec3(-10.0, 5.0, 20.0))
    let v5 = m.addVert(vec3(10.0, 5.0, 20.0))
    discard m.addFace(@[v0, v1, v3, v2], 1, none(string))
    discard m.addFace(@[v1, v0, v4, v5], 1, none(string))
    discard m.addFace(@[v2, v3, v5, v4], 1, none(string))
    discard m.addFace(@[v0, v2, v4], 1, none(string))
    discard m.addFace(@[v1, v5, v3], 1, none(string))
    discard m.ensureOutwardWinding()
    let rep = auditMesh(m, getPrinter("bambu_p1s").get,
      getMaterial("PLA").get, defaultDfmOptions())
    check not rep.printable
    check rep.checks["bed_adhesion"] == dcsFail
    check rep.stats.heightToWidthRatio.isFinite

  test "closed hollow box ceiling bridges":
    let p1s = getPrinter("bambu_p1s").get
    let pla = getMaterial("PLA").get
    var outer = boxAt(16.0, 30.0, 20.0, 0.0, 0.0, 10.0, 1)
    let hollow = shellSolid(outer, 2.0, false, 2)
    let rep = auditMesh(hollow, p1s, pla, defaultDfmOptions())
    check rep.printable
    check rep.checks["bridges"] == dcsPass
    check rep.stats.bridgeFaceCount > 0

  test "subdivided multi-chain ceiling span is exact":
    # Regression pin for the support-segment BVH behind the
    # multi-chain span computation: the measured span (2x the
    # farthest ceiling sample distance to the support chains) must
    # stay at its pre-BVH value.
    proc makeCornerSlab(n: int): PolyMesh =
      let half = 60.0
      let cell = 2.0 * half / float(n)
      var m = newPolyMesh()
      var bot = newSeq[seq[int]](n + 1)
      var top = newSeq[seq[int]](n + 1)
      for ix in 0..n:
        bot[ix] = newSeq[int](n + 1)
        top[ix] = newSeq[int](n + 1)
        for iy in 0..n:
          let x = -half + float(ix) * cell
          let y = -half + float(iy) * cell
          bot[ix][iy] = m.addVert(vec3(x, y, 40.0))
          top[ix][iy] = m.addVert(vec3(x, y, 45.0))
      for ix in 0..<n:
        for iy in 0..<n:
          discard m.addFace(@[bot[ix][iy], bot[ix][iy + 1],
            bot[ix + 1][iy + 1], bot[ix + 1][iy]], 1, none(string))
          discard m.addFace(@[top[ix][iy], top[ix + 1][iy],
            top[ix + 1][iy + 1], top[ix][iy + 1]], 1, none(string))
      for ix in 0..<n:
        discard m.addFace(@[bot[ix][0], bot[ix + 1][0],
          top[ix + 1][0], top[ix][0]], 1, none(string))
        discard m.addFace(@[bot[ix][n], top[ix][n],
          top[ix + 1][n], bot[ix + 1][n]], 1, none(string))
      for iy in 0..<n:
        discard m.addFace(@[bot[0][iy], top[0][iy],
          top[0][iy + 1], bot[0][iy + 1]], 1, none(string))
        discard m.addFace(@[bot[n][iy], bot[n][iy + 1],
          top[n][iy + 1], top[n][iy]], 1, none(string))
      var pilL = newSeq[int](n + 1)
      var pilR = newSeq[int](n + 1)
      for iy in 0..n:
        let y = -half + float(iy) * cell
        pilL[iy] = m.addVert(vec3(-half, y, 0.0))
        pilR[iy] = m.addVert(vec3(half, y, 0.0))
      for iy in 0..<n:
        if iy < n div 12 or iy >= n - n div 12:
          discard m.addFace(@[bot[0][iy], bot[0][iy + 1],
            pilL[iy + 1], pilL[iy]], 1, none(string))
          discard m.addFace(@[bot[n][iy], pilR[iy],
            pilR[iy + 1], bot[n][iy + 1]], 1, none(string))
      m
    var opts = defaultDfmOptions()
    opts.skipWallThickness = true
    let rep = auditMesh(makeCornerSlab(36), getPrinter("bambu_p1s").get,
      getMaterial("PLA").get, opts)
    check rep.checks["bridges"] == dcsFail
    var span = -1.0
    for iss in rep.issues:
      if iss.check == "bridges" and iss.measuredValue.isSome:
        span = iss.measuredValue.get
        check iss.count == 36 * 36
    check abs(span - 153.075468) < 1e-3

  test "intersecting parts clearance fail":
    let p1s = getPrinter("bambu_p1s").get
    let pla = getMaterial("PLA").get
    let a = boxAt(20.0, 20.0, 20.0, 0.0, 0.0, 10.0, 1)
    let b = boxAt(20.0, 20.0, 20.0, 10.0, 0.0, 10.0, 2)
    let rep = auditScene(@[part("a", a), part("b", b)],
      p1s, pla, defaultDfmOptions())
    check not rep.printable
    check rep.checks["clearance"] == dcsFail
    check rep.stats.minPartClearanceMm.get == 0.0

  test "annular flange mushroom fails bridges":
    let p1s = getPrinter("bambu_p1s").get
    let pla = getMaterial("PLA").get
    var stem = makeCylinder(3.0, 10.0, 32, 1)
    stem.translate(vec3(0.0, 0.0, 5.0))
    var cap = makeCylinder(10.0, 5.0, 32, 2)
    cap.translate(vec3(0.0, 0.0, 12.5))
    let mushroom = booleanOp(stem, cap, boUnion, none(string), 3)
    let repMush = auditMesh(mushroom, p1s, pla, defaultDfmOptions())
    check not repMush.printable
    check repMush.checks["bridges"] == dcsFail
    check repMush.stats.unsupportedCeilingCount > 0
    var bore = makeCylinder(2.0, 20.0, 32, 4)
    bore.translate(vec3(0.0, 0.0, 7.5))
    let hollowFlange =
      booleanOp(mushroom, bore, boDifference, none(string), 5)
    let repPipe = auditMesh(hollowFlange, p1s, pla, defaultDfmOptions())
    check repPipe.checks["floating_islands"] == dcsPass
    check repPipe.checks["bridges"] == dcsFail
    check repPipe.stats.unsupportedCeilingCount > 0

  test "scene per-part tipping not masked":
    let p1s = getPrinter("bambu_p1s").get
    let pla = getMaterial("PLA").get
    let foot = boxAt(10.0, 10.0, 10.0, 0.0, 0.0, 5.0, 1)
    let arm = boxAt(60.0, 10.0, 10.0, 25.0, 0.0, 15.0, 2)
    var tipper = booleanOp(foot, arm, boUnion, none(string), 3)
    tipper.translate(vec3(-50.0, 0.0, 0.0))
    let anchor = boxAt(40.0, 40.0, 20.0, 50.0, 0.0, 10.0, 4)
    let rep = auditScene(
      @[part("tipping_bracket", tipper), part("wide_anchor", anchor)],
      p1s, pla, defaultDfmOptions())
    check not rep.printable
    check rep.checks["bed_adhesion"] == dcsFail
    var citesTipper = false
    for iss in rep.issues:
      if iss.check == "bed_adhesion" and
          iss.message.contains("tipping_bracket"):
        citesTipper = true
    check citesTipper

  test "SLS exempt from bed adhesion tipping":
    let fuse = getPrinter("formlabs_fuse_1p").get
    let pa12 = getMaterial("SLS_PA12").get
    let a1 = getPrinter("bambu_a1").get
    let pla = getMaterial("PLA").get
    let foot = boxAt(10.0, 10.0, 10.0, 0.0, 0.0, 5.0, 1)
    let arm = boxAt(60.0, 10.0, 10.0, 25.0, 0.0, 15.0, 2)
    let tipL = booleanOp(foot, arm, boUnion, none(string), 3)
    check auditMesh(tipL, a1, pla,
      defaultDfmOptions()).checks["bed_adhesion"] == dcsFail
    let repSls = auditMesh(tipL, fuse, pa12, defaultDfmOptions())
    check repSls.printable
    check repSls.checks["bed_adhesion"] == dcsPass

  test "OOB vertex index returns fail without panic":
    var m = makeBox(10.0, 10.0, 10.0, 1)
    discard m.addFace(@[0, 1, 999], 2, none(string))
    let rep = auditMesh(m, getPrinter("bambu_p1s").get,
      getMaterial("PLA").get, defaultDfmOptions())
    check not rep.printable
    check rep.checks["watertight"] == dcsFail
    check rep.checks["clearance"] == dcsSkipped

  test "audit scene OOB NaN and empty part safety":
    let p1s = getPrinter("bambu_p1s").get
    let pla = getMaterial("PLA").get
    let validA = boxAt(20.0, 20.0, 20.0, -20.0, 0.0, 10.0, 1)
    let validB = boxAt(20.0, 20.0, 20.0, 20.0, 0.0, 10.0, 2)
    var oobA = validA
    discard oobA.addFace(@[0, 9999], 1, none(string))
    let repOob = auditScene(@[part("a", oobA), part("b", validB)],
      p1s, pla, defaultDfmOptions())
    check not repOob.printable
    check repOob.checks["watertight"] == dcsFail
    check repOob.checks["clearance"] == dcsSkipped
    check repOob.checks["bed_adhesion"] == dcsSkipped
    var nanA = validA
    nanA.verts[0].x = NaN
    let repNan = auditScene(@[part("a", nanA), part("b", validB)],
      p1s, pla, defaultDfmOptions())
    check not repNan.printable
    check repNan.checks["watertight"] == dcsFail
    check repNan.checks["clearance"] == dcsSkipped
    let repEmpty = auditScene(
      @[part("a", validA), part("b", newPolyMesh())],
      p1s, pla, defaultDfmOptions())
    check not repEmpty.printable
    check repEmpty.checks["watertight"] == dcsFail
    check repEmpty.checks["clearance"] == dcsSkipped
    var hasEmptyIssue = false
    for iss in repEmpty.issues:
      if iss.check == "watertight" and
          (iss.message.contains("'b'") or
            iss.message.contains("empty")):
        hasEmptyIssue = true
    check hasEmptyIssue

  test "needle cone fails wall thickness, broad frustum passes":
    let x1c = getPrinter("bambu_x1c").get
    let pla = getMaterial("PLA").get
    let needle = makeCone(5.0, 0.1, 40.0, 3, 1)
    let repNeedle = auditMesh(needle, x1c, pla, defaultDfmOptions())
    check repNeedle.checks["wall_thickness"] == dcsFail
    check repNeedle.stats.minWallMeasuredMm.get < 0.42
    check repNeedle.stats.thinWallFaceCount > 0
    let broad = makeCone(20.0, 5.0, 20.0, 3, 1)
    let repBroad = auditMesh(broad, x1c, pla, defaultDfmOptions())
    check repBroad.checks["wall_thickness"] == dcsPass
    check repBroad.stats.thinWallFaceCount == 0

  test "report JSON shape":
    let boxM = boxAt(40.0, 40.0, 20.0, 0.0, 0.0, 10.0, 1)
    let rep = auditMesh(boxM, getPrinter("bambu_p1s").get,
      getMaterial("PLA").get, defaultDfmOptions())
    let node = toJson(rep)
    check node["printer_id"].getStr == "bambu_p1s"
    check node["printable"].getBool
    check node["stats"]["volume_mm3"].getFloat > 0.0
    check node["checks"]["watertight"].getStr == "pass"
    let compact = toJson(compactReport(rep))
    check not compact.hasKey("face_severities")
    let summary = toJson(summaryReport(rep))
    check summary["issue_count"].getInt == 0
    check not summary.hasKey("issues")
