## Orientation solver: canonical, face-cluster, hull, yaw-fit candidates.
##
## Ported from `drawingbadger-print/src/orient.rs` tests.

import std/[math, options, tables, unittest]

import builderbadger/core/[boolean, mesh, primitives, vecmath]
import builderbadger/print/[dfm, errors, orient, profiles]

proc boxAt(sx: float, sy: float, sz: float, tx: float, ty: float,
    tz: float, opId: uint32): PolyMesh =
  result = makeBox(sx, sy, sz, opId)
  result.translate(vec3(tx, ty, tz))

proc makeTBracketFlangeUp(): PolyMesh =
  var flange = boxAt(40.0, 40.0, 5.0, 0.0, 0.0, 27.5, 1)
  var stem = boxAt(12.0, 12.0, 25.5, 0.0, 0.0, 12.5, 2)
  booleanOp(flange, stem, boUnion, none(string), 3)

proc makeUArch(spanMm: float): PolyMesh =
  let pillarW = 10.0
  let pillarH = 12.0
  let depth = 14.0
  let barH = 6.0
  let footH = 4.0
  let totalW = spanMm + 2.0 * pillarW
  let left = boxAt(pillarW, depth, pillarH + 1.0,
    -(spanMm * 0.5 + pillarW * 0.5), 0.0,
    footH - 0.5 + pillarH * 0.5, 1)
  let right = boxAt(pillarW, depth, pillarH + 1.0,
    spanMm * 0.5 + pillarW * 0.5, 0.0,
    footH - 0.5 + pillarH * 0.5, 2)
  let top = boxAt(totalW, depth, barH + 0.5, 0.0, 0.0,
    footH + pillarH - 0.25 + barH * 0.5, 3)
  let footL = boxAt(16.0, 28.0, footH,
    -(spanMm * 0.5 + pillarW * 0.5), 0.0, footH * 0.5, 6)
  let footR = boxAt(16.0, 28.0, footH,
    spanMm * 0.5 + pillarW * 0.5, 0.0, footH * 0.5, 7)
  let flP = booleanOp(footL, left, boUnion, none(string), 4)
  let frP = booleanOp(footR, right, boUnion, none(string), 8)
  let pillars = booleanOp(flP, frP, boUnion, none(string), 9)
  booleanOp(pillars, top, boUnion, none(string), 5)

proc makeSplitTwoColorBlock(): PolyMesh =
  var m = newPolyMesh()
  let matA = m.addMaterial(material("left_red",
    [0.9'f32, 0.2'f32, 0.2'f32, 1.0'f32], 0.0'f32, 0.5'f32))
  let matB = m.addMaterial(material("right_blue",
    [0.2'f32, 0.4'f32, 0.9'f32, 1.0'f32], 0.0'f32, 0.5'f32))
  for x in [-20.0, 0.0, 20.0]:
    discard m.addVert(vec3(x, -20.0, 0.0))
    discard m.addVert(vec3(x, 20.0, 0.0))
    discard m.addVert(vec3(x, 20.0, 20.0))
    discard m.addVert(vec3(x, -20.0, 20.0))
  discard matA
  discard matB
  let f0 = m.addFace(@[0, 3, 2, 1], 1, none(string))
  m.faces[f0].matId = matA
  for k in 0..<4:
    let kn = (k + 1) mod 4
    let f = m.addFace(@[k, kn, 4 + kn, 4 + k], 1, none(string))
    m.faces[f].matId = matA
  for k in 0..<4:
    let kn = (k + 1) mod 4
    let f = m.addFace(@[4 + k, 4 + kn, 8 + kn, 8 + k], 2, none(string))
    m.faces[f].matId = matB
  let fl = m.addFace(@[8, 9, 10, 11], 2, none(string))
  m.faces[fl].matId = matB
  discard m.ensureOutwardWinding()
  m

suite "orient":
  test "rotation matrix matches Euler XYZ":
    let dirs = @[
      vec3(1.0, 0.0, 0.0), vec3(0.0, 1.0, 0.0),
      vec3(0.0, 0.0, 1.0), vec3(0.0, 0.0, -1.0),
      vec3(1.0, -2.0, -3.0).normalized]
    for dir in dirs:
      for yaw in [0.0, 90.0, 180.0]:
        let r = rotateMatZDegForTest(
          rotationAlignToNegZForTest(dir), yaw)
        let euler = matrixToEulerXyzDegForTest(r)
        let rx = euler[0]
        let ry = euler[1]
        let rz = euler[2]
        let probe = vec3(1.3, -2.7, 4.1)
        let a = applyMat3ForTest(r, probe)
        let b = probe.rotateEulerXyzDeg(rx, ry, rz)
        check (a - b).len < 1e-9

  test "upside-down L bracket flips":
    let bracket = makeTBracketFlangeUp()
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    let before = auditMesh(bracket, printer, mat, defaultDfmOptions())
    check before.stats.unsupportedCeilingCount > 0
    check not before.printable
    let res = autoOrient(bracket, printer, mat, defaultDfmOptions())
    check res.rotatedFromInput
    check abs(res.report.stats.bboxMinMm[2]) < 1e-6
    check res.report.stats.unsupportedCeilingCount == 0
    check res.report.printable

  test "tall tower lies flat":
    var tower = makeBox(10.0, 10.0, 100.0, 1)
    tower.translate(vec3(0.0, 0.0, 50.0))
    let printer = getPrinter("bambu_a1_mini").get
    let mat = getMaterial("PLA").get
    let res = autoOrient(tower, printer, mat, defaultDfmOptions())
    check res.rotatedFromInput
    check abs(res.report.stats.sizeMm[2] - 10.0) < 1e-4
    check res.report.stats.heightToWidthRatio <= 1.1
    check res.report.checks.getOrDefault("bed_adhesion",
      dcsPass) == dcsPass
    check res.report.printable

  test "horizontal bridge preserved":
    let arch = makeUArch(12.0)
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    let res = autoOrient(arch, printer, mat, defaultDfmOptions())
    check not res.rotatedFromInput
    check res.report.printable
    check res.report.checks.getOrDefault("bridges",
      dcsFail) == dcsPass

  test "multi-color AMS swap minimization":
    let split = makeSplitTwoColorBlock()
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    let before = auditMesh(split, printer, mat, defaultDfmOptions())
    check before.stats.amsSwapCount >= 50
    let res = autoOrient(split, printer, mat, defaultDfmOptions())
    check res.rotatedFromInput
    check res.report.stats.amsSwapCount <= 2

  test "rectangular bed Z-yaw fit":
    var bar = makeBox(30.0, 220.0, 10.0, 1)
    bar.translate(vec3(0.0, 0.0, 5.0))
    let printer = getPrinter("prusa_mk4s").get
    let mat = getMaterial("PLA").get
    let before = auditMesh(bar, printer, mat, defaultDfmOptions())
    check before.checks.getOrDefault("build_volume",
      dcsPass) == dcsFail
    let res = autoOrient(bar, printer, mat, defaultDfmOptions())
    check res.rotatedFromInput
    check res.report.checks.getOrDefault("build_volume",
      dcsFail) == dcsPass
    check res.report.printable

  test "tetrahedron convex hull candidate":
    var tet = newPolyMesh()
    let v0 = tet.addVert(vec3(0.0, 0.0, 0.0))
    let v1 = tet.addVert(vec3(30.0, 0.0, 25.0))
    let v2 = tet.addVert(vec3(-15.0, 26.0, 25.0))
    let v3 = tet.addVert(vec3(-15.0, -26.0, 25.0))
    discard tet.addFace(@[v0, v1, v2], 1, none(string))
    discard tet.addFace(@[v0, v2, v3], 1, none(string))
    discard tet.addFace(@[v0, v3, v1], 1, none(string))
    discard tet.addFace(@[v1, v3, v2], 1, none(string))
    discard tet.ensureOutwardWinding()
    tet.rotateDeg(17.0, 11.0, 0.0)
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    let res = autoOrient(tet, printer, mat, defaultDfmOptions())
    check res.rotatedFromInput
    check abs(res.report.stats.bboxMinMm[2]) < 1e-6
    check res.report.stats.bedContactAreaMm2 > 200.0
    check res.report.printable

  test "final audit runs wall thickness":
    var thin = makeBox(0.3, 30.0, 20.0, 1)
    thin.translate(vec3(0.0, 0.0, 10.0))
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    let res = autoOrient(thin, printer, mat, defaultDfmOptions())
    check res.report.checks.getOrDefault("wall_thickness",
      dcsPass) == dcsFail
    check not res.report.printable

  test "empty and corrupt mesh rejected":
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    expect InvalidMeshError:
      discard autoOrient(newPolyMesh(), printer, mat,
        defaultDfmOptions())
    var nanMesh = makeBox(10.0, 10.0, 10.0, 1)
    nanMesh.verts[0].y = NaN
    expect InvalidMeshError:
      discard autoOrient(nanMesh, printer, mat, defaultDfmOptions())
    var oobMesh = makeBox(10.0, 10.0, 10.0, 1)
    discard oobMesh.addFace(@[0, 1, 999], 2, none(string))
    expect InvalidMeshError:
      discard autoOrient(oobMesh, printer, mat, defaultDfmOptions())

  test "twisted wide plate MBR yaw fit":
    var plate = makeBox(235.0, 195.0, 10.0, 1)
    plate.rotateDeg(37.0, 23.0, 35.0)
    let printer = getPrinter("prusa_mk4s").get
    let mat = getMaterial("PLA").get
    let res = autoOrient(plate, printer, mat, defaultDfmOptions())
    check res.report.stats.sizeMm[2] <= 10.1
    check res.report.checks.getOrDefault("build_volume",
      dcsFail) == dcsPass
    check res.report.checks.getOrDefault("bed_adhesion",
      dcsFail) == dcsPass
    check res.report.printable
    let probe = vec3(1.5, -2.5, 3.5)
    let byMat = applyMat3ForTest(res.best.rotationMatrix, probe)
    let byEuler = probe.rotateEulerXyzDeg(
      res.best.rotationDeg[0], res.best.rotationDeg[1],
      res.best.rotationDeg[2])
    check (byMat - byEuler).len < 1e-8

  test "plate-center false keeps non-negative XY":
    var bar = boxAt(40.0, 20.0, 10.0, 20.0, 10.0, 5.0, 1)
    discard bar
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    var opts = defaultDfmOptions()
    opts.plateCenterXy = false
    let res = autoOrient(bar, printer, mat, opts)
    let bb = res.mesh.aabb
    check bb.min.x >= -1e-9 and bb.min.y >= -1e-9
    check abs(bb.min.z) <= 1e-9

  test "MBR yaw large hull rotating calipers":
    var ell = makeCylinder(50.0, 10.0, 600, 1)
    for v in mitems(ell.verts):
      v.y *= 0.4
    ell.rotateDeg(0.0, 0.0, 33.0)
    let yaw = mbrXyYawDegForTest(ell)
    check yaw.isSome
    var aligned = ell
    aligned.rotateDeg(0.0, 0.0, yaw.get)
    let bb = aligned.aabb
    let sx = bb.size.x
    let sy = bb.size.y
    check abs(fmax(sx, sy) - 100.0) < 0.2 and
      abs(fmin(sx, sy) - 40.0) < 0.2
