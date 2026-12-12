## Unit-mode parsing, resolution rules, and mm scaling.
##
## Ported from `drawingbadger-print/src/units.rs` tests.

import std/[math, options, unittest]

import builderbadger/core/[mesh, primitives, vecmath]
import builderbadger/print/errors
import builderbadger/print/units

suite "units":
  test "unit mode parse and display":
    check parseUnitMode("auto") == umAuto
    check parseUnitMode("M") == umMeters
    check parseUnitMode("meters") == umMeters
    check parseUnitMode("mm") == umMillimeters
    check parseUnitMode("millimeter") == umMillimeters
    expect InvalidUnitError:
      discard parseUnitMode("inch")
    check unitModeName(umAuto) == "auto"
    check unitModeName(umMeters) == "m"
    check unitModeName(umMillimeters) == "mm"

  test "resolve unit scale rules":
    let mBox = Aabb(min: vec3(-0.02, -0.02, 0.0),
      max: vec3(0.02, 0.02, 0.04))
    let r = resolveUnitScale(umAuto, none(float), true, mBox)
    check r.scaleToMm == 1000.0
    check r.sourceUnit == "m"
    check r.inferred
    check r.warnings.len == 0

    let bigDrawingbadger = Aabb(min: Vec3Zero, max: vec3(20.0, 20.0, 20.0))
    let rBig = resolveUnitScale(umAuto, none(float), true, bigDrawingbadger)
    check rBig.scaleToMm == 1000.0
    check rBig.warnings.len > 0

    let stlMm = Aabb(min: Vec3Zero, max: vec3(40.0, 30.0, 10.0))
    let rStlMm = resolveUnitScale(umAuto, none(float), false, stlMm)
    check rStlMm.scaleToMm == 1.0
    check rStlMm.sourceUnit == "mm"
    check rStlMm.warnings.len == 0

    let stlM = Aabb(min: Vec3Zero, max: vec3(0.1, 0.05, 0.02))
    let rStlM = resolveUnitScale(umAuto, none(float), false, stlM)
    check rStlM.scaleToMm == 1000.0
    check rStlM.sourceUnit == "m"
    check rStlM.warnings.len > 0

    let rOverride =
      resolveUnitScale(umMeters, some(25.4), false, stlMm)
    check rOverride.scaleToMm == 25.4
    check rOverride.sourceUnit == "custom"
    check not rOverride.inferred
    check rOverride.warnings.len == 1

    expect InvalidUnitError:
      discard resolveUnitScale(umAuto, some(0.0), false, stlMm)
    expect InvalidUnitError:
      discard resolveUnitScale(umAuto, some(-1.0), false, stlMm)
    expect InvalidUnitError:
      discard resolveUnitScale(umAuto, some(NaN), false, stlMm)

    let empty = emptyAabb()
    let rEmpty = resolveUnitScale(umAuto, none(float), false, empty)
    check rEmpty.scaleToMm == 1.0
    check rEmpty.warnings.len > 0

  test "NaN and corrupted inf AABB rejected":
    let nanMax = Aabb(min: Vec3Zero, max: vec3(NaN, 10.0, 10.0))
    expect InvalidMeshError:
      discard resolveUnitScale(umAuto, none(float), false, nanMax)
    let nanMin = Aabb(min: vec3(NaN, 0.0, 0.0),
      max: vec3(10.0, 10.0, 10.0))
    expect InvalidMeshError:
      discard resolveUnitScale(umAuto, none(float), false, nanMin)
    let badInf = Aabb(min: vec3(Inf, 0.0, 0.0),
      max: vec3(10.0, 10.0, 10.0))
    expect InvalidMeshError:
      discard resolveUnitScale(umAuto, none(float), false, badInf)
    let huge = Aabb(min: Vec3Zero, max: vec3(1e308, 1e308, 0.0))
    expect InvalidMeshError:
      discard resolveUnitScale(umMeters, none(float), false, huge)
    expect InvalidMeshError:
      discard resolveUnitScale(umAuto, some(1000.0), false, huge)

  test "scale scene parts preserves names and sizes":
    var alpha = makeBox(0.04, 0.04, 0.02, 1)
    discard alpha
    var openZeta = makeBox(0.02, 0.02, 0.02, 2)
    if openZeta.faces.len > 0:
      discard openZeta.faces.pop()
    var mid = newPolyMesh()
    let v0 = mid.addVert(Vec3Zero)
    let v1 = mid.addVert(vec3(0.01, 0.0, 0.0))
    let v2 = mid.addVert(vec3(0.0, 0.01, 0.0))
    discard mid.addFace(@[v0, v1, v2], 3, none(string))
    let parts = @[
      PrintPart(name: "zeta", mesh: openZeta, group: none(string)),
      PrintPart(name: "mid", mesh: mid, group: none(string)),
      PrintPart(name: "alpha", mesh: alpha, group: none(string)),
    ]
    let scaled = scaleSceneToMm(parts, 1000.0)
    check scaled.len == 3
    check scaled[0].mesh.aabb.size.z == 20.0
    check scaled[2].mesh.aabb.size.x == 40.0
    let bb = sceneAabb(scaled)
    check abs(bb.size.x - 40.0) < 1e-9
    # Identity and invalid scales are no-ops.
    let same = scaleSceneToMm(parts, 1.0)
    check same[2].mesh.aabb.size.x == 0.04
    let badScale = scaleSceneToMm(parts, -5.0)
    check badScale[2].mesh.aabb.size.x == 0.04
