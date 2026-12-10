import std/[math, unittest]
import builderbadger/core/[invariants, mesh, primitives]

suite "primitives":
  test "box":
    let m = makeBox(2, 4, 6, 0)
    check m.verts.len == 8
    check m.faces.len == 6
    check m.surfaces.len == 6
    check m.faces[0].tags == @["top"]
    let inv = compute(m)
    check inv.watertight
    check inv.components == 1
    check abs(inv.volume - 48.0) < 1e-12
    check inv.bboxMin == [-1.0, -2.0, -3.0]
    check inv.bboxMax == [1.0, 2.0, 3.0]

  test "invalid box is empty":
    check makeBox(0.0, 1.0, 1.0, 0).faces.len == 0
    check makeBox(NaN, 1.0, 1.0, 0).faces.len == 0

  test "cylinder":
    let m = makeCylinder(1.0, 2.0, 32, 0)
    let inv = compute(m)
    check inv.watertight
    check inv.components == 1
    check m.surfaces.len == 3 # side cylinder + two cap planes
    check abs(inv.volume - PI * 2.0) / (PI * 2.0) < 0.01
    check abs(inv.bboxMax[2] - 1.0) < 1e-12
    check abs(inv.bboxMin[2] + 1.0) < 1e-12

  test "cone":
    let m = makeCone(1.0, 0.0, 2.0, 32, 0)
    let inv = compute(m)
    check inv.watertight
    check m.surfaces.len == 2 # side cone + bottom plane
    let exact = PI * 2.0 / 3.0
    check abs(inv.volume - exact) / exact < 0.02

  test "sphere":
    let m = makeSphere(1.0, 32, 16, 0)
    let inv = compute(m)
    check inv.watertight
    check inv.components == 1
    check m.surfaces.len == 1
    let exact = 4.0 / 3.0 * PI
    check abs(inv.volume - exact) / exact < 0.02

  test "torus":
    let m = makeTorus(2.0, 0.5, 32, 16, 0)
    let inv = compute(m)
    check inv.watertight
    check inv.components == 1
    check inv.genus == 1
    check m.surfaces.len == 1
    let exact = 2.0 * PI * PI * 2.0 * 0.25
    check abs(inv.volume - exact) / exact < 0.05
