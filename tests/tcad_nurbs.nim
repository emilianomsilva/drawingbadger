## NURBS surface evaluation, Coons patches and tessellation.
##
## Ported from `drawingbadger-cad/tests/cad_pipeline.rs`
## (`nurbs_coons_patch_evaluates_and_tessellates`) and extended with
## constructor/validation coverage from `nurbs.rs`.

import std/[math, options, unittest]
import builderbadger/cad/[errors, nurbs]
import builderbadger/core/vecmath

func v(x, y, z: float): Vec3 = vec3(x, y, z)

suite "NURBS surfaces":
  test "Coons patch evaluates and tessellates (cad_pipeline)" :
    let patch = coonsPatch(
      @[v(0, 0, 0), v(5, 0, 2), v(10, 0, 0)],
      @[v(0, 10, 0), v(5, 10, 2), v(10, 10, 0)],
      @[v(0, 0, 0), v(0, 5, 1), v(0, 10, 0)],
      @[v(10, 0, 0), v(10, 5, 1), v(10, 10, 0)],
    )
    let (mid, n) = patch.evalPointAndNormal(0.5, 0.5)
    check abs(mid.x - 5.0) < 1e-6
    check abs(mid.y - 5.0) < 1e-6
    check mid.z > 1.0
    check abs(n.z) > 0.9

    let mesh = patch.tessellate(NurbsTessOptions(uSegs: 8, vSegs: 8, opId: 1))
    check mesh.verts.len == 81
    check mesh.faces.len == 64
    for f in mesh.faces:
      check f.tags == @["nurbs"]
      check f.opId == 1'u32

  test "Coons patch corners interpolate the boundary curves":
    let patch = coonsPatch(
      @[v(0, 0, 0), v(5, 0, 2), v(10, 0, 0)],
      @[v(0, 10, 0), v(5, 10, 2), v(10, 10, 0)],
      @[v(0, 0, 0), v(0, 5, 1), v(0, 10, 0)],
      @[v(10, 0, 0), v(10, 5, 1), v(10, 10, 0)],
    )
    let ((u0, u1), (v0, v1)) = patch.domain()
    check abs(patch.evalPoint(u0, v0).x - 0.0) < 1e-9
    check abs(patch.evalPoint(u0, v0).y - 0.0) < 1e-9
    check abs(patch.evalPoint(u1, v1).x - 10.0) < 1e-9
    check abs(patch.evalPoint(u1, v1).y - 10.0) < 1e-9

  test "bilinear patch midpoint":
    let patch = bilinearPatch(v(0, 0, 0), v(10, 0, 0), v(0, 10, 0), v(10, 10, 4))
    let p = patch.evalPoint(0.5, 0.5)
    check abs(p.x - 5.0) < 1e-9
    check abs(p.y - 5.0) < 1e-9
    check abs(p.z - 1.0) < 1e-9

  test "clamped uniform knots expand multiplicities":
    let s = fromStepKnots(
      1, 1,
      @[2, 1, 2], @[0.0, 0.5, 1.0],
      @[2, 2], @[0.0, 1.0],
      @[@[v(0, 0, 0), v(0, 1, 0)], @[v(1, 0, 0), v(1, 1, 0)], @[v(2, 0, 0), v(2, 1, 0)]],
    )
    check s.knotsU == @[0.0, 0.0, 0.5, 1.0, 1.0]
    check s.knotsV == @[0.0, 0.0, 1.0, 1.0]

  test "invalid control nets are rejected":
    expect NurbsError:
      discard clampedUniform(1, 1, @[@[v(0, 0, 0)]]) # 1x1
    expect NurbsError:
      discard clampedUniform(1, 1, @[@[v(0, 0, 0), v(1, 0, 0)], @[v(0, 1, 0)]]) # ragged
    expect NurbsError:
      discard newNurbsSurface(
        2, 1, @[0.0, 0.0, 0.0, 1.0], @[0.0, 0.0, 1.0, 1.0],
        @[@[v(0, 0, 0), v(0, 1, 0)], @[v(1, 0, 0), v(1, 1, 0)]],
      ) # degree 2 >= 2 rows
    expect NurbsError:
      discard newNurbsSurface(
        -1, 1, @[0.0, 0.0, 1.0, 1.0], @[0.0, 0.0, 1.0, 1.0],
        @[@[v(0, 0, 0), v(0, 1, 0)], @[v(1, 0, 0), v(1, 1, 0)]],
      ) # negative degree

  test "invalid knot vectors and weights are rejected":
    expect NurbsError:
      discard newNurbsSurface(
        1, 1, @[0.0, 1.0], @[0.0, 0.0, 1.0, 1.0],
        @[@[v(0, 0, 0), v(0, 1, 0)], @[v(1, 0, 0), v(1, 1, 0)]],
      ) # knots_u too short
    expect NurbsError:
      discard newNurbsSurface(
        1, 1, @[0.0, 0.0, 1.0, 1.0], @[0.0, 0.0, 1.0, 1.0],
        @[@[v(0, 0, 0), v(0, 1, 0)], @[v(1, 0, 0), v(1, 1, 0)]],
        some(@[@[1.0, 1.0], @[1.0, -1.0]]),
      ) # non-positive weight
    expect NurbsError:
      discard newNurbsSurface(
        1, 1, @[0.0, 0.0, 1.0, 1.0], @[0.0, 0.0, 1.0, 1.0],
        @[@[v(0, 0, 0), v(0, 1, 0)], @[v(1, 0, 0), v(1, 1, 0)]],
        some(@[@[1.0, 1.0]]),
      ) # weight grid dimensions mismatch

  test "tessellation clamps segment counts":
    let patch = bilinearPatch(v(0, 0, 0), v(1, 0, 0), v(0, 1, 0), v(1, 1, 0))
    let mesh = patch.tessellate(NurbsTessOptions(uSegs: 0, vSegs: 1000, opId: 1))
    check mesh.verts.len == (2 + 1) * (256 + 1)

  test "default options":
    let o = defaultNurbsTessOptions()
    check o.uSegs == 24
    check o.vSegs == 24
    check o.opId == 1'u32
