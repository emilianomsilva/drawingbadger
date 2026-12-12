## Tests for core/analytic.nim (ported from `analytic.rs` tests plus validity
## and oriented-matching coverage).

import std/[math, options, unittest]
import builderbadger/core/[analytic, vecmath]

suite "analytic":
  test "cylinder_and_plane_snap_3_surfaces_exact":
    let cyl = cylinder(Vec3Zero, Vec3Z, 5.0)
    let plZ = plane(vec3(0.0, 0.0, 2.0), Vec3Z)
    let plX = plane(vec3(3.0, 0.0, 0.0), Vec3X)
    let seed = vec3(3.05, 3.92, 2.02)
    let snapped = snap3Surfaces(cyl, plZ, plX, seed, 0.5)
    check snapped.isSome
    let p = snapped.get
    check abs(p.x - 3.0) < 1e-11
    check abs(p.y - 4.0) < 1e-11
    check abs(p.z - 2.0) < 1e-11

  test "equal_radius_orthogonal_cylinders_project_smoothly_at_saddle":
    let c1 = cylinder(Vec3Zero, Vec3Z, 10.0)
    let c2 = cylinder(Vec3Zero, Vec3X, 10.0)
    let p = project2Surfaces(c1, c2, vec3(0.01, 9.95, 0.01), 1.0)
    check p.isFinite
    check abs(c1.signedDistance(p)) < 1e-6
    check abs(c2.signedDistance(p)) < 1e-6

  test "cone_signed_distance_and_normal_match_iso_step_convention":
    let axis = -Vec3Z
    let origin = vec3(0.0, 0.0, 5.0) # small end r=2
    let semiAngle = arctan(2.0 / 10.0)
    let cone = cone(origin, axis, 2.0, semiAngle)
    check abs(cone.signedDistance(vec3(2.0, 0.0, 5.0))) < 1e-12
    check abs(cone.signedDistance(vec3(4.0, 0.0, -5.0))) < 1e-12
    check abs(cone.signedDistance(vec3(3.0, 0.0, 0.0))) < 1e-12
    let n = cone.unitNormal(vec3(3.0, 0.0, 0.0))
    check n.x > 0.9 and n.z > 0.1

  test "validity_checks_parameters":
    check plane(Vec3Zero, Vec3Z).isValid
    check cylinder(Vec3Zero, Vec3Z, 1.0).isValid
    check not cylinder(Vec3Zero, Vec3Z, 0.0).isValid
    check sphere(Vec3Zero, 1.0).isValid
    check not sphere(Vec3Zero, -1.0).isValid
    check torus(Vec3Zero, Vec3Z, 2.0, 0.5).isValid
    check not torus(Vec3Zero, Vec3Z, 0.5, 2.0).isValid
    check cone(Vec3Zero, Vec3Z, 1.0, 0.5).isValid

  test "same_oriented_plane_and_quadric":
    let a = plane(vec3(0.0, 0.0, 1.0), Vec3Z)
    let b = plane(vec3(0.0, 0.0, 1.0 + 1e-9), Vec3Z)
    let c = plane(vec3(0.0, 0.0, 1.0), -Vec3Z)
    check a.sameOrientedPlane(true, b, true, 1e-6)
    check not a.sameOrientedPlane(true, c, true, 1e-6)
    check a.sameOrientedPlane(true, c, false, 1e-6)

    let ca = cylinder(vec3(1.0, 2.0, 0.0), Vec3Z, 3.0)
    let cb = cylinder(vec3(1.0, 2.0, 5.0), Vec3Z, 3.0)
    let cc = cylinder(vec3(1.5, 2.0, 0.0), Vec3Z, 3.0)
    check ca.sameOrientedQuadric(true, cb, true, 1e-6)
    check not ca.sameOrientedQuadric(true, cb, false, 1e-6)
    check not ca.sameOrientedQuadric(true, cc, true, 1e-6)

  test "offset_scales_radius_and_rejects_collapse":
    let c = cylinder(Vec3Zero, Vec3Z, 1.0)
    check c.offset(0.5).get.cylRadius == 1.5
    check c.offset(-0.5).get.cylRadius == 0.5
    check c.offset(-2.0).isNone
    let p = plane(vec3(0.0, 0.0, 1.0), Vec3Z)
    check p.offset(2.0).get.planeOrigin == vec3(0.0, 0.0, 3.0)

  test "project_point_lands_on_surface":
    let c = cylinder(Vec3Zero, Vec3Z, 2.0)
    let q = c.projectPoint(vec3(3.0, 4.0, 7.0))
    check abs(c.signedDistance(q)) < 1e-12
    check abs(q.z - 7.0) < 1e-12

  test "intersection_tangent_follows_chord_hint":
    let a = cylinder(Vec3Zero, Vec3Z, 2.0)
    let b = plane(Vec3Zero, Vec3X)
    let p = vec3(0.0, 2.0, 0.0)
    let t1 = intersectionTangent(a, b, p, vec3(0.0, 0.0, 1.0))
    let t2 = intersectionTangent(a, b, p, vec3(0.0, 0.0, -1.0))
    check abs(abs(t1.z) - 1.0) < 1e-6
    check abs(abs(t2.z) - 1.0) < 1e-6
    check t1.dot(t2) < 0.0
