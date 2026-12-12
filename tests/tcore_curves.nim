## Tests for core/curves.nim.

import std/[math, options, unittest]
import builderbadger/core/[curves, errors, invariants, mesh, vecmath]

suite "curves":
  test "bezier_evaluates_endpoints_and_midpoint":
    let ctrl = @[
      vec3(0.0, 0.0, 0.0), vec3(1.0, 2.0, 0.0),
      vec3(3.0, 2.0, 0.0), vec3(4.0, 0.0, 0.0),
    ]
    let pts = evalBezier3d(ctrl, 16)
    check pts.len == 17
    check pts[0] == ctrl[0]
    check pts[^1] == ctrl[^1]
    # De Casteljau midpoint of a symmetric curve stays on the symmetry axis.
    check abs(pts[8].x - 2.0) < 1e-12
    check abs(pts[8].y - 1.5) < 1e-12

  test "bezier_rejects_bad_input":
    var raised = false
    try:
      discard evalBezier3d(@[vec3(0.0, 0.0, 0.0)], 16)
    except DrawingbadgerError:
      raised = true
    check raised

  test "nurbs_interpolates_endpoints":
    let ctrl = @[vec3(0.0, 0.0, 0.0), vec3(1.0, 1.0, 0.0), vec3(2.0, 0.0, 1.0), vec3(3.0, 1.0, 0.0)]
    let pts = evalNurbs3d(ctrl, none(seq[float]), 3, 20)
    check pts.len == 21
    check pts[0] == ctrl[0]
    check pts[^1] == ctrl[^1]
    # Clamped curve stays inside the control hull.
    for p in pts:
      check p.x >= -1e-12 and p.x <= 3.0 + 1e-12

  test "nurbs_weights_pull_curve":
    let ctrl = @[vec3(0.0, 0.0, 0.0), vec3(1.0, 5.0, 0.0), vec3(2.0, 0.0, 0.0)]
    let plain = evalNurbs3d(ctrl, none(seq[float]), 2, 16)
    let weighted = evalNurbs3d(ctrl, some(@[1.0, 10.0, 1.0]), 2, 16)
    var plainMaxY = 0.0
    var weightMaxY = 0.0
    for i in 0..<plain.len:
      plainMaxY = max(plainMaxY, plain[i].y)
      weightMaxY = max(weightMaxY, weighted[i].y)
    check weightMaxY > plainMaxY

  test "polygon_area_sign_and_value":
    check abs(polyArea2d(@[(0.0, 0.0), (2.0, 0.0), (2.0, 3.0), (0.0, 3.0)]) - 6.0) < 1e-12
    check abs(polyArea2d(@[(0.0, 3.0), (2.0, 3.0), (2.0, 0.0), (0.0, 0.0)]) + 6.0) < 1e-12

  test "extrude_with_holes_is_watertight_manifold":
    let outer = @[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
    let hole = @[(1.0, 1.0), (1.0, 3.0), (3.0, 3.0), (3.0, 1.0)]
    let m = makeExtrude2dWithHoles(outer, @[hole], 0.0, 1.0, 1)
    check m.faces.len > 0
    let inv = compute(m)
    check inv.watertight
    check inv.consistentWinding
    check inv.nonManifoldEdges == 0
    check inv.genus == 1

  test "extrude_with_two_holes_is_watertight":
    let outer = @[(0.0, 0.0), (6.0, 0.0), (6.0, 4.0), (0.0, 4.0)]
    let h1 = @[(1.0, 1.0), (1.0, 3.0), (2.0, 3.0), (2.0, 1.0)]
    let h2 = @[(4.0, 1.0), (4.0, 3.0), (5.0, 3.0), (5.0, 1.0)]
    let m = makeExtrude2dWithHoles(outer, @[h1, h2], 0.0, 2.0, 1)
    let inv = compute(m)
    check inv.watertight
    check inv.genus == 2

  test "extrude_rejects_degenerate_input":
    var raised = false
    try:
      discard makeExtrude2dWithHoles(@[(0.0, 0.0), (1.0, 0.0)], @[], 0.0, 1.0, 1)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard makeExtrude2dWithHoles(
        @[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)], @[], 0.0, 0.0, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "sweep_advanced_builds_closed_solid":
    let profile = @[(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)]
    let path = @[vec3(0.0, 0.0, 0.0), vec3(0.0, 0.0, 2.0), vec3(0.0, 1.0, 3.0)]
    let m = makeSweepAdvanced(profile, path, 1.0, 0.0, false, 1)
    check m.faces.len > 0
    let inv = compute(m)
    check inv.watertight

  test "gear_is_watertight_with_and_without_bore":
    let solid = makeGear(12, 1.0, 1.0, 20.0, 0.0, 1)
    let si = compute(solid)
    check si.watertight
    check si.genus == 0
    let holed = makeGear(12, 1.0, 1.0, 20.0, 0.3, 1)
    let hi = compute(holed)
    check hi.watertight
    check hi.genus == 1
    # Outer radius ~ pitch radius + module.
    check holed.aabb().max.x > 6.0

  test "gear_rejects_bad_params":
    var raised = false
    try:
      discard makeGear(3, 1.0, 1.0, 20.0, 0.0, 1)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard makeGear(12, 1.0, 1.0, 20.0, 100.0, 1)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard makeGear(12, 0.0, 1.0, 20.0, 0.0, 1)
    except DrawingbadgerError:
      raised = true
    check raised
