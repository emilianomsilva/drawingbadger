## Tests for core/deform.nim.

import std/[math, unittest]
import builderbadger/core/[deform, errors, invariants, mesh, primitives, vecmath]

suite "deform":
  test "solidify_box_makes_watertight_shell":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let s = solidifyMesh(m, 0.1, 0.0, false, 2)
    let inv = compute(s)
    check inv.watertight
    check inv.consistentWinding
    check inv.signedVolume > 0.0
    # Two shells (outer + cavity) and a rim.
    check inv.components >= 1

  test "solidify_outward_only_increases_size":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let s = solidifyMesh(m, 0.2, 1.0, false, 2)
    let bb = s.aabb()
    check abs(bb.size.x - 2.4) < 1e-6
    check abs(bb.size.z - 2.4) < 1e-6

  test "solidify_open_top_opens_flat_top":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let s = solidifyMesh(m, 0.1, -1.0, true, 2)
    check s.faces.len > m.faces.len
    var rim = 0
    for f in s.faces:
      if f.hasTag("rim"):
        inc rim
    check rim > 0

  test "solidify_rejects_bad_input":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    var raised = false
    try:
      discard solidifyMesh(m, 0.0, 0.0, false, 2)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard solidifyMesh(newPolyMesh(), 0.1, 0.0, false, 2)
    except DrawingbadgerError:
      raised = true
    check raised

  test "twist_preserves_watertightness":
    let m = makeCylinder(0.5, 2.0, 16, 1)
    let d = deformSimple(m, "twist", 'z', 90.0, 0.0, 0, 2)
    let inv = compute(d)
    check inv.watertight
    check d.verts.len >= m.verts.len

  test "bend_curves_along_axis":
    let m = makeBox(4.0, 1.0, 0.5, 1)
    let flat = deformSimple(m, "bend", 'x', 0.0, 0.0, 0, 2)
    let bent = deformSimple(m, "bend", 'x', 60.0, 0.0, 0, 2)
    check compute(flat).watertight
    check compute(bent).watertight
    # Bending lifts the ends in Z.
    check bent.aabb().max.z > flat.aabb().max.z + 0.1

  test "taper_scales_cross_section":
    let m = makeBox(1.0, 1.0, 4.0, 1)
    let t = deformSimple(m, "taper", 'z', 0.0, -0.5, 0, 2)
    check compute(t).watertight
    # Top (z high) narrows with negative factor while the bottom keeps its width.
    let bb = t.aabb()
    check abs(bb.size.x - 1.0) < 1e-9
    var topMaxX = 0.0
    for v in t.verts:
      if v.z > bb.max.z - 1e-6:
        topMaxX = max(topMaxX, abs(v.x))
    check topMaxX < 0.4

  test "deform_rejects_unknown_mode_and_axis":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    var raised = false
    try:
      discard deformSimple(m, "nope", 'z', 10.0, 0.0, 0, 2)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard deformSimple(m, "twist", 'q', 10.0, 0.0, 0, 2)
    except DrawingbadgerError:
      raised = true
    check raised

  test "deform_curve_follows_path":
    let m = makeCylinder(0.2, 2.0, 12, 1)
    let path = @[vec3(0.0, 0.0, 0.0), vec3(0.0, 1.0, 1.0), vec3(1.0, 1.0, 2.0)]
    let d = deformCurve(m, path, 'z', 2)
    check compute(d).watertight
    let bb = d.aabb()
    check bb.max.x > 0.5

  test "deform_lattice_identity_keeps_bounds":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let bb = m.aabb()
    let corners = [
      vec3(bb.min.x, bb.min.y, bb.min.z), vec3(bb.max.x, bb.min.y, bb.min.z),
      vec3(bb.min.x, bb.max.y, bb.min.z), vec3(bb.max.x, bb.max.y, bb.min.z),
      vec3(bb.min.x, bb.min.y, bb.max.z), vec3(bb.max.x, bb.min.y, bb.max.z),
      vec3(bb.min.x, bb.max.y, bb.max.z), vec3(bb.max.x, bb.max.y, bb.max.z),
    ]
    let d = deformLattice(m, corners, 2)
    let nb = d.aabb()
    check abs(nb.min.x - bb.min.x) < 1e-6
    check abs(nb.max.z - bb.max.z) < 1e-6
    check compute(d).watertight

  test "subdivide_for_deform_splits_long_edges":
    let m = makeBox(4.0, 4.0, 4.0, 1)
    let s = subdivideForDeform(m, 'x', 4, 2)
    check s.faces.len > m.faces.len
    check compute(s).watertight
