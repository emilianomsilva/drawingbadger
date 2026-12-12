## Tests for core/ops.nim: extrude/inset, Catmull-Clark, shell, mirror,
## arrays, decimation, and vertex colors.

import std/[math, options, strutils, unittest]
import builderbadger/core/[errors, invariants, mesh, ops, primitives, selector, vecmath]

suite "ops":
  test "extrude_top_face_outward":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let ex = extrudeFaces(m, faceTag("top"), 1.0, none(Vec3), 2)
    check ex.faces.len > m.faces.len
    check ex.aabb().max.z > m.aabb().max.z + 0.99
    check compute(ex).watertight
    var capFaces = 0
    for f in ex.faces:
      if f.hasTag("cap"):
        inc capFaces
    check capFaces == 1

  test "extrude_inward_creates_pocket":
    let m = makeBox(4.0, 4.0, 4.0, 1)
    let ex = extrudeFaces(m, faceTag("top"), 1.0, some(-Vec3Z), 2)
    check ex.faces.len > m.faces.len
    let inv = compute(ex)
    check inv.watertight
    check inv.volume < compute(m).volume

  test "extrude_requires_selection":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    var raised = false
    try:
      discard extrudeFaces(m, faceTag("nope"), 1.0, none(Vec3), 2)
    except DrawingbadgerError:
      raised = true
    check raised

  test "inset_top_face":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let ins = insetFaces(m, faceTag("top"), 0.2, 0.0, 2)
    check ins.faces.len > m.faces.len
    check compute(ins).watertight
    var inner = 0
    for f in ins.faces:
      if f.hasTag("inner"):
        inc inner
    check inner == 1

  test "inset_rejects_too_large_amount":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    var raised = false
    try:
      discard insetFaces(m, faceTag("top"), 5.0, 0.0, 2)
    except DrawingbadgerError:
      raised = true
    check raised

  test "subsurf_catmull_clark_box":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let s = subsurfCatmullClark(m, 1, 2)
    check s.faces.len == 24
    check compute(s).watertight
    # Corners move toward the limit surface (face centers keep the extremes).
    var anyShrunkCorner = false
    for v in s.verts:
      if abs(v.x) > 0.5 and abs(v.x) < 1.0 - 1e-9:
        anyShrunkCorner = true
    check anyShrunkCorner

  test "subsurf_creased_keeps_sharp_edges":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let smooth = subsurfCatmullClark(m, 2, 2)
    let creased = subsurfCatmullClarkCreased(m, 2, some(30.0), 2)
    check creased.aabb().size.x > smooth.aabb().size.x

  test "shell_box_hollows":
    let m = makeBox(4.0, 4.0, 4.0, 1)
    let s = shellSolid(m, 0.5, false, 2)
    let inv = compute(s)
    check inv.watertight
    check inv.volume < compute(m).volume
    check inv.volume > 0.0

  test "shell_open_top":
    let m = makeBox(4.0, 4.0, 4.0, 1)
    let s = shellSolid(m, 0.5, true, 2)
    check compute(s).watertight

  test "shell_rejects_thick_walls":
    let m = makeBox(4.0, 4.0, 4.0, 1)
    var raised = false
    try:
      discard shellSolid(m, 3.0, false, 2)
    except DrawingbadgerError:
      raised = true
    check raised

  test "mirror_without_union":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    var off = m
    off.translate(vec3(2.0, 0.0, 0.0))
    let mir = mirrorMesh(off, 'x', false, 2)
    check abs(mir.aabb().max.x + 1.5) < 1e-9
    var raised = false
    try:
      discard mirrorMesh(m, 'q', false, 2)
    except DrawingbadgerError:
      raised = true
    check raised

  test "array_linear_disjoint":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    let a = arrayLinear(m, 4, vec3(2.0, 0.0, 0.0), false, 2)
    check a.verts.len == 4 * m.verts.len
    check a.faces.len == 4 * m.faces.len
    check abs(a.aabb().max.x - 6.5) < 1e-9

  test "array_linear_union_overlapping":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    let a = arrayLinear(m, 3, vec3(0.5, 0.0, 0.0), true, 2)
    check a.faces.len > m.faces.len
    check compute(a).watertight

  test "array_radial":
    let m = makeBox(0.2, 0.2, 1.0, 1)
    let a = arrayRadialEx(m, 4, 2.0, 'z', false, 2)
    check a.verts.len == 4 * m.verts.len
    # Four instances around the ring span roughly +-2.1 in X and Y.
    check a.aabb().max.x > 2.0
    check a.aabb().min.x < -2.0

  test "decimate_sphere_reduces_faces":
    let m = makeSphere(1.0, 24, 16, 1)
    let d = decimateMesh(m, 0.5, none(int), 2)
    check d.faces.len < m.faces.len
    check d.faces.len > 0
    let inv = compute(d)
    check inv.watertight
    check inv.nonManifoldEdges == 0

  test "decimate_ratio_one_is_identity":
    let m = makeSphere(1.0, 12, 8, 1)
    let d = decimateMesh(m, 1.0, none(int), 2)
    check d.faces.len == m.faces.len

  test "decimate_target_faces":
    let m = makeSphere(1.0, 24, 16, 1)
    let d = decimateMesh(m, 1.0, some(100), 2)
    check d.faces.len <= 100
    check d.faces.len > 50

  test "decimate_rejects_bad_input":
    var raised = false
    try:
      discard decimateMesh(makeBox(1.0, 1.0, 1.0, 1), 0.0, none(int), 2)
    except DrawingbadgerError:
      raised = true
    check raised

  test "vcolor_solid_and_gradient":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    var params = defaultVColorParams()
    params.color = some([1.0'f32, 0.0'f32, 0.0'f32, 1.0'f32])
    let painted = opVcolor(m, params)
    for f in painted.faces:
      check f.colors.len == f.verts.len
      for c in f.colors:
        check c == [1.0'f32, 0.0'f32, 0.0'f32, 1.0'f32]

    var grad = defaultVColorParams()
    grad.low = some([0.0'f32, 0.0'f32, 0.0'f32, 1.0'f32])
    grad.high = some([1.0'f32, 1.0'f32, 1.0'f32, 1.0'f32])
    grad.axis = 2
    let g = opVcolor(m, grad)
    for f in g.faces:
      for c in f.colors:
        check c[0] == c[1] and c[1] == c[2]

  test "vcolor_shading_and_errors":
    let m = makeSphere(1.0, 12, 8, 1)
    var params = defaultVColorParams()
    params.sun = some(vec3(0.0, 0.0, 1.0))
    params.ao = 0.5'f32
    let shaded = opVcolor(m, params)
    check shaded.faces.len == m.faces.len
    var raised = false
    var bad = defaultVColorParams()
    bad.axis = 3
    try:
      discard opVcolor(m, bad)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    bad = defaultVColorParams()
    bad.steps = 1
    try:
      discard opVcolor(m, bad)
    except DrawingbadgerError:
      raised = true
    check raised

  test "bevel_all_edges_of_box":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let b = bevelEdges(m, edgeAll(), 0.1, 1, 2)
    check b.faces.len > m.faces.len
    let inv = compute(b)
    check inv.watertight
    check inv.nonManifoldEdges == 0
    check inv.volume < compute(m).volume

  test "bevel_vertical_edges_of_prism":
    let m = makeBox(2.0, 2.0, 1.0, 1)
    let b = bevelEdges(m, EdgeSelector(kind: eskVertical), 0.2, 1, 2)
    check compute(b).watertight
    let bb = b.aabb()
    # Corners round inward (volume drops) while the flat walls keep the bounds
    # and Z is untouched.
    check abs(bb.size.z - 1.0) < 1e-9
    check compute(b).volume < compute(m).volume

  test "bevel_vertical_edges_with_segments":
    let m = makeBox(2.0, 2.0, 1.0, 1)
    let b1 = bevelEdges(m, EdgeSelector(kind: eskVertical), 0.2, 1, 2)
    let b3 = bevelEdges(m, EdgeSelector(kind: eskVertical), 0.2, 3, 2)
    check b3.faces.len > b1.faces.len
    check compute(b3).watertight

  test "bevel_top_rim":
    let m = makeBox(2.0, 2.0, 1.0, 1)
    let b = bevelEdges(m, EdgeSelector(kind: eskTopRim), 0.1, 1, 2)
    check compute(b).watertight
    check b.aabb().max.z < 1.0 + 1e-9
    check b.faces.len > m.faces.len

  test "bevel_outer_rim":
    let m = makeBox(2.0, 2.0, 1.0, 1)
    let b = bevelEdges(m, EdgeSelector(kind: eskOuterRim), 0.05, 2, 2)
    check compute(b).watertight

  test "bevel_clamped_width_reports_warning":
    let m = makeBox(2.0, 2.0, 1.0, 1)
    let (b, warning) = bevelEdgesWithWarning(m, EdgeSelector(kind: eskVertical), 50.0, 1, 2)
    check warning.isSome
    check "clamped to" in warning.get
    check compute(b).watertight

  test "bevel_zero_width_is_identity":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let b = bevelEdges(m, edgeAll(), 0.0, 1, 2)
    check b.faces.len == m.faces.len

  test "bevel_requires_selection":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    var raised = false
    try:
      discard bevelEdges(m, EdgeSelector(kind: eskSharp, minDeg: 179.0), 0.1, 1, 2)
    except DrawingbadgerError:
      raised = true
    check raised

  test "decimate_after_subsurf_matches_reference_exactly":
    # Regression for decimate signed-volume drift (~5e-5 rel): the
    # Catmull-Clark half-edge sort must replicate Rust's
    # `sort_unstable_by_key` (ipnsort) permutation, or 1-ulp edge-point
    # differences flip decimation cost ties. Reference values from the
    # Rust build (subsurf vertices verified bit-identical).
    let s = subsurfCatmullClark(makeCylinder(1.0, 2.0, 24, 1), 1, 2)
    check s.verts.len == 146
    check abs(s.signedVolume() - 4.0341047363200726) < 1e-12
    let d = decimateMesh(s, 0.5, none(int), 2)
    let inv = compute(d)
    check inv.verts == 74
    check inv.faces == 144
    check abs(inv.volume - 4.027282978767334) < 1e-12
    check inv.watertight
    let s2 = subsurfCatmullClark(makeTorus(1.5, 0.4, 24, 12, 1), 1, 2)
    let d2 = decimateMesh(s2, 0.5, none(int), 2)
    let inv2 = compute(d2)
    check inv2.verts == 576
    check inv2.faces == 1152
    check abs(inv2.volume - 4.2829018647154236) < 1e-12
    check inv2.watertight

  test "decimate_matches_reference_exactly":
    # Regression for signed-volume drift: Rust BinaryHeap tie ordering must be
    # replicated exactly, or the collapse sequence (and volume) diverges.
    # Reference (Rust oracle): V=182 F=360 vol=4.081.
    let s = makeSphere(1.0, 24, 16, 1)
    let d = decimateMesh(s, 0.5, none(int), 2)
    let inv = compute(d)
    check inv.verts == 182
    check inv.faces == 360
    check abs(inv.volume - 4.081013470734347) < 1e-12
    check inv.watertight
