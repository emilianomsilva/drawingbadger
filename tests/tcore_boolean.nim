## Tests for the multi-shell overlap check and solid conversion.

import std/[options, tables, unittest]
import builderbadger/core/[boolean, deform, errors, importers, invariants, mesh, primitives, vecmath]

suite "boolean overlap":
  test "single_component_is_clear":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    check checkOverlappingComponents(m) == ocClear
    check not hasOverlappingComponents(m)

  test "disjoint_shells_are_clear":
    var m = makeBox(1.0, 1.0, 1.0, 1)
    var b = makeBox(1.0, 1.0, 1.0, 2)
    b.translate(vec3(5.0, 0.0, 0.0))
    m.appendMesh(b)
    check checkOverlappingComponents(m) == ocClear

  test "crossing_shells_overlap":
    var m = makeBox(2.0, 2.0, 2.0, 1)
    var b = makeBox(2.0, 2.0, 2.0, 2)
    b.translate(vec3(1.0, 0.0, 0.0))
    m.appendMesh(b)
    check checkOverlappingComponents(m) == ocOverlap
    check hasOverlappingComponents(m)

  test "contained_solid_overlaps":
    var m = makeBox(4.0, 4.0, 4.0, 1)
    let inner = makeBox(1.0, 1.0, 1.0, 2)
    m.appendMesh(inner)
    check checkOverlappingComponents(m) == ocOverlap

  test "cavity_shell_is_not_an_overlap":
    let box = makeBox(4.0, 4.0, 4.0, 1)
    let s = solidifyMesh(box, 0.5, -1.0, false, 2)
    # Outer shell + negative-volume inner cavity: valid, not overlapping.
    check checkOverlappingComponents(s) == ocClear

  test "coplanar_overlapping_faces_are_reported":
    var m = makeBox(1.0, 1.0, 1.0, 1)
    var b = makeBox(1.0, 1.0, 1.0, 2)
    b.translate(vec3(0.5, 0.0, 0.0))
    m.appendMesh(b)
    check checkOverlappingComponents(m) == ocOverlap

  test "union_glb_parts_merges_disjoint_solids":
    let a = makeBox(1.0, 1.0, 1.0, 1)
    var b = makeBox(1.0, 1.0, 1.0, 2)
    b.translate(vec3(4.0, 0.0, 0.0))
    let u = unionGlbParts(@[("a", a), ("b", b)])
    check u.faces.len >= a.faces.len + b.faces.len

  test "union_glb_parts_merges_overlapping_solids":
    let a = makeBox(2.0, 2.0, 2.0, 1)
    var b = makeBox(2.0, 2.0, 2.0, 2)
    b.translate(vec3(1.0, 0.0, 0.0))
    let u = unionGlbParts(@[("a", a), ("b", b)])
    let inv = compute(u)
    check inv.watertight
    check abs(inv.volume - 12.0) < 0.5

  test "union_glb_parts_rejects_empty":
    var raised = false
    try:
      discard unionGlbParts(@[])
    except DrawingbadgerError:
      raised = true
    check raised

  test "batch_clusters_disjoint_tools_like_the_reference":
    # Regression for topology drift: pairwise-disjoint tools are merged and
    # applied in one boolean pass. Reference (Rust oracle): V=136 F=284.
    var plate = makeBox(4.0, 4.0, 1.0, 1)
    var tools: seq[PolyMesh] = @[]
    for p in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)]:
      var c = makeCylinder(0.3, 2.0, 16, 2)
      c.translate(vec3(p[0], p[1], 0.0))
      tools.add(c)
    let r = booleanBatch(plate, tools, boDifference, none(string), 3)
    let inv = compute(r)
    check inv.verts == 136
    check inv.faces == 284
    check inv.watertight
    check abs(inv.volume - 14.897871714788531) < 1e-12
    # A single tool takes the plain boolean path and still matches.
    let one = booleanBatch(plate, @[tools[0]], boDifference, none(string), 3)
    check compute(one).verts == 40
    check compute(one).faces == 80

  test "localized_boolean_keeps_untouched_quads":
    # Regression for topology drift: the localized fast path splices the
    # rebuilt patch onto untouched faces, preserving their original arity.
    # Reference (Rust oracle): V=160 F=240 vol=1.943.
    let t = makeTorus(1.2, 0.3, 16, 10, 1)
    let c = makeCylinder(0.711, 2.174, 12, 2)
    let r = booleanOp(t, c, boDifference, none(string), 3)
    let inv = compute(r)
    check inv.verts == 160
    check inv.faces == 240
    check inv.watertight
    check abs(inv.volume - 1.9434442565450614) < 1e-12
    # The untouched torus quads survive as quads.
    var quads = 0
    for f in r.faces:
      if f.verts.len == 4:
        inc quads
    check quads == 80

  test "certify_from_operand_kept_prefix_is_clear":
    let prev = makeBox(2.0, 2.0, 2.0, 1)
    var res = prev
    var extra = makeBox(1.0, 1.0, 1.0, 2)
    extra.translate(vec3(5.0, 0.0, 0.0))
    res.appendMesh(extra)
    let prov = Provenance(
      keptPrefix: prev.faces.len, rebuiltFrom: @[],
      oldSigs: none(seq[Fingerprint]), proof: prGivenA)
    check certifyFromOperand(prev, true, res, prov) == svClear

  test "certify_from_operand_detects_new_face_overlap":
    let prev = makeBox(2.0, 2.0, 2.0, 1)
    var res = prev
    var extra = makeBox(2.0, 2.0, 2.0, 2)
    extra.translate(vec3(1.0, 0.0, 0.0))
    res.appendMesh(extra)
    let prov = Provenance(
      keptPrefix: prev.faces.len, rebuiltFrom: @[],
      oldSigs: none(seq[Fingerprint]), proof: prGivenA)
    check certifyFromOperand(prev, true, res, prov) == svOverlap

  test "certify_from_operand_all_old_short_circuits":
    let prev = makeBox(2.0, 2.0, 2.0, 1)
    let res = prev
    let prov = Provenance(
      keptPrefix: prev.faces.len, rebuiltFrom: @[],
      oldSigs: none(seq[Fingerprint]), proof: prWhole)
    check certifyFromOperand(prev, true, res, prov) == svClear

  test "certify_from_operand_proves_small_scratch":
    let prev = makeBox(2.0, 2.0, 2.0, 1)
    let res = makeBox(1.0, 1.0, 1.0, 2)
    check certifyFromOperand(prev, false, res, defaultProvenance()) == svClear

  test "certify_from_operand_old_sigs_trust_prev":
    let prev = makeBox(2.0, 2.0, 2.0, 1)
    var res = prev
    var extra = makeBox(2.0, 2.0, 2.0, 2)
    extra.translate(vec3(1.0, 0.0, 0.0))
    res.appendMesh(extra)
    # Claim every tail face is old: the prover trusts prev's certificate.
    var sigs: seq[Fingerprint] = @[]
    for fi in 0..<res.faces.len:
      sigs.add faceGeomSignature(res, fi)
    let prov = Provenance(
      keptPrefix: prev.faces.len, rebuiltFrom: @[],
      oldSigs: some(sigs), proof: prGivenA)
    check certifyFromOperand(prev, true, res, prov) == svClear

  test "certify_from_operand_rebuilt_from_signatures":
    let prev = makeBox(2.0, 2.0, 2.0, 1)
    var res = prev
    var extra = makeBox(1.0, 1.0, 1.0, 2)
    extra.translate(vec3(5.0, 0.0, 0.0))
    res.appendMesh(extra)
    # rebuilt_from names faces of prev, so old_sigs would be their signatures;
    # the disjoint tail is still proven clean.
    var rebuilt: seq[int] = @[]
    for fi in 0..<prev.faces.len:
      rebuilt.add fi
    let prov = Provenance(
      keptPrefix: prev.faces.len, rebuiltFrom: rebuilt,
      oldSigs: none(seq[Fingerprint]), proof: prGivenA)
    check certifyFromOperand(prev, true, res, prov) == svClear

  test "boolean_op_certified_returns_without_stamping":
    # Rust `boolean_op_certified` (write_certs=false) returns the proof but
    # leaves the mesh unstamped; the caller decides whether to record it.
    let a = makeBox(4.0, 4.0, 4.0, 1)
    let b = makeCylinder(1.0, 6.0, 24, 2)
    let (res, certs) = booleanOpCertified(
      a, some((true, true)), b, boDifference, none(string), 3)
    check certs == (true, true)
    check res.certificates() == (false, false)

  test "boolean_op_stamps_certificates":
    # Rust `boolean_op` (write_certs=true) records the proven certificates.
    let a = makeBox(4.0, 4.0, 4.0, 1)
    let b = makeCylinder(1.0, 6.0, 24, 2)
    let r = booleanOp(a, b, boDifference, none(string), 3)
    check r.certificates() == (true, true)

  test "boolean_op_provenance_localized_given_a":
    let t = makeTorus(1.2, 0.3, 16, 10, 1)
    let c = makeCylinder(0.711, 2.174, 12, 2)
    let (res, prov) = booleanOpWithProvenance(t, c, boDifference, none(string), 3)
    check res.faces.len > 0
    check prov.proof == prGivenA
    check prov.keptPrefix > 0
    check prov.rebuiltFrom.len > 0
    for fi in prov.rebuiltFrom:
      check fi >= 0 and fi < t.faces.len

  test "boolean_batch_certified_uses_clustering":
    var plate = makeBox(4.0, 4.0, 1.0, 1)
    var tools: seq[PolyMesh] = @[]
    for p in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)]:
      var c = makeCylinder(0.3, 2.0, 16, 2)
      c.translate(vec3(p[0], p[1], 0.0))
      tools.add(c)
    let (r, _) = booleanBatchCertified(plate, none((bool, bool)), tools, boDifference)
    let inv = compute(r)
    check inv.verts == 136
    check inv.faces == 284

  test "silent_noop_rejected_at_extreme_size_ratio":
    # Regression: the reference `silent_noop_reason` safety net rejects
    # booleans whose tool falls below the kernel tolerance at extreme
    # part/tool size ratios instead of silently returning operand A
    # (or nothing). Messages must match the Rust text byte-for-byte.
    let big = makeBox(1e6, 1e6, 1e6, 1)
    var tiny = makeBox(1e-6, 1e-6, 1e-6, 1)
    var msg = ""
    try:
      discard booleanOp(big, tiny, boDifference, none(string), 1)
    except DrawingbadgerError as e:
      msg = e.msg
    check msg == "cut: removed no material although the cutter " &
      "penetrates the part (part/tool size ratio 1.0e12 is beyond what " &
      "the boolean tolerance resolves; rescale or split the operation)"
    msg = ""
    try:
      discard booleanOp(big, tiny, boIntersect, none(string), 1)
    except DrawingbadgerError as e:
      msg = e.msg
    check msg == "intersect: returned nothing although the operands " &
      "overlap (size ratio 1.0e12 is beyond what the boolean tolerance " &
      "resolves; rescale or split the operation)"
    # Tool straddling the face at 1e-5: union is rejected with the
    # coplanar/grazing diagnose hint appended.
    var face = makeBox(1e-5, 1e-5, 1e-5, 1)
    face.translate(vec3(5e5, 0.0, 0.0))
    msg = ""
    try:
      discard booleanOp(big, face, boUnion, none(string), 1)
    except DrawingbadgerError as e:
      msg = e.msg
    check msg == "add: added nothing although the tool extends " &
      "outside the part (part/tool size ratio 1.0e11 is beyond what " &
      "the boolean tolerance resolves; rescale or split the operation); " &
      "coplanar/grazing face at x=500000.000 (max), x=500000.000 " &
      "(tangent); increase overlap past tangent/coplanar face by +1.000"
    # The same tool fully inside is a union no-op the reference accepts.
    let okRes = booleanOp(big, tiny, boUnion, none(string), 1)
    check okRes.faces.len > 0

  test "benchmark_plate_counts_match_reference":
    # Reference counts from the Rust drawingbadger 0.1.0 binary for
    # bench/csg-style plate 10x6x0.5 with N 32-seg through-holes.
    proc plate(n: int): PolyMesh =
      var acc = makeBox(10.0, 6.0, 0.5, 1)
      var tools: seq[PolyMesh] = @[]
      for i in 0..<n:
        var c = makeCylinder(0.15, 1.0, 32, 2)
        c.translate(vec3(-4.5 + 1.0*float(i mod 10), -1.5 + 3.0*float(i div 10), 0.0))
        tools.add(c)
      booleanBatch(acc, tools, boDifference, none(string), 3)

    let i1 = compute(plate(1))
    check i1.verts == 72
    check i1.faces == 144
    check abs(i1.volume - 29.964883742037077) < 1e-12

    let i4 = compute(plate(4))
    check i4.verts == 265
    check i4.faces == 542
    check abs(i4.volume - 29.859534968148395) < 1e-12

    let i8 = compute(plate(8))
    check i8.verts == 525
    check i8.faces == 1078
    check abs(i8.volume - 29.71906993629682) < 1e-12

    # 20 holes (bench/csg/plate20_batch.drawingbadger): five batch groups, every one
    # localized. Pins the exact reference topology and tag histogram; the
    # pre-fix port drifted to V=1335 F=2746 because the assembly cleanup
    # skipped delaunay flips after an earlier stage had already reported a
    # change (`or` short-circuiting a side-effecting call).
    let i20 = compute(plate(20))
    check i20.verts == 1330
    check i20.faces == 2736
    check i20.watertight
    check abs(i20.volume - 29.297674840742005) < 1e-12
    check i20.tags["back"] == 2
    check i20.tags["bottom"] == 728
    check i20.tags["front"] == 2
    check i20.tags["left"] == 2
    check i20.tags["right"] == 6
    check i20.tags["side"] == 1280
    check i20.tags["top"] == 716
