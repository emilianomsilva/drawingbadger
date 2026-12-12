## Tests for core/spatial.nim: clearance, contact classification, sections,
## and relational placement.

import std/[math, options, strutils, unittest]
import builderbadger/core/[boolean, errors, mesh, primitives, spatial, vecmath]

suite "spatial":
  test "clearance_disjoint_boxes":
    let a = makeBox(1.0, 1.0, 1.0, 1)
    var b = makeBox(1.0, 1.0, 1.0, 2)
    b.translate(vec3(3.0, 0.0, 0.0))
    let r = clearance(a, b)
    check not r.intersecting
    check not r.flushContact
    check abs(r.minDistance - 2.0) < 1e-9
    check abs(r.aabbGap[0] - 2.0) < 1e-9
    check "CLEAR" in r.summary("a", "b")

  test "clearance_flush_contact":
    let a = makeBox(1.0, 1.0, 1.0, 1)
    var b = makeBox(1.0, 1.0, 1.0, 2)
    b.translate(vec3(1.0, 0.0, 0.0))
    let r = clearance(a, b)
    check not r.intersecting
    check r.flushContact
    check r.minDistance == 0.0
    check "CONTACT" in r.summary("a", "b")

  test "clearance_interpenetrating":
    let a = makeBox(2.0, 2.0, 2.0, 1)
    var b = makeBox(1.0, 1.0, 1.0, 2)
    b.translate(vec3(0.5, 0.5, 0.5))
    let r = clearance(a, b)
    check r.intersecting
    check r.minDistance == 0.0
    check "INTERSECTING" in r.summary("a", "b")

  test "clearance_contained_solid":
    let a = makeBox(4.0, 4.0, 4.0, 1)
    let b = makeBox(1.0, 1.0, 1.0, 2)
    let r = clearance(a, b)
    check r.intersecting

  test "classify_contact_regimes":
    let a = makeBox(1.0, 1.0, 1.0, 1)
    var far = makeBox(1.0, 1.0, 1.0, 2)
    far.translate(vec3(10.0, 0.0, 0.0))
    check classifyContact(a, far, 0.01, none(float))[0] == ckDisjoint

    var near = makeBox(1.0, 1.0, 1.0, 2)
    near.translate(vec3(1.02, 0.0, 0.0))
    let (nearKind, nearDist) = classifyContact(a, near, 0.05, none(float))
    check nearKind == ckNearGap
    check abs(nearDist - 0.02) < 1e-9

    var flush = makeBox(1.0, 1.0, 1.0, 2)
    flush.translate(vec3(1.0, 0.0, 0.0))
    check classifyContact(a, flush, 0.05, none(float))[0] == ckFlushContact

    var deep = makeBox(1.0, 1.0, 1.0, 2)
    deep.translate(vec3(0.5, 0.0, 0.0))
    check classifyContact(a, deep, 0.05, none(float))[0] == ckIntersecting

  test "section_through_box":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let s = sectionZ(m, 0.0)
    check s.loops == 1
    check abs(s.area - 4.0) < 1e-9
    check abs(s.perimeter - 8.0) < 1e-9
    check abs(s.bboxMin[0] + 1.0) < 1e-9
    check abs(s.size[0] - 2.0) < 1e-9
    check "section(" in s.summary("box")

  test "section_outside_is_empty":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let s = sectionZ(m, 5.0)
    check s.loops == 0
    check s.area == 0.0

  test "section_through_holed_plate_has_two_loops":
    var m = makeBox(4.0, 4.0, 1.0, 1)
    let hole = makeCylinder(1.0, 2.0, 24, 2)
    m = booleanOp(m, hole, boDifference, none(string), 0)
    let s = sectionZ(m, 0.0)
    check s.loops == 2
    check abs(s.area - (16.0 - PI * 1.0 * 1.0)) < 0.1

  test "align_and_place":
    var m = makeBox(2.0, 2.0, 2.0, 1)
    m.alignMesh('z', "min", 5.0)
    check abs(m.aabb().min.z - 5.0) < 1e-9
    m.alignMesh('x', "center", 1.0)
    check abs((m.aabb().min.x + m.aabb().max.x) * 0.5 - 1.0) < 1e-9

    var top = makeBox(1.0, 1.0, 1.0, 2)
    let base = makeBox(2.0, 2.0, 2.0, 3)
    top.placeOnMesh(base, 0.5)
    check abs(top.aabb().min.z - 1.5) < 1e-9

  test "align_rejects_bad_axis_and_mode":
    var m = makeBox(2.0, 2.0, 2.0, 1)
    var raised = false
    try:
      m.alignMesh('q', "min", 0.0)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      m.alignMesh('x', "nope", 0.0)
    except DrawingbadgerError:
      raised = true
    check raised
