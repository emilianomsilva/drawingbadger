## `dims(part)` query op in Drawingbadger-Pipe: the part's bounding-box
## size as a Vec3 (tuple) value, like `clearance()` returns a number.

import std/[math, strutils, unittest]

import builderbadger/core/[mesh, vecmath]
import builderbadger/lang/[pipe, scene, specs]

proc runPipe(src: string): LangScene =
  result = newLangScene()
  evalScript(result, dkPipe, src)

proc pipeErr(src: string): string =
  let sc = newLangScene()
  try:
    evalScript(sc, dkPipe, src)
    "<no error>"
  except CatchableError as e:
    e.msg

proc probeCenter(sc: LangScene, name: string): Vec3 =
  sc.getPart(name).aabb().center()

suite "dims()":
  test "box_2_3_4_dims_are_2_3_4":
    let sc = runPipe("""
b = box(2, 3, 4)
d = dims(b)
probe = box(1, 1, 1, at=d)
""")
    check "dims(b): size=[2.000,3.000,4.000]" in sc.takeNotes().join("\n")
    let c = probeCenter(sc, "probe")
    check abs(c.x - 2.0) < 1e-9
    check abs(c.y - 3.0) < 1e-9
    check abs(c.z - 4.0) < 1e-9

  test "dims_unchanged_by_translate":
    let sc = runPipe("""
b = box(2, 3, 4) | translate(10, -5, 7)
d = dims(b)
probe = box(1, 1, 1, at=d)
""")
    check "dims(b): size=[2.000,3.000,4.000]" in sc.takeNotes().join("\n")
    let c = probeCenter(sc, "probe")
    check abs(c.x - 2.0) < 1e-9
    check abs(c.y - 3.0) < 1e-9
    check abs(c.z - 4.0) < 1e-9

  test "rotated_box_dims_grow":
    let sc = runPipe("""
b = box(2, 3, 4) | rot(0, 0, 45)
d = dims(b)
probe = box(1, 1, 1, at=d)
""")
    check "dims(b): size=[3.536,3.536,4.000]" in sc.takeNotes().join("\n")
    let c = probeCenter(sc, "probe")
    let want = 5.0 * sqrt(2.0) / 2.0
    check c.x > 3.0
    check abs(c.x - want) < 1e-9
    check abs(c.y - want) < 1e-9
    check abs(c.z - 4.0) < 1e-9

  test "keyword_forms_work":
    for kw in ["part=b", "p=b", "part=\"b\"", "p=\"b\""]:
      let sc = runPipe("""
b = box(2, 3, 4)
d = dims(""" & kw & """)
probe = box(1, 1, 1, at=d)
""")
      check "dims(b): size=[2.000,3.000,4.000]" in sc.takeNotes().join("\n")
      let c = probeCenter(sc, "probe")
      check abs(c.x - 2.0) < 1e-9 and abs(c.y - 3.0) < 1e-9 and
        abs(c.z - 4.0) < 1e-9

  test "string_name_positional_works":
    let sc = runPipe("""
b = box(2, 3, 4)
d = dims("b")
probe = box(1, 1, 1, at=d)
""")
    check "dims(b): size=[2.000,3.000,4.000]" in sc.takeNotes().join("\n")

  test "unknown_part_errors":
    check "unknown identifier 'nope'" in pipeErr("""
b = box(1, 1, 1)
d = dims(nope)
""")
    let msg = pipeErr("""
b = box(1, 1, 1)
d = dims("nope")
""")
    check "unknown part 'nope'" in msg
    check "(existing parts: b)" in msg
    check "unknown part 'nope'" in pipeErr("""
b = box(1, 1, 1)
d = dims(part="nope")
""")

  test "missing_part_and_reserved_name":
    check "missing part" in pipeErr("d = dims()")
    check pipeErr("def dims(x) = x") ==
      "line 1: cannot redefine built-in 'dims'"
