## Assembly ops in Drawingbadger-Pipe: `solve()` (translation-only
## collision solver) and `fuse()` (touching-parts boolean union).

import std/[math, strutils, tables, unittest]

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

proc centerX(sc: LangScene, name: string): float =
  sc.getPart(name).aabb().center().x

suite "solve()":
  test "pinned_part_stays_and_other_moves_out":
    let sc = runPipe("""
a = box(1, 1, 1)
b = box(1, 1, 1) | translate(0.5, 0, 0)
ok = solve(pinned=["a"])
""")
    check abs(centerX(sc, "a")) < 1e-9
    check abs(centerX(sc, "b") - 1.0) < 1e-5
    check sc.takeNotes().join("\n").contains("solve: converged=true")

  test "both_pinned_reports_non_convergence_without_moving":
    let sc = runPipe("""
a = box(1, 1, 1)
b = box(1, 1, 1) | translate(0.5, 0, 0)
ok = solve(pinned=["a", "b"])
""")
    let notes = sc.takeNotes().join("\n")
    check "converged=false" in notes
    check abs(centerX(sc, "b") - 0.5) < 1e-12
    check "residual a<->b" in notes

  test "unknown_pinned_name_is_an_error":
    let msg = pipeErr("""
a = box(1, 1, 1)
solve(pinned=["nope"])
""")
    check "unknown pinned part 'nope'" in msg

  test "ignore_pairs_leaves_pair_untouched":
    let sc = runPipe("""
a = box(1, 1, 1)
b = box(1, 1, 1) | translate(0.5, 0, 0)
solve(ignore_pairs=[["a", "b"]])
""")
    check abs(centerX(sc, "b") - 0.5) < 1e-12

  test "seat_closes_micro_gap":
    let sc = runPipe("""
a = box(1, 1, 1)
b = box(1, 1, 1) | translate(1.02, 0, 0)
ok = solve(pinned=["a"], seat=true, tolerance=0.1)
""")
    check abs(centerX(sc, "b") - 1.0) < 1e-5

  test "pinned_instance_set_name_pins_every_instance":
    let sc = runPipe("""
a = box(1, 1, 1)
inst(box(1, 1, 1), at=[(0.5, 0, 0)], name="tiles")
solve(pinned=["tiles"])
""")
    check abs(centerX(sc, "a") + 0.5) < 1e-5
    check abs(sc.instances["tiles"][0].trs.translation[0] - 0.5) < 1e-12

  test "parts_list_selects_an_instance_set":
    let sc = runPipe("""
a = box(1, 1, 1)
inst(box(1, 1, 1), at=[(0.5, 0, 0)], name="tiles")
solve(parts=["tiles"])
""")
    check abs(centerX(sc, "a")) < 1e-12
    check abs(sc.instances["tiles"][0].trs.translation[0] - 0.5) < 1e-12

  test "instance_moves_by_trs_translation":
    # The prototype mesh is baked at x=10; the instance placement at
    # x=-10 puts its world copy exactly on `a` (both pinned), so the
    # instance alone must sidestep by the 1.0 MTV.
    let sc = runPipe("""
a = box(1, 1, 1)
proto = box(1, 1, 1) | translate(10, 0, 0)
inst(proto, at=[(-10, 0, 0)], name="inst1")
solve(pinned=["a", "proto"])
""")
    let tr = sc.instances["inst1"][0].trs.translation
    check abs(tr[0] - (-9.0)) < 1e-5
    check "solve: converged=true" in sc.takeNotes().join("\n")

suite "fuse()":
  test "touching_walls_with_equal_bim_attrs_fuse":
    let sc = runPipe("""
units("mm")
parede_fundos = box(7000, 200, 2600) | translate(0, 4400, 2100) | bim(ifc="IfcWall", material="Alvenaria")
parede_esquerda = box(200, 9000, 2600) | translate(-3400, 0, 2100) | bim(ifc="IfcWall", material="Alvenaria")
n = fuse()
""")
    check sc.parts.len == 1
    check sc.hasPart("parede_esquerda")
    check sc.scalars["n"] == 1.0
    check "fuse: components=1" in sc.takeNotes().join("\n")

  test "different_materials_do_not_fuse":
    let sc = runPipe("""
a = box(1, 1, 1) | bim(ifc="IfcWall", material="Wood")
b = box(1, 1, 1) | translate(1, 0, 0) | bim(ifc="IfcWall", material="Concrete")
fuse()
""")
    check sc.parts.len == 2

  test "explicit_list_and_result_name":
    let sc = runPipe("""
a = box(1, 1, 1)
b = box(1, 1, 1) | translate(1, 0, 0)
c = box(1, 1, 1) | translate(10, 0, 0)
fuse(["a", "b"], name="ab")
""")
    check sc.hasPart("ab")
    check sc.hasPart("c")
    check not sc.hasPart("a")
    check not sc.hasPart("b")

  test "unknown_part_is_an_error":
    let msg = pipeErr("""
a = box(1, 1, 1)
fuse(["a", "nope"])
""")
    check "unknown part 'nope'" in msg

  test "flush_pair_fuses_without_attrs":
    let sc = runPipe("""
a = box(1, 1, 1)
b = box(1, 1, 1) | translate(1, 0, 0)
fuse()
""")
    check sc.parts.len == 1

  test "instances_fuse_and_bake_into_a_part":
    let sc = runPipe("""
inst(box(1, 1, 1), at=[(0, 0, 0), (1, 0, 0)], name="tiles")
n = fuse()
""")
    check sc.instances.len == 0
    check sc.parts.len == 1
    check sc.hasPart("tiles_0")
    check sc.scalars["n"] == 1.0
    check "fuse: components=1" in sc.takeNotes().join("\n")

  test "instance_set_name_selects_the_whole_set":
    let sc = runPipe("""
inst(box(1, 1, 1), at=[(0, 0, 0), (1, 0, 0)], name="tiles")
fuse(["tiles"])
""")
    check sc.instances.len == 0
    check sc.hasPart("tiles_0")

  test "instances_of_different_sets_never_fuse":
    # Flush contact, but each instance only fuses within its own set.
    let sc = runPipe("""
inst(box(1, 1, 1), at=[(0, 0, 0)], name="a")
inst(box(1, 1, 1), at=[(1, 0, 0)], name="b")
n = fuse()
""")
    check sc.scalars["n"] == 0.0
    check sc.parts.len == 0
    check sc.totalInstanceCount() == 2
