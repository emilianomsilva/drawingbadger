## Script evaluation adapter: observation shape, units and strict errors.

import std/[json, options, strutils, tables, unittest]

import builderbadger/cli/engine
import builderbadger/cli/exporting
import builderbadger/lang/specs
import builderbadger/core/[errors, mesh, units, vecmath]
import builderbadger/lang/scene

suite "CLI engine":
  test "box evaluation":
    let res = evaluateScript("a = box(1,1,1)", defaultEvalSettings())
    check res.observation.ok
    check res.parts.len == 1
    check res.objectCount == 1
    check res.lastPart == "a"
    check res.consumedHelpers.len == 0
    check res.observation.text.contains("OK [")
    check res.observation.text.contains("- a: V=8 F=6")
    check res.observation.text.contains("diff: +a (vol=1.000)")
    let j = res.observation.toJson()
    check j["ok"].getBool
    check j["parts"].hasKey("a")
    check j["diff"].getStr == "+a (vol=1.000)"

  test "unit flag":
    var settings = defaultEvalSettings()
    settings.unit = some(Unit.Millimeter)
    let res = evaluateScript("a = box(1,1,1)", settings)
    check res.unit == Unit.Millimeter
    check res.observation.text.contains("unit=mm")

  test "parse error is not an invariant violation":
    try:
      discard evaluateScript("a = box(1,", defaultEvalSettings())
      check false
    except DrawingbadgerError as e:
      check not isInvariantViolation(e)

  test "strict invariant error":
    try:
      discard evaluateScript(
        "a = box(1,1,1) | cut(box(2,2,2))", defaultEvalSettings()
      )
      check false
    except DrawingbadgerError as e:
      check isInvariantViolation(e)

  test "non-strict self-intersection is reported in the observation":
    var settings = defaultEvalSettings()
    settings.strict = false
    let res = evaluateScript("a = torus(0.5, 1)", settings)
    check not res.observation.ok
    check res.observation.text.startsWith("ERR ")
    check res.observation.warnings.len > 0

  test "consumed helpers are reported":
    let res = evaluateScript(
      "a = box(1,1,1)\nb = box(2,2,2) | cut(a)", defaultEvalSettings()
    )
    check res.consumedHelpers == @["a"]

  test "instances recover their prototype from the named part":
    let res = evaluateScript(
      "p = box(1,1,1)\ninst(p, at=[(0,0,0),(3,0,0)])", defaultEvalSettings()
    )
    check res.instances.len == 2
    check res.instanceSetCount == 1
    check res.instances[0].protoName == "p"
    check res.instances[0].name == "p_0"
    check res.instances[1].name == "p_1"
    check res.objectCount == 3

  test "anonymous prototype instances keep their mesh":
    let res = evaluateScript(
      "inst(box(1,1,1), at=[(0,0,0),(2,0,0)], name=\"tiles\")",
      defaultEvalSettings())
    check res.instances.len == 2
    check res.instanceSetCount == 1
    check res.parts.len == 0
    check res.instances[0].name == "tiles_0"
    check res.instances[0].protoName == "tiles"
    check res.instances[0].mesh.aabb().size == vec3(1.0, 1.0, 1.0)
    check res.instances[1].trs.translation == [2.0, 0.0, 0.0]
    check res.objectCount == 2

  test "compact dialect":
    var settings = defaultEvalSettings()
    settings.dialect = dkCompact
    let res = evaluateScript("new a box 1 1 1", settings)
    check res.observation.ok
    check res.parts.len == 1

  test "scene export pairs are sorted by part name (Rust BTreeMap order)":
    # Rust iterates `parts` (BTreeMap) in sorted-name order for scene
    # exports and merged meshes; insertion order must not leak through.
    var parts = initOrderedTable[string, PolyMesh]()
    parts["zeta"] = newPolyMesh()
    parts["alpha"] = newPolyMesh()
    parts["mid"] = newPolyMesh()
    var names: seq[string] = @[]
    for (name, _) in partPairs(parts):
      names.add name
    check names == @["alpha", "mid", "zeta"]
