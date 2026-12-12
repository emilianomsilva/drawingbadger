## Parametric schema extraction, bounded overrides, drift diffs and re-eval.
##
## Golden values captured from the Rust reference `drawingbadger-cad params` on the
## same script.

import std/[options, strutils, tables, unittest]
import builderbadger/cad/[errors, params]
import builderbadger/core/scene

const Script = """
units("mm")
width = 50.0    # [20..120, step=1] mm: Outer flange width
bore_r = 6.0    # [2..20, step=0.5] mm: Center bore radius
thick = 8.0     # [4..25] mm: Plate thickness
holes = 4       # [2..12, step=1] Mounting bolt count
plain = 3.5
negative = -2
_zero = 99.0
def helper(x) = x * 2
x = helper(2)
flange = box(width, 30, thick) | cut(cyl(bore_r, thick * 2, segs=32))
"""

proc overrides(pairs: openArray[(string, float)]): Table[string, float] =
  result = initTable[string, float]()
  for (k, v) in pairs:
    result[k] = v

suite "Param schema extraction":
  test "extracts only top-level literal public assignments":
    let schema = extractParams(Script)
    check schema.params.len == 6
    var names: seq[string] = @[]
    for p in schema.params:
      names.add(p.name)
    check names == @["width", "bore_r", "thick", "holes", "plain", "negative"]

  test "annotated width spec":
    let p = extractParams(Script).params[0]
    check p.name == "width"
    check p.label == "Outer flange width"
    check p.default == 50.0
    check p.value == 50.0
    check p.min == some(20.0)
    check p.max == some(120.0)
    check p.step == some(1.0)
    check p.unit == some("mm")
    check p.description == some("Outer flange width")
    check p.line == 2
    check not p.drifted

  test "underscore literals are not parameters":
    check extractParams("x = 1_0.0\n").params.len == 0

  test "annotation bounds accept Rust inf spelling":
    let p = extractParams("x = 5.0 # [inf..120] mm: Width\n").params[0]
    check p.min == some(Inf)
    check p.max == some(120.0)

  test "annotated bore_r spec":
    let p = extractParams(Script).params[1]
    check p.min == some(2.0)
    check p.max == some(20.0)
    check p.step == some(0.5)
    check p.unit == some("mm")
    check p.line == 3

  test "range without step leaves step unset":
    let p = extractParams(Script).params[2]
    check p.name == "thick"
    check p.min == some(4.0)
    check p.max == some(25.0)
    check p.step.isNone
    check p.unit == some("mm")

  test "annotation without unit":
    let p = extractParams(Script).params[3]
    check p.name == "holes"
    check p.min == some(2.0)
    check p.max == some(12.0)
    check p.step == some(1.0)
    check p.unit.isNone
    check p.description == some("Mounting bolt count")

  test "unannotated literals get automatic bounds":
    let ps = extractParams(Script).params
    check ps[4].name == "plain"
    check ps[4].min == some(0.9)
    check ps[4].max == some(10.5)
    check ps[4].step == some(0.1)
    check ps[4].min.get == 0.9
    check ps[5].name == "negative"
    check ps[5].min == some(-6.0)
    check ps[5].max == some(6.0)
    check ps[5].step == some(1.0)

  test "integer literal auto bounds":
    let s = extractParams("n = 4\n")
    check s.params[0].min == some(1.0)
    check s.params[0].max == some(12.0)
    check s.params[0].step == some(1.0)

  test "zero literal auto bounds":
    let s = extractParams("z = 0\n")
    check s.params[0].min == some(-10.0)
    check s.params[0].max == some(10.0)
    check s.params[0].step == some(0.5)

  test "comparisons and expressions are not parameters":
    let s = extractParams("a = 1\nb = a == 1\nc = a * 2\nd = -e\n")
    var names: seq[string] = @[]
    for p in s.params:
      names.add(p.name)
    check names == @["a"]

  test "indented and commented lines are skipped":
    let s = extractParams("  x = 1\n# y = 2\n// z = 3\nw = 4\n")
    check s.params.len == 1
    check s.params[0].name == "w"

  test "CRLF scripts split lines like Rust":
    let s = extractParams("a = 1\r\nb = 2\r\n")
    check s.params.len == 2
    check s.params[1].line == 2

  test "humanized labels":
    let s = extractParams("mounting_hole_diameter = 1\n")
    check s.params[0].label == "Mounting Hole Diameter"

  test "long descriptions fall back to humanized label":
    let s = extractParams(
      "d = 1.0 # this description is definitely longer than forty characters\n"
    )
    check s.params[0].label == "D"

suite "Param overrides":
  test "valid overrides rewrite the script and mark drift":
    let (schema, rewritten) =
      applyParamOverrides(Script, overrides({"width": 80.0, "bore_r": 10.0}), true)
    check schema.params[0].drifted
    check schema.params[0].value == 80.0
    check schema.params[1].drifted
    check schema.params[1].value == 10.0
    check not schema.params[2].drifted
    check rewritten.contains("width = 80  # [20..120, step=1] mm: Outer flange width")
    check rewritten.contains("bore_r = 10  # [2..20, step=0.5] mm: Center bore radius")
    check rewritten.contains("thick = 8.0     # [4..25] mm: Plate thickness")
    check rewritten.endsWith("\n")

  test "fractional override formatting keeps six significant decimals":
    let (_, rewritten) =
      applyParamOverrides("v = 1.0\n", overrides({"v": 1.23456789}), false)
    check rewritten == "v = 1.234568\n"

  test "out-of-bounds is rejected when enforced":
    expect InvalidOptionError:
      discard applyParamOverrides(Script, overrides({"width": 250.0}), true)

  test "out-of-bounds is accepted when not enforced":
    let (schema, _) =
      applyParamOverrides(Script, overrides({"width": 250.0}), false)
    check schema.params[0].value == 250.0

  test "unknown parameter is rejected":
    expect InvalidOptionError:
      discard applyParamOverrides(Script, overrides({"nope": 1.0}), true)

  test "non-finite override is rejected":
    expect InvalidOptionError:
      discard applyParamOverrides(Script, overrides({"width": Inf}), true)

  test "no overrides leaves the script byte-identical":
    let (_, rewritten) = applyParamOverrides(Script, overrides([]), true)
    check rewritten == Script

suite "Param drift diffs":
  test "only changed parameters produce deltas":
    let schema = extractParams(Script)
    let deltas = diffParams(schema, overrides({"width": 80.0, "bore_r": 6.0}))
    check deltas.len == 1
    check deltas[0].name == "width"
    check deltas[0].baseline == 50.0
    check deltas[0].current == 80.0
    check deltas[0].delta == 30.0

  test "unknown names are ignored by diff":
    let schema = extractParams(Script)
    check diffParams(schema, overrides({"nope": 1.0})).len == 0

suite "Param re-evaluation":
  test "evalWithParams returns schema, rewritten script and scene":
    let res = evalWithParams(Script, overrides({"width": 80.0}), true, true)
    check res.schema.params[0].drifted
    check res.rewrittenScript.contains("width = 80")
    check res.scene.partNames() == @["flange"]
    check res.scene.strictManifold
    let inv = res.scene.getInvariants("flange")
    check abs((inv.bboxMax[0] - inv.bboxMin[0]) - 80.0) < 1e-3

  test "evalWithParamsWithRoots forwards the filesystem roots":
    let res = evalWithParamsWithRoots(
      "p = box(1, 2, 3)\n", overrides([]), true, false, @["/tmp"])
    check res.scene.partNames() == @["p"]

  test "evalWithParams rejects a script with no parts":
    expect InvalidGeometryError:
      discard evalWithParams("width = 5.0\n", overrides([]), true, false)
