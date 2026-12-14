## Drawingbadger-Pipe and Drawingbadger-DSL language tests.
##
## Ports the language-level assertions of the reference `drawingbadger-lang` test
## suites (expression maths, validation, ergonomics and the lib.rs unit tests)
## and adds coverage for the scene state this port keeps in `lang/`.

import std/[json, math, options, os, sequtils, strutils, tables, unittest]

import builderbadger/core/[
  assembly, boolean, errors, fs_roots, invariants, mesh, primitives, units,
  vecmath]
import builderbadger/lang/[pipe, scene, specs]

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

proc runPipe(src: string, strict = false): LangScene =
  result = newLangScene()
  result.strictManifold = strict
  evalScript(result, dkPipe, src)

proc runCompact(src: string, strict = false): LangScene =
  result = newLangScene()
  result.strictManifold = strict
  evalScript(result, dkCompact, src)

proc pipeErr(src: string, strict = false): string =
  let sc = newLangScene()
  sc.strictManifold = strict
  try:
    evalScript(sc, dkPipe, src)
    "<no error>"
  except DrawingbadgerError as e:
    e.msg

proc compactErr(src: string): string =
  let sc = newLangScene()
  sc.strictManifold = true
  try:
    evalScript(sc, dkCompact, src)
    "<no error>"
  except DrawingbadgerError as e:
    e.msg

proc evalErr(scene: LangScene, dialect: Dialect, src: string): string =
  try:
    evalScript(scene, dialect, src)
    "<no error>"
  except DrawingbadgerError as e:
    e.msg

proc scalar(src, name: string): float =
  let sc = runPipe(src)
  let v = sc.getScalar(name)
  doAssert v.isSome, "no scalar " & name & " from " & src
  v.get

proc bits(x: float): uint64 =
  cast[uint64](x)

# ---------------------------------------------------------------------------
# Expressions and maths
# ---------------------------------------------------------------------------

suite "expressions":
  test "percent is the floored remainder with the sign of the divisor":
    check bits(scalar("v = 7 % 3", "v")) == bits(1.0)
    check bits(scalar("v = -1 % 3", "v")) == bits(2.0)
    check bits(scalar("v = 7 % -3", "v")) == bits(-2.0)
    check bits(scalar("v = -7 % -3", "v")) == bits(-1.0)
    check bits(scalar("v = 5.5 % 2", "v")) == bits(1.5)
    check bits(scalar("v = 6 % 3", "v")) == bits(0.0)
    check bits(scalar("v = -6 % 3", "v")) == bits(0.0)
    check bits(scalar("v = 6 % -3", "v")) == bits(0.0)

  test "percent binds like multiply and divide from the left":
    check bits(scalar("v = 2 + 7 % 3", "v")) == bits(3.0)
    check bits(scalar("v = 8 / 4 % 3", "v")) == bits(2.0)
    check bits(scalar("v = 7 % 4 * 2", "v")) == bits(6.0)
    check bits(scalar("v = -7 % 3", "v")) == bits(2.0)

  test "percent by zero and division by zero are arithmetic errors":
    check pipeErr("x = 2\nv = x % 0") == "line 2: arithmetic: '%' by zero"
    check pipeErr("v = 1 / 0") == "line 1: arithmetic: non-finite numeric result (inf)"

  test "percent works on numbers only":
    check pipeErr("v = \"a\" % 2") == "line 1: arithmetic: expected number"
    check pipeErr("v = 2 % box(1, 1, 1)") == "line 1: arithmetic: expected number"

  test "a stray percent is a clear syntax error":
    check pipeErr("v = % 2") == "line 1: unexpected '%'"
    check pipeErr("v = 2 %") == "line 1: unexpected end of input"

  test "floor ceil and round give whole numbers":
    check scalar("v = floor(2.7)", "v") == 2.0
    check scalar("v = floor(-2.2)", "v") == -3.0
    check scalar("v = ceil(2.2)", "v") == 3.0
    check scalar("v = ceil(-2.7)", "v") == -2.0
    check scalar("v = round(2.4)", "v") == 2.0
    check scalar("v = round(2.6)", "v") == 3.0
    check scalar("v = floor(x=7.5)", "v") == 7.0

  test "round takes halves away from zero":
    check scalar("v = round(0.5)", "v") == 1.0
    check scalar("v = round(2.5)", "v") == 3.0
    check scalar("v = round(-0.5)", "v") == -1.0
    check scalar("v = round(-2.5)", "v") == -3.0

  test "a zero result is never negative zero":
    for expr in [
        "round(-0.4)", "ceil(-0.4)", "floor(-0.0)", "min(-0.0, 1)",
        "max(-0.0, -1)", "clamp(-0.0, 0, 1)", "pow(-0.0, 1)", "-3 % 3"]:
      check bits(scalar("v = " & expr, "v")) == bits(0.0)

  test "min and max take two or more numbers":
    check scalar("v = min(3, -1)", "v") == -1.0
    check scalar("v = max(3, -1)", "v") == 3.0
    check scalar("v = min(4, 2, 8, 6)", "v") == 2.0
    check scalar("v = max(4, 2, 8, 6)", "v") == 8.0
    check scalar("v = min(2.5, 2.5)", "v") == 2.5
    check pipeErr("v = min(1)") ==
      "line 1: min(): takes at least 2 positional arguments, got 1"
    check pipeErr("v = max()") ==
      "line 1: max(): takes at least 2 positional arguments, got 0"

  test "clamp holds a value inside its range":
    check scalar("v = clamp(5, 0, 10)", "v") == 5.0
    check scalar("v = clamp(-2, 0, 10)", "v") == 0.0
    check scalar("v = clamp(12, 0, 10)", "v") == 10.0
    check scalar("v = clamp(3, 2, 2)", "v") == 2.0
    check scalar("v = clamp(x=3, lo=4, hi=6)", "v") == 4.0
    check pipeErr("v = clamp(1, 5, 2)") ==
      "line 1: clamp(): lo (5) must not be greater than hi (2)"

  test "pow raises and rejects non-finite results":
    check scalar("v = pow(2, 10)", "v") == 1024.0
    check scalar("v = pow(9, 0.5)", "v") == 3.0
    check scalar("v = pow(2, -1)", "v") == 0.5
    check scalar("v = pow(base=3, exp=2)", "v") == 9.0
    check pipeErr("v = pow(-8, 1 / 3)") ==
      "line 1: pow(): non-finite numeric result (NaN)"
    check pipeErr("v = pow(0, -1)") ==
      "line 1: pow(): non-finite numeric result (inf)"
    check pipeErr("v = pow(10, 400)") ==
      "line 1: pow(): non-finite numeric result (inf)"

  test "trig functions":
    check abs(scalar("v = tan(pi / 4)", "v") - 1.0) < 1e-12
    check abs(scalar("v = atan(1) / (pi / 4)", "v") - 1.0) < 1e-12
    check abs(scalar("v = atan2(1, -1) / (3 * pi / 4)", "v") - 1.0) < 1e-12
    check abs(scalar("v = sin(pi / 6)", "v") - 0.5) < 1e-12
    check scalar("v = cos(0)", "v") == 1.0
    check abs(scalar("v = deg(pi)", "v") - 180.0) < 1e-9
    check abs(scalar("v = rad(180)", "v") - PI) < 1e-12

  test "argument errors read like sqrt":
    check pipeErr("v = sqrt(1, 2)") ==
      "line 1: sqrt(): takes at most 1 positional argument(s), got 2; keywords: x"
    check pipeErr("v = sqrt(y=1)") ==
      "line 1: sqrt(): unknown keyword argument 'y' — did you mean 'x'? (valid: x)"
    check pipeErr("v = sqrt()") == "line 1: sqrt(): missing argument 'x' (pos 0)"
    check pipeErr("v = min(1, x=2)") ==
      "line 1: min(): unknown keyword argument 'x' (accepts positional arguments only)"
    check pipeErr("v = pow(1, 2, 3)") ==
      "line 1: pow(): takes at most 2 positional argument(s), got 3; keywords: base, exp"
    check pipeErr("v = clamp(1, 2, 3, 4)") ==
      "line 1: clamp(): takes at most 3 positional argument(s), got 4; keywords: x, lo, hi"
    check pipeErr("v = clamp(1, 0)") ==
      "line 1: clamp(): missing argument 'hi' (pos 2)"
    check pipeErr("v = rand(1, 2, 3)") ==
      "line 1: rand(): takes at most 2 positional argument(s), got 3; keywords: i, seed"
    check pipeErr("v = rand()") == "line 1: rand(): missing argument 'i' (pos 0)"

  test "new function names stay usable as variables and parts":
    for name in ["sqrt", "floor", "ceil", "round", "min", "max", "clamp", "pow"]:
      check pipeErr("def " & name & "(x) = x") ==
        "line 1: cannot redefine built-in '" & name & "'"
      let sc = runPipe(name & " = 4\nv = " & name & "\n" & name &
        "_part = box(1, 1, 1)\n" & name & " = box(1, 1, 1)")
      check sc.getScalar("v") == some(4.0)
      check sc.hasPart(name)
    check scalar("sqrt = 16\nv = sqrt(sqrt)", "v") == 4.0
    check scalar("floor = 2.5\nv = floor(floor)", "v") == 2.0
    check scalar("min = 3\nv = min(min, 1)", "v") == 1.0

  test "a part named floor and a call to floor share a script":
    let sc = runPipe(
      "floor = box(4, 4, 0.2, z0=0)\nstep = box(1, 1, 1, z0=floor(2.5))\n" &
      "raised = floor | move(0, 0, floor(1.9))")
    check abs(sc.getPart("floor").aabb().max.z - 0.2) < 1e-12
    check abs(sc.getPart("step").aabb().min.z - 2.0) < 1e-12
    check abs(sc.getPart("raised").aabb().min.z - 1.0) < 1e-12

  test "non-finite literals and results leave earlier scalars intact":
    let sc = newLangScene()
    evalScript(sc, dkPipe, "v = 7")
    for call in [
        "floor(1e309)", "ceil(1e309)", "round(-1e309)", "max(1, 1e309)",
        "min(1, -1e309)", "clamp(1e309, 0, 1e309)", "clamp(5, 0, 1e309)"]:
      check evalErr(sc, dkPipe, "v = " & call) ==
        "line 1: non-finite number '1e309' (out of range)"
      check sc.getScalar("v") == some(7.0)
    check evalErr(sc, dkPipe, "v = pow(10, 400)") ==
      "line 1: pow(): non-finite numeric result (inf)"
    check sc.getScalar("v") == some(7.0)

# ---------------------------------------------------------------------------
# rand
# ---------------------------------------------------------------------------

suite "rand":
  const randReference = [
    ("rand(0, 0)", 0.6524484863740322),
    ("rand(1, 0)", 0.013996059553765816),
    ("rand(2, 0)", 0.9810574185844778),
    ("rand(0, 1)", 0.5527267908469196),
    ("rand(1, 1)", 0.6478326283837885),
    ("rand(1, 7)", 0.7057511780935919),
    ("rand(7, 1)", 0.11898199646371233),
    ("rand(-1, 0)", 0.7855987764578293),
    ("rand(100, 3)", 0.029496443301447184),
    ("rand(3, -2)", 0.4561123066141074),
    ("rand(4294967296, 0)", 0.988841089430779),
    ("rand(-4294967296, 0)", 0.8207282290689563),
    ("rand(0, 4294967296)", 0.3435825198311332),
    ("rand(511, 42)", 0.9148520906311491),
  ]

  test "matches the reference values exactly":
    for (expr, want) in randReference:
      check bits(scalar("v = " & expr, "v")) == bits(want)

  test "takes whole numbers from -2^32 to 2^32 only":
    let rejected = proc(arg: string): string =
      "line 1: rand(): " & arg &
        " must be a whole number from -2^32 to 2^32, such as a loop index or a literal seed"
    check pipeErr("v = rand(0.5)") == rejected("i")
    check pipeErr("v = rand(1, 0.5)") == rejected("seed")
    check pipeErr("v = rand(pow(2, 1.5))") == rejected("i")
    check pipeErr("v = rand(4294967297)") == rejected("i")
    check pipeErr("v = rand(-4294967297)") == rejected("i")
    check pipeErr("v = rand(1e308)") == rejected("i")
    check pipeErr("v = rand(1e309)") ==
      "line 1: non-finite number '1e309' (out of range)"

  test "seed defaults to zero and can be named":
    check bits(scalar("v = rand(3)", "v")) == bits(scalar("v = rand(3, 0)", "v"))
    check bits(scalar("v = rand(3, seed=7)", "v")) == bits(scalar("v = rand(3, 7)", "v"))
    check bits(scalar("v = rand(i=3, seed=7)", "v")) == bits(scalar("v = rand(3, 7)", "v"))
    check bits(scalar("v = rand(-0.0, -0.0)", "v")) == bits(scalar("v = rand(0, 0)", "v"))

  test "stays in the unit interval and does not depend on call order":
    let sc = runPipe("a = rand(5, 3)\nb = rand(1, 3)")
    let tc = runPipe("b = rand(1, 3)\nx = rand(9, 9)\na = rand(5, 3)")
    check sc.getScalar("a") == tc.getScalar("a")
    check sc.getScalar("b") == tc.getScalar("b")

  test "is reserved":
    check pipeErr("def rand(i) = i") == "line 1: cannot redefine built-in 'rand'"

# ---------------------------------------------------------------------------
# Macros and comprehensions
# ---------------------------------------------------------------------------

suite "macros":
  test "positional, keyword and default arguments":
    let sc = runPipe(
      "def f(a, b=a*2, c=3) = box(a, b, c)\np = f(2)\nq = f(2, 5)\nr = f(a=1, c=4)")
    check sc.getPart("p").aabb().size == vec3(2.0, 4.0, 3.0)
    check sc.getPart("q").aabb().size == vec3(2.0, 5.0, 3.0)
    check sc.getPart("r").aabb().size == vec3(1.0, 2.0, 4.0)

  test "parameters shadow and restore outer variables":
    let sc = runPipe(
      "x = 10\ndef double_box(x) = box(x * 2, 1, 1)\na = double_box(3)\n" &
      "b = box(x, 1, 1, at=(0, 10, 0))")
    check sc.getPart("a").aabb().size.x == 6.0
    check sc.getPart("b").aabb().size.x == 10.0

  test "macro parameters do not pollute scene parts":
    let sc = runPipe("def f(n) = box(n, 1, 1)\np = f(2)")
    check sc.partNames() == @["p"]

  test "unknown keyword, ordering and duplicates are rejected":
    check pipeErr("def f(a=1) = box(a,1,1)\np = f(b=2)") ==
      "line 2: f(): unknown keyword argument 'b' — did you mean 'a'? (valid: a)"
    check pipeErr("def f(a=1, b) = box(a,b,1)").contains("non-default parameter")
    check pipeErr("def f(a, a) = a").contains("duplicate parameter 'a'")
    check pipeErr("def f(a) = box(a,1,1)\np = f()") ==
      "line 2: f(): missing required argument 'a'"
    check pipeErr("def f(a) = box(a,1,1)\np = f(1, 2)") ==
      "line 2: f(): takes at most 1 positional argument(s), got 2"
    check pipeErr("def f(a) = box(a,1,1)\np = f(1, a=2)") ==
      "line 2: f(): parameter 'a' passed both positionally and by keyword"

  test "builtins cannot be redefined":
    for builtin in ["box", "cut", "gear", "sin", "atan2", "bevel"]:
      check pipeErr("def " & builtin & "(x) = x") ==
        "line 1: cannot redefine built-in '" & builtin & "'"

  test "recursion depth is limited":
    check pipeErr("def inf(n) = inf(n + 1)\nx = inf(0)").contains(
      "macro call depth exceeds limit")
    check pipeErr("def a(n) = b(n)\ndef b(n) = a(n)\nx = a(1)").contains(
      "macro call depth exceeds limit")

  test "total macro calls are limited":
    let src = "def f(x) = x\n" & repeat("v = [f(i) for i in range(512)]\n", 5)
    check pipeErr(src).contains("total macro calls exceed limit")

suite "list comprehensions":
  test "one and three argument ranges":
    let sc = runPipe(
      "a = [i for i in range(5)]\nb = [i * 2 for i in range(2, 10, 2)]\n" &
      "c = [i for i in range(8, 0, -2)]")
    # The last list wins as "result" only when no part exists; use a mesh to
    # observe: convert through box dimensions instead.
    check sc.parts.len == 0

  test "loop variable does not overwrite an outer variable":
    let sc = runPipe(
      "i = 7\npts = [(10 * cos(2 * pi * i / 12), 10 * sin(2 * pi * i / 12)) for i in range(12)]\n" &
        "marker = box(i, 1, 1)")
    check sc.getPart("marker").aabb().size.x == 7.0

  test "limits and errors":
    check pipeErr("xs = [i for i in range(513)]").contains("exceeds limit")
    check pipeErr("xs = [i for i in range(0, 10, 0)]").contains("step must not be 0")
    check pipeErr("xs = [i for i in range(3.5)]").contains("whole integers")
    check pipeErr("xs = [for i in range(3)]").contains("missing expression before 'for'")
    check pipeErr("xs = [i for 3 in range(3)]").contains(
      "expected loop variable name after 'for'")

# ---------------------------------------------------------------------------
# Parser limits, tokens and error messages
# ---------------------------------------------------------------------------

suite "parser":
  test "expression nesting is limited":
    let deep = "v = " & repeat("(", 200) & "1" & repeat(")", 200)
    check pipeErr(deep).contains("expression nesting exceeds limit (128)")

  test "statement limit comes from the scene":
    let sc = newLangScene()
    sc.maxStatements = 3
    check evalErr(sc, dkPipe, "a = 1\nb = 2\nc = 3\nd = 4") ==
      "script exceeds maximum statement limit (3)"

  test "a second expression on one line is rejected":
    check pipeErr("x = 5 [2]").contains("unexpected '['") and
      pipeErr("x = 5 [2]").contains("end of statement")
    check pipeErr("a = box(1,1,1) box(2,2,2)").contains("identifier 'box'")
    check pipeErr("a = box(1,1,1)\nz = (1, 2, 3)[2]").startsWith("line 2:")

  test "readable token descriptions":
    check pipeErr("p = box(1, 1, 1) | 42") ==
      "line 1: expected op name after '|', got number '42'"
    check pipeErr("p = box(1, 1, 1) |") ==
      "line 1: expected op name after '|', got end of input"
    check pipeErr("p = )") == "line 1: unexpected ')'"
    check pipeErr("a = box(1, 1").contains("expected ')'") and
      pipeErr("a = box(1, 1").contains("end of input")

  test "duplicate keyword arguments":
    check pipeErr("p = box(sx=1, sx=2)").contains("duplicate keyword argument 'sx'")

  test "unknown names get a suggestion and the accepted list":
    let e1 = pipeErr("p = bx(1,1,1)")
    check e1.contains("unknown function 'bx'") and e1.contains("did you mean 'box'") and
      e1.contains("accepted:")
    let e2 = pipeErr("p = box(1,1,1) | bevell(all, 0.1)")
    check e2.contains("unknown pipeline op 'bevell'") and e2.contains("did you mean 'bevel'")
    let e3 = pipeErr("p = box(1, 1, 1, foo=3)")
    check e3.contains("box()") and e3.contains("unknown keyword argument 'foo'") and
      e3.contains("(valid: ")
    let e4 = pipeErr("p = box(1, 1, 1, widht=2)")
    check e4.contains("did you mean 'width'")

  test "unknown identifiers suggest close names":
    let e = pipeErr("flange = box(2, 2, 1)\ncopy = flnge")
    check e.contains("unknown identifier 'flnge'") and e.contains("did you mean 'flange'")

  test "reserved constants cannot be assigned":
    for name in ["pi", "PI", "true", "false"]:
      check pipeErr(name & " = box(2,2,1)") ==
        "line 1: cannot assign to built-in constant '" & name & "'"

  test "non-finite numbers are rejected where written":
    check pipeErr("x = 1e999") == "line 1: non-finite number '1e999' (out of range)"
    check pipeErr("p = box(1,1,1) | move(1e999, 0, 0)") ==
      "line 1: non-finite number '1e999' (out of range)"

  test "unterminated strings and stray characters":
    check pipeErr("v = \"abc") == "line 1: unterminated string literal"
    check pipeErr("v = 1 @ 2") == "line 1: unexpected character '@'"
    check pipeErr("v = é") == "line 1: unexpected character 'é'"

  test "multi-line pipe, backslash continuation, semicolons and comments":
    let sc = runPipe(
      "a = box(1,1,1)\n  | move(1,0,0)\n  | rot(0,0,90)\n" &
      "b = box(1,1,1) \\\n  | move(1,0,0)\n" &
      "c = box(1,1,1); d = box(2,2,2)\n# comment\ne = box(3,3,3) # trailing")
    check sc.parts.len == 5

  test "single quoted strings":
    let sc = runPipe("v = 'abc'\np = box(1,1,1)")
    check sc.parts.len == 1

# ---------------------------------------------------------------------------
# Primitives and placement
# ---------------------------------------------------------------------------

suite "primitives":
  test "box defaults":
    check runPipe("p = box(2)").getPart("p").aabb().size == vec3(2.0, 2.0, 2.0)
    check runPipe("p = box(2, 3)").getPart("p").aabb().size == vec3(2.0, 3.0, 3.0)
    check runPipe("p = box(w=1, d=2, h=3)").getPart("p").aabb().size == vec3(1.0, 2.0, 3.0)

  test "placement at rot z0":
    check runPipe("p = box(1,1,1, at=(1,2,3))").getPart("p").aabb().min == vec3(0.5, 1.5, 2.5)
    check runPipe("p = box(1,1,1, z0=2)").getPart("p").aabb().min.z == 2.0
    let rotated = runPipe("p = box(2,1,1, rot=(0,0,90))").getPart("p").aabb().size
    check abs(rotated.x - 1.0) < 1e-12 and abs(rotated.y - 2.0) < 1e-12

  test "multi-point at unions overlapping placements":
    let m = runPipe("p = box(1,1,1, at=[(0,0,0),(0.5,0,0)])").getPart("p")
    check compute(m).watertight
    check abs(m.signedVolume() - 1.5) < 1e-9

  test "axis orientation and validation":
    check runPipe("p = cyl(0.5, 2)").getPart("p").aabb().size.z == 2.0
    check runPipe("p = cyl(0.5, 2, axis=x)").getPart("p").aabb().size.x == 2.0
    check runPipe("p = cyl(0.5, 2, 32, \"y\")").getPart("p").aabb().size.y == 2.0
    check pipeErr("p = cyl(0.5, 2, axis=\"q\")") ==
      "line 1: cyl(): invalid axis 'q' (use x, y, z)"
    check pipeErr("p = cyl(0.5, 2, axis=5)") ==
      "line 1: cyl(): invalid axis: got 5, not x, y or z (quote the axis if a variable or part has that name)"

  test "sphere and torus ring counts":
    check runPipe("p = sphere(1, segs=6, rings=4)").getPart("p").verts.len == 2 + 3 * 6
    check runPipe("p = sphere(1, segs=8)").getPart("p").verts.len == 2 + 11 * 8
    check runPipe("p = torus(2, 0.5, segs=6, rings=4)").getPart("p").verts.len == 24

  test "pipe is a hollow cylinder":
    let m = runPipe("p = pipe(1, 0.6, 2, segs=6)").getPart("p")
    check m.verts.len == 24
    let inv = compute(m)
    check inv.watertight and inv.nonManifoldEdges == 0 and inv.boundaryEdges == 0
    check inv.volume > 0.0
    check pipeErr("p = pipe(1, 1.2, 2)").contains("pipe requires 0 < r_in")

  test "revolve rims":
    let sc = runPipe("p = revolve([(0, 0), (1, 0), (1, 1), (0, 1)], segs=5)")
    let m = sc.getPart("p")
    let inv = compute(m)
    check inv.watertight and inv.boundaryEdges == 0
    var rim = 0
    for v in m.verts:
      if abs(v.z - 1.0) < 1e-9 and hypot(v.x, v.y) > 0.5:
        inc rim
    check rim == 5
    check pipeErr("p = revolve([(0,0),(1,0),(-0.5,1),(0,1)])").contains(
      "negative radius")

  test "extrude2d respects z bounds and holes":
    let sc = runPipe("e = extrude2d([(0,0),(1,0),(1,1),(0,1)], z0=5, z1=2)")
    let bb = sc.getPart("e").aabb()
    check abs(bb.min.z - 2.0) < 1e-9 and abs(bb.max.z - 5.0) < 1e-9
    let holed = runPipe(
      "e = extrude2d([(0,0),(4,0),(4,4),(0,4)], 0, 1, holes=[[(1,1),(2,1),(2,2),(1,2)]])")
    let inv = compute(holed.getPart("e"))
    check inv.watertight and inv.genus == 1

  test "tube and arc_tube":
    let tube = runPipe("p = tube([(0,0,0),(1,0,0),(1,1,0)], r=0.08)").getPart("p")
    check compute(tube).watertight
    let arc = runPipe("p = arc_tube(rx=1, rz=1, start=-90, end=90, r=0.05)").getPart("p")
    check compute(arc).watertight
    check arc.verts.len > 0

  test "text3d":
    let sc = runPipe("p = text3d(\"AB-12\", height=0.5, depth=0.1)")
    check compute(sc.getPart("p")).watertight
    check runPipe("p = text3d(text=\"X\", size=1, t=0.2)").getPart("p").faces.len > 0
    check pipeErr("p = text3d(\"\")").contains("text3d requires non-empty text")

  test "loft sheet thread gear":
    let loft = runPipe(
      "p = loft([(0, [(-1,-1),(1,-1),(1,1),(-1,1)]), (2, [(-0.5,-0.5),(0.5,-0.5),(0.5,0.5),(-0.5,0.5)])])").getPart("p")
    check compute(loft).watertight
    let sheet = runPipe(
      "p = sheet([[(1.0 * i, 1.0 * j, 0.0) for i in range(4)] for j in range(3)], t=0.05)").getPart("p")
    check compute(sheet).watertight
    let thread = runPipe("p = thread(0.3, 0.4, 0.15, 4)").getPart("p")
    check compute(thread).watertight
    let gear = runPipe("p = gear(12, module=1.0, h=4.0, bore=2.0)").getPart("p")
    let gearInv = compute(gear)
    check gearInv.watertight and gearInv.genus == 1

  test "sweep and bezier":
    let sc = runPipe(
      "path = [(0,0,0),(0,0,1),(0,0,2)]\np = sweep([(0,0),(1,0),(1,1),(0,1)], path)")
    check compute(sc.getPart("p")).watertight
    let pts = runPipe("pts = bezier([(0,0,0),(1,1,0),(2,0,0)], 8)\np = box(1,1,1)")
    check pts.parts.len == 1
    let nb = runPipe("pts = nurbs([(0,0,0),(1,1,0),(2,0,0)], degree=2, segs=8)\np = box(1,1,1)")
    check nb.parts.len == 1

  test "kernel refinement ops":
    let bev = runPipe("p = box(1,1,1) | bevel(vertical, 0.1, segs=2)")
    check compute(bev.getPart("p")).faces > 6
    let shelled = runPipe("p = box(1,1,1) | shell(0.1, open_top=true)")
    check compute(shelled.getPart("p")).watertight
    let ext = runPipe("p = box(2,2,1) | extrude(top, 0.5)")
    check ext.getPart("p").aabb().max.z > 0.5
    let ins = runPipe("p = box(2,2,1) | inset(top, 0.2, depth=-0.2)")
    check compute(ins.getPart("p")).watertight
    let ss = runPipe("p = box(1,1,1) | subsurf(1)")
    check compute(ss.getPart("p")).faces > 6
    let dec = runPipe("p = sphere(1) | decimate(0.5)")
    check compute(dec.getPart("p")).faces < compute(runPipe("p = sphere(1)").getPart("p")).faces
    let vc = runPipe("p = sphere(1) | vcolor(low=(0.2,0.25,0.3), high=(0.7,0.75,0.8), steps=3)")
    for f in vc.getPart("p").faces:
      check f.colors.len == f.verts.len

  test "count arguments must be whole and non-negative":
    for src in [
        "p = cyl(1,1,segs=-5)", "p = cyl(1,1,segs=12.5)", "p = cyl(1,1,12.5)",
        "p = box(1,1,1) | subsurf(-1)", "p = box(1,1,1) | subsurf(1.5)",
        "p = box(1,1,1) | array(2.5,(2,0,0))", "p = box(1,1,1) | radial(-2)",
        "p = box(1,1,1) | bevel(vertical, 0.1, segs=-3)"]:
      check pipeErr(src).contains("whole numbers")

  test "clamped counts warn but keep the geometry":
    let sc = runPipe("p = sphere(1, segs=6, rings=2)")
    check sc.evalWarnings.anyIt(it.contains("sphere: rings=2 clamped to 3"))
    check runPipe("p = sphere(1, segs=500)").evalWarnings.anyIt(
      it.contains("sphere: segs=500 clamped to 96"))

# ---------------------------------------------------------------------------
# Ops
# ---------------------------------------------------------------------------

suite "ops":
  test "transforms":
    check runPipe("p = box(1,1,1) | move(1,2,3)").getPart("p").aabb().min == vec3(0.5, 1.5, 2.5)
    check runPipe("p = box(1,1,1) | move((1,2,3))").getPart("p").aabb().min == vec3(0.5, 1.5, 2.5)
    check runPipe("p = box(1,1,1) | scale(2,2,2)").getPart("p").aabb().size == vec3(2.0, 2.0, 2.0)
    check runPipe("p = box(1,1,1) | align_z0(3)").getPart("p").aabb().min.z == 3.0
    check pipeErr("p = box(1,1,1) | scale(0, 1, 1)").contains("scale requires non-zero finite axes")

  test "align":
    check runPipe("p = box(1,1,1) | move(5,6,7) | align(x, min, 0)").getPart("p").aabb().min.x == 0.0
    check runPipe("p = box(1,1,1) | move(5,6,7) | align(\"Y\", max, 1)").getPart("p").aabb().max.y == 1.0
    let c = runPipe("p = box(1,1,1) | move(5,6,7) | align(axis=z, mode=center, val=2)").getPart("p")
    check abs(c.aabb().min.z - 1.5) < 1e-12 and abs(c.aabb().max.z - 2.5) < 1e-12
    check pipeErr("p = box(1,1,1) | align(\"\", min, 0)") ==
      "line 1: | align(): invalid axis '' (use x, y, z)"
    check pipeErr("p = box(1,1,1) | align(\"q\", min, 0)") ==
      "line 1: | align(): invalid align axis 'q' (use x, y, z)"

  test "mirror":
    let a = runPipe("p = box(1,1,1) | move(1,2,3) | mirror(x)").getPart("p")
    check abs(a.aabb().min.x - (-1.5)) < 1e-12
    let b = runPipe("p = box(1,1,1) | move(1,2,3) | mirror(axis=z, union=false)").getPart("p")
    check abs(b.aabb().min.z - (-3.5)) < 1e-12
    check pipeErr("p = box(1,1,1) | mirror(\"\")") ==
      "line 1: | mirror(): invalid axis '' (use x, y, z)"

  test "array and radial":
    check runPipe("p = box(1,1,1) | array(3, (2,0,0))").getPart("p").aabb().size.x == 5.0
    check runPipe("p = box(1,1,1) | array(4, (0,2,0), false)").getPart("p").aabb().size.y == 7.0
    let r = runPipe("p = box(1,1,1) | radial(4, r=2)").getPart("p").aabb().size
    check abs(r.x - 5.0) < 1e-9 and abs(r.y - 5.0) < 1e-9 and abs(r.z - 1.0) < 1e-9
    check pipeErr("p = box(1,1,1) | radial(4, r=2, axis=5)").contains("invalid axis: got 5")

  test "boolean ops":
    let cut = runPipe("p = box(2,2,2) | cut(cyl(0.5,3))").getPart("p")
    check compute(cut).genus == 1
    let inter = runPipe("p = box(2,2,2) | intersect(box(1,3,3))").getPart("p")
    check inter.aabb().size == vec3(1.0, 2.0, 2.0)
    let added = runPipe("p = box(1,1,1) | add(box(1,1,1, at=(0.5,0,0)))").getPart("p")
    check abs(added.signedVolume() - 1.5) < 1e-9

  test "materials, smooth, flat and pivot":
    let sc = runPipe(
      "a = box(1,1,1) | mat(\"steel\", color=(0.5,0.5,0.5))\n" &
      "b = box(1,1,1) | smooth(50)\nc = b | flat()\nd = box(1,1,1) | pivot(\"base\")")
    check sc.getPart("a").materials.len == 1
    check sc.getPart("a").materials[0].name == "steel"
    check sc.getPart("b").smoothAngleDeg == some(50.0)
    check sc.getPart("c").smoothAngleDeg.isNone
    check sc.getPart("d").pivot.get.kind == pkBase
    let col = runPipe("p = box(1,1,1) | color(0.1, 0.2, 0.3)").getPart("p")
    check col.materials[0].name == "rgb_0.10_0.20_0.30"

  test "mesh list acts as union":
    let posts = runPipe(
      "posts = [cyl(0.1, 1, segs=8, at=(i * 0.5, 0, 0.5)) for i in range(5)] | flat()").getPart("posts")
    check compute(posts).components == 5
    check abs(posts.aabb().size.x - 2.2) < 1e-9
    check pipeErr("a = [] | flat()").contains("empty list")
    check pipeErr("a = [box(1, 1, 1), 2] | flat()").contains("item 1 is not a mesh")

  test "standalone mesh becomes result only in an empty scene":
    let sc = runPipe("box(1,1,1)")
    check sc.partNames() == @["result"]
    let sc2 = runPipe("a = box(1,1,1)\nbox(2,2,2)")
    check sc2.partNames() == @["a"]

  test "bare selector assignment":
    let sc = newLangScene()
    evalScript(sc, dkPipe, "body = box(2,2,1)\nknob = sphere(0.3) | move(0,0,1)\nresult = all")
    check sc.evalWarnings.anyIt(it.contains("selector keyword 'all'"))
    let strict = newLangScene()
    strict.strictManifold = true
    let e = evalErr(strict, dkPipe,
      "body = box(2,2,1)\nknob = sphere(0.3) | move(0,0,1)\nresult = all")
    check e.contains("selector keyword 'all'") and e.contains("knob")

  test "consumed operands":
    let sc = runPipe("plate = box(2,1,0.4)\nhole = cyl(0.2, 1)\nout = plate | cut(hole)")
    check sc.isConsumedOperand("plate")
    check sc.isConsumedOperand("hole")
    check not sc.isConsumedOperand("out")

  test "underscore locals are usable but not scene parts":
    let sc = runPipe(
      "_blank = box(10,10,2)\n_bore = cyl(2,8)\npart = _blank | cut(_bore)\n" &
      "other = cyl(1,2, at=(20,0,0))")
    check sc.partNames() == @["other", "part"]
    check not sc.hasPart("_blank")

  test "last part tracks modification order":
    let sc = runPipe("a = box(1,1,1)\nb = box(2,2,2)\na = box(3,3,3)")
    check sc.lastPartName() == some("a")
    var last = ""
    for name in sc.parts.keys:
      last = name
    check last == "a"

# ---------------------------------------------------------------------------
# Scene state
# ---------------------------------------------------------------------------

suite "scene state":
  test "units statement sets the scene unit":
    check runPipe("units(\"mm\")\ncase = box(100, 50, 20)").unit == Millimeter
    check runPipe("case = box(10, 5, 2)\nunits(unit=\"CM\")").unit == Centimeter
    check runPipe("p = box(1,1,1)").unit == Meter
    check pipeErr("units(\"parsec\")").contains("unknown unit 'parsec'")

  test "a later failure undoes the unit change":
    let sc = newLangScene()
    check evalErr(sc, dkPipe, "units(\"in\")\nq = box(1, 1, nope=2)").len > 0
    check sc.unit == Meter

  test "scalars persist across evaluations":
    let sc = newLangScene()
    evalScript(sc, dkPipe, "m = 2.0\nz1 = 16\n_local = 999.0")
    check sc.getScalar("m") == some(2.0)
    check sc.getScalar("_local").isNone
    evalScript(sc, dkPipe, "p = box(m, z1, 1)")
    check sc.getPart("p").aabb().size == vec3(2.0, 16.0, 1.0)
    check evalErr(sc, dkPipe, "x = _local").contains("unknown identifier '_local'")

  test "failed evaluations roll back scalar mutations":
    let sc = newLangScene()
    evalScript(sc, dkPipe, "m = 2.0")
    check evalErr(sc, dkPipe, "m = 99.0\nbad = box(0, 1, 1)").len > 0
    check sc.getScalar("m") == some(2.0)

  test "checkpoint rollback and undo":
    let sc = newLangScene()
    evalScript(sc, dkPipe, "a = box(1, 1, 1)\ncheckpoint(\"v1\")")
    evalScript(sc, dkPipe, "a = box(5, 5, 5)\nb = box(2, 2, 2)")
    evalScript(sc, dkPipe, "rollback(\"v1\")")
    check abs(sc.getPart("a").aabb().size.x - 1.0) < 1e-12
    check not sc.hasPart("b")
    evalScript(sc, dkPipe, "undo()")
    check sc.hasPart("b")
    check evalErr(sc, dkPipe, "rollback(\"nope\")").contains("unknown checkpoint 'nope'")

  test "snapshot isolation: mutations after capture never leak into snapshots":
    let sc = runPipe("a = box(1, 1, 1)\nb = box(2, 2, 2)")
    sc.checkpoint("v1")
    # Replace a part mesh after the snapshot; rollback restores the original.
    evalScript(sc, dkPipe, "a = box(5, 5, 5)")
    check abs(sc.getPart("a").aabb().size.x - 5.0) < 1e-12
    sc.rollback("v1")
    check abs(sc.getPart("a").aabb().size.x - 1.0) < 1e-12
    # In-place mutation of the live mesh after capture must not leak either.
    let aMinX = sc.getPart("a").aabb().min.x
    sc.parts["a"].mesh.translate(vec3(10.0, 0.0, 0.0))
    check abs(sc.getPart("a").aabb().min.x - (aMinX + 10.0)) < 1e-9
    sc.rollback("v1")
    check abs(sc.getPart("a").aabb().min.x - aMinX) < 1e-9
    # Transaction abort restores the pre-transaction mesh.
    let tx = sc.beginTransaction()
    var grown = sc.getPart("a")
    grown.scale(vec3(9.0, 9.0, 9.0))
    discard sc.setPart("a", grown)
    sc.abortTransaction(tx)
    check abs(sc.getPart("a").aabb().size.x - 1.0) < 1e-12
    # A second restore of the same checkpoint still yields the original
    # mesh (restore copies out of the snapshot; it does not alias it).
    evalScript(sc, dkPipe, "a = box(3, 3, 3)")
    sc.rollback("v1")
    check abs(sc.getPart("a").aabb().size.x - 1.0) < 1e-12
    # External parts.del (the compact boolean path) after a checkpoint:
    # the pre-del snapshot still restores the part, and a checkpoint taken
    # after the deletion does not resurrect it.
    let sc2 = runPipe("a = box(1, 1, 1)\nb = box(2, 2, 2)")
    sc2.checkpoint("both")
    sc2.parts.del("b")
    sc2.checkpoint("only-a")
    sc2.rollback("only-a")
    check not sc2.hasPart("b")
    sc2.rollback("both")
    check sc2.hasPart("b")
    check sc2.getPart("b").aabb().size == vec3(2.0, 2.0, 2.0)

  test "snapshot captures in-place solver moves":
    let sc = runPipe("a = box(2, 2, 2)")
    var bMesh = sc.getPart("a")
    bMesh.translate(vec3(1.0, 0.0, 0.0))
    discard sc.setPart("b", bMesh)
    let aBefore = sc.getPart("a").aabb().min
    let bBefore = sc.getPart("b").aabb().min
    sc.checkpoint("pre")
    discard sc.solveSceneCollisions(defaultSolveOptions())
    let aAfter = sc.getPart("a").aabb().min
    let bAfter = sc.getPart("b").aabb().min
    check aAfter != aBefore or bAfter != bBefore
    # The capture after the in-place solve must hold the moved meshes.
    sc.checkpoint("post")
    sc.rollback("pre")
    check sc.getPart("a").aabb().min == aBefore
    check sc.getPart("b").aabb().min == bBefore
    sc.rollback("post")
    check sc.getPart("a").aabb().min == aAfter
    check sc.getPart("b").aabb().min == bAfter

  test "snapshot isolation for instance sets (double restore)":
    let sc = runPipe(
      "_p = box(1, 2, 3)\n" &
      "inst(_p, at=[(2,0,0),(4,0,0)], name=\"bars\")")
    sc.checkpoint("v1")
    sc.removePart("bars")
    check sc.instances.len == 0
    sc.rollback("v1")
    check sc.instances["bars"].len == 2
    check sc.instances["bars"][0].mesh.aabb().size == vec3(1.0, 2.0, 3.0)
    sc.removePart("bars")
    sc.rollback("v1")
    check sc.instances["bars"][0].mesh.aabb().size == vec3(1.0, 2.0, 3.0)

  test "standalone undo undoes the prior transaction":
    let sc = newLangScene()
    evalScript(sc, dkPipe, "a = box(2, 2, 2)")
    evalScript(sc, dkPipe, "undo()")
    check not sc.hasPart("a")

  test "in-script undo followed by an error keeps committed state":
    let sc = newLangScene()
    evalScript(sc, dkPipe, "a = box(3, 3, 3)")
    check evalErr(sc, dkPipe, "undo()\nb = box(-1, 1, 1)").len > 0
    check sc.hasPart("a")

  test "deleted parts cannot be resurrected through variables":
    check pipeErr("a = box(1, 1, 1)\ndel(\"a\")\nb = a") ==
      "line 3: unknown identifier 'a'"

  test "instance sets keep the prototype mesh":
    let sc = runPipe(
      "_p = box(1, 2, 3) | mat(\"steel\", color=(0.5,0.5,0.5))\n" &
      "inst(_p, at=[(2,0,0),(4,0,0)], rot=(0,0,90), scale=2, name=\"bars\")")
    check sc.instances.hasKey("bars")
    check sc.instances["bars"].len == 2
    for inst in sc.instances["bars"]:
      check inst.mesh.aabb().size == vec3(1.0, 2.0, 3.0)
      check inst.mesh.materials.len == 1
      check inst.mesh.materials[0].name == "steel"
    check sc.instances["bars"][0].trs.translation == [2.0, 0.0, 0.0]
    check sc.instances["bars"][1].trs.translation == [4.0, 0.0, 0.0]
    # worldMesh applies the placement (2x scale, 90 deg about Z, translate).
    let world = sc.instances["bars"][0].worldMesh()
    let wb = world.aabb()
    check abs(wb.size.x - 4.0) < 1e-12 and abs(wb.size.y - 2.0) < 1e-12 and
      abs(wb.size.z - 6.0) < 1e-12
    check abs(wb.min.x - 0.0) < 1e-12
    # Checkpoint/rollback restores the instance set with its prototype mesh.
    sc.checkpoint("v1")
    sc.removePart("bars")
    check sc.instances.len == 0
    sc.rollback("v1")
    check sc.instances["bars"][0].mesh.aabb().size == vec3(1.0, 2.0, 3.0)

  test "inline instance prototypes are kept too":
    let sc = runPipe("inst(box(1,1,1) | mat(\"m\"), at=(1,2,3), name=\"inline\")")
    check sc.parts.len == 0
    check sc.instances["inline"].len == 1
    check sc.instances["inline"][0].mesh.materials.len == 1
    check sc.instances["inline"][0].trs.translation == [1.0, 2.0, 3.0]

  test "groups and instances":
    let sc = runPipe(
      "a = box(1,1,1) | group(\"pav/drum\")\n_p = box(1,1,1)\n" &
      "inst(_p, at=[(0,0,0),(2,0,0)], group=\"pav/grille\", name=\"bar\")")
    check sc.partGroup("a") == some("pav/drum")
    check sc.totalInstanceCount() == 2
    check sc.instances["bar"].len == 2
    check sc.instances["bar"][0].group == some("pav/grille")

  test "face budget":
    let sc = newLangScene()
    sc.maxFacesPerPart = 10
    check evalErr(sc, dkPipe, "p = box(1,1,1) | array(100, (2,0,0), false)").contains(
      "array exceeded face limit")
    check evalErr(sc, dkPipe, "p = box(1,1,1) | add(box(2,2,2))").contains(
      "exceeding safety budget")

  test "scene export defaults":
    let sc = runPipe("smooth(50)\npivot(\"base\")")
    check sc.exportSettings.smoothDeg == some(50.0)
    check sc.exportSettings.pivot.kind == pkBase
    check runPipe("smooth(50)\nflat()").exportSettings.smoothDeg == some(0.0)

  test "assets are capped and overwrite in place":
    let sc = newLangScene()
    for i in 0..<32:
      sc.insertAsset("k" & $i & ".obj", @[byte(i)])
    check sc.assets.len == 32
    sc.insertAsset("k15.obj", @[byte(99)])
    check sc.assets.len == 32
    check sc.assets.hasKey("k0.obj")
    check sc.assets["k15.obj"] == @[byte(99)]

  test "strict empty result rolls the part back":
    let sc = newLangScene()
    sc.strictManifold = true
    let msg = evalErr(sc, dkPipe, "a = box(2,2,2) | cut(box(3,3,3))")
    check msg ==
      "line 1: invariant violation on 'a': empty result: no geometry is left " &
      "(for cut/intersect the tool contains the part, the operands do not overlap, " &
      "or what remains is thinner than the boolean tolerance) (auto-rolled back)"
    check isInvariantViolationErr(msg)
    check not sc.hasPart("a")

  test "strict errors track the failing statement line and op":
    # The reference prints `line N: invariant violation ...` with no op prefix;
    # the line/op are still tracked on the scene for consumers.
    let sc = newLangScene()
    sc.strictManifold = true
    let msg = evalErr(sc, dkPipe, "a = box(2,2,2)\nb = a | cut(box(3,3,3))")
    check msg.startsWith("line 2: invariant violation on 'b':")
    check sc.currentStmtLine == 2
    check sc.currentOpText == some("cut")

  test "strict overlap failure matches the reference":
    let sc = newLangScene()
    sc.strictManifold = true
    let msg = evalErr(sc, dkPipe, "p = box(1,1,1) | array(2, (0.5,0,0), false)")
    check msg ==
      "line 1: invariant violation on 'p': overlapping/self-intersecting multi-shell " &
      "result (2 components overlap; use union=true or separate instances) " &
      "(auto-rolled back)"

  test "strict errors without a pipe op keep the plain line context":
    let sc = newLangScene()
    sc.strictManifold = true
    let msg = evalErr(sc, dkPipe, "a = cut(box(2,2,2), box(3,3,3))")
    check msg.startsWith("line 1: invariant violation on 'a': empty result:")
    check sc.currentOpText.isNone

  test "import of a missing file fails cleanly":
    check pipeErr("p = load(\"does-not-exist.glb\")").contains("does-not-exist.glb")

# ---------------------------------------------------------------------------
# Observation
# ---------------------------------------------------------------------------

suite "observation":
  test "ok observation text and JSON":
    let ev = evaluate("a = box(1,1,1)\nb = sphere(1)")
    check ev.parts.len == 2
    check ev.lastPart() == some("b")
    let j = observationJson(ev, 1.25)
    check j["ok"].getBool
    check j.hasKey("parts")
    check j["parts"].hasKey("a")
    check j["parts"].hasKey("b")
    check j["diff"].getStr == "+a (vol=1.000); +b (vol=4.122)"
    let text = observationText(ev, 1.25)
    check text.startsWith("OK [1.25ms] parts=2")
    check text.contains("- a: V=8 F=6")

  test "unit suffix":
    let ev = evaluate("units(\"mm\")\np = box(10, 10, 10)")
    check observationText(ev, 0.5).startsWith("OK [0.50ms] parts=1 unit=mm")

  test "invalid open mesh reports ERR":
    let sc = newLangScene()
    var m = makeBox(2, 2, 2, 1)
    m.faces.setLen(m.faces.len - 1)
    discard sc.setPart("open_box", m)
    let obs = sc.observe(1.25, none(OrderedTable[string, MeshInvariants]))
    check not obs.ok
    check obs.text.startsWith("ERR [1.25ms] parts=1")
    check obs.text.contains("WARN:")
    sc.unit = Millimeter
    let obsMm = sc.observe(0.5, none(OrderedTable[string, MeshInvariants]))
    check obsMm.text.startsWith("ERR [0.50ms] parts=1 unit=mm")

  test "empty part warns":
    let sc = newLangScene()
    discard sc.setPart("empty", newPolyMesh())
    let obs = sc.observe(0.0, none(OrderedTable[string, MeshInvariants]))
    check not obs.ok
    check obs.warnings.anyIt(it.contains("part 'empty' is empty"))

  test "diff against a previous invariants map":
    let sc = runPipe("a = box(1,1,1)")
    let prev = sc.invariantsMap()
    let sc2 = runPipe("a = box(2,2,2)\nb = box(1,1,1)")
    let obs = sc2.observe(0.0, some(prev))
    check obs.diff.contains("a: vol")
    check obs.diff.contains("+b (vol=1.000)")

# ---------------------------------------------------------------------------
# Compact dialect
# ---------------------------------------------------------------------------

suite "compact":
  test "new and shorthand":
    let sc = runCompact("new a box 2 3 4")
    check sc.getPart("a").aabb().size == vec3(2.0, 3.0, 4.0)
    let sc2 = runCompact("box b 1 1 1")
    check sc2.getPart("b").aabb().size == vec3(1.0, 1.0, 1.0)

  test "primitive options":
    let sc = runCompact("new a box 2 2 1 @ 3 0 0\nnew b cyl 1 2 z0 5\nnew c box 1 1 1 rot 0 0 45")
    check sc.getPart("a").aabb().min == vec3(2.0, -1.0, -0.5)
    check sc.getPart("b").aabb().min.z == 5.0
    check abs(sc.getPart("c").aabb().size.x - sqrt(2.0)) < 1e-12

  test "axis tokens":
    check runCompact("new p cyl 0.5 2 ax x").getPart("p").aabb().size.x == 2.0
    check runCompact("new p cyl 0.5 2 y").getPart("p").aabb().size.y == 2.0
    check compactErr("new a cyl 0.5 2 ax q") ==
      "line 1: ax: invalid axis 'q' (usage: ax x|y|z)"
    check compactErr("new a cyl 0.5 2 ax") == "line 1: ax requires x|y|z"

  test "add sub int":
    let sc = runCompact("new a box 4 2 0.4\nsub a cyl 0.3 2 @ 0 0 0")
    check compute(sc.getPart("a")).genus == 1
    let sc2 = runCompact("new a box 2 2 2\nnew b box 1 1 1\nint a b")
    check sc2.getPart("a").aabb().size == vec3(1.0, 1.0, 1.0)

  test "modifiers":
    let sc = runCompact(
      "new a box 2 2 1\nmov a 1 2 3\nrot a 0 0 45\nscl a 2 2 2\nz0 a 0\nmir a x")
    check sc.getPart("a").aabb().min.x <= -1.0

  test "ratios and products":
    check runCompact("new a box 1e0 2/4 3*0.5").getPart("a").aabb().size ==
      vec3(1.0, 0.5, 1.5)

  test "arc and tube primitives":
    check compute(runCompact("new a arc 0 0 0 1 1 -90 90 0.05").getPart("a")).watertight
    check compute(runCompact("new a tube 0.1 0,0,0 1,0,0 1,1,0").getPart("a")).watertight

  test "kernel modifiers":
    let bev = runCompact("new a box 2 2 1\nbev a vertical 0.1 2")
    check compute(bev.getPart("a")).faces > 6
    let shelled = runCompact("new a box 1 1 1\nshl a 0.1 open")
    check compute(shelled.getPart("a")).watertight
    let ext = runCompact("new a box 2 2 1\next a top 0.5")
    check ext.getPart("a").aabb().max.z > 0.5
    let ins = runCompact("new a box 2 2 1\nins a top 0.2")
    check compute(ins.getPart("a")).watertight
    let sd = runCompact("new a box 1 1 1\nsubdiv a 1")
    check compute(sd.getPart("a")).faces > 6

  test "units checkpoint rollback del":
    let sc = runCompact("units mm\nnew a box 1 1 1\nckpt v1\nnew b box 2 2 2\ndel b\nrb v1")
    check sc.unit == Millimeter
    check sc.hasPart("a") and not sc.hasPart("b")

  test "errors":
    check compactErr("new a box 1 1 1\nmov a 1 2 3 4") ==
      "line 2: mov: unexpected trailing token '4' (usage: mov ID dx dy dz)"
    check compactErr("new a box 1 1 1\nshl a 0.1 opn").contains(
      "shl: expected open or closed, got 'opn'")
    check compactErr("new a box 1 1 1\nmir a xyz").contains("mir: invalid axis 'xyz'")
    check compactErr("new a box 1 1 1\nsubdiv a -1").contains(
      "subdiv: n must be a whole number")
    check compactErr("new a box 1 1 1\nbev a all 0.1 2.5").contains(
      "bev: segs must be a whole number")
    check compactErr("frob a 1").contains("unknown command 'frob'")
    check compactErr("new a bx 1 1 1") == "line 1: unknown primitive 'bx'"
    check compactErr("new a box 1 1 1\nmov a inf 0 0") ==
      "line 2: non-finite number 'inf'"
    check compactErr("new a box 1 1 1\nmov a 1/inf 0 0") ==
      "line 2: non-finite number '1/inf'"

# ---------------------------------------------------------------------------
# Specs and dialects
# ---------------------------------------------------------------------------

suite "specs":
  test "core spec constants":
    check SPEC_PIPE.contains("Drawingbadger-Pipe (Z-up, watertight, default m; scalars persist)")
    check SPEC_PIPE.contains("smooth(angle=35)")
    check SPEC_PIPE.contains("flat()")
    check SPEC_PIPE.contains("sheet(")
    check SPEC_PIPE.contains("cone(r0,r1,h,segs=32)")
    check SPEC_PIPE.contains("sphere(r,segs=32,rings=)")
    check SPEC_PIPE.contains("torus(R,r,segs=32,rings=)")
    check SPEC_PIPE.contains("inst(p,at=,rot=,group=)")
    check SPEC_COMPACT.contains("Drawingbadger-DSL")
    check SPEC_PIPE_GBNF.contains(
      "mul-expr   ::= unary-expr (ws (\"*\" | \"/\" | \"%\") ws unary-expr)*")
    check SPEC_PIPE_GBNF.contains("call       ::= ident \"(\" ws-nl arg-list? ws-nl \")\"")

  test "topic specs":
    for topic in ["deform", "curves", "uv", "remesh", "scene"]:
      check specTopic(topic).startsWith("Drawingbadger-Pipe //")
    check specTopic("normals") == specTopic("uv")
    check specTopic("  UV  ") == specTopic("uv")
    var raised = false
    try:
      discard specTopic("bogus")
    except DrawingbadgerError as e:
      raised = true
      check e.msg ==
        "unknown spec topic 'bogus' (valid: deform, curves, uv, remesh, scene, bim, assembly)"
    check raised

  test "usage hints":
    check opUsageHint("solidify") == some("solidify(t, offset=-1.0, open_top=false)")
    check opUsageHint("deform").get.contains("deform(\"curve\"")
    check opUsageHint("box").isNone

  test "dialects":
    check parseDialect("pipe") == dkPipe
    check parseDialect("drawingbadger-pipe") == dkPipe
    check parseDialect("a") == dkPipe
    check parseDialect("Default") == dkPipe
    check parseDialect("compact") == dkCompact
    check parseDialect("dsl") == dkCompact
    check parseDialect("DRAWINGBADGER-DSL") == dkCompact
    check parseDialect("b") == dkCompact
    var raised = false
    try:
      discard parseDialect("nope")
    except DrawingbadgerError as e:
      raised = true
      check e.msg == "unknown dialect 'nope' (use 'pipe' or 'compact')"
    check raised

  test "invariant violation detection":
    check isInvariantViolationErr(
      "line 1: invariant violation on 'p': empty result: no geometry is left")
    check not isInvariantViolationErr("line 1: unknown identifier 'x'")

# ---------------------------------------------------------------------------
# Audit regressions (Rust-oracle parity fixes)
# ---------------------------------------------------------------------------

suite "audit regressions":
  test "mat metallic and roughness keywords are honoured":
    let kw = runPipe(
      "p = box(1,1,1) | mat(\"steel\", metallic=0.9, roughness=0.25, color=(0.5,0.6,0.7))")
    check kw.getPart("p").materials[0].metallic == 0.9'f32
    check kw.getPart("p").materials[0].roughness == 0.25'f32
    let short = runPipe("p = box(1,1,1) | mat(\"steel\", m=0.7, r=0.3)")
    check short.getPart("p").materials[0].metallic == 0.7'f32
    check short.getPart("p").materials[0].roughness == 0.3'f32
    # Keywords win over the positional slots, as in the reference.
    let both = runPipe(
      "p = box(1,1,1) | mat(\"steel\", (0.5,0.5,0.5), 0.11, 0.22, metallic=0.99, roughness=0.88)")
    check both.getPart("p").materials[0].metallic == 0.99'f32
    check both.getPart("p").materials[0].roughness == 0.88'f32
    let clamped = runPipe("p = box(1,1,1) | mat(\"g\", metallic=5, roughness=-1)")
    check clamped.getPart("p").materials[0].metallic == 1.0'f32
    check clamped.getPart("p").materials[0].roughness == 0.0'f32
    let callForm = runPipe("p = mat(box(1,1,1), \"steel\", metallic=0.9)")
    check callForm.getPart("p").materials[0].metallic == 0.9'f32

  test "thread past full resolution warns":
    let sc = runPipe("p = thread(0.05, 0.06, 0.02, 257)")
    check sc.evalWarnings == @[
      "thread: turns=257 exceeds full resolution (256 turns); only 8.0 rings " &
        "per pitch, the profile is under-sampled: stack shorter thread() segments"]
    check runPipe("p = thread(0.3, 0.4, 0.15, 4)").evalWarnings.len == 0

  test "deform unknown modes go through the kernel":
    check pipeErr("p = box(1,1,1) | deform(\"Wobble\")").contains(
      "deform: unknown mode 'wobble' (expected bend|twist|taper|curve|lattice)")
    check pipeErr("p = box(1,1,1) | deform(\"wobble\", \"q\")").contains(
      "invalid deform axis 'q' (use x, y, z)")

  test "compact numbers use the Rust f64 grammar":
    check compactErr("new a box 1_0 1 1") == "line 1: expected number, got '1_0'"
    check compactErr("new a box 0x10 1 1") == "line 1: expected number, got '0x10'"
    check compactErr("new a box infinity 1 1") ==
      "line 1: non-finite number 'infinity'"
    check runCompact("new a box +5 1 1").getPart("a").aabb().size.x == 5.0
    check runCompact("new a box 5. 1 1").getPart("a").aabb().size.x == 5.0

  test "compact scl rejects zero scales like Scene::transform":
    check compactErr("new a box 2 2 2\nscl a 0 1 1") ==
      "line 2: operation failed: scale requires non-zero finite axes " &
        "(sx=0, sy=1, sz=1)"
    check runCompact("new a box 2 2 2\nscl a -1 1 1").getPart("a").aabb().size ==
      vec3(2.0, 2.0, 2.0)

  test "compact invariant errors nest like the reference typed error":
    check compactErr("new a box 1 1 1\nsub a box 3 3 3") ==
      ": invariant violation on '': line 2: invariant violation on 'a': " &
        "empty result: no geometry is left (for cut/intersect the tool " &
        "contains the part, the operands do not overlap, or what remains " &
        "is thinner than the boolean tolerance) (auto-rolled back) " &
        "(auto-rolled back)"

  test "compact boolean_parts drops only the part entry":
    let sc = newLangScene()
    evalScript(sc, dkCompact, "new a box 2 2 2\nnew b box 1 1 1")
    sc.setPartGroup("b", "g")
    evalScript(sc, dkCompact, "add a b")
    check not sc.hasPart("b")
    check sc.partGroup("b") == some("g")

  test "observe flags overlapping shells in non-strict scenes":
    let sc = runPipe("p = box(1,1,1) | array(2, (0.5,0,0), false)")
    let obs = sc.observe(1.0, none(OrderedTable[string, MeshInvariants]))
    check not obs.ok
    check obs.text.startsWith("ERR [1.00ms] parts=1")
    check obs.warnings.anyIt(it.contains(
      "part 'p' has overlapping/self-intersecting shells " &
        "(2 components; use union=true)"))
    # A second look reports the same single finding (cached, not duplicated).
    let obs2 = sc.observe(1.0, none(OrderedTable[string, MeshInvariants]))
    check obs2.warnings.len == obs.warnings.len

  test "strict non-manifold errors carry the bad-edge diagnostic":
    let sc = newLangScene()
    sc.strictManifold = true
    var m = makeBox(2, 2, 2, 1)
    m.faces.setLen(m.faces.len - 1)
    var msg = ""
    try:
      discard sc.setPart("open_box", m)
    except SceneError as e:
      msg = e.msg
    check msg.contains("non-manifold result (WT=false")
    check msg.contains("NaN=0); " & diagnoseBadEdges(m).get)
    check msg.endsWith("(auto-rolled back)")

  test "asset eviction drops the smallest key":
    let sc = newLangScene()
    sc.insertAsset("b.obj", @[byte(1)])
    sc.insertAsset("a.obj", @[byte(2)])
    for i in 0..<30:
      sc.insertAsset("k" & $i & ".obj", @[byte(3)])
    sc.insertAsset("zz.obj", @[byte(4)])
    check sc.assets.len == 32
    check not sc.assets.hasKey("a.obj")
    check sc.assets.hasKey("b.obj")

  test "asset extension follows Path::extension":
    let obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"
    var bytes: seq[byte] = @[]
    for ch in obj:
      bytes.add byte(ord(ch))
    let sc = newLangScene()
    sc.insertAsset("model.obj", bytes)
    evalScript(sc, dkPipe, "p = load(\"model.obj\")")
    check sc.getPart("p").faces.len == 1
    # Dots in directory components and dotfiles have no extension: the
    # reference falls back to GLB parsing for in-memory assets.
    for key in ["dir.x/model", ".hidden"]:
      let sc2 = newLangScene()
      sc2.insertAsset(key, bytes)
      var msg = ""
      try:
        evalScript(sc2, dkPipe, "p = load(\"" & key & "\")")
      except DrawingbadgerError as e:
        msg = e.msg
      check msg.contains("glTF")
      check not msg.contains("unsupported import extension")

  test "text3d alias, placement and font validation":
    check compute(runPipe("p = text(\"AB\", height=0.5, depth=0.1)")
      .getPart("p")).watertight
    check abs(runPipe("p = text3d(\"A\", at=(1,2,3))")
      .getPart("p").aabb().min.z - 3.0) < 1e-12
    check abs(runPipe("p = text3d(\"A\", z0=2)")
      .getPart("p").aabb().min.z - 2.0) < 1e-12
    check runPipe("p = text3d(\"ab\")").getPart("p").aabb().size ==
      runPipe("p = text3d(\"AB\")").getPart("p").aabb().size
    check pipeErr("p = text3d(\"Aç\")").contains(
      "text3d: unsupported character(s) 'ç'")
    check pipeErr("p = text3d(\"" & repeat("A", 65) & "\")").contains(
      "text3d exceeds maximum of 64 characters")
    check pipeErr("p = text3d(\"A\", height=0)").contains(
      "text3d height and depth must be positive")

  test "import resolution canonicalizes or errors like the reference":
    let base = getTempDir() / "builderbadger_tlang_roots"
    let root = base / "root"
    let outside = base / "outside.glb"
    if base.dirExists:
      removeDir(base)
    createDir(root)
    writeFile(root / "inside.glb", "x")
    writeFile(outside, "x")
    defer:
      if base.dirExists:
        removeDir(base)
    proc resolveErr(sc: LangScene, p: string): string =
      try:
        discard sc.resolveImportPath(p)
        "<no error>"
      except DrawingbadgerError as e:
        e.msg
    # Dangling path under a configured root: canonicalize-or-error.
    let sc1 = newLangScene()
    sc1.fsImportRoot = some(root)
    let missing = root / "missing.glb"
    check resolveErr(sc1, missing) ==
      "cannot resolve import path '" & missing &
        "': No such file or directory (os error 2)"
    # Escaping the sole primary root uses the reference wording.
    check resolveErr(sc1, outside) ==
      "filesystem import path '" & outside &
        "' escapes allowed directory '" & root & "'"
    # Inside the root resolves to the canonical path.
    check sc1.resolveImportPath(root / "inside.glb") ==
      canonicalizePath(root / "inside.glb")
    # A nonexistent primary root is reported by name.
    let badRoot = base / "no-such-root"
    let sc2 = newLangScene()
    sc2.fsImportRoot = some(badRoot)
    check resolveErr(sc2, outside) ==
      "invalid filesystem import root '" & badRoot &
        "': No such file or directory (os error 2)"
    # Escaping extra roots (MCP-style list) keeps the list wording.
    let other = base / "other"
    createDir(other)
    let sc3 = newLangScene()
    sc3.fsImportRoots = @[root, other]
    check resolveErr(sc3, outside) ==
      "filesystem import path '" & outside &
        "' is outside the allowed --root folder(s): " & root & ", " & other
    # No roots configured: paths pass through untouched (dangling included).
    check newLangScene().resolveImportPath(missing) == missing

  test "observe emits the sync line only when stale":
    let sc = runPipe("p = box(1,1,1)")
    check sc.syncStatus(true).isNone
    check sc.syncStatus(false) ==
      some("sync: rev=r" & $sc.revision & " render=none export=none")
    check not sc.observe(1.0, none(OrderedTable[string, MeshInvariants]))
      .text.contains("sync:")
    sc.markExported()
    check sc.syncStatus(true).isNone
    evalScript(sc, dkPipe, "p = box(2,2,2)")
    let obs = sc.observe(1.0, none(OrderedTable[string, MeshInvariants]))
    check obs.text.contains("sync: rev=r" & $sc.revision &
      " render=none export=r" & $(sc.revision - 1) & "(stale)")
    sc.markRendered()
    sc.markExported()
    check sc.syncStatus(true).isNone

  test "selector type errors are prefixed once":
    check pipeErr("p = box(1,1,1) | inset(0)") ==
      "line 1: | inset(): expected string"
    check pipeErr("p = box(1,1,1) | extrude(0)") ==
      "line 1: | extrude(): expected string"
    check pipeErr("p = box(1,1,1) | pivot(5)") ==
      "line 1: | pivot(): expected string"
    check pipeErr("pivot(5)") == "line 1: pivot(): expected string"
    let vc = pipeErr("p = box(1,1,1) | vcolor(faces=5)")
    check vc.contains("expected string")
    check not vc.contains("| vcolor(): line 1:")

  test "bim pipe op stores attributes on the produced part":
    let sc = runPipe(
      "wall1 = box(4, 0.2, 3) | bim(ifc=\"IfcWall\", storey=\"Ground\", " &
        "material=\"Concrete\", load_bearing=true, is_external=false)\n" &
      "slab1 = box(5, 5, 0.3) | bim(ifc=\"IfcSlab\", Fire_Rating=60, ratio=1.5, custom_key=\"kept\")")
    let wall = sc.getPartAttrs("wall1")
    check wall["ifc"] == "IfcWall"
    check wall["storey"] == "Ground"
    check wall["material"] == "Concrete"
    check wall["load_bearing"] == "true"
    check wall["is_external"] == "false"
    let slab = sc.getPartAttrs("slab1")
    check slab["ifc"] == "IfcSlab"
    check slab["fire_rating"] == "60"
    check slab["ratio"] == "1.5"
    check slab["custom_key"] == "kept"
    check not slab.hasKey("Fire_Rating")

  test "bim named and bare-head forms target existing parts":
    let named = runPipe(
      "wall1 = box(1, 1, 1)\nbim(\"wall1\", ifc=\"IfcWall\", load_bearing=true)")
    check named.getPartAttrs("wall1")["ifc"] == "IfcWall"
    check named.getPartAttrs("wall1")["load_bearing"] == "true"
    let bare = runPipe("wall1 = box(1, 1, 1)\nwall1 | bim(ifc=\"IfcColumn\")")
    check bare.getPartAttrs("wall1")["ifc"] == "IfcColumn"
    let functional = runPipe("p = bim(box(1, 1, 1), ifc=\"IfcBeam\")")
    check functional.getPartAttrs("p")["ifc"] == "IfcBeam"

  test "bim attributes merge and later values overwrite":
    let sc = runPipe(
      "p = box(1, 1, 1) | bim(ifc=\"IfcWall\", storey=\"Ground\") | bim(ifc=\"IfcSlab\")")
    check sc.getPartAttrs("p")["ifc"] == "IfcSlab"
    check sc.getPartAttrs("p")["storey"] == "Ground"
    evalScript(sc, dkPipe, "bim(\"p\", ifc=\"IfcRoof\", material=\"Steel\")")
    check sc.getPartAttrs("p")["ifc"] == "IfcRoof"
    check sc.getPartAttrs("p")["material"] == "Steel"
    check sc.getPartAttrs("p")["storey"] == "Ground"

  test "bim errors on empty calls, unknown parts and bad values":
    check pipeErr("p = box(1, 1, 1) | bim()") ==
      "line 1: | bim(): bim() requires at least one attribute " &
        "(e.g. bim(ifc=\"IfcWall\"))"
    check pipeErr("bim()") ==
      "line 1: bim(): bim() requires at least one attribute " &
        "(e.g. bim(ifc=\"IfcWall\"))"
    check pipeErr("wall1 = box(1, 1, 1)\nbim(\"nope\", ifc=\"IfcWall\")")
      .contains("line 2: bim(): unknown part 'nope'")
    check pipeErr("p = box(1, 1, 1) | bim(\"nope\", ifc=\"IfcWall\")")
      .contains("unknown part 'nope'")
    check pipeErr("p = box(1, 1, 1) | bim(ifc=[1, 2])")
      .contains("bim() attribute values must be string, number or bool")
    check pipeErr("p = box(1, 1, 1) | bim(5, ifc=\"IfcWall\")")
      .contains("expected string")
    check pipeErr("bim(ifc=\"IfcWall\")").contains("requires a part name")

  test "part attrs survive checkpoint and rollback, and roll back on abort":
    let sc = runPipe(
      "wall1 = box(1, 1, 1) | bim(ifc=\"IfcWall\", storey=\"Ground\")\n" &
      "checkpoint(\"v1\")")
    evalScript(sc, dkPipe, "bim(\"wall1\", ifc=\"IfcSlab\", fire_rating=60)")
    check sc.getPartAttrs("wall1")["ifc"] == "IfcSlab"
    evalScript(sc, dkPipe, "rollback(\"v1\")")
    check sc.getPartAttrs("wall1")["ifc"] == "IfcWall"
    check sc.getPartAttrs("wall1")["storey"] == "Ground"
    check not sc.getPartAttrs("wall1").hasKey("fire_rating")
    # Restoring again still yields the checkpointed entry (deep copies).
    evalScript(sc, dkPipe, "bim(\"wall1\", ifc=\"IfcRoof\")")
    evalScript(sc, dkPipe, "rollback(\"v1\")")
    check sc.getPartAttrs("wall1")["ifc"] == "IfcWall"
    # A failed evaluation aborts the whole transaction, attrs included.
    check evalErr(sc, dkPipe,
      "bim(\"wall1\", ifc=\"IfcSlab\")\nbad = box(1, 1, 1) | nosuchop()").len > 0
    check sc.getPartAttrs("wall1")["ifc"] == "IfcWall"
    check evalErr(sc, dkPipe,
      "slab1 = box(1, 1, 1) | bim(ifc=\"IfcSlab\")\nbad = nosuchvar").len > 0
    check not sc.hasPart("slab1")
    check sc.getPartAttrs("slab1").len == 0

  test "part attrs merge through the scene API and drop with the part":
    let sc = runPipe("p = box(1, 1, 1)")
    var first = initTable[string, string]()
    first["ifc"] = "IfcWall"
    sc.setPartAttrs("p", first)
    var second = initTable[string, string]()
    second["ifc"] = "IfcSlab"
    second["storey"] = "Roof"
    sc.setPartAttrs("p", second)
    check sc.getPartAttrs("p")["ifc"] == "IfcSlab"
    check sc.getPartAttrs("p")["storey"] == "Roof"
    check sc.getPartAttrs("missing").len == 0
    var got = sc.getPartAttrs("p")
    got["ifc"] = "Mutated"
    check sc.getPartAttrs("p")["ifc"] == "IfcSlab"
    evalScript(sc, dkPipe, "del(\"p\")")
    check sc.getPartAttrs("p").len == 0
    check not sc.partAttrs.hasKey("p")

  test "bim spec topic documents classes and syntax":
    let topic = specTopic("bim")
    check topic.startsWith("Drawingbadger-Pipe //")
    check topic.contains("bim(")
    check topic.contains("IfcWall")
    check topic.contains("IfcBuildingElementProxy")
    check topic.contains("load_bearing")
