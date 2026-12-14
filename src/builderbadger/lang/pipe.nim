## Drawingbadger-Pipe: declarative pipeline modeling dialect
## (`name = prim(...) | op(...)`).
##
## Port of `drawingbadger-lang/src/pipeline.rs`: lexer with line tracking and
## multi-line pipes, recursive-descent parser with arithmetic precedence,
## `def` macros, list comprehensions, seeded `rand`, and the full op
## dispatch. Every reference op name is routed; kernel failures keep their
## exact kernel message instead of being guessed around.
##
## Public API (stable; the CLI, MCP server and CAD surface consume it):
## - `evaluate(script, unit)`: run Drawingbadger-Pipe in a fresh scene, returning an
##   `Evaluator` with `parts`, `lastPart()` and the pre-eval invariants that
##   `observationJson` / `observationText` diff against.
## - `evalScript(scene, dialect, src)` /
##   `evalScriptWithUnit(scene, dialect, src, unit)`: run either dialect
##   against an existing `LangScene` inside one transaction (all-or-nothing).
## - `evalPipe(scene, src)` / `evalCompact(scene, src)`: one dialect directly.
## - `LangScene` (`lang/scene.nim`): parts, scalars, groups, instances,
##   checkpoint/rollback/undo history and export defaults.
## - `SPEC_PIPE`, `SPEC_COMPACT`, `SPEC_PIPE_GBNF`, `specTopic`,
##   `opUsageHint`, `Dialect`/`parseDialect` (`lang/specs.nim`).
## - `isInvariantViolationErr(msg)`: true when a failure was a strict
##   manifold/invariant violation (CLI exit code 3).

import std/[algorithm, json, math, options, sequtils, strutils, tables]
import ../core/[
  assembly, boolean, curves, deform, errors, features, importers, instancing,
  invariants, mesh, ops, primitives, remesh, selector, spatial, units, uv,
  vecmath]
import ./[scene, specs]

export scene

# ---------------------------------------------------------------------------
# Limits
# ---------------------------------------------------------------------------

const
  MaxParseDepth = 128
  MaxBatchPoints = 512
  MaxCompIters = 512
  MaxTotalCompSteps = 8192
  MaxMacroDepth = 16
  MaxMacroCalls = 2048

# ---------------------------------------------------------------------------
# Tokens
# ---------------------------------------------------------------------------

type
  TokKind = enum
    tkIdent, tkNum, tkStr, tkLParen, tkRParen, tkLBracket, tkRBracket,
    tkComma, tkEq, tkPipe, tkPlus, tkMinus, tkStar, tkPercent, tkSlash,
    tkNewline, tkEof

  Token = object
    kind: TokKind
    line: int
    text: string
    num: float

## Expand a shortest-roundtrip scientific literal (`1.5e+20`) into Rust's
## positional `f64` Display form (`150000000000000000000`).
proc expandExponent(s: string): string =
  var sign = ""
  var body = s
  if body.startsWith("-"):
    sign = "-"
    body = body[1..^1]
  var eIdx = body.find('e')
  if eIdx < 0:
    eIdx = body.find('E')
  if eIdx < 0:
    return s
  let mant = body[0..<eIdx]
  let exp = parseInt(body[eIdx + 1..^1])
  let dot = mant.find('.')
  let point = if dot >= 0: dot else: mant.len
  let digits = mant.replace(".", "")
  let shift = exp - (digits.len - point)
  var res: string
  if shift >= 0:
    res = digits & repeat('0', shift)
  else:
    let frac = -shift
    if frac < digits.len:
      res = digits[0..<digits.len - frac] & "." & digits[digits.len - frac..^1]
    else:
      res = "0." & repeat('0', frac - digits.len) & digits
  sign & res

## Rust's `f64` Display for the values that reach a message.
proc rustFloat(v: float): string =
  if v != v:
    return "NaN"
  if v == Inf:
    return "inf"
  if v == NegInf:
    return "-inf"
  if v == 0.0:
    if (cast[uint64](v) shr 63) == 1'u64:
      return "-0"
    return "0"
  let s = $v
  if s.contains('e') or s.contains('E'):
    return expandExponent(s)
  if s.endsWith(".0"):
    return s[0..^3]
  s

proc describe(t: Token): string =
  case t.kind
  of tkIdent: "identifier '" & t.text & "'"
  of tkNum: "number '" & rustFloat(t.num) & "'"
  of tkStr: "string \"" & t.text & "\""
  of tkLParen: "'('"
  of tkRParen: "')'"
  of tkLBracket: "'['"
  of tkRBracket: "']'"
  of tkComma: "','"
  of tkEq: "'='"
  of tkPipe: "'|'"
  of tkPlus: "'+'"
  of tkMinus: "'-'"
  of tkStar: "'*'"
  of tkPercent: "'%'"
  of tkSlash: "'/'"
  of tkNewline: "end of line"
  of tkEof: "end of input"

proc describeKind(k: TokKind): string =
  Token(kind: k).describe()

# ---------------------------------------------------------------------------
# Lexer
# ---------------------------------------------------------------------------

proc tokenize(src: string): seq[Token] =
  var i = 0
  var line = 1
  var depth = 0
  while i < src.len:
    let c = src[i]
    if c == ' ' or c == '\t' or c == '\r':
      inc i
      continue
    if c == '\\' and i + 1 < src.len and src[i + 1] == '\n':
      i += 2
      inc line
      continue
    if c == '#':
      while i < src.len and src[i] != '\n':
        inc i
      continue
    if c == '\n':
      inc line
      inc i
      if depth == 0:
        while i < src.len:
          if src[i] == '\n':
            inc line
            inc i
          elif src[i] == ' ' or src[i] == '\t' or src[i] == '\r':
            inc i
          elif src[i] == '#':
            while i < src.len and src[i] != '\n':
              inc i
          else:
            break
        if i < src.len and src[i] == '|':
          continue
        result.add Token(kind: tkNewline, line: line)
      continue
    case c
    of '(':
      inc depth
      result.add Token(kind: tkLParen, line: line)
      inc i
    of ')':
      dec depth
      result.add Token(kind: tkRParen, line: line)
      inc i
    of '[':
      inc depth
      result.add Token(kind: tkLBracket, line: line)
      inc i
    of ']':
      dec depth
      result.add Token(kind: tkRBracket, line: line)
      inc i
    of ',':
      result.add Token(kind: tkComma, line: line)
      inc i
    of '=':
      result.add Token(kind: tkEq, line: line)
      inc i
    of '|':
      result.add Token(kind: tkPipe, line: line)
      inc i
    of '+':
      result.add Token(kind: tkPlus, line: line)
      inc i
    of '-':
      result.add Token(kind: tkMinus, line: line)
      inc i
    of '*':
      result.add Token(kind: tkStar, line: line)
      inc i
    of '/':
      result.add Token(kind: tkSlash, line: line)
      inc i
    of '%':
      result.add Token(kind: tkPercent, line: line)
      inc i
    of ';':
      result.add Token(kind: tkNewline, line: line)
      inc i
    of '"', '\'':
      let q = c
      inc i
      var s = ""
      while i < src.len and src[i] != q:
        s.add src[i]
        inc i
      if i >= src.len:
        raise newException(ParseError, "line " & $line & ": unterminated string literal")
      inc i
      result.add Token(kind: tkStr, line: line, text: s)
    else:
      if c in {'0'..'9'} or (c == '.' and i + 1 < src.len and src[i + 1] in {'0'..'9'}):
        let start = i
        while i < src.len and (src[i] in {'0'..'9'} or src[i] == '.' or src[i] == 'e' or
            src[i] == 'E' or ((src[i] == '+' or src[i] == '-') and i > start and
            (src[i - 1] == 'e' or src[i - 1] == 'E'))):
          inc i
        let text = src[start..<i]
        var v: float
        try:
          v = parseFloat(text)
        except ValueError:
          raise newException(
            ParseError, "line " & $line & ": invalid number '" & text & "'")
        if not v.isFinite:
          raise newException(
            ParseError,
            "line " & $line & ": non-finite number '" & text & "' (out of range)")
        result.add Token(kind: tkNum, line: line, text: text, num: v)
      elif c in {'a'..'z', 'A'..'Z'} or c == '_':
        let start = i
        while i < src.len and (src[i] in {'a'..'z', 'A'..'Z', '0'..'9'} or src[i] == '_'):
          inc i
        result.add Token(kind: tkIdent, line: line, text: src[start..<i])
      else:
        let b = uint8(c)
        var n = 1
        if b >= 0xF0'u8: n = 4
        elif b >= 0xE0'u8: n = 3
        elif b >= 0xC0'u8: n = 2
        if i + n > src.len: n = 1
        let r = src[i..<i + n]
        raise newException(
          ParseError, "line " & $line & ": unexpected character '" & r & "'")
  result.add Token(kind: tkEof, line: line)

# ---------------------------------------------------------------------------
# Values
# ---------------------------------------------------------------------------

type
  ValKind = enum vkNum, vkBool, vkStr, vkList, vkMesh

  Val = object
    case kind: ValKind
    of vkNum:
      num: float
    of vkBool:
      b: bool
    of vkStr:
      s: string
    of vkList:
      items: seq[Val]
    of vkMesh:
      mesh: PolyMesh

proc numVal(x: float): Val = Val(kind: vkNum, num: x)
proc boolVal(x: bool): Val = Val(kind: vkBool, b: x)
proc strVal(x: string): Val = Val(kind: vkStr, s: x)
proc listVal(x: seq[Val]): Val = Val(kind: vkList, items: x)
proc meshVal(x: PolyMesh): Val = Val(kind: vkMesh, mesh: x)

proc asNum(v: Val, ctx: string): float =
  if v.kind == vkNum: v.num
  else: raise newException(OpError, ctx & ": expected number")

proc asBool(v: Val, ctx: string): bool =
  case v.kind
  of vkBool: v.b
  of vkNum: v.num != 0.0
  else: raise newException(OpError, ctx & ": expected bool")

proc asStr(v: Val, ctx: string): string =
  if v.kind == vkStr: v.s
  else: raise newException(OpError, ctx & ": expected string")

## A `bim(...)` attribute value as the stored string: strings verbatim,
## bools as `true`/`false`, numbers via `rustFloat`.
proc bimAttrString(v: Val, ctx: string): string =
  case v.kind
  of vkStr: v.s
  of vkBool:
    if v.b: "true" else: "false"
  of vkNum: rustFloat(v.num)
  else:
    raise newException(
      OpError,
      ctx & ": bim() attribute values must be string, number or bool")

proc bimAttrsFromKwargs(kw: Table[string, Val], ctx: string): Table[string, string] =
  result = initTable[string, string]()
  for k, v in kw:
    result[k.toLowerAscii()] = bimAttrString(v, ctx)

proc asVec3(v: Val, ctx: string): Vec3 =
  if v.kind == vkList and v.items.len == 3:
    vec3(
      v.items[0].asNum(ctx), v.items[1].asNum(ctx), v.items[2].asNum(ctx))
  else:
    raise newException(OpError, ctx & ": expected 3-tuple (x, y, z)")

proc asRgba(v: Val, ctx: string): array[4, float32] =
  if v.kind == vkList and v.items.len == 3:
    [
      float32(v.items[0].asNum(ctx)),
      float32(v.items[1].asNum(ctx)),
      float32(v.items[2].asNum(ctx)),
      1.0'f32,
    ]
  elif v.kind == vkList and v.items.len == 4:
    [
      float32(v.items[0].asNum(ctx)),
      float32(v.items[1].asNum(ctx)),
      float32(v.items[2].asNum(ctx)),
      float32(v.items[3].asNum(ctx)),
    ]
  else:
    raise newException(
      OpError, ctx & ": expected RGB (r, g, b) or RGBA (r, g, b, a) tuple")

proc asVec3List(v: Val, ctx: string): seq[Vec3] =
  if v.kind == vkList and v.items.len == 3 and v.items[0].kind == vkNum:
    result = @[v.asVec3(ctx)]
  elif v.kind == vkList:
    for it in v.items:
      result.add it.asVec3(ctx)
  else:
    raise newException(OpError, ctx & ": expected (x,y,z) or [(x,y,z), ...]")

proc asVec2List(v: Val, ctx: string): seq[(float, float)] =
  if v.kind == vkList:
    for it in v.items:
      if it.kind == vkList and it.items.len == 2:
        result.add (it.items[0].asNum(ctx), it.items[1].asNum(ctx))
      else:
        raise newException(OpError, ctx & ": expected list of (a, b) pairs")
  else:
    raise newException(OpError, ctx & ": expected list of (a, b) pairs")

proc asMesh(v: Val, ctx: string): PolyMesh =
  if v.kind == vkMesh: v.mesh
  else: raise newException(OpError, ctx & ": expected mesh")

# ---------------------------------------------------------------------------
# Pure helpers
# ---------------------------------------------------------------------------

proc noNegativeZero(v: float): float =
  if v == 0.0: 0.0 else: v

## Rust's `f64::fract`: the fractional part with the sign of the value.
proc fractOf(v: float): float =
  v - trunc(v)

proc checkFinite(v: float, ctx: string): float =
  if v.isFinite: v
  else:
    raise newException(
      OpError, ctx & ": non-finite numeric result (" & rustFloat(v) & ")")

proc finiteResult(v: float, ctx: string): Val =
  numVal(noNegativeZero(checkFinite(v, ctx)))

## `a % b` as in Python: the remainder takes the sign of `b`. None when b is 0.
proc flooredRem(a, b: float): Option[float] =
  if b == 0.0:
    return none(float)
  var r = a mod b
  if r != 0.0 and ((r < 0.0) != (b < 0.0)):
    r += b
  some(noNegativeZero(r))

## SplitMix64 finaliser.
proc mix64(x0: uint64): uint64 =
  var x = x0
  x = x + 0x9E37_79B9_7F4A_7C15'u64
  x = (x xor (x shr 30)) * 0xBF58_476D_1CE4_E5B9'u64
  x = (x xor (x shr 27)) * 0x94D0_49BB_1331_11EB'u64
  x xor (x shr 31)

proc seededRand(i, seed: float): float =
  let h = mix64(cast[uint64](noNegativeZero(i)) xor
    mix64(cast[uint64](noNegativeZero(seed))))
  float(h shr 11) / float(1'u64 shl 53)

proc randArg(v: float, arg, ctx: string): float =
  if v.fractOf() == 0.0 and abs(v) <= 4_294_967_296.0:
    v
  else:
    raise newException(
      OpError,
      ctx & ": " & arg &
        " must be a whole number from -2^32 to 2^32, such as a loop index or a literal seed")

proc wholeCount(v: float, ctx: string): int =
  if v.isFinite and v >= 0.0 and v.fractOf() == 0.0 and v <= 1.0e9:
    int(v)
  else:
    raise newException(
      OpError,
      ctx & ": count arguments (segs, levels, n, degree) must be whole numbers >= 0 (got " &
        rustFloat(v) & ")")

proc wholeInt(v: float, ctx: string): int64 =
  if v.isFinite and v.fractOf() == 0.0 and abs(v) <= 1.0e9:
    int64(v)
  else:
    raise newException(
      OpError,
      ctx & ": range bounds/step must be finite whole integers (got " & rustFloat(v) & ")")

proc editDistance(a, b: string): int =
  # Identifiers are ASCII, so bytes are characters here.
  let ab: seq[char] = toSeq(a.items)
  let bb: seq[char] = toSeq(b.items)
  var prev: seq[int] = @[]
  for j in 0..bb.len:
    prev.add j
  var cur = newSeq[int](bb.len + 1)
  for i, ca in ab:
    cur[0] = i + 1
    for j, cb in bb:
      let cost = if ca == cb: 0 else: 1
      cur[j + 1] = min(prev[j + 1] + 1, min(cur[j] + 1, prev[j] + cost))
    swap(prev, cur)
  prev[bb.len]

proc checkAllowedKwargs(
    kw: Table[string, Val], allowed: openArray[string], ctx: string) =
  if kw.len == 0:
    return
  var unknown: seq[string] = @[]
  for k in kw.keys:
    var found = false
    for a in allowed:
      if a == k:
        found = true
        break
    if not found:
      unknown.add k
  if unknown.len == 0:
    return
  unknown.sort()
  let first = unknown[0]
  var suggestion = ""
  var bestD = high(int)
  var bestK = ""
  for cand in allowed:
    let d = editDistance(first, cand)
    if d <= 2 and d < bestD:
      bestD = d
      bestK = cand
  if bestD != high(int):
    suggestion = " — did you mean '" & bestK & "'?"
  if allowed.len == 0:
    raise newException(
      OpError, ctx & ": unknown keyword argument '" & first &
        "' (accepts positional arguments only)")
  else:
    raise newException(
      OpError, ctx & ": unknown keyword argument '" & first & "'" & suggestion &
        " (valid: " & allowed.join(", ") & ")")

# ---------------------------------------------------------------------------
# Name tables and argument checks
# ---------------------------------------------------------------------------

type
  ArgNames = object
    pos: seq[Option[string]]
    kw: Table[string, string]

  MacroParam = object
    name: string
    defaultRange: Option[(int, int)]

  MacroDef = object
    params: seq[MacroParam]
    bodyStart: int
    bodyEnd: int

const
  CallNames = [
    "box", "cyl", "cylinder", "prism", "cone", "frustum", "sphere", "torus",
    "revolve", "arc_tube", "tube", "extrude2d", "pipe", "hollow_cyl", "loft",
    "sheet", "thread", "helix", "sweep", "text3d", "text", "gear", "load",
    "import", "load_scene", "load_solid", "bezier", "nurbs", "bspline",
    "clearance", "section", "dims", "features", "facts", "checkpoint", "rollback",
    "solve", "fuse",
    "undo", "units", "unit", "del", "remove", "group", "inst", "instance",
    "sqrt", "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "abs",
    "deg", "rad", "floor", "ceil", "round", "min", "max", "clamp", "pow",
    "rand"]

  PipeOpNames = [
    "add", "union", "cut", "sub", "diff", "intersect", "bevel", "shell",
    "extrude", "inset", "subsurf", "subdiv", "move", "translate", "rot",
    "rotate", "scale", "align_z0", "align", "on", "place_on", "mat",
    "material", "color", "mirror", "pattern_linear", "array", "pattern_radial",
    "radial", "decimate", "lod", "smooth", "flat", "solidify", "deform",
    "unwrap", "uv", "vcolor", "bake_color", "remesh", "bisect", "pivot",
    "group", "bim"]

proc isBooleanOp(name: string): bool =
  name in ["add", "union", "cut", "sub", "diff", "intersect"]

proc isInplaceRefinementOp(name: string): bool =
  name in [
    "bevel", "shell", "extrude", "inset", "subsurf", "subdiv", "mat",
    "material", "color", "decimate", "lod", "smooth", "flat", "solidify",
    "deform", "unwrap", "uv", "remesh", "bisect"]

proc isReservedConstant(name: string): bool =
  name in ["true", "True", "false", "False", "pi", "PI"]

proc isBareSelectorKw(id: string): bool =
  id in [
    "vertical", "horizontal", "top_rim", "bottom_rim", "outer_rim", "rim",
    "sharp", "boundary", "all", "top", "bottom", "front", "back", "left",
    "right", "sides", "side", "x", "y", "z", "min", "center", "mid", "max"]

proc isBuiltinName(name: string): bool =
  name in CallNames or name in PipeOpNames or
    name in ["def", "for", "in", "range"] or isReservedConstant(name)

## " — did you mean 'x'?" for the closest known name, plus the accepted list.
proc unknownNameHint(name: string, known: openArray[string]): string =
  let lower = name.toLowerAscii()
  var bestD = high(int)
  var bestK = ""
  for k in known:
    let d = editDistance(lower, k)
    if d < bestD or (d == bestD and k < bestK):
      bestD = d
      bestK = k
  var suggestion = ""
  if bestD != high(int) and bestD <= max(2, name.len div 3):
    suggestion = " (did you mean '" & bestK & "'?)"
  suggestion & "; accepted: " & known.join(", ")

proc attachTopicUsageHint(name, err: string): string =
  let usage = opUsageHint(name)
  if usage.isSome and not err.contains("usage:"):
    err & " (usage: " & usage.get & ")"
  else:
    err

proc maxCallPositional(name: string): Option[int] =
  case name
  of "sqrt", "sin", "cos", "tan", "asin", "acos", "atan", "abs", "deg", "rad": some(1)
  of "atan2": some(2)
  of "floor", "ceil", "round": some(1)
  of "pow", "rand": some(2)
  of "clamp": some(3)
  of "bezier": some(2)
  of "nurbs", "bspline": some(3)
  of "clearance", "section": some(2)
  of "dims": some(1)
  of "solve": some(0)
  of "fuse": some(1)
  of "features", "facts": some(1)
  of "checkpoint", "rollback", "del", "remove", "units", "unit": some(1)
  of "undo": some(0)
  of "box": some(3)
  of "cyl", "cylinder", "prism": some(4)
  of "cone", "frustum": some(4)
  of "sphere": some(2)
  of "torus": some(3)
  of "revolve": some(2)
  of "arc_tube": some(7)
  of "tube": some(3)
  of "extrude2d": some(3)
  of "pipe", "hollow_cyl": some(5)
  of "loft": some(3)
  of "sheet": some(3)
  of "thread", "helix": some(5)
  of "sweep": some(2)
  of "text3d", "text": some(3)
  of "gear": some(5)
  of "load_scene", "load_solid": some(2)
  of "load", "import": some(2)
  of "pivot": some(2)
  of "smooth": some(3)
  of "flat": some(1)
  else: none(int)

proc maxPipePositional(opName: string): Option[int] =
  case opName
  of "add", "union", "cut", "sub", "diff", "intersect": some(1)
  of "bevel": some(3)
  of "shell", "extrude", "subsurf", "subdiv": some(2)
  of "inset": some(3)
  of "move", "translate", "rot", "rotate", "scale": some(3)
  of "color": some(4)
  of "align_z0": some(1)
  of "align": some(3)
  of "on", "place_on": some(2)
  of "mat", "material": some(5)
  of "mirror": some(2)
  of "pattern_linear", "array", "pattern_radial", "radial": some(3)
  of "decimate", "lod", "remesh", "group": some(1)
  of "flat": some(0)
  of "pivot": some(1)
  of "smooth", "unwrap", "uv": some(2)
  of "vcolor", "bake_color": some(1)
  of "bim": some(1)
  of "solidify", "deform", "bisect": some(3)
  else: none(int)

proc checkPositionalCount(
    n: int, max: Option[int], allowedKw: Option[seq[string]], ctx: string) =
  if max.isNone:
    return
  let m = max.get
  if n <= m:
    return
  var kws = ""
  if allowedKw.isSome and allowedKw.get.len > 0:
    kws = "; keywords: " & allowedKw.get.join(", ")
  raise newException(
    OpError, ctx & ": takes at most " & $m & " positional argument(s), got " & $n & kws)

## `slots` names the parameter each positional argument fills, in order.
proc checkPositionalSlots(
    n: int, slots: openArray[string], kw: Table[string, Val], ctx: string) =
  if n > slots.len:
    raise newException(
      OpError,
      ctx & ": takes at most " & $slots.len & " positional argument(s) (" &
        slots.join(", ") & "), got " & $n)
  for i in 0..<n:
    if kw.hasKey(slots[i]):
      raise newException(
        OpError,
        ctx & ": parameter '" & slots[i] &
          "' passed both positionally and by keyword (positional order: " &
          slots.join(", ") & ")")

proc allowedCallKwargs(name: string): Option[seq[string]] =
  case name
  of "sqrt", "sin", "cos", "tan", "asin", "acos", "atan", "abs", "deg", "rad":
    some(@["x"])
  of "atan2": some(@["y", "x"])
  of "floor", "ceil", "round": some(@["x"])
  of "min", "max": some(newSeq[string]())
  of "clamp": some(@["x", "lo", "hi"])
  of "pow": some(@["base", "exp"])
  of "rand": some(@["i", "seed"])
  of "bezier": some(@["points", "pts", "segs", "segments"])
  of "nurbs", "bspline":
    some(@["points", "pts", "degree", "deg", "segs", "segments", "weights"])
  of "clearance": some(@["a", "b"])
  of "section": some(@["part", "p", "z"])
  of "dims": some(@["part", "p"])
  of "solve":
    some(@["pinned", "clearance", "max_iter", "max_iterations", "seat",
      "ignore_pairs", "tolerance", "parts"])
  of "fuse": some(@["name", "parts", "tolerance", "min_area"])
  of "features", "facts": some(@["part", "p"])
  of "checkpoint", "rollback", "del", "remove": some(@["name", "tag"])
  of "group": some(@["path", "name", "parts", "children"])
  of "inst", "instance":
    some(@["part", "mesh", "proto", "at", "pos", "rot", "rotate", "scale",
      "group", "parent", "name"])
  of "units", "unit": some(@["name", "unit"])
  of "undo": some(newSeq[string]())
  of "box":
    some(@["sx", "x", "w", "width", "sy", "y", "d", "depth", "sz", "z", "h",
      "height", "rot", "rotate", "at", "center", "z0"])
  of "cyl", "cylinder", "prism":
    some(@["r", "radius", "h", "height", "len", "length", "segs", "segments",
      "sides", "axis", "rot", "rotate", "at", "center", "z0"])
  of "cone", "frustum":
    some(@["r0", "r_bot", "r_bottom", "r1", "r_top", "h", "height", "segs",
      "segments", "axis", "rot", "rotate", "at", "center", "z0"])
  of "sphere":
    some(@["r", "radius", "segs", "segments", "rings", "rot", "rotate", "at",
      "center", "z0"])
  of "torus":
    some(@["R", "major", "r", "minor", "segs", "segments", "rings", "rot",
      "rotate", "at", "center", "z0"])
  of "revolve":
    some(@["profile", "points", "pts", "segs", "segments", "rot", "rotate",
      "at", "center", "z0"])
  of "arc_tube":
    some(@["center", "at", "rx", "r_x", "rz", "r_z", "start", "start_deg",
      "a0", "end", "end_deg", "a1", "r", "tube_r", "radius", "segs",
      "segments", "arc_segs", "rot", "rotate", "z0"])
  of "tube":
    some(@["points", "pts", "r", "radius", "segs", "segments", "closed",
      "rot", "rotate", "at", "center", "z0"])
  of "extrude2d":
    some(@["points", "pts", "z0", "z1", "holes", "rot", "rotate", "at",
      "center"])
  of "pipe", "hollow_cyl":
    some(@["r_out", "ro", "outer", "r", "r_in", "ri", "inner", "h", "height",
      "len", "length", "segs", "segments", "axis", "rot", "rotate", "at",
      "center", "z0"])
  of "loft":
    some(@["sections", "profiles", "segs", "segments", "thickness", "t",
      "wall", "align", "rot", "rotate", "at", "center", "z0"])
  of "sheet":
    some(@["rows", "grid", "points", "pts", "thickness", "t", "wall",
      "wrap_u", "closed", "rot", "rotate", "at", "center", "z0"])
  of "thread", "helix":
    some(@["r_minor", "r_min", "r_in", "r0", "r", "r_major", "r_maj", "r_out",
      "r1", "pitch", "p", "turns", "n", "segs", "segments", "rot", "rotate",
      "at", "center", "z0"])
  of "sweep":
    some(@["profile", "path", "closed", "scale_end", "taper", "twist",
      "twist_deg", "rot", "rotate", "at", "center", "z0"])
  of "text3d", "text":
    some(@["text", "size", "h", "height", "depth", "d", "t", "rot", "rotate",
      "at", "center", "z0"])
  of "gear":
    some(@["teeth", "z", "n", "module", "m", "h", "height", "pressure_angle",
      "pa", "bore", "bore_r", "rot", "rotate", "at", "center", "z0"])
  of "load_scene", "load_solid": some(@["path", "yup"])
  of "load", "import":
    some(@["path", "file", "yup", "rot", "rotate", "at", "center", "z0"])
  of "pivot": some(@["mode", "at"])
  of "smooth": some(@["angle", "weighted"])
  of "flat": some(newSeq[string]())
  else: none(seq[string])

proc allowedPipeKwargs(opName: string): Option[seq[string]] =
  case opName
  of "add", "union", "cut", "sub", "diff", "intersect": some(@["other", "at"])
  of "bevel":
    some(@["edges", "w", "width", "r", "radius", "segs", "segments"])
  of "shell": some(@["t", "thickness", "wall", "open_top"])
  of "extrude": some(@["faces", "dist", "d"])
  of "inset": some(@["faces", "amt", "amount", "depth"])
  of "subsurf", "subdiv": some(@["levels", "level", "n", "crease"])
  of "move", "translate", "rot", "rotate", "scale", "align_z0", "flat":
    some(newSeq[string]())
  of "color":
    some(@["alpha", "opacity", "a", "faces", "tag"])
  of "align": some(@["axis", "mode", "val", "to"])
  of "on", "place_on": some(@["base", "gap"])
  of "mat", "material":
    some(@["name", "color", "metallic", "m", "roughness", "r", "alpha",
      "opacity", "a", "emissive", "emissive_strength", "transmission", "ior",
      "double_sided", "faces", "tag"])
  of "mirror": some(@["axis", "union"])
  of "pattern_linear", "array": some(@["count", "n", "step", "union"])
  of "pattern_radial", "radial":
    some(@["count", "n", "r", "radius", "axis", "union"])
  of "decimate", "lod": some(@["ratio", "faces", "target_faces"])
  of "smooth": some(@["angle", "weighted"])
  of "pivot": some(@["mode", "at"])
  of "solidify": some(@["t", "thickness", "offset", "open_top"])
  of "deform":
    some(@["mode", "axis", "path", "corners", "angle", "factor", "subdivs"])
  of "unwrap", "uv": some(@["angle", "margin"])
  of "vcolor", "bake_color":
    some(@["color", "low", "high", "axis", "sun", "shadow", "ambient", "steps",
      "ao", "faces", "multiply"])
  of "remesh": some(@["voxel_size", "size"])
  of "bisect": some(@["normal", "offset", "clear_inner"])
  of "group": some(@["path", "name"])
  of "bim": none(seq[string]) # any keys accepted; stored verbatim (forward compat)
  else: none(seq[string])

# ---------------------------------------------------------------------------
# Parser state
# ---------------------------------------------------------------------------

type
  Parser = ref object
    toks: seq[Token]
    pos: int
    depth: int
    stmts: int
    compSteps: int
    macroDepth: int
    macroCalls: int
    scene: LangScene
    vars: Table[string, Val]
    macros: Table[string, MacroDef]
    lastStmtBareSelector: Option[tuple[line: int, name: string, sel: string]]
    pendingGroup: Option[string]
    pendingBim: Table[string, string]
    stmtHeadPart: Option[string]
    boolReadDepth: int
    consumedReads: seq[string]
    refinedReads: seq[string]
    invariantErr: Option[string]

proc newParser(toks: seq[Token], scene: LangScene): Parser =
  Parser(
    toks: toks,
    pos: 0,
    depth: 0,
    stmts: 0,
    compSteps: 0,
    macroDepth: 0,
    macroCalls: 0,
    scene: scene,
    vars: initTable[string, Val](),
    macros: initTable[string, MacroDef](),
    lastStmtBareSelector: none(tuple[line: int, name: string, sel: string]),
    pendingGroup: none(string),
    pendingBim: initTable[string, string](),
    stmtHeadPart: none(string),
    boolReadDepth: 0,
    consumedReads: @[],
    refinedReads: @[],
    invariantErr: none(string))

proc peek(p: Parser): Token = p.toks[p.pos]

proc peekAt(p: Parser, off: int): Token =
  if p.pos + off < p.toks.len: p.toks[p.pos + off]
  else: Token(kind: tkEof)

proc line(p: Parser): int = p.toks[p.pos].line

proc bump(p: Parser): Token =
  result = p.toks[p.pos]
  if p.pos + 1 < p.toks.len:
    inc p.pos

proc expect(p: Parser, k: TokKind) =
  if p.peek.kind == k:
    discard p.bump()
  else:
    raise newException(
      ParseError,
      "line " & $p.line & ": expected " & describeKind(k) & ", got " &
        p.peek.describe)

proc enter(p: Parser) =
  inc p.depth
  if p.depth > MaxParseDepth:
    raise newException(
      ParseError,
      "line " & $p.line & ": expression nesting exceeds limit (" & $MaxParseDepth & ")")

proc leave(p: Parser) =
  if p.depth > 0:
    dec p.depth

proc parsePipe(p: Parser): Val
proc parseAdd(p: Parser): Val
proc parseMul(p: Parser): Val
proc parseUnary(p: Parser): Val
proc parseAtom(p: Parser): Val
proc meshOrUnion(p: Parser, v: Val, ctx: string): PolyMesh
proc applyPipeOp(
    p: Parser, mesh: PolyMesh, opName: string, posArgs: seq[Val],
    kw: Table[string, Val], line: int): PolyMesh
proc evalCall(
    p: Parser, name: string, posArgs: seq[Val], kw: Table[string, Val],
    argNames: ArgNames, line: int): Val
proc evalCallInner(
    p: Parser, name: string, posArgs: seq[Val], kw: Table[string, Val],
    argNames: ArgNames, line: int): Val
proc parseCallArgsNamed(p: Parser): tuple[pos: seq[Val], kw: Table[string, Val], names: ArgNames]
proc parseCallArgs(p: Parser): tuple[pos: seq[Val], kw: Table[string, Val]]
proc orientAlongAxis(m: var PolyMesh, axis: Option[Val], ctx: string)
proc anyOverlaps(bbs: seq[Aabb], bb: Aabb): bool
proc parseScaleItem(v: Val, ctx: string): Vec3

# ---------------------------------------------------------------------------
# Statements
# ---------------------------------------------------------------------------

proc mapSceneErr(p: Parser, ctx, msg: string): string =
  if msg.contains("invariant violation on '"):
    p.invariantErr = some(ctx & ": " & msg)
  ctx & ": " & msg

proc parseDefStmt(p: Parser) =
  let defLine = p.line
  discard p.bump() # 'def'
  let nameTok = p.bump()
  if nameTok.kind != tkIdent:
    raise newException(
      ParseError,
      "line " & $defLine & ": expected macro name after 'def', got " &
        nameTok.describe)
  let macroName = nameTok.text
  if isBuiltinName(macroName):
    raise newException(
      ParseError, "line " & $defLine & ": cannot redefine built-in '" & macroName & "'")
  p.expect(tkLParen)
  var params: seq[MacroParam] = @[]
  var seenDefault = false
  while p.peek.kind notin {tkRParen, tkEof}:
    let pLine = p.line
    let pTok = p.bump()
    if pTok.kind != tkIdent:
      raise newException(
        ParseError,
        "line " & $pLine & ": expected parameter name in macro '" & macroName &
          "', got " & pTok.describe)
    let pname = pTok.text
    for q in params:
      if q.name == pname:
        raise newException(
          ParseError,
          "line " & $pLine & ": duplicate parameter '" & pname & "' in macro '" &
            macroName & "'")
    var defaultRange = none((int, int))
    if p.peek.kind == tkEq:
      discard p.bump() # '='
      let dStart = p.pos
      var pd = 0
      var bd = 0
      while p.peek.kind != tkEof:
        if pd == 0 and bd == 0 and p.peek.kind in {tkComma, tkRParen}:
          break
        case p.peek.kind
        of tkLParen: inc pd
        of tkRParen:
          if pd > 0: dec pd
        of tkLBracket: inc bd
        of tkRBracket:
          if bd > 0: dec bd
        else: discard
        discard p.bump()
      let dEnd = p.pos
      if dStart == dEnd:
        raise newException(
          ParseError,
          "line " & $pLine & ": missing default expression for parameter '" &
            pname & "' in macro '" & macroName & "'")
      seenDefault = true
      defaultRange = some((dStart, dEnd))
    else:
      if seenDefault:
        raise newException(
          ParseError,
          "line " & $pLine & ": non-default parameter '" & pname &
            "' follows default parameter in macro '" & macroName & "'")
    params.add MacroParam(name: pname, defaultRange: defaultRange)
    if p.peek.kind == tkComma:
      discard p.bump()
    else:
      break
  p.expect(tkRParen)
  p.expect(tkEq)
  let bodyStart = p.pos
  var pd = 0
  var bd = 0
  while p.peek.kind notin {tkNewline, tkEof}:
    case p.peek.kind
    of tkLParen: inc pd
    of tkRParen:
      if pd == 0:
        raise newException(
          ParseError, "line " & $p.line & ": unmatched ')' in macro '" & macroName & "'")
      dec pd
    of tkLBracket: inc bd
    of tkRBracket:
      if bd == 0:
        raise newException(
          ParseError, "line " & $p.line & ": unmatched ']' in macro '" & macroName & "'")
      dec bd
    else: discard
    discard p.bump()
  if pd != 0 or bd != 0:
    raise newException(
      ParseError, "line " & $defLine & ": unclosed delimiter in macro '" & macroName & "'")
  let bodyEnd = p.pos
  if bodyStart == bodyEnd:
    raise newException(
      ParseError,
      "line " & $defLine & ": macro '" & macroName &
        "' requires a body expression after '='")
  p.macros[macroName] =
    MacroDef(params: params, bodyStart: bodyStart, bodyEnd: bodyEnd)

proc markReadsAfterAssign(
    p: Parser, name: string, dstBb: Aabb, pendingConsumed, pendingRefined: seq[string]) =
  for consumed in pendingConsumed:
    if consumed != name:
      p.scene.markConsumedOperand(consumed)
  for refined in pendingRefined:
    if refined != name and p.scene.hasPart(refined):
      let src = p.scene.getPart(refined)
      if dstBb.isValid and src.aabb().overlaps(dstBb, 0.0):
        p.scene.markConsumedOperand(refined)

proc parseStmt(p: Parser) =
  let stmtLine = p.line
  p.scene.currentStmtLine = stmtLine
  p.scene.currentOpText = none(string)
  p.lastStmtBareSelector = none(tuple[line: int, name: string, sel: string])
  p.pendingGroup = none(string)
  p.pendingBim = initTable[string, string]()
  p.stmtHeadPart = none(string)
  p.consumedReads.setLen(0)
  p.refinedReads.setLen(0)
  if p.peek.kind == tkIdent and p.peek.text == "def" and p.peekAt(1).kind != tkEq:
    p.parseDefStmt()
    return
  if p.peek.kind == tkIdent and p.peekAt(1).kind == tkEq:
    let name = p.peek.text
    if isReservedConstant(name):
      raise newException(
        ParseError, "line " & $stmtLine & ": cannot assign to built-in constant '" & name & "'")
    discard p.bump() # ident
    discard p.bump() # '='
    let rhsStart = p.pos
    let val = p.parsePipe()
    let rhsEnd = p.pos
    if rhsEnd == rhsStart + 1 and p.toks[rhsStart].kind == tkIdent:
      let rhsId = p.toks[rhsStart].text
      if isBareSelectorKw(rhsId) and val.kind == vkStr and val.s == rhsId:
        p.lastStmtBareSelector = some((stmtLine, name, rhsId))
    var storedVal = val
    case val.kind
    of vkMesh:
      if not name.startsWith("_"):
        let ctx = "line " & $stmtLine
        try:
          discard p.scene.setPart(name, val.mesh)
        except SceneError as e:
          raise newException(SceneError, p.mapSceneErr(ctx, e.msg))
        if p.pendingGroup.isSome:
          try:
            p.scene.setPartGroup(name, p.pendingGroup.get)
          except SceneError as e:
            raise newException(SceneError, p.mapSceneErr(ctx, e.msg))
          p.pendingGroup = none(string)
        if p.pendingBim.len > 0:
          p.scene.setPartAttrs(name, p.pendingBim)
          p.pendingBim = initTable[string, string]()
        let pendingConsumed = p.consumedReads
        let pendingRefined = p.refinedReads
        p.consumedReads = @[]
        p.refinedReads = @[]
        p.markReadsAfterAssign(name, p.scene.getPart(name).aabb(), pendingConsumed, pendingRefined)
        storedVal = meshVal(p.scene.getPart(name))
    of vkNum:
      if not name.startsWith("_") and val.num.isFinite:
        p.scene.setScalar(name, val.num)
    else:
      discard
    p.vars[name] = storedVal
    return
  let val = p.parsePipe()
  let pendingConsumed = p.consumedReads
  let pendingRefined = p.refinedReads
  p.consumedReads = @[]
  p.refinedReads = @[]
  if val.kind == vkMesh and p.scene.parts.len == 0:
    let ctx = "line " & $stmtLine
    try:
      discard p.scene.setPart("result", val.mesh)
    except SceneError as e:
      raise newException(SceneError, p.mapSceneErr(ctx, e.msg))
    p.markReadsAfterAssign("result", p.scene.getPart("result").aabb(), pendingConsumed, pendingRefined)
    if p.pendingBim.len > 0:
      p.scene.setPartAttrs("result", p.pendingBim)
      p.pendingBim = initTable[string, string]()
  elif p.pendingBim.len > 0:
    # Bare `existing | bim(...)`: tag the head part in place.
    if p.stmtHeadPart.isSome and p.scene.hasPart(p.stmtHeadPart.get):
      p.scene.setPartAttrs(p.stmtHeadPart.get, p.pendingBim)
    p.pendingBim = initTable[string, string]()

proc run(p: Parser) =
  while p.peek.kind != tkEof:
    while p.peek.kind == tkNewline:
      discard p.bump()
    if p.peek.kind == tkEof:
      break
    inc p.stmts
    if p.scene.maxStatements > 0 and p.stmts > p.scene.maxStatements:
      raise newException(
        ParseError,
        "script exceeds maximum statement limit (" & $p.scene.maxStatements & ")")
    p.parseStmt()
    if p.peek.kind notin {tkNewline, tkEof}:
      raise newException(
        ParseError,
        "line " & $p.line & ": unexpected " & p.peek.describe &
          " after end of statement (one statement per line, or separate with ';')")
    while p.peek.kind == tkNewline:
      discard p.bump()
  if p.lastStmtBareSelector.isSome:
    let (ln, name, sel) = p.lastStmtBareSelector.get
    let fallback = p.scene.lastPartName().get("none")
    if p.scene.strictManifold:
      raise newException(
        ParseError,
        "line " & $ln & ": '" & name & " = " & sel &
          "' evaluates to selector keyword '" & sel & "', not a part (no part '" &
          name & "' was created; export would fall back to '" & fallback & "')")
    p.scene.pushWarning(
      "line " & $ln & ": '" & name & " = " & sel &
        "' evaluates to selector keyword '" & sel & "', not a part; exporting '" &
        fallback & "'")

# ---------------------------------------------------------------------------
# Expressions
# ---------------------------------------------------------------------------

proc parsePipe(p: Parser): Val =
  p.enter()
  try:
    let headStart = p.pos
    var cur = p.parseAdd()
    var headIdent = none(string)
    if p.pos == headStart + 1 and p.toks[headStart].kind == tkIdent:
      headIdent = some(p.toks[headStart].text)
    if p.depth == 1 and headIdent.isSome and p.scene.hasPart(headIdent.get):
      p.stmtHeadPart = headIdent
    var usedBoolOp = false
    var usedRefineOp = false
    while p.peek.kind == tkPipe:
      discard p.bump()
      let ln = p.line
      let opTok = p.bump()
      if opTok.kind != tkIdent:
        raise newException(
          ParseError,
          "line " & $ln & ": expected op name after '|', got " & opTok.describe)
      let opName = opTok.text
      let isBool = isBooleanOp(opName)
      if isInplaceRefinementOp(opName):
        usedRefineOp = true
      if isBool:
        inc p.boolReadDepth
      var argsPos: seq[Val]
      var argsKw: Table[string, Val]
      try:
        (argsPos, argsKw) = p.parseCallArgs()
      finally:
        if isBool and p.boolReadDepth > 0:
          dec p.boolReadDepth
      if isBool:
        usedBoolOp = true
      let base = p.meshOrUnion(cur, "line " & $ln & ": pipe into '" & opName & "'")
      cur = meshVal(p.applyPipeOp(base, opName, argsPos, argsKw, ln))
      if p.depth == 1:
        p.scene.currentOpText = some(opName)
    if headIdent.isSome and p.scene.hasPart(headIdent.get):
      if usedBoolOp:
        p.consumedReads.add headIdent.get
      elif usedRefineOp:
        p.refinedReads.add headIdent.get
    result = cur
  finally:
    p.leave()

proc parseAdd(p: Parser): Val =
  var lhs = p.parseMul()
  while p.peek.kind in {tkPlus, tkMinus}:
    let ln = p.line
    let op = p.bump()
    let rhs = p.parseMul()
    let ctx = "line " & $ln & ": arithmetic"
    let a = lhs.asNum(ctx)
    let b = rhs.asNum(ctx)
    let r = if op.kind == tkPlus: a + b else: a - b
    lhs = numVal(checkFinite(r, ctx))
  lhs

proc parseMul(p: Parser): Val =
  var lhs = p.parseUnary()
  while p.peek.kind in {tkStar, tkSlash, tkPercent}:
    let ln = p.line
    let op = p.bump()
    let rhs = p.parseUnary()
    let ctx = "line " & $ln & ": arithmetic"
    let a = lhs.asNum(ctx)
    let b = rhs.asNum(ctx)
    var r: float
    case op.kind
    of tkStar: r = a * b
    of tkSlash: r = a / b
    else:
      let rem = flooredRem(a, b)
      if rem.isNone:
        raise newException(OpError, ctx & ": '%' by zero")
      r = rem.get
    lhs = numVal(checkFinite(r, ctx))
  lhs

proc parseUnary(p: Parser): Val =
  p.enter()
  try:
    if p.peek.kind == tkMinus:
      let ln = p.line
      discard p.bump()
      let v = p.parseUnary()
      result = numVal(-v.asNum("line " & $ln & ": unary '-'"))
    elif p.peek.kind == tkPlus:
      discard p.bump()
      result = p.parseUnary()
    else:
      result = p.parseAtom()
  finally:
    p.leave()

proc findListCompFor(p: Parser): Option[int] =
  var k = p.pos
  var pd = 0
  var bd = 0
  while k < p.toks.len:
    let t = p.toks[k]
    case t.kind
    of tkEof: return none(int)
    of tkLParen: inc pd
    of tkRParen:
      if pd > 0: dec pd
    of tkLBracket: inc bd
    of tkRBracket:
      if bd == 0 and pd == 0:
        return none(int)
      if bd > 0: dec bd
    of tkComma:
      if pd == 0 and bd == 0:
        return none(int)
    of tkIdent:
      if pd == 0 and bd == 0 and t.text == "for":
        return some(k)
    else: discard
    inc k
  none(int)

proc parseListComp(p: Parser, bodyStart, forPos, ln: int): Val =
  let ctx = "line " & $ln & ": list comprehension"
  if bodyStart == forPos:
    raise newException(ParseError, ctx & ": missing expression before 'for'")
  p.pos = forPos + 1
  let varTok = p.bump()
  if varTok.kind != tkIdent or varTok.text in ["for", "in", "def"]:
    raise newException(
      ParseError,
      ctx & ": expected loop variable name after 'for', got " & varTok.describe)
  let varName = varTok.text
  let inTok = p.bump()
  if inTok.kind != tkIdent or inTok.text != "in":
    raise newException(
      ParseError,
      ctx & ": expected 'in' after '" & varName & "', got " & inTok.describe)
  let rangeTok = p.bump()
  if rangeTok.kind != tkIdent or rangeTok.text != "range":
    raise newException(
      ParseError,
      ctx & ": expected 'range(...)' after 'in', got " & rangeTok.describe)
  let (rPos, rKw) = p.parseCallArgs()
  if rKw.len > 0:
    raise newException(ParseError, ctx & ": range() accepts positional arguments only")
  var start: int64
  var stop: int64
  var step: int64
  case rPos.len
  of 1:
    start = 0
    stop = wholeInt(rPos[0].asNum(ctx), ctx)
    step = 1
  of 2:
    start = wholeInt(rPos[0].asNum(ctx), ctx)
    stop = wholeInt(rPos[1].asNum(ctx), ctx)
    step = 1
  of 3:
    start = wholeInt(rPos[0].asNum(ctx), ctx)
    stop = wholeInt(rPos[1].asNum(ctx), ctx)
    step = wholeInt(rPos[2].asNum(ctx), ctx)
  else:
    raise newException(
      ParseError, ctx & ": range() takes 1 to 3 arguments, got " & $rPos.len)
  if step == 0:
    raise newException(ParseError, ctx & ": range() step must not be 0")
  p.expect(tkRBracket)
  let afterBracket = p.pos
  var count: int64
  if step > 0:
    if stop <= start: count = 0
    else: count = (stop - start + step - 1) div step
  elif stop >= start:
    count = 0
  else:
    count = (start - stop + (-step) - 1) div (-step)
  if count > int64(MaxCompIters):
    raise newException(
      ParseError, ctx & ": range count (" & $count & ") exceeds limit (" & $MaxCompIters & ")")
  var prevVar = none(Val)
  if p.vars.hasKey(varName):
    prevVar = some(p.vars[varName])
  var items: seq[Val] = @[]
  try:
    for idx in 0..<int(count):
      inc p.compSteps
      if p.compSteps > MaxTotalCompSteps:
        raise newException(
          ParseError,
          ctx & ": total list comprehension iterations exceed limit (" &
            $MaxTotalCompSteps & ")")
      let curVal = start + int64(idx) * step
      p.vars[varName] = numVal(float(curVal))
      p.pos = bodyStart
      let item = p.parsePipe()
      if p.pos != forPos:
        raise newException(
          ParseError,
          "line " & $p.line & ": unexpected " & p.peek.describe &
            " before 'for' in list comprehension")
      items.add item
  finally:
    if prevVar.isSome:
      p.vars[varName] = prevVar.get
    else:
      p.vars.del(varName)
    p.pos = afterBracket
  result = listVal(items)

proc parseAtom(p: Parser): Val =
  let ln = p.line
  let tok = p.bump()
  case tok.kind
  of tkNum: numVal(tok.num)
  of tkStr: strVal(tok.text)
  of tkLParen:
    if p.peek.kind == tkRParen:
      discard p.bump()
      return listVal(@[])
    let first = p.parsePipe()
    if p.peek.kind == tkComma:
      var items = @[first]
      while p.peek.kind == tkComma:
        discard p.bump()
        if p.peek.kind == tkRParen:
          break
        items.add p.parsePipe()
      p.expect(tkRParen)
      listVal(items)
    else:
      p.expect(tkRParen)
      first
  of tkLBracket:
    let forPos = p.findListCompFor()
    if forPos.isSome:
      return p.parseListComp(p.pos, forPos.get, ln)
    var items: seq[Val] = @[]
    while p.peek.kind notin {tkRBracket, tkEof}:
      items.add p.parsePipe()
      if p.peek.kind == tkComma:
        discard p.bump()
      else:
        break
    p.expect(tkRBracket)
    listVal(items)
  of tkIdent:
    let id = tok.text
    if p.peek.kind == tkLParen:
      let isBool = isBooleanOp(id)
      if isBool:
        inc p.boolReadDepth
      var argsPos: seq[Val]
      var argsKw: Table[string, Val]
      var argNames: ArgNames
      try:
        (argsPos, argsKw, argNames) = p.parseCallArgsNamed()
      finally:
        if isBool and p.boolReadDepth > 0:
          dec p.boolReadDepth
      if isInplaceRefinementOp(id) and argNames.pos.len > 0:
        let srcName = argNames.pos[0]
        if srcName.isSome and p.scene.hasPart(srcName.get):
          p.refinedReads.add srcName.get
      return p.evalCall(id, argsPos, argsKw, argNames, ln)
    case id
    of "true", "True":
      boolVal(true)
    of "false", "False":
      boolVal(false)
    of "pi", "PI":
      numVal(PI)
    else:
      if p.vars.hasKey(id):
        if p.boolReadDepth > 0 and p.scene.hasPart(id):
          p.consumedReads.add id
        p.vars[id]
      elif p.scene.hasPart(id):
        if p.boolReadDepth > 0:
          p.consumedReads.add id
        meshVal(p.scene.getPart(id))
      elif isBareSelectorKw(id):
        strVal(id)
      else:
        var candidates: seq[string] = @[]
        for k in p.vars.keys:
          candidates.add k
        for part in p.scene.partNames():
          if not p.vars.hasKey(part):
            candidates.add part
        candidates.sort()
        let lower = id.toLowerAscii()
        var bestD = high(int)
        var bestK = ""
        for k in candidates:
          let d = editDistance(lower, k.toLowerAscii())
          if d < bestD or (d == bestD and k < bestK):
            bestD = d
            bestK = k
        var hint = ""
        if bestD != high(int) and bestD <= max(2, id.len div 3):
          hint = " (did you mean '" & bestK & "'?)"
        raise newException(
          ParseError, "line " & $ln & ": unknown identifier '" & id & "'" & hint)
  else:
    raise newException(ParseError, "line " & $ln & ": unexpected " & tok.describe)

# ---------------------------------------------------------------------------
# Small Option helpers
# ---------------------------------------------------------------------------

proc getOpt[T](t: Table[string, T], key: string): Option[T] =
  if t.hasKey(key): some(t[key]) else: none(T)

proc firstOpt[T](s: seq[T]): Option[T] =
  if s.len > 0: some(s[0]) else: none(T)

proc nthOpt[T](s: seq[T], i: int): Option[T] =
  if i >= 0 and i < s.len: some(s[i]) else: none(T)

proc orElse[T](a, b: Option[T]): Option[T] =
  if a.isSome: a else: b

proc mapNum(o: Option[Val], ctx: string): Option[float] =
  if o.isSome: some(o.get.asNum(ctx)) else: none(float)

proc mapBool(o: Option[Val], ctx: string): Option[bool] =
  if o.isSome: some(o.get.asBool(ctx)) else: none(bool)

proc mapStr(o: Option[Val], ctx: string): Option[string] =
  if o.isSome: some(o.get.asStr(ctx)) else: none(string)

proc mapVec3(o: Option[Val], ctx: string): Option[Vec3] =
  if o.isSome: some(o.get.asVec3(ctx)) else: none(Vec3)

proc strListFromVal(v: Val, ctx: string): seq[string] =
  if v.kind == vkStr:
    return @[v.s]
  if v.kind == vkList:
    for it in v.items:
      result.add it.asStr(ctx)
    return
  raise newException(OpError, ctx & ": expected string or list of strings")

proc strListFromOpt(o: Option[Val], ctx: string): seq[string] =
  if o.isSome: strListFromVal(o.get, ctx) else: @[]

proc pairListFromOpt(o: Option[Val], ctx: string): seq[(string, string)] =
  if o.isNone:
    return @[]
  let v = o.get
  if v.kind != vkList:
    raise newException(OpError, ctx & ": ignore_pairs must be [[a, b], ...]")
  for it in v.items:
    let pair = strListFromVal(it, ctx)
    if pair.len != 2:
      raise newException(OpError, ctx & ": ignore_pairs entries must be [a, b]")
    result.add (pair[0], pair[1])

# ---------------------------------------------------------------------------
# Call arguments
# ---------------------------------------------------------------------------

proc parseCallArgsNamed(
    p: Parser): tuple[pos: seq[Val], kw: Table[string, Val], names: ArgNames] =
  p.expect(tkLParen)
  result.kw = initTable[string, Val]()
  result.names.kw = initTable[string, string]()
  while p.peek.kind notin {tkRParen, tkEof}:
    if p.peek.kind == tkIdent and p.peekAt(1).kind == tkEq:
      let k = p.peek.text
      if result.kw.hasKey(k):
        raise newException(
          ParseError, "line " & $p.line & ": duplicate keyword argument '" & k & "'")
      discard p.bump()
      discard p.bump()
      let argStart = p.pos
      let v = p.parsePipe()
      if p.pos == argStart + 1 and p.toks[argStart].kind == tkIdent:
        result.names.kw[k] = p.toks[argStart].text
      result.kw[k] = v
    else:
      let argStart = p.pos
      let v = p.parsePipe()
      var argName = none(string)
      if p.pos == argStart + 1 and p.toks[argStart].kind == tkIdent:
        argName = some(p.toks[argStart].text)
      result.pos.add v
      result.names.pos.add argName
    if p.peek.kind == tkComma:
      discard p.bump()
    else:
      break
  p.expect(tkRParen)

proc parseCallArgs(
    p: Parser): tuple[pos: seq[Val], kw: Table[string, Val]] =
  let (posArgs, kwArgs, _) = p.parseCallArgsNamed()
  (posArgs, kwArgs)

# ---------------------------------------------------------------------------
# Macro expansion
# ---------------------------------------------------------------------------

proc evalMacroCall(
    p: Parser, name: string, mdef: MacroDef, posArgs: seq[Val],
    kw: Table[string, Val], line: int): Val =
  let ctx = "line " & $line & ": " & name & "()"
  if p.macroDepth >= MaxMacroDepth:
    raise newException(
      OpError, ctx & ": macro call depth exceeds limit (" & $MaxMacroDepth & ")")
  inc p.macroCalls
  if p.macroCalls > MaxMacroCalls:
    raise newException(
      OpError, ctx & ": total macro calls exceed limit (" & $MaxMacroCalls & ")")
  if posArgs.len > mdef.params.len:
    raise newException(
      OpError,
      ctx & ": takes at most " & $mdef.params.len & " positional argument(s), got " &
        $posArgs.len)
  var paramNames: seq[string] = @[]
  for q in mdef.params:
    paramNames.add q.name
  checkAllowedKwargs(kw, paramNames, ctx)
  for i, q in mdef.params:
    if i < posArgs.len and kw.hasKey(q.name):
      raise newException(
        OpError,
        ctx & ": parameter '" & q.name & "' passed both positionally and by keyword")
  let savedPos = p.pos
  inc p.macroDepth
  var shadowed: seq[(string, Option[Val])] = @[]
  try:
    for i, param in mdef.params:
      var v: Val
      if i < posArgs.len:
        v = posArgs[i]
      elif kw.hasKey(param.name):
        v = kw[param.name]
      elif param.defaultRange.isSome:
        let (dStart, dEnd) = param.defaultRange.get
        p.pos = dStart
        v = p.parsePipe()
        if p.pos != dEnd:
          raise newException(
            ParseError,
            "line " & $p.line & ": unexpected " & p.peek.describe &
              " in default value for parameter '" & param.name & "'")
      else:
        raise newException(
          OpError, ctx & ": missing required argument '" & param.name & "'")
      let old = getOpt(p.vars, param.name)
      p.vars[param.name] = v
      shadowed.add (param.name, old)
    p.pos = mdef.bodyStart
    result = p.parsePipe()
    if p.pos != mdef.bodyEnd:
      raise newException(
        ParseError,
        "line " & $p.line & ": unexpected " & p.peek.describe & " in body of macro '" &
          name & "'")
  finally:
    for i in countdown(shadowed.len - 1, 0):
      let (pname, old) = shadowed[i]
      if old.isSome:
        p.vars[pname] = old.get
      else:
        p.vars.del(pname)
    p.pos = savedPos
    if p.macroDepth > 0:
      dec p.macroDepth

# ---------------------------------------------------------------------------
# Numeric argument helpers
# ---------------------------------------------------------------------------

proc getNumAny(
    ctx: string, kw: Table[string, Val], posArgs: seq[Val], idx: int,
    keys: openArray[string], def: Option[float]): float =
  for k in keys:
    if kw.hasKey(k):
      return kw[k].asNum(ctx)
  if idx < posArgs.len:
    return posArgs[idx].asNum(ctx)
  if def.isSome:
    return def.get
  raise newException(
    OpError, ctx & ": missing argument '" & keys[0] & "' (pos " & $idx & ")")

proc getNum(
    ctx: string, kw: Table[string, Val], posArgs: seq[Val], idx: int,
    key: string, def: Option[float]): float =
  getNumAny(ctx, kw, posArgs, idx, [key], def)

proc warnIfClamped(
    scene: LangScene, op, param: string, requested, lo, hi: int) =
  if requested < lo or requested > hi:
    let clamped = min(max(requested, lo), hi)
    scene.pushWarning(
      op & ": " & param & "=" & $requested & " clamped to " & $clamped &
        " (supported range " & $lo & "..=" & $hi & ")")

# ---------------------------------------------------------------------------
# Mesh helpers
# ---------------------------------------------------------------------------

proc anyOverlaps(bbs: seq[Aabb], bb: Aabb): bool =
  for b in bbs:
    if b.overlaps(bb, 1e-5):
      return true
  false

## Every item of a non-empty list as a mesh (a list where a mesh is expected).
proc meshList(items: seq[Val], ctx: string): seq[PolyMesh] =
  if items.len == 0:
    raise newException(OpError, ctx & ": expected mesh, got an empty list")
  if items.len > MaxBatchPoints:
    raise newException(
      OpError,
      ctx & ": list of " & $items.len & " meshes exceeds limit (" &
        $MaxBatchPoints & ")")
  for i, v in items:
    if v.kind == vkMesh:
      result.add v.mesh
    else:
      raise newException(
        OpError,
        ctx & ": expected mesh or list of meshes (item " & $i & " is not a mesh)")

## A mesh, or a list of meshes taken as their boolean union.
proc meshOrUnion(p: Parser, v: Val, ctx: string): PolyMesh =
  case v.kind
  of vkList:
    var meshes = meshList(v.items, ctx)
    let first = meshes[0]
    if meshes.len == 1:
      return first
    let opId = p.scene.nextOp()
    return booleanBatch(first, meshes[1..^1], boUnion, none(string), opId)
  of vkMesh:
    v.mesh
  else:
    v.asMesh(ctx)

proc orientAlongAxis(m: var PolyMesh, axis: Option[Val], ctx: string) =
  if axis.isNone:
    return
  let v = axis.get
  if v.kind == vkStr:
    case v.s.toLowerAscii()
    of "x": m.rotateDeg(0.0, 90.0, 0.0)
    of "y": m.rotateDeg(90.0, 0.0, 0.0)
    of "z": discard
    else:
      raise newException(
        OpError, ctx & ": invalid axis '" & v.s & "' (use x, y, z)")
  else:
    var got: string
    case v.kind
    of vkNum: got = rustFloat(v.num)
    of vkBool: got = $v.b
    of vkList: got = "a list"
    else: got = "a mesh"
    raise newException(
      OpError,
      ctx & ": invalid axis: got " & got &
        ", not x, y or z (quote the axis if a variable or part has that name)")

## The axis of radial and deform, given by keyword or position.
proc axisLetter(v: Option[Val], ctx: string): char =
  if v.isNone:
    return 'z'
  let x = v.get
  if x.kind == vkStr:
    if x.s.len == 0:
      raise newException(OpError, ctx & ": invalid axis '' (use x, y, z)")
    return x.s[0]
  var got: string
  case x.kind
  of vkNum: got = rustFloat(x.num)
  of vkBool: got = $x.b
  of vkList: got = "a list"
  else: got = "a mesh"
  raise newException(
    OpError,
    ctx & ": invalid axis: got " & got &
      ", not x, y or z (quote the axis if a variable or part has that name)")

proc parseScaleItem(v: Val, ctx: string): Vec3 =
  if v.kind == vkNum:
    let s = v.num
    if not s.isFinite or s <= 1e-9:
      raise newException(
        OpError, ctx & ": scale must be positive (got " & rustFloat(s) & ")")
    vec3(s, s, s)
  else:
    let sv = v.asVec3(ctx)
    if sv.x <= 1e-9 or sv.y <= 1e-9 or sv.z <= 1e-9:
      raise newException(OpError, ctx & ": scale components must be positive")
    sv

# ---------------------------------------------------------------------------
# Function dispatch
# ---------------------------------------------------------------------------

proc evalCall(
    p: Parser, name: string, posArgs: seq[Val], kw: Table[string, Val],
    argNames: ArgNames, line: int): Val =
  try:
    p.evalCallInner(name, posArgs, kw, argNames, line)
  except DrawingbadgerError as e:
    let hinted = attachTopicUsageHint(name, e.msg)
    if hinted == e.msg:
      raise
    raise newException(OpError, hinted)

proc evalCallInner(
    p: Parser, name: string, posArgs: seq[Val], kw: Table[string, Val],
    argNames: ArgNames, line: int): Val =
  var pos = posArgs
  let kwm = kw
  if p.macros.hasKey(name):
    return p.evalMacroCall(name, p.macros[name], pos, kwm, line)
  let ctx = "line " & $line & ": " & name & "()"
  if allowedCallKwargs(name).isSome:
    checkAllowedKwargs(kwm, allowedCallKwargs(name).get, ctx)
  checkPositionalCount(
    pos.len, maxCallPositional(name), allowedCallKwargs(name), ctx)

  # Math helpers
  case name
  of "sqrt":
    let x = getNum(ctx, kwm, pos, 0, "x", none(float))
    return numVal(checkFinite(if x < 0.0: NaN else: sqrt(x), "sqrt"))
  of "sin":
    return numVal(checkFinite(sin(getNum(ctx, kwm, pos, 0, "x", none(float))), "sin"))
  of "cos":
    return numVal(checkFinite(cos(getNum(ctx, kwm, pos, 0, "x", none(float))), "cos"))
  of "tan":
    return numVal(checkFinite(tan(getNum(ctx, kwm, pos, 0, "x", none(float))), "tan"))
  of "asin":
    return numVal(checkFinite(arcsin(getNum(ctx, kwm, pos, 0, "x", none(float))), "asin"))
  of "acos":
    return numVal(checkFinite(arccos(getNum(ctx, kwm, pos, 0, "x", none(float))), "acos"))
  of "atan":
    return numVal(checkFinite(arctan(getNum(ctx, kwm, pos, 0, "x", none(float))), "atan"))
  of "atan2":
    let y = getNum(ctx, kwm, pos, 0, "y", none(float))
    let x = getNum(ctx, kwm, pos, 1, "x", none(float))
    return numVal(checkFinite(arctan2(y, x), "atan2"))
  of "abs":
    return numVal(abs(getNum(ctx, kwm, pos, 0, "x", none(float))))
  of "deg":
    return numVal(checkFinite(
      getNum(ctx, kwm, pos, 0, "x", none(float)) * (180.0 / PI), "deg"))
  of "rad":
    return numVal(getNum(ctx, kwm, pos, 0, "x", none(float)) * (PI / 180.0))
  of "floor", "ceil", "round":
    let x = getNum(ctx, kwm, pos, 0, "x", none(float))
    let r =
      case name
      of "floor": floor(x)
      of "ceil": ceil(x)
      else: round(x)
    return finiteResult(r, ctx)
  of "min", "max":
    if pos.len < 2:
      raise newException(
        OpError,
        ctx & ": takes at least 2 positional arguments, got " & $pos.len)
    var acc = if name == "min": Inf else: NegInf
    for v in pos:
      let x = v.asNum(ctx)
      acc = if name == "min": fmin(acc, x) else: fmax(acc, x)
    return finiteResult(acc, ctx)
  of "clamp":
    let x = getNum(ctx, kwm, pos, 0, "x", none(float))
    let lo = getNum(ctx, kwm, pos, 1, "lo", none(float))
    let hi = getNum(ctx, kwm, pos, 2, "hi", none(float))
    if lo > hi:
      raise newException(
        OpError,
        ctx & ": lo (" & rustFloat(lo) & ") must not be greater than hi (" &
          rustFloat(hi) & ")")
    return finiteResult(fmin(fmax(x, lo), hi), ctx)
  of "pow":
    let base = getNum(ctx, kwm, pos, 0, "base", none(float))
    let exp = getNum(ctx, kwm, pos, 1, "exp", none(float))
    return finiteResult(pow(base, exp), ctx)
  of "rand":
    let i = randArg(getNum(ctx, kwm, pos, 0, "i", none(float)), "i", ctx)
    let seed = randArg(getNum(ctx, kwm, pos, 1, "seed", some(0.0)), "seed", ctx)
    return numVal(seededRand(i, seed))
  of "bezier":
    let ctrlVal = orElse(orElse(getOpt(kwm, "points"), getOpt(kwm, "pts")), firstOpt(pos))
    if ctrlVal.isNone:
      raise newException(OpError, ctx & ": missing control points")
    let ctrl = ctrlVal.get.asVec3List(ctx)
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 1, ["segs", "segments"], some(24.0)), ctx)
    warnIfClamped(p.scene, "bezier", "segs", segs, 4, 128)
    var pts: seq[Vec3]
    try:
      pts = evalBezier3d(ctrl, segs)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    var outs: seq[Val] = @[]
    for pt in pts:
      outs.add listVal(@[numVal(pt.x), numVal(pt.y), numVal(pt.z)])
    return listVal(outs)
  of "nurbs", "bspline":
    let ctrlVal = orElse(orElse(getOpt(kwm, "points"), getOpt(kwm, "pts")), firstOpt(pos))
    if ctrlVal.isNone:
      raise newException(OpError, ctx & ": missing control points")
    let ctrl = ctrlVal.get.asVec3List(ctx)
    let degree = wholeCount(getNumAny(ctx, kwm, pos, 1, ["degree", "deg"], some(3.0)), ctx)
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 2, ["segs", "segments"], some(32.0)), ctx)
    warnIfClamped(p.scene, "nurbs", "segs", segs, 4, 128)
    var weights = none(seq[float])
    if kwm.hasKey("weights"):
      let wv = kwm["weights"]
      if wv.kind == vkList:
        var ws: seq[float] = @[]
        for it in wv.items:
          ws.add it.asNum(ctx)
        weights = some(ws)
      else:
        raise newException(OpError, ctx & ": weights must be list of numbers")
    var pts: seq[Vec3]
    try:
      pts = evalNurbs3d(ctrl, weights, degree, segs)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    var outs: seq[Val] = @[]
    for pt in pts:
      outs.add listVal(@[numVal(pt.x), numVal(pt.y), numVal(pt.z)])
    return listVal(outs)
  else:
    discard

  # Scene-wide and stateful calls
  case name
  of "checkpoint":
    let tagVal = orElse(orElse(firstOpt(pos), getOpt(kwm, "name")), getOpt(kwm, "tag"))
    if tagVal.isNone:
      raise newException(OpError, ctx & ": missing tag")
    p.scene.checkpoint(tagVal.get.asStr(ctx))
    return boolVal(true)
  of "rollback":
    let tagVal = orElse(orElse(firstOpt(pos), getOpt(kwm, "name")), getOpt(kwm, "tag"))
    if tagVal.isNone:
      raise newException(OpError, ctx & ": missing tag")
    let tag = tagVal.get.asStr(ctx)
    try:
      p.scene.rollback(tag)
    except SceneError as e:
      raise newException(SceneError, ctx & ": " & e.msg)
    p.vars.clear()
    for k, v in p.scene.scalars:
      p.vars[k] = numVal(v)
    return boolVal(true)
  of "units", "unit":
    let unitVal = orElse(orElse(firstOpt(pos), getOpt(kwm, "unit")), getOpt(kwm, "name"))
    if unitVal.isNone:
      raise newException(
        OpError, ctx & ": missing unit name (m, cm, mm, um, in, ft)")
    let unitName = unitVal.get.asStr(ctx)
    try:
      p.scene.unit = parseUnit(unitName)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    return boolVal(true)
  of "undo":
    try:
      p.scene.undo()
    except SceneError as e:
      raise newException(SceneError, ctx & ": " & e.msg)
    p.vars.clear()
    for k, v in p.scene.scalars:
      p.vars[k] = numVal(v)
    return boolVal(true)
  of "del", "remove":
    let targetVal = orElse(orElse(firstOpt(pos), getOpt(kwm, "name")), getOpt(kwm, "tag"))
    if targetVal.isNone:
      raise newException(OpError, ctx & ": missing part name")
    let target = targetVal.get.asStr(ctx)
    try:
      p.scene.removePart(target)
    except SceneError as e:
      raise newException(SceneError, ctx & ": " & e.msg)
    p.vars.del(target)
    return boolVal(true)
  else:
    discard

  # Bare scene-wide glTF defaults: pivot("base"), smooth(50), flat().
  if name in ["pivot", "smooth", "flat"] and
      not (pos.len > 0 and pos[0].kind == vkMesh):
    case name
    of "pivot":
      let v = orElse(firstOpt(pos), getOpt(kwm, "mode"))
      if v.isNone:
        raise newException(
          OpError, ctx & ": missing pivot mode (\"origin\", \"center\", \"base\")")
      if kwm.hasKey("at") or v.get.kind == vkList:
        raise newException(
          OpError,
          ctx & ": a point pivot applies to one part: `part | pivot((x, y, z))`")
      let modeStr = v.get.asStr(ctx)
      try:
        p.scene.exportSettings.pivot = parsePivot(modeStr)
      except DrawingbadgerError as e:
        raise newException(OpError, ctx & ": " & e.msg)
    of "smooth":
      if kwm.hasKey("weighted") or pos.len > 1:
        raise newException(
          OpError,
          ctx &
            ": the scene default takes only an angle; use `part | smooth(angle, weighted)` per part")
      var angle = DefaultSmoothAngleDeg
      let angleVal = orElse(getOpt(kwm, "angle"), firstOpt(pos))
      if angleVal.isSome:
        angle = angleVal.get.asNum(ctx)
      p.scene.exportSettings.smoothDeg = some(min(max(angle, 0.0), 180.0))
    else:
      p.scene.exportSettings.smoothDeg = some(0.0)
    return boolVal(true)

  if name == "group":
    let pathVal = orElse(orElse(firstOpt(pos), getOpt(kwm, "path")), getOpt(kwm, "name"))
    if pathVal.isNone:
      raise newException(
        OpError,
        ctx & ": missing group path (e.g. group(\"pavilion/drum\", [\"a\", \"b\"]))")
    let path = pathVal.get.asStr(ctx)
    let partsVal = orElse(orElse(getOpt(kwm, "parts"), getOpt(kwm, "children")), nthOpt(pos, 1))
    if partsVal.isNone:
      raise newException(OpError, ctx & ": missing parts list (e.g. [\"a\", \"b\"])")
    var count = 0
    let pv = partsVal.get
    if pv.kind == vkStr:
      try:
        p.scene.setPartGroup(pv.s, path)
      except SceneError as e:
        raise newException(SceneError, ctx & ": " & e.msg)
      inc count
    elif pv.kind == vkList:
      for it in pv.items:
        let pname = it.asStr(ctx)
        try:
          p.scene.setPartGroup(pname, path)
        except SceneError as e:
          raise newException(SceneError, ctx & ": " & e.msg)
        inc count
    else:
      raise newException(
        OpError,
        ctx & ": parts must be a part name string or list of part name strings")
    return numVal(float(count))

  if name in ["inst", "instance"]:
    let protoVal = orElse(orElse(orElse(getOpt(kwm, "part"), getOpt(kwm, "mesh")),
      getOpt(kwm, "proto")), firstOpt(pos))
    if protoVal.isNone:
      raise newException(OpError, ctx & ": missing prototype mesh")
    let proto = protoVal.get.asMesh(ctx)
    let atVal = orElse(orElse(getOpt(kwm, "at"), getOpt(kwm, "pos")), nthOpt(pos, 1))
    if atVal.isNone:
      raise newException(
        OpError, ctx & ": missing at=(x,y,z) or at=[(x,y,z), ...]")
    var positions: seq[Vec3] = @[]
    try:
      positions = @[atVal.get.asVec3(ctx)]
    except DrawingbadgerError:
      positions = atVal.get.asVec3List(ctx)
    let n = positions.len
    if n == 0:
      raise newException(OpError, ctx & ": at list must not be empty")
    var rots: seq[Vec3] = @[]
    let rotVal = orElse(orElse(getOpt(kwm, "rot"), getOpt(kwm, "rotate")), nthOpt(pos, 2))
    if rotVal.isSome:
      try:
        let v = rotVal.get.asVec3(ctx)
        for i in 0..<n:
          rots.add v
      except DrawingbadgerError:
        let list = rotVal.get.asVec3List(ctx)
        if list.len == 1:
          for i in 0..<n:
            rots.add list[0]
        elif list.len == n:
          rots = list
        else:
          raise newException(
            OpError,
            ctx & ": rot list length (" & $list.len & ") must match at length (" &
              $n & ")")
    else:
      for i in 0..<n:
        rots.add Vec3Zero
    var scales: seq[Vec3] = @[]
    let scaleVal = orElse(getOpt(kwm, "scale"), nthOpt(pos, 3))
    if scaleVal.isSome:
      var oneOk = true
      var one: Vec3
      try:
        one = parseScaleItem(scaleVal.get, ctx)
      except DrawingbadgerError:
        oneOk = false
      if oneOk:
        for i in 0..<n:
          scales.add one
      elif scaleVal.get.kind == vkList:
        var outVecs: seq[Vec3] = @[]
        for it in scaleVal.get.items:
          outVecs.add parseScaleItem(it, ctx)
        if outVecs.len == 1:
          for i in 0..<n:
            scales.add outVecs[0]
        elif outVecs.len == n:
          scales = outVecs
        else:
          raise newException(
            OpError,
            ctx & ": scale list length (" & $outVecs.len & ") must match at length (" &
              $n & ")")
      else:
        raise newException(OpError, ctx & ": invalid scale value")
    else:
      for i in 0..<n:
        scales.add vec3(1.0, 1.0, 1.0)
    var grp = none(string)
    let grpVal = orElse(getOpt(kwm, "group"), getOpt(kwm, "parent"))
    if grpVal.isSome:
      grp = some(grpVal.get.asStr(ctx))
    var defaultName = "inst"
    var firstName = none(string)
    if argNames.pos.len > 0:
      firstName = argNames.pos[0]
    if firstName.isSome:
      defaultName = firstName.get
    elif argNames.kw.hasKey("part"):
      defaultName = argNames.kw["part"]
    elif argNames.kw.hasKey("proto"):
      defaultName = argNames.kw["proto"]
    defaultName = defaultName.strip(chars = {'_'}, leading = true)
    if defaultName.len == 0:
      defaultName = "inst"
    var instName = defaultName
    if kwm.hasKey("name"):
      instName = kwm["name"].asStr(ctx)
    var transforms: seq[Trs] = @[]
    for i in 0..<n:
      transforms.add fromTranslationRotDegScale(positions[i], rots[i], scales[i])
    try:
      let added = p.scene.addInstances(instName, proto, transforms, grp)
      return numVal(float(added))
    except SceneError as e:
      raise newException(SceneError, p.mapSceneErr(ctx, e.msg))

  if name == "bim":
    if pos.len > 1:
      raise newException(
        OpError,
        ctx & ": takes at most 1 positional argument(s), got " & $pos.len)
    if kwm.len == 0 and pos.len == 0:
      raise newException(
        OpError,
        ctx & ": bim() requires at least one attribute (e.g. bim(ifc=\"IfcWall\"))")
    let attrs = bimAttrsFromKwargs(kwm, ctx)
    if pos.len == 0:
      raise newException(
        OpError,
        ctx &
          ": requires a part name as first argument (or use `mesh | bim(...)`)")
    elif pos[0].kind == vkStr:
      let target = pos[0].asStr(ctx)
      try:
        discard p.scene.getPart(target)
      except SceneError as e:
        raise newException(SceneError, ctx & ": " & e.msg)
      if attrs.len > 0:
        p.scene.setPartAttrs(target, attrs)
      return boolVal(true)
    elif pos[0].kind in {vkMesh, vkList}:
      # Functional mesh form: `bim(box(...), ifc=...)` -- defer to the
      # assigned part exactly like the pipe form.
      for k, v in attrs:
        p.pendingBim[k] = v
      return meshVal(p.meshOrUnion(pos[0], ctx))
    else:
      discard pos[0].asStr(ctx) # raises the expected-string error
      return boolVal(true)

  # Functional call equivalents of pipeline ops.
  if name in [
      "add", "union", "cut", "sub", "diff", "intersect", "bevel", "shell",
      "extrude", "inset", "subsurf", "subdiv", "move", "translate", "rot",
      "rotate", "scale", "align_z0", "align", "on", "place_on", "mirror",
      "pattern_linear", "pattern_radial", "array", "radial", "mat", "material",
      "color", "decimate", "lod", "smooth", "flat", "solidify", "deform",
      "unwrap", "uv", "vcolor", "bake_color", "remesh", "bisect", "pivot"]:
    if pos.len == 0:
      raise newException(
        OpError,
        ctx & ": requires target mesh as first argument (or use `mesh | " & name &
          "(...)`)")
    let first = pos[0]
    var rest: seq[Val] = @[]
    if pos.len > 1:
      rest = pos[1..^1]
    let wasList = first.kind == vkList
    let base = p.meshOrUnion(first, ctx)
    if wasList and rest.len == 0 and kwm.len == 0 and name in ["add", "union"]:
      return meshVal(base)
    return meshVal(p.applyPipeOp(base, name, rest, kwm, line))

  let opId = p.scene.nextOp()
  var mesh: PolyMesh
  case name
  of "box":
    let sx = getNumAny(ctx, kwm, pos, 0, ["sx", "x", "w", "width"], none(float))
    let sy = getNumAny(ctx, kwm, pos, 1, ["sy", "y", "d", "depth"], some(sx))
    let sz = getNumAny(ctx, kwm, pos, 2, ["sz", "z", "h", "height"], some(sy))
    if not sx.isFinite or not sy.isFinite or not sz.isFinite or
        sx <= 1e-9 or sy <= 1e-9 or sz <= 1e-9:
      raise newException(
        OpError,
        ctx & ": box requires positive dimensions (sx=" & rustFloat(sx) &
          ", sy=" & rustFloat(sy) & ", sz=" & rustFloat(sz) & ")")
    mesh = makeBox(sx, sy, sz, opId)
  of "cyl", "cylinder", "prism":
    let r = getNumAny(ctx, kwm, pos, 0, ["r", "radius"], none(float))
    let h = getNumAny(ctx, kwm, pos, 1, ["h", "height", "len", "length"], none(float))
    if not r.isFinite or not h.isFinite or r <= 1e-9 or h <= 1e-9:
      raise newException(
        OpError,
        ctx & ": cyl requires positive radius and height (r=" & rustFloat(r) &
          ", h=" & rustFloat(h) & ")")
    let segs = wholeCount(
      getNumAny(ctx, kwm, pos, 2, ["segs", "segments", "sides"], some(32.0)), ctx)
    warnIfClamped(p.scene, "cyl", "segs", segs, 3, 128)
    mesh = makeCylinder(r, h, segs, opId)
    orientAlongAxis(mesh, orElse(getOpt(kwm, "axis"), nthOpt(pos, 3)), ctx)
  of "cone", "frustum":
    let r0 = getNumAny(ctx, kwm, pos, 0, ["r0", "r_bot", "r_bottom"], none(float))
    let r1 = getNumAny(ctx, kwm, pos, 1, ["r1", "r_top"], none(float))
    let h = getNumAny(ctx, kwm, pos, 2, ["h", "height"], none(float))
    if not h.isFinite or h <= 1e-9 or not r0.isFinite or not r1.isFinite or
        r0 < 0.0 or r1 < 0.0 or max(r0, r1) <= 1e-9:
      raise newException(
        OpError,
        ctx & ": cone requires positive height and at least one positive radius (r0=" &
          rustFloat(r0) & ", r1=" & rustFloat(r1) & ", h=" & rustFloat(h) & ")")
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 3, ["segs", "segments"], some(32.0)), ctx)
    warnIfClamped(p.scene, "cone", "segs", segs, 3, 128)
    mesh = makeCone(r0, r1, h, segs, opId)
    orientAlongAxis(mesh, getOpt(kwm, "axis"), ctx)
  of "sphere":
    let r = getNumAny(ctx, kwm, pos, 0, ["r", "radius"], none(float))
    if not r.isFinite or r <= 1e-9:
      raise newException(
        OpError, ctx & ": sphere requires positive radius (r=" & rustFloat(r) & ")")
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 1, ["segs", "segments"], some(32.0)), ctx)
    warnIfClamped(p.scene, "sphere", "segs", segs, 4, 96)
    var rings = max(segs div 2, 12)
    if kwm.hasKey("rings"):
      let n0 = wholeCount(kwm["rings"].asNum(ctx), ctx)
      warnIfClamped(p.scene, "sphere", "rings", n0, 3, 48)
      rings = n0
    mesh = makeSphere(r, segs, rings, opId)
  of "torus":
    let maj = getNumAny(ctx, kwm, pos, 0, ["R", "major"], none(float))
    let mnr = getNumAny(ctx, kwm, pos, 1, ["r", "minor"], none(float))
    if not maj.isFinite or not mnr.isFinite or maj <= 1e-9 or mnr <= 1e-9:
      raise newException(
        OpError,
        ctx & ": torus requires positive major and minor radii (R=" &
          rustFloat(maj) & ", r=" & rustFloat(mnr) & ")")
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 2, ["segs", "segments"], some(32.0)), ctx)
    warnIfClamped(p.scene, "torus", "segs", segs, 3, 96)
    var rings = max(segs div 2, 12)
    if kwm.hasKey("rings"):
      let n0 = wholeCount(kwm["rings"].asNum(ctx), ctx)
      warnIfClamped(p.scene, "torus", "rings", n0, 3, 48)
      rings = n0
    mesh = makeTorus(maj, mnr, segs, rings, opId)
  of "revolve":
    let profVal = orElse(orElse(orElse(getOpt(kwm, "profile"), getOpt(kwm, "points")),
      getOpt(kwm, "pts")), firstOpt(pos))
    if profVal.isNone:
      raise newException(OpError, ctx & ": missing profile list")
    let prof = profVal.get.asVec2List(ctx)
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 1, ["segs", "segments"], some(32.0)), ctx)
    warnIfClamped(p.scene, "revolve", "segs", segs, 3, 128)
    try:
      mesh = makeRevolve(prof, segs, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "pipe", "hollow_cyl":
    let rOut = getNumAny(ctx, kwm, pos, 0, ["r_out", "ro", "outer", "r"], none(float))
    let rIn = getNumAny(ctx, kwm, pos, 1, ["r_in", "ri", "inner"], none(float))
    let h = getNumAny(ctx, kwm, pos, 2, ["h", "height", "len", "length"], none(float))
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 3, ["segs", "segments"], some(32.0)), ctx)
    warnIfClamped(p.scene, "pipe", "segs", segs, 3, 128)
    try:
      mesh = makePipe(rOut, rIn, h, segs, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    orientAlongAxis(mesh, orElse(getOpt(kwm, "axis"), nthOpt(pos, 4)), ctx)
  of "extrude2d":
    let ptsVal = orElse(orElse(orElse(getOpt(kwm, "points"), getOpt(kwm, "pts")),
      firstOpt(pos)), none(Val))
    if ptsVal.isNone:
      raise newException(OpError, ctx & ": missing points")
    let pts = ptsVal.get.asVec2List(ctx)
    let z0 = getNum(ctx, kwm, pos, 1, "z0", some(0.0))
    let z1 = getNum(ctx, kwm, pos, 2, "z1", some(1.0))
    if kwm.hasKey("holes"):
      var holes: seq[seq[(float, float)]] = @[]
      let holesV = kwm["holes"]
      if holesV.kind == vkList:
        for h in holesV.items:
          holes.add h.asVec2List(ctx)
      else:
        raise newException(OpError, ctx & ": holes must be list of 2D polygons")
      try:
        mesh = makeExtrude2dWithHoles(pts, holes, z0, z1, opId)
      except DrawingbadgerError as e:
        raise newException(OpError, ctx & ": " & e.msg)
    else:
      try:
        mesh = makeExtrude2d(pts, z0, z1, opId)
      except DrawingbadgerError as e:
        raise newException(OpError, ctx & ": " & e.msg)
  of "sweep":
    let profVal = orElse(getOpt(kwm, "profile"), firstOpt(pos))
    if profVal.isNone:
      raise newException(OpError, ctx & ": missing 2D profile")
    let prof = profVal.get.asVec2List(ctx)
    let pathVal = orElse(getOpt(kwm, "path"), nthOpt(pos, 1))
    if pathVal.isNone:
      raise newException(OpError, ctx & ": missing 3D path")
    let path = pathVal.get.asVec3List(ctx)
    let closed = getOpt(kwm, "closed").mapBool(ctx).get(false)
    let scaleEnd = orElse(getOpt(kwm, "scale_end"), getOpt(kwm, "taper")).mapNum(ctx).get(1.0)
    let twistDeg = orElse(getOpt(kwm, "twist"), getOpt(kwm, "twist_deg")).mapNum(ctx).get(0.0)
    try:
      if abs(scaleEnd - 1.0) > 1e-6 or abs(twistDeg) > 1e-6:
        mesh = makeSweepAdvanced(prof, path, scaleEnd, twistDeg, closed, opId)
      else:
        mesh = makeSweep(prof, path, closed, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "features", "facts":
    var val: Val
    var partName = none(string)
    if pos.len > 0:
      val = pos[0]
      if argNames.pos.len > 0:
        partName = argNames.pos[0]
    elif kwm.hasKey("part"):
      val = kwm["part"]
      if argNames.kw.hasKey("part"):
        partName = some(argNames.kw["part"])
    elif kwm.hasKey("p"):
      val = kwm["p"]
      if argNames.kw.hasKey("p"):
        partName = some(argNames.kw["p"])
    else:
      raise newException(OpError, ctx & ": missing part")
    if partName.isSome and p.scene.hasPart(partName.get):
      let m = p.scene.getPart(partName.get)
      let rep = extractFeatures(m)
      let count = rep.planes.len + rep.cylinders.len
      p.scene.pushNote(summary(rep, partName.get, p.scene.unit))
      return numVal(float(count))
    let m = val.asMesh(ctx)
    let rep = extractFeatures(m)
    let count = rep.planes.len + rep.cylinders.len
    p.scene.pushNote(summary(rep, partName.get("part"), p.scene.unit))
    return numVal(float(count))
  of "clearance":
    var ma: PolyMesh
    var aName = "a"
    if pos.len > 0:
      ma = pos[0].asMesh(ctx)
      if argNames.pos.len > 0 and argNames.pos[0].isSome:
        aName = argNames.pos[0].get
    elif kwm.hasKey("a"):
      ma = kwm["a"].asMesh(ctx)
      if argNames.kw.hasKey("a"):
        aName = argNames.kw["a"]
    else:
      raise newException(OpError, ctx & ": missing part a")
    var mb: PolyMesh
    var bName = "b"
    if pos.len > 1:
      mb = pos[1].asMesh(ctx)
      if argNames.pos.len > 1 and argNames.pos[1].isSome:
        bName = argNames.pos[1].get
    elif kwm.hasKey("b"):
      mb = kwm["b"].asMesh(ctx)
      if argNames.kw.hasKey("b"):
        bName = argNames.kw["b"]
    else:
      raise newException(OpError, ctx & ": missing part b")
    let rep = clearance(ma, mb)
    p.scene.pushNote(summary(rep, aName, bName))
    return numVal(rep.minDistance)
  of "section":
    var m: PolyMesh
    var partName = "part"
    if pos.len > 0:
      m = pos[0].asMesh(ctx)
      if argNames.pos.len > 0 and argNames.pos[0].isSome:
        partName = argNames.pos[0].get
    elif kwm.hasKey("part"):
      m = kwm["part"].asMesh(ctx)
      if argNames.kw.hasKey("part"):
        partName = argNames.kw["part"]
    elif kwm.hasKey("p"):
      m = kwm["p"].asMesh(ctx)
      if argNames.kw.hasKey("p"):
        partName = argNames.kw["p"]
    else:
      raise newException(OpError, ctx & ": missing part")
    let z = getNum(ctx, kwm, pos, 1, "z", some(0.0))
    let rep = sectionZ(m, z)
    p.scene.pushNote(summary(rep, partName))
    return numVal(rep.area)
  of "dims":
    var m: PolyMesh
    var partName = "part"
    var src = none(Val)
    if pos.len > 0:
      src = some(pos[0])
      if argNames.pos.len > 0 and argNames.pos[0].isSome:
        partName = argNames.pos[0].get
    elif kwm.hasKey("part"):
      src = some(kwm["part"])
      if argNames.kw.hasKey("part"):
        partName = argNames.kw["part"]
    elif kwm.hasKey("p"):
      src = some(kwm["p"])
      if argNames.kw.hasKey("p"):
        partName = argNames.kw["p"]
    if src.isNone:
      raise newException(OpError, ctx & ": missing part")
    if src.get.kind == vkStr:
      partName = src.get.s
      try:
        m = p.scene.getPart(src.get.s)
      except SceneError as e:
        raise newException(OpError, ctx & ": " & e.msg)
    else:
      m = src.get.asMesh(ctx)
    let sz = m.aabb().size
    p.scene.pushNote("dims(" & partName & "): size=[" &
      formatFloat(sz.x, ffDecimal, 3) & "," &
      formatFloat(sz.y, ffDecimal, 3) & "," &
      formatFloat(sz.z, ffDecimal, 3) & "]")
    return listVal(@[numVal(sz.x), numVal(sz.y), numVal(sz.z)])
  of "solve":
    var known: seq[string] = @[]
    for n in p.scene.partNames():
      known.add n
    for setName in p.scene.instances.keys:
      known.add setName
      for inst in p.scene.instances[setName]:
        known.add inst.name
    let pinned = strListFromOpt(getOpt(kwm, "pinned"), ctx)
    for pn in pinned:
      if pn notin known:
        raise newException(OpError, ctx & ": unknown pinned part '" & pn &
          "' (existing parts: " & known.join(", ") & ")")
    let onlyParts = strListFromOpt(getOpt(kwm, "parts"), ctx)
    for pn in onlyParts:
      if pn notin known:
        raise newException(OpError, ctx & ": unknown part '" & pn &
          "' (existing parts: " & known.join(", ") & ")")
    var sopts = defaultSolveOptions()
    sopts.pinned = pinned
    let clearanceVal = getOpt(kwm, "clearance").mapNum(ctx).get(0.0)
    if not clearanceVal.isFinite or clearanceVal < 0.0:
      raise newException(OpError, ctx & ": clearance must be a non-negative number")
    sopts.clearance = clearanceVal
    let maxIterVal = orElse(
      getOpt(kwm, "max_iter"), getOpt(kwm, "max_iterations")).mapNum(ctx)
    if maxIterVal.isSome:
      if maxIterVal.get < 0.0 or not maxIterVal.get.isFinite:
        raise newException(OpError, ctx & ": max_iter must be a non-negative number")
      sopts.maxIterations = int(maxIterVal.get)
    sopts.seatGaps = getOpt(kwm, "seat").mapBool(ctx).get(false)
    sopts.ignorePairs = pairListFromOpt(getOpt(kwm, "ignore_pairs"), ctx)
    if kwm.hasKey("tolerance"):
      let tol = kwm["tolerance"].asNum(ctx)
      if not tol.isFinite or tol <= 0.0:
        raise newException(OpError, ctx & ": tolerance must be a positive number")
      sopts.contactTolerance = some(tol)
    let srep = p.scene.solveSceneCollisions(sopts, onlyParts)
    p.scene.pushNote(assembly.summary(srep))
    return boolVal(srep.converged)
  of "fuse":
    var fuseNames: seq[string] = @[]
    if pos.len > 0:
      fuseNames = strListFromVal(pos[0], ctx)
    elif kwm.hasKey("parts"):
      fuseNames = strListFromVal(kwm["parts"], ctx)
    var fopts = defaultFuseOptions()
    if kwm.hasKey("tolerance"):
      let tol = kwm["tolerance"].asNum(ctx)
      if not tol.isFinite or tol <= 0.0:
        raise newException(OpError, ctx & ": tolerance must be a positive number")
      fopts.contactTolerance = some(tol)
    let minArea = getOpt(kwm, "min_area").mapNum(ctx).get(0.0)
    if not minArea.isFinite or minArea < 0.0:
      raise newException(OpError, ctx & ": min_area must be a non-negative number")
    fopts.minContactArea = minArea
    let fuseResultName = getOpt(kwm, "name").mapStr(ctx)
    var frep: FuseReport
    try:
      frep = p.scene.fuseSceneParts(fuseNames, fopts, fuseResultName)
    except SceneError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    p.scene.pushNote(assembly.summary(frep))
    return numVal(float(frep.components.len))
  of "load", "import":
    let pathVal = orElse(orElse(getOpt(kwm, "path"), getOpt(kwm, "file")), firstOpt(pos))
    if pathVal.isNone:
      raise newException(OpError, ctx & ": missing path/asset string")
    let pathOrKey = pathVal.get.asStr(ctx)
    let yup = orElse(getOpt(kwm, "yup"), nthOpt(pos, 1)).mapBool(ctx)
    try:
      mesh = p.scene.loadAssetMeshWithOpts(pathOrKey, yup)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "load_scene", "load_solid":
    let pathVal = orElse(getOpt(kwm, "path"), firstOpt(pos))
    if pathVal.isNone:
      raise newException(OpError, ctx & ": missing GLB path or asset")
    let path = pathVal.get.asStr(ctx)
    let yup = orElse(getOpt(kwm, "yup"), nthOpt(pos, 1)).mapBool(ctx)
    var glbParts: seq[(string, PolyMesh)]
    try:
      glbParts = p.scene.loadGlbParts(path, yup)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    if name == "load_solid":
      try:
        mesh = unionGlbParts(glbParts)
      except DrawingbadgerError as e:
        raise newException(OpError, ctx & ": " & e.msg)
    else:
      let tx = p.scene.beginTransaction()
      for item in glbParts:
        try:
          discard p.scene.setPart(item[0], item[1])
        except SceneError as e:
          p.scene.abortTransaction(tx)
          raise newException(SceneError, p.mapSceneErr(ctx, e.msg))
        p.vars.del(item[0])
      return boolVal(true)
  of "arc_tube":
    let center = orElse(orElse(getOpt(kwm, "center"), getOpt(kwm, "at")),
      firstOpt(pos)).mapVec3(ctx).get(Vec3Zero)
    let rx = getNumAny(ctx, kwm, pos, 1, ["rx", "r_x"], none(float))
    let rz = getNumAny(ctx, kwm, pos, 2, ["rz", "r_z"], some(rx))
    let startDeg = getNumAny(ctx, kwm, pos, 3, ["start", "start_deg", "a0"], some(-90.0))
    let endDeg = getNumAny(ctx, kwm, pos, 4, ["end", "end_deg", "a1"], some(90.0))
    let r = getNumAny(ctx, kwm, pos, 5, ["r", "tube_r", "radius"], some(0.08))
    let segs = wholeCount(
      getNumAny(ctx, kwm, pos, 6, ["segs", "segments", "arc_segs"], some(16.0)), ctx)
    warnIfClamped(p.scene, "arc_tube", "segs", segs, 4, 128)
    try:
      mesh = makeArcTube(center, rx, rz, startDeg, endDeg, r, segs, 12, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "tube":
    let ptsVal = orElse(orElse(getOpt(kwm, "points"), getOpt(kwm, "pts")), firstOpt(pos))
    if ptsVal.isNone:
      raise newException(OpError, ctx & ": missing points")
    let pts = ptsVal.get.asVec3List(ctx)
    let r = getNumAny(ctx, kwm, pos, 1, ["r", "radius"], some(0.08))
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 2, ["segs", "segments"], some(12.0)), ctx)
    warnIfClamped(p.scene, "tube", "segs", segs, 6, 64)
    var closed = false
    if kwm.hasKey("closed"):
      closed = kwm["closed"].asBool(ctx)
    try:
      mesh = makeTube(pts, r, segs, closed, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "loft":
    let secsVal = orElse(orElse(orElse(getOpt(kwm, "sections"), getOpt(kwm, "profiles")),
      firstOpt(pos)), none(Val))
    if secsVal.isNone:
      raise newException(OpError, ctx & ": missing sections [(z, [(x,y),...]), ...]")
    var sections: seq[(float, seq[(float, float)])] = @[]
    if secsVal.get.kind == vkList:
      for it in secsVal.get.items:
        if it.kind == vkList and it.items.len == 2:
          let z = it.items[0].asNum(ctx)
          let poly = it.items[1].asVec2List(ctx)
          sections.add (z, poly)
        else:
          raise newException(OpError, ctx & ": each loft section must be (z, [(x,y), ...])")
    else:
      raise newException(OpError, ctx & ": sections must be a list")
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 1, ["segs", "segments"], some(24.0)), ctx)
    let thickness = getNumAny(ctx, kwm, pos, 2, ["thickness", "t", "wall"], some(0.0))
    let align = getOpt(kwm, "align").mapBool(ctx).get(true)
    warnIfClamped(p.scene, "loft", "segs", segs, 8, 128)
    try:
      mesh = makeLoftExt(sections, segs, thickness, align, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "sheet":
    let rowsVal = orElse(orElse(orElse(orElse(getOpt(kwm, "rows"), getOpt(kwm, "grid")),
      getOpt(kwm, "points")), getOpt(kwm, "pts")), firstOpt(pos))
    if rowsVal.isNone:
      raise newException(
        OpError, ctx & ": missing 3D point grid [[(x,y,z),...], ...]")
    var grid: seq[seq[Vec3]] = @[]
    if rowsVal.get.kind == vkList:
      for rv in rowsVal.get.items:
        grid.add rv.asVec3List(ctx)
    else:
      raise newException(OpError, ctx & ": rows must be a list of 3D point lists")
    let thickness = getNumAny(ctx, kwm, pos, 1, ["thickness", "t", "wall"], some(0.02))
    let wrapU = orElse(orElse(orElse(getOpt(kwm, "wrap_u"), getOpt(kwm, "closed")),
      nthOpt(pos, 2)), none(Val)).mapBool(ctx).get(false)
    try:
      mesh = makeSheet(grid, thickness, wrapU, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "thread", "helix":
    let rMin = getNumAny(ctx, kwm, pos, 0, ["r_minor", "r_min", "r_in", "r0", "r"], none(float))
    let rMaj = getNumAny(ctx, kwm, pos, 1, ["r_major", "r_maj", "r_out", "r1"], some(rMin * 1.15))
    let pitch = getNumAny(ctx, kwm, pos, 2, ["pitch", "p"], some(rMin * 0.3))
    let turns = getNumAny(ctx, kwm, pos, 3, ["turns", "n"], some(4.0))
    let segs = wholeCount(getNumAny(ctx, kwm, pos, 4, ["segs", "segments"], some(28.0)), ctx)
    warnIfClamped(p.scene, "thread", "segs", segs, 12, 96)
    if turns.isFinite and turns * float(ThreadRingsPerPitch) > float(ThreadMaxRings):
      let per = float(ThreadMaxRings) / turns
      p.scene.pushWarning(
        "thread: turns=" & rustFloat(turns) & " exceeds full resolution (" &
          $(ThreadMaxRings div ThreadRingsPerPitch) & " turns); only " &
          formatFloat(per, ffDecimal, 1) &
          " rings per pitch, the profile is under-sampled: stack shorter thread() segments")
    try:
      mesh = makeThread(rMin, rMaj, pitch, turns, segs, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "gear":
    let teeth = wholeCount(getNumAny(ctx, kwm, pos, 0, ["teeth", "z", "n"], none(float)), ctx)
    let module = getNumAny(ctx, kwm, pos, 1, ["module", "m"], some(1.0))
    let h = getNumAny(ctx, kwm, pos, 2, ["h", "height"], some(1.0))
    let pa = getNumAny(ctx, kwm, pos, 3, ["pressure_angle", "pa"], some(20.0))
    let bore = getNumAny(ctx, kwm, pos, 4, ["bore", "bore_r"], some(0.0))
    try:
      mesh = makeGear(teeth, module, h, pa, bore, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "text3d", "text":
    let txtVal = orElse(getOpt(kwm, "text"), firstOpt(pos))
    if txtVal.isNone:
      raise newException(OpError, ctx & ": missing text string")
    let txt = txtVal.get.asStr(ctx)
    let h = getNumAny(ctx, kwm, pos, 1, ["size", "h", "height"], some(0.5))
    let d = getNumAny(ctx, kwm, pos, 2, ["depth", "d", "t"], some(0.1))
    try:
      mesh = makeText3d(txt, h, d, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  else:
    var known: seq[string] = @[]
    for k in CallNames:
      known.add k
    for k in PipeOpNames:
      known.add k
    raise newException(
      OpError,
      ctx & ": unknown function '" & name & "'" & unknownNameHint(name, known))

  # Optional placement kwargs common to all primitives: rot=, at=, z0=
  if kwm.hasKey("rot") or kwm.hasKey("rotate"):
    let rot = orElse(getOpt(kwm, "rot"), getOpt(kwm, "rotate")).get
    let rv = rot.asVec3(ctx)
    mesh.rotateDeg(rv.x, rv.y, rv.z)
  if name != "arc_tube":
    let atOpt = orElse(getOpt(kwm, "at"), getOpt(kwm, "center"))
    if atOpt.isSome:
      let pts = atOpt.get.asVec3List(ctx)
      if pts.len > MaxBatchPoints:
        raise newException(
          OpError,
          ctx & ": at=[...] count " & $pts.len & " exceeds limit (" &
            $MaxBatchPoints & ")")
      if pts.len == 1:
        mesh.translate(pts[0])
      elif pts.len > 1:
        let base = mesh
        let baseBb = base.aabb()
        var combined = newPolyMesh()
        var instBbs: seq[Aabb] = @[]
        for pt in pts:
          var inst = base
          inst.translate(pt)
          let ibb =
            if baseBb.isValid:
              Aabb(min: baseBb.min + pt, max: baseBb.max + pt)
            else:
              inst.aabb()
          if combined.faces.len == 0:
            combined = inst
          elif anyOverlaps(instBbs, ibb):
            combined = booleanOp(combined, inst, boUnion, none(string), opId)
          else:
            combined.appendMesh(inst)
          if p.scene.maxFacesPerPart > 0 and
              combined.faces.len > p.scene.maxFacesPerPart:
            raise newException(
              OpError,
              ctx & ": at=[...] exceeded face limit (" & $combined.faces.len &
                " > " & $p.scene.maxFacesPerPart & ")")
          instBbs.add ibb
        mesh = combined
  if name != "extrude2d":
    if kwm.hasKey("z0"):
      let z0 = kwm["z0"].asNum(ctx)
      let bb = mesh.aabb()
      if bb.isValid:
        mesh.translate(vec3(0.0, 0.0, z0 - bb.min.z))
  meshVal(mesh)
# ---------------------------------------------------------------------------
# Pipe op application
# ---------------------------------------------------------------------------

proc applyBooleanOp(
    p: Parser, mesh: PolyMesh, opName: string, pos: seq[Val],
    kw: Table[string, Val], line: int): PolyMesh =
  let ctx = "line " & $line & ": | " & opName & "()"
  if allowedPipeKwargs(opName).isSome:
    checkAllowedKwargs(kw, allowedPipeKwargs(opName).get, ctx)
  checkPositionalCount(
    pos.len, maxPipePositional(opName), allowedPipeKwargs(opName), ctx)
  let opId = p.scene.nextOp()
  var kind: BoolOp
  case opName
  of "add", "union": kind = boUnion
  of "intersect": kind = boIntersect
  else: kind = boDifference
  let operand = orElse(firstOpt(pos), getOpt(kw, "other"))
  if operand.isNone:
    raise newException(OpError, ctx & ": missing operand")
  var others: seq[PolyMesh] = @[]
  if operand.get.kind == vkList:
    others = meshList(operand.get.items, ctx)
  else:
    others = @[operand.get.asMesh(ctx)]
  if kind == boIntersect and others.len > 1:
    let first = others[0]
    let u = booleanBatch(first, others[1..^1], boUnion, none(string), opId)
    others = @[u]
  var placements: seq[Vec3] = @[]
  if kw.hasKey("at"):
    placements = kw["at"].asVec3List(ctx)
    if placements.len > MaxBatchPoints:
      raise newException(
        OpError,
        ctx & ": at=[...] count " & $placements.len & " exceeds limit (" &
          $MaxBatchPoints & ")")
  else:
    placements = @[Vec3Zero]
  if placements.len * others.len > MaxBatchPoints:
    raise newException(
      OpError,
      ctx & ": " & $others.len & " tools x " & $placements.len &
        " placements exceeds limit (" & $MaxBatchPoints & ")")
  if placements.len * others.len > 1:
    var tools: seq[PolyMesh] = @[]
    for pl in placements:
      for o in others:
        var inst = o
        if pl.lenSq > 1e-12:
          inst.translate(pl)
        tools.add inst
    return booleanBatch(mesh, tools, kind, none(string), opId)
  if placements.len > 0 and others.len > 0:
    var inst = others.pop()
    let pl = placements[0]
    if pl.lenSq > 1e-12:
      inst.translate(pl)
    return booleanOp(mesh, inst, kind, none(string), opId)
  mesh

proc applyPipeOpInner(
    p: Parser, meshIn: PolyMesh, opName: string, pos: seq[Val],
    kw: Table[string, Val], line: int): PolyMesh =
  var mesh = meshIn
  let ctx = "line " & $line & ": | " & opName & "()"
  if allowedPipeKwargs(opName).isSome:
    checkAllowedKwargs(kw, allowedPipeKwargs(opName).get, ctx)
  checkPositionalCount(
    pos.len, maxPipePositional(opName), allowedPipeKwargs(opName), ctx)
  let opId = p.scene.nextOp()
  result = case opName
  of "bevel":
    let selVal = orElse(getOpt(kw, "edges"), firstOpt(pos))
    if selVal.isNone:
      raise newException(OpError, ctx & ": missing edges selector")
    let selS = selVal.get.asStr(ctx)
    var sel: EdgeSelector
    try:
      sel = parseEdgeSelector(selS)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    let widthVal = orElse(orElse(orElse(orElse(getOpt(kw, "w"), getOpt(kw, "width")),
      getOpt(kw, "r")), getOpt(kw, "radius")), nthOpt(pos, 1))
    if widthVal.isNone:
      raise newException(OpError, ctx & ": missing width")
    let w = widthVal.get.asNum(ctx)
    var segsNum = 1.0
    let segsVal = orElse(orElse(getOpt(kw, "segs"), getOpt(kw, "segments")), nthOpt(pos, 2))
    if segsVal.isSome:
      segsNum = segsVal.get.asNum(ctx)
    let segs = wholeCount(segsNum, ctx)
    let (outMesh, warn) = bevelEdgesWithWarning(mesh, sel, w, segs, opId)
    if warn.isSome:
      p.scene.pushWarning(warn.get)
    outMesh
  of "shell":
    let tVal = orElse(orElse(orElse(getOpt(kw, "t"), getOpt(kw, "thickness")),
      getOpt(kw, "wall")), firstOpt(pos))
    if tVal.isNone:
      raise newException(OpError, ctx & ": missing thickness")
    let t = tVal.get.asNum(ctx)
    let openTop = orElse(getOpt(kw, "open_top"), nthOpt(pos, 1)).mapBool(ctx).get(true)
    try:
      shellSolid(mesh, t, openTop, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "extrude":
    let selVal = orElse(getOpt(kw, "faces"), firstOpt(pos))
    if selVal.isNone:
      raise newException(OpError, ctx & ": missing faces selector")
    var sel: FaceSelector
    let selStr = selVal.get.asStr(ctx)
    try:
      sel = parseFaceSelector(selStr)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    let distVal = orElse(orElse(getOpt(kw, "dist"), getOpt(kw, "d")), nthOpt(pos, 1))
    if distVal.isNone:
      raise newException(OpError, ctx & ": missing dist")
    let dist = distVal.get.asNum(ctx)
    try:
      extrudeFaces(mesh, sel, dist, none(Vec3), opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "inset":
    let selVal = orElse(getOpt(kw, "faces"), firstOpt(pos))
    if selVal.isNone:
      raise newException(OpError, ctx & ": missing faces selector")
    var sel: FaceSelector
    let selStr = selVal.get.asStr(ctx)
    try:
      sel = parseFaceSelector(selStr)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    let amtVal = orElse(orElse(getOpt(kw, "amt"), getOpt(kw, "amount")), nthOpt(pos, 1))
    if amtVal.isNone:
      raise newException(OpError, ctx & ": missing amount")
    let amt = amtVal.get.asNum(ctx)
    let depth = orElse(getOpt(kw, "depth"), nthOpt(pos, 2)).mapNum(ctx).get(0.0)
    try:
      insetFaces(mesh, sel, amt, depth, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "subsurf", "subdiv":
    var lvNum = 1.0
    let lvVal = orElse(orElse(orElse(getOpt(kw, "levels"), getOpt(kw, "level")),
      getOpt(kw, "n")), firstOpt(pos))
    if lvVal.isSome:
      lvNum = lvVal.get.asNum(ctx)
    let lv = wholeCount(lvNum, ctx)
    warnIfClamped(p.scene, "subsurf", "levels", lv, 0, 4)
    let creaseVal = orElse(getOpt(kw, "crease"), nthOpt(pos, 1))
    var creaseDeg = none(float)
    if creaseVal.isSome:
      let cv = creaseVal.get
      case cv.kind
      of vkBool:
        creaseDeg = if cv.b: some(55.0) else: none(float)
      of vkNum:
        if not cv.num.isFinite:
          raise newException(
            OpError,
            ctx & ": invalid crease value (expected bool or finite angle in degrees)")
        creaseDeg = if cv.num > 0.0: some(cv.num) else: none(float)
      else:
        raise newException(
          OpError,
          ctx & ": invalid crease value (expected bool or finite angle in degrees)")
    let effLv = min(lv, 4)
    if p.scene.maxFacesPerPart > 0 and effLv > 0:
      var corners = 0
      for f in mesh.faces:
        corners += f.verts.len
      var mult = 1'u64
      for k in 0..<(effLv - 1):
        mult = if mult > high(uint64) div 4'u64: high(uint64) else: mult * 4'u64
      var est = uint64(corners)
      if mult > 0 and est > high(uint64) div mult:
        est = high(uint64)
      else:
        est *= mult
      if est > uint64(p.scene.maxFacesPerPart):
        raise newException(
          OpError,
          ctx & ": subsurf(" & $lv & ") would produce ~" & $est &
            " faces, exceeding max_faces_per_part (" & $p.scene.maxFacesPerPart & ")")
    try:
      subsurfCatmullClarkCreased(mesh, lv, creaseDeg, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "move", "translate":
    var v: Vec3
    if pos.len == 1:
      v = pos[0].asVec3(ctx)
    else:
      v = vec3(
        nthOpt(pos, 0).mapNum(ctx).get(0.0),
        nthOpt(pos, 1).mapNum(ctx).get(0.0),
        nthOpt(pos, 2).mapNum(ctx).get(0.0))
    mesh.translate(v)
    mesh
  of "rot", "rotate":
    let rx = nthOpt(pos, 0).mapNum(ctx).get(0.0)
    let ry = nthOpt(pos, 1).mapNum(ctx).get(0.0)
    let rz = nthOpt(pos, 2).mapNum(ctx).get(0.0)
    mesh.rotateDeg(rx, ry, rz)
    mesh
  of "scale":
    if pos.len == 0:
      raise newException(OpError, ctx & ": missing scale")
    let sx = pos[0].asNum(ctx)
    let sy = nthOpt(pos, 1).mapNum(ctx).get(sx)
    let sz = nthOpt(pos, 2).mapNum(ctx).get(sy)
    if not sx.isFinite or not sy.isFinite or not sz.isFinite or
        abs(sx) <= 1e-9 or abs(sy) <= 1e-9 or abs(sz) <= 1e-9:
      raise newException(
        OpError,
        ctx & ": scale requires non-zero finite axes (sx=" & rustFloat(sx) &
          ", sy=" & rustFloat(sy) & ", sz=" & rustFloat(sz) & ")")
    mesh.scale(vec3(sx, sy, sz))
    mesh
  of "align_z0":
    let z = nthOpt(pos, 0).mapNum(ctx).get(0.0)
    let bb = mesh.aabb()
    if bb.isValid:
      mesh.translate(vec3(0.0, 0.0, z - bb.min.z))
    mesh
  of "align":
    let axVal = orElse(getOpt(kw, "axis"), firstOpt(pos))
    if axVal.isNone:
      raise newException(OpError, ctx & ": missing axis")
    let axStr = axVal.get.asStr(ctx)
    if axStr.len == 0:
      raise newException(OpError, ctx & ": invalid axis '' (use x, y, z)")
    let ax = axStr[0]
    let mode = orElse(getOpt(kw, "mode"), nthOpt(pos, 1)).mapStr(ctx).get("min")
    let val = orElse(orElse(getOpt(kw, "val"), getOpt(kw, "to")),
      nthOpt(pos, 2)).mapNum(ctx).get(0.0)
    try:
      alignMesh(mesh, ax, mode, val)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    mesh
  of "on", "place_on":
    let baseVal = orElse(firstOpt(pos), getOpt(kw, "base"))
    if baseVal.isNone:
      raise newException(OpError, ctx & ": missing base part")
    let base = baseVal.get.asMesh(ctx)
    let gap = orElse(getOpt(kw, "gap"), nthOpt(pos, 1)).mapNum(ctx).get(0.0)
    placeOnMesh(mesh, base, gap)
    mesh
  of "mat", "material":
    var mname = "mat"
    let nameVal = orElse(getOpt(kw, "name"), firstOpt(pos))
    if nameVal.isSome:
      mname = nameVal.get.asStr(ctx)
    var rgba: array[4, float32]
    let colorVal = orElse(getOpt(kw, "color"), nthOpt(pos, 1))
    if colorVal.isSome:
      rgba = colorVal.get.asRgba(ctx)
    else:
      rgba = [0.78'f32, 0.80'f32, 0.84'f32, 1.0'f32]
    let metallic = float32(orElse(orElse(getOpt(kw, "metallic"), getOpt(kw, "m")),
      nthOpt(pos, 2)).mapNum(ctx).get(0.0))
    let roughness = float32(orElse(orElse(getOpt(kw, "roughness"), getOpt(kw, "r")),
      nthOpt(pos, 3)).mapNum(ctx).get(0.5))
    let alphaVal = orElse(orElse(orElse(getOpt(kw, "alpha"), getOpt(kw, "opacity")),
      getOpt(kw, "a")), nthOpt(pos, 4))
    if alphaVal.isSome:
      rgba[3] = float32(alphaVal.get.asNum(ctx))
    rgba = [
      min(max(rgba[0], 0.0'f32), 1.0'f32),
      min(max(rgba[1], 0.0'f32), 1.0'f32),
      min(max(rgba[2], 0.0'f32), 1.0'f32),
      min(max(rgba[3], 0.0'f32), 1.0'f32),
    ]
    var emissive: array[3, float32] = [0.0'f32, 0.0'f32, 0.0'f32]
    if kw.hasKey("emissive"):
      let v = kw["emissive"].asVec3(ctx)
      emissive = [
        min(max(float32(v.x), 0.0'f32), 1.0'f32),
        min(max(float32(v.y), 0.0'f32), 1.0'f32),
        min(max(float32(v.z), 0.0'f32), 1.0'f32),
      ]
    var emissiveStrength = 1.0'f32
    if kw.hasKey("emissive_strength"):
      emissiveStrength = float32(kw["emissive_strength"].asNum(ctx))
    var transmission = 0.0'f32
    if kw.hasKey("transmission"):
      transmission = float32(kw["transmission"].asNum(ctx))
    var ior = 1.5'f32
    if kw.hasKey("ior"):
      ior = float32(kw["ior"].asNum(ctx))
    var doubleSided = false
    if kw.hasKey("double_sided"):
      doubleSided = kw["double_sided"].asBool(ctx)
    var tagFilter = none(string)
    let tagVal = orElse(getOpt(kw, "faces"), getOpt(kw, "tag"))
    if tagVal.isSome:
      tagFilter = some(tagVal.get.asStr(ctx))
    let mat = material(
      mname, rgba, min(max(metallic, 0.0'f32), 1.0'f32),
      min(max(roughness, 0.0'f32), 1.0'f32), emissive, max(emissiveStrength, 0.0'f32),
      min(max(transmission, 0.0'f32), 1.0'f32), min(max(ior, 1.0'f32), 3.0'f32),
      doubleSided)
    mesh.assignMaterial(mat, tagFilter)
    mesh
  of "color":
    var rgba: array[4, float32]
    if pos.len == 1:
      rgba = pos[0].asRgba(ctx)
    else:
      if pos.len < 1:
        raise newException(OpError, ctx & ": missing r")
      let r = float32(pos[0].asNum(ctx))
      if pos.len < 2:
        raise newException(OpError, ctx & ": missing g")
      let g = float32(pos[1].asNum(ctx))
      if pos.len < 3:
        raise newException(OpError, ctx & ": missing b")
      let b = float32(pos[2].asNum(ctx))
      let a = float32(nthOpt(pos, 3).mapNum(ctx).get(1.0))
      rgba = [r, g, b, a]
    let alphaVal = orElse(orElse(getOpt(kw, "alpha"), getOpt(kw, "opacity")),
      getOpt(kw, "a"))
    if alphaVal.isSome:
      rgba[3] = float32(alphaVal.get.asNum(ctx))
    rgba = [
      min(max(rgba[0], 0.0'f32), 1.0'f32),
      min(max(rgba[1], 0.0'f32), 1.0'f32),
      min(max(rgba[2], 0.0'f32), 1.0'f32),
      min(max(rgba[3], 0.0'f32), 1.0'f32),
    ]
    var tagFilter = none(string)
    let tagVal = orElse(getOpt(kw, "faces"), getOpt(kw, "tag"))
    if tagVal.isSome:
      tagFilter = some(tagVal.get.asStr(ctx))
    let name =
      if rgba[3] < 1.0'f32 - 1e-4'f32:
        "rgba_" & formatFloat(float(rgba[0]), ffDecimal, 2) & "_" &
          formatFloat(float(rgba[1]), ffDecimal, 2) & "_" &
          formatFloat(float(rgba[2]), ffDecimal, 2) & "_" &
          formatFloat(float(rgba[3]), ffDecimal, 2)
      else:
        "rgb_" & formatFloat(float(rgba[0]), ffDecimal, 2) & "_" &
          formatFloat(float(rgba[1]), ffDecimal, 2) & "_" &
          formatFloat(float(rgba[2]), ffDecimal, 2)
    mesh.assignMaterial(material(name, rgba, 0.0'f32, 0.5'f32), tagFilter)
    mesh
  of "mirror":
    let axVal = orElse(firstOpt(pos), getOpt(kw, "axis"))
    if axVal.isNone:
      raise newException(OpError, ctx & ": missing axis")
    let axStr = axVal.get.asStr(ctx)
    if axStr.len == 0:
      raise newException(OpError, ctx & ": invalid axis '' (use x, y, z)")
    let u = orElse(getOpt(kw, "union"), nthOpt(pos, 1)).mapBool(ctx).get(true)
    try:
      mirrorMesh(mesh, axStr[0], u, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "pattern_linear", "array":
    let cntVal = orElse(orElse(getOpt(kw, "count"), getOpt(kw, "n")), firstOpt(pos))
    if cntVal.isNone:
      raise newException(OpError, ctx & ": missing count")
    let cnt = wholeCount(cntVal.get.asNum(ctx), ctx)
    let stepVal = orElse(getOpt(kw, "step"), nthOpt(pos, 1))
    if stepVal.isNone:
      raise newException(OpError, ctx & ": missing step (dx,dy,dz)")
    let step = stepVal.get.asVec3(ctx)
    let u = orElse(getOpt(kw, "union"), nthOpt(pos, 2)).mapBool(ctx).get(true)
    try:
      arrayLinearBounded(mesh, cnt, step, u, p.scene.maxFacesPerPart, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "pattern_radial", "radial":
    let cntVal = orElse(orElse(getOpt(kw, "count"), getOpt(kw, "n")), firstOpt(pos))
    if cntVal.isNone:
      raise newException(OpError, ctx & ": missing count")
    let cnt = wholeCount(cntVal.get.asNum(ctx), ctx)
    var posR = none(Val)
    var posU = none(Val)
    if pos.len > 1:
      if pos[1].kind == vkBool:
        posU = some(pos[1])
      else:
        posR = some(pos[1])
        if pos.len > 2:
          posU = some(pos[2])
    let radius = orElse(orElse(getOpt(kw, "r"), getOpt(kw, "radius")),
      posR).mapNum(ctx).get(0.0)
    let axis = axisLetter(getOpt(kw, "axis"), ctx)
    let u = orElse(getOpt(kw, "union"), posU).mapBool(ctx).get(true)
    try:
      arrayRadialExBounded(
        mesh, cnt, radius, axis, u, p.scene.maxFacesPerPart, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "decimate", "lod":
    let ratio = orElse(getOpt(kw, "ratio"), firstOpt(pos)).mapNum(ctx).get(0.5)
    var targetFaces = none(int)
    let targetVal = orElse(getOpt(kw, "faces"), getOpt(kw, "target_faces")).mapNum(ctx)
    if targetVal.isSome:
      targetFaces = some(int(max(targetVal.get, 4.0)))
    try:
      decimateMesh(mesh, ratio, targetFaces, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "smooth":
    let angle = orElse(getOpt(kw, "angle"), firstOpt(pos)).mapNum(ctx).get(35.0)
    let weighted = orElse(getOpt(kw, "weighted"), nthOpt(pos, 1)).mapBool(ctx).get(true)
    mesh.smoothAngleDeg = some(min(max(angle, 0.0), 180.0))
    mesh.weightedNormals = weighted
    mesh
  of "flat":
    mesh.smoothAngleDeg = none(float)
    mesh.weightedNormals = false
    mesh
  of "pivot":
    let vVal = orElse(orElse(getOpt(kw, "at"), getOpt(kw, "mode")), firstOpt(pos))
    if vVal.isNone:
      raise newException(
        OpError,
        ctx & ": missing pivot (\"origin\", \"center\", \"base\" or (x, y, z))")
    if vVal.get.kind == vkList:
      let pt = vVal.get.asVec3(ctx)
      mesh.pivot = some(Pivot(kind: pkPoint, point: [pt.x, pt.y, pt.z]))
    else:
      let modeStr = vVal.get.asStr(ctx)
      try:
        mesh.pivot = some(parsePivot(modeStr))
      except DrawingbadgerError as e:
        raise newException(OpError, ctx & ": " & e.msg)
    mesh
  of "solidify":
    let tVal = orElse(orElse(getOpt(kw, "t"), getOpt(kw, "thickness")), firstOpt(pos))
    if tVal.isNone:
      raise newException(OpError, ctx & ": missing thickness")
    let t = tVal.get.asNum(ctx)
    let openTop = orElse(getOpt(kw, "open_top"), nthOpt(pos, 2)).mapBool(ctx).get(false)
    let offset = orElse(getOpt(kw, "offset"), nthOpt(pos, 1)).mapNum(ctx).get(-1.0)
    try:
      mesh = solidifyMesh(mesh, t, offset, openTop, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    mesh
  of "deform":
    let modeVal = orElse(getOpt(kw, "mode"), firstOpt(pos))
    if modeVal.isNone:
      raise newException(
        OpError, ctx & ": missing deform mode (bend|twist|taper|curve|lattice)")
    let mode = modeVal.get.asStr(ctx)
    let lowerMode = mode.toLowerAscii()
    var slots: seq[string] = @[]
    case lowerMode
    of "curve": slots = @["mode", "path", "axis"]
    of "lattice": slots = @["mode", "corners"]
    of "bend", "twist": slots = @["mode", "axis", "angle"]
    of "taper": slots = @["mode", "axis", "factor"]
    else: discard
    if slots.len > 0:
      checkPositionalSlots(pos.len, slots, kw, ctx)
    case lowerMode
    of "curve":
      let pathVal = orElse(getOpt(kw, "path"), nthOpt(pos, 1))
      if pathVal.isNone:
        raise newException(
          OpError, ctx & ": deform('curve') missing path=[(x,y,z),...]")
      let path = pathVal.get.asVec3List(ctx)
      let axis = axisLetter(orElse(getOpt(kw, "axis"), nthOpt(pos, 2)), ctx)
      try:
        mesh = deformCurve(mesh, path, axis, opId)
      except DrawingbadgerError as e:
        raise newException(OpError, ctx & ": " & e.msg)
    of "lattice":
      let cornersVal = orElse(getOpt(kw, "corners"), nthOpt(pos, 1))
      if cornersVal.isNone:
        raise newException(
          OpError, ctx & ": deform('lattice') missing 8 corner points")
      let pts = cornersVal.get.asVec3List(ctx)
      if pts.len != 8:
        raise newException(
          OpError,
          ctx & ": deform('lattice') requires exactly 8 corner points, got " &
            $pts.len)
      var corners: array[8, Vec3]
      for i in 0..<8:
        corners[i] = pts[i]
      try:
        mesh = deformLattice(mesh, corners, opId)
      except DrawingbadgerError as e:
        raise newException(OpError, ctx & ": " & e.msg)
    else:
      # bend/twist/taper and every other mode: the kernel checks the axis
      # first and reports unknown modes itself (lowercased).
      let axis = axisLetter(orElse(getOpt(kw, "axis"), nthOpt(pos, 1)), ctx)
      let angle = orElse(getOpt(kw, "angle"), nthOpt(pos, 2)).mapNum(ctx).get(45.0)
      let factor = orElse(getOpt(kw, "factor"), nthOpt(pos, 2)).mapNum(ctx).get(0.5)
      let subdivs = wholeCount(getOpt(kw, "subdivs").mapNum(ctx).get(0.0), ctx)
      try:
        mesh = deformSimple(mesh, mode, axis, angle, factor, subdivs, opId)
      except DrawingbadgerError as e:
        raise newException(OpError, ctx & ": " & e.msg)
    mesh
  of "unwrap", "uv":
    let angle = orElse(getOpt(kw, "angle"), firstOpt(pos)).mapNum(ctx).get(45.0)
    let margin = float32(orElse(getOpt(kw, "margin"), nthOpt(pos, 1)).mapNum(ctx).get(0.01))
    try:
      let stats = unwrapLscm(mesh, angle, margin)
      p.scene.pushNote(
        "uv: charts=" & $stats.charts & " util=" &
          formatFloat(stats.utilization * 100.0, ffDecimal, 1) & "% stretch=" &
          formatFloat(stats.meanStretch, ffDecimal, 3) & " inv=" & $stats.invertedTris)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    mesh
  of "vcolor", "bake_color":
    var params = defaultVColorParams()
    let colorVal = orElse(getOpt(kw, "color"), firstOpt(pos))
    if colorVal.isSome:
      params.color = some(colorVal.get.asRgba(ctx))
    let lowVal = getOpt(kw, "low")
    let highVal = getOpt(kw, "high")
    if lowVal.isSome:
      params.low = some(lowVal.get.asRgba(ctx))
    if highVal.isSome:
      params.high = some(highVal.get.asRgba(ctx))
    if params.low.isSome != params.high.isSome:
      raise newException(
        OpError, ctx & ": gradient requires both low= and high= colors")
    if kw.hasKey("axis"):
      let s = kw["axis"].asStr(ctx)
      params.axis =
        case s.toLowerAscii()
        of "x": 0
        of "y": 1
        of "z": 2
        else:
          raise newException(
            OpError, ctx & ": axis must be x, y, or z (got '" & s & "')")
    if kw.hasKey("sun"):
      params.sun = some(kw["sun"].asVec3(ctx))
    if kw.hasKey("shadow"):
      params.shadow = some(kw["shadow"].asRgba(ctx))
    if kw.hasKey("ambient"):
      params.ambient = float32(kw["ambient"].asNum(ctx))
    if kw.hasKey("steps"):
      params.steps = uint32(wholeCount(kw["steps"].asNum(ctx), ctx))
    if kw.hasKey("ao"):
      params.ao = float32(kw["ao"].asNum(ctx))
    if kw.hasKey("faces"):
      let selStr = kw["faces"].asStr(ctx)
      try:
        params.selector = some(parseFaceSelector(selStr))
      except DrawingbadgerError as e:
        raise newException(OpError, ctx & ": " & e.msg)
    if kw.hasKey("multiply"):
      params.multiply = kw["multiply"].asBool(ctx)
    try:
      opVcolor(mesh, params)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
  of "remesh":
    let vs = orElse(orElse(getOpt(kw, "voxel_size"), getOpt(kw, "size")),
      firstOpt(pos)).mapNum(ctx).get(0.0)
    try:
      mesh = remeshVoxel(mesh, vs, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    mesh
  of "bisect":
    let nrm = orElse(getOpt(kw, "normal"), firstOpt(pos)).mapVec3(ctx).get(Vec3Z)
    let offset = orElse(getOpt(kw, "offset"), nthOpt(pos, 1)).mapNum(ctx).get(0.0)
    let clearInner = orElse(getOpt(kw, "clear_inner"), nthOpt(pos, 2)).mapBool(ctx).get(false)
    try:
      mesh = bisectMesh(mesh, nrm, offset, clearInner, opId)
    except DrawingbadgerError as e:
      raise newException(OpError, ctx & ": " & e.msg)
    mesh
  of "bim":
    if kw.len == 0 and pos.len == 0:
      raise newException(
        OpError,
        ctx & ": bim() requires at least one attribute (e.g. bim(ifc=\"IfcWall\"))")
    let attrs = bimAttrsFromKwargs(kw, ctx)
    if pos.len > 0:
      let target = pos[0].asStr(ctx)
      try:
        discard p.scene.getPart(target)
      except SceneError as e:
        raise newException(SceneError, ctx & ": " & e.msg)
      if attrs.len > 0:
        p.scene.setPartAttrs(target, attrs)
    else:
      # No explicit target: defer like `group` -- applyPipeOpInner runs
      # before the assignment creates the part, so parseStmt applies the
      # pending attrs to the assigned (or bare head) part.
      for k, v in attrs:
        p.pendingBim[k] = v
    mesh
  of "group":
    let pathVal = orElse(orElse(getOpt(kw, "path"), getOpt(kw, "name")), firstOpt(pos))
    if pathVal.isNone:
      raise newException(
        OpError,
        ctx & ": missing group path (e.g. | group(\"pavilion/drum\"))")
    p.pendingGroup = some(pathVal.get.asStr(ctx))
    mesh
  else:
    raise newException(
      OpError,
      ctx & ": unknown pipeline op '" & opName & "'" &
        unknownNameHint(opName, PipeOpNames))

proc applyPipeOp(
    p: Parser, mesh: PolyMesh, opName: string, posArgs: seq[Val],
    kw: Table[string, Val], line: int): PolyMesh =
  try:
    if isBooleanOp(opName):
      p.applyBooleanOp(mesh, opName, posArgs, kw, line)
    else:
      p.applyPipeOpInner(mesh, opName, posArgs, kw, line)
  except DrawingbadgerError as e:
    let hinted = attachTopicUsageHint(opName, e.msg)
    if hinted == e.msg:
      raise
    raise newException(OpError, hinted)

# ---------------------------------------------------------------------------
# Entry points
# ---------------------------------------------------------------------------

proc syncVarsToScalars(p: Parser) =
  p.vars.clear()
  for k, v in p.scene.scalars:
    p.vars[k] = numVal(v)

## Evaluate a Drawingbadger-Pipe script against an existing scene.
proc evalPipe*(scene: LangScene, src: string) =
  let toks = tokenize(src)
  let p = newParser(toks, scene)
  for k, v in scene.scalars:
    p.vars[k] = numVal(v)
  try:
    p.run()
  except DrawingbadgerError:
    if p.invariantErr.isSome:
      raise newException(SceneError, p.invariantErr.get)
    raise

proc evalCompact(scene: LangScene, src: string)

## Evaluate a script in the chosen dialect inside one transaction: commits on
## success, restores the whole pre-eval scene on any error.
proc evalScriptWithUnit*(
    scene: LangScene, dialect: Dialect, src: string, unit: Option[Unit]) =
  let tx = scene.beginTransaction()
  try:
    if unit.isSome:
      scene.unit = unit.get
    discard scene.takeNotes()
    discard scene.takeWarnings()
    case dialect
    of dkPipe: evalPipe(scene, src)
    of dkCompact: evalCompact(scene, src)
    scene.commitTransaction(tx)
  except CatchableError as e:
    scene.abortTransaction(tx)
    # The reference wraps compact invariant failures in a typed error whose
    # display nests the whole compact message (empty context and part).
    if dialect == dkCompact and e of DrawingbadgerError and
        e.msg.contains("invariant violation on '"):
      raise newException(
        SceneError,
        ": invariant violation on '': " & e.msg & " (auto-rolled back)")
    raise

## Evaluate a script in the chosen dialect against a scene.
proc evalScript*(scene: LangScene, dialect: Dialect, src: string) =
  evalScriptWithUnit(scene, dialect, src, none(Unit))

## True when an error string came from a strict manifold/invariant violation
## (CLIs exit with the documented code 3 for these).
proc isInvariantViolationErr*(err: string): bool =
  err.contains("invariant violation on '")

# ---------------------------------------------------------------------------
# Convenience evaluator (the CLI entry point)
# ---------------------------------------------------------------------------

type
  ## Result of `evaluate`: the final scene plus the pre-eval invariants that
  ## `observationJson` diffs against.
  Evaluator* = object
    scene*: LangScene
    unit*: Unit
    prev: Option[OrderedTable[string, MeshInvariants]]

## Named parts of the evaluated scene, in modification order.
proc parts*(ev: Evaluator): OrderedTable[string, PolyMesh] =
  result = initOrderedTable[string, PolyMesh]()
  for name, entry in ev.scene.parts:
    result[name] = entry.mesh

## Last-modified part name, if any.
proc lastPart*(ev: Evaluator): Option[string] =
  ev.scene.lastPartName()

## Parse and evaluate a Drawingbadger-Pipe script in a fresh scene.
proc evaluate*(script: string, unit: Unit = DefaultUnit): Evaluator =
  let sc = newLangScene()
  result.scene = sc
  result.unit = unit
  result.prev = some(sc.invariantsMap())
  evalScriptWithUnit(sc, dkPipe, script, some(unit))

## Structured observation in the reference JSON shape.
proc observationJson*(ev: Evaluator, elapsedMs: float): JsonNode =
  ev.scene.observe(elapsedMs, ev.prev).toJson()

## Human-readable observation.
proc observationText*(ev: Evaluator, elapsedMs: float): string =
  ev.scene.observe(elapsedMs, ev.prev).text

# ---------------------------------------------------------------------------
# Drawingbadger-DSL (compact positional notation)
# ---------------------------------------------------------------------------

## Rust's `v as usize` saturating cast.
proc rustUsize(v: float): int =
  if v != v: 0
  elif v <= 0.0: 0
  elif v >= float(high(int)): high(int)
  else: int(v)

## Rust `f64::from_str` grammar: optional sign, then `inf`/`infinity`/`nan`
## (case-insensitive) or a decimal float. Nim's `parseFloat` also accepts
## underscores, so the shape is validated first.
proc rustParseF64(s: string): Option[float] =
  var body = s
  var neg = false
  if body.startsWith("+"):
    body = body[1..^1]
  elif body.startsWith("-"):
    neg = true
    body = body[1..^1]
  case body.toLowerAscii()
  of "inf", "infinity":
    return some(if neg: NegInf else: Inf)
  of "nan":
    return some(NaN)
  else:
    discard
  var i = 0
  var digits = 0
  while i < body.len and body[i] in {'0'..'9'}:
    inc i
    inc digits
  if i < body.len and body[i] == '.':
    inc i
    while i < body.len and body[i] in {'0'..'9'}:
      inc i
      inc digits
  if digits == 0:
    return none(float)
  if i < body.len and body[i] in {'e', 'E'}:
    inc i
    if i < body.len and body[i] in {'+', '-'}:
      inc i
    var expDigits = 0
    while i < body.len and body[i] in {'0'..'9'}:
      inc i
      inc expDigits
    if expDigits == 0:
      return none(float)
  if i != body.len:
    return none(float)
  try:
    result = some(parseFloat(s))
  except ValueError:
    result = none(float)

proc compactParseF(s: string, line: int): float =
  let finite = proc(v: float): float =
    if v.isFinite: v
    else:
      raise newException(
        ParseError, "line " & $line & ": non-finite number '" & s & "'")
  let whole = rustParseF64(s)
  if whole.isSome:
    return finite(whole.get)
  let slash = s.find('/')
  if slash >= 0:
    let x = rustParseF64(s[0..<slash])
    let y = rustParseF64(s[slash + 1..^1])
    if x.isSome and y.isSome:
      return finite(finite(x.get) / finite(y.get))
  let star = s.find('*')
  if star >= 0:
    let x = rustParseF64(s[0..<star])
    let y = rustParseF64(s[star + 1..^1])
    if x.isSome and y.isSome:
      return finite(finite(x.get) * finite(y.get))
  raise newException(ParseError, "line " & $line & ": expected number, got '" & s & "'")

proc compactParsePair(s: string, line: int): (float, float) =
  let comma = s.find(',')
  if comma < 0:
    raise newException(
      ParseError, "line " & $line & ": expected 'r,z' pair, got '" & s & "'")
  (compactParseF(s[0..<comma], line), compactParseF(s[comma + 1..^1], line))

proc compactParseTriple(s: string, line: int): Vec3 =
  let parts = s.split(',')
  if parts.len != 3:
    raise newException(
      ParseError, "line " & $line & ": expected 'x,y,z' triple, got '" & s & "'")
  vec3(
    compactParseF(parts[0], line), compactParseF(parts[1], line),
    compactParseF(parts[2], line))

proc isOptKw(tok: string): bool =
  tok in ["@", "z0", "ax", "rot"]

proc parseAxisTok(tok: string): Option[char] =
  case tok
  of "x": some('x')
  of "y": some('y')
  of "z": some('z')
  of "X": some('X')
  of "Y": some('Y')
  of "Z": some('Z')
  else: none(char)

proc isAxisTok(tok: string): bool =
  parseAxisTok(tok).isSome

proc isPrimKw(tok: string): bool =
  tok in ["box", "cyl", "cone", "sph", "sphere", "tor", "torus", "rev", "arc",
    "tube", "ext2"]

## Parse a primitive expression at `tokens[idx]`, returning
## `(mesh, next_idx, multi_at placements)`.
proc parseCompactPrim(
    scene: LangScene, tokens: seq[string], idxIn: int,
    line: int): tuple[mesh: PolyMesh, next: int, placements: seq[Vec3]] =
  var idx = idxIn
  if idx >= tokens.len:
    raise newException(ParseError, "line " & $line & ": expected primitive")
  let kind = tokens[idx]
  inc idx
  let opId = scene.nextOp()
  var axis = 'z'
  var mesh: PolyMesh
  case kind
  of "box":
    if idx + 3 > tokens.len:
      raise newException(ParseError, "line " & $line & ": box requires sx sy sz")
    let sx = compactParseF(tokens[idx], line)
    let sy = compactParseF(tokens[idx + 1], line)
    let sz = compactParseF(tokens[idx + 2], line)
    idx += 3
    if not sx.isFinite or not sy.isFinite or not sz.isFinite or
        sx <= 1e-9 or sy <= 1e-9 or sz <= 1e-9:
      raise newException(
        ParseError,
        "line " & $line & ": box requires positive dimensions (sx=" &
          rustFloat(sx) & ", sy=" & rustFloat(sy) & ", sz=" & rustFloat(sz) & ")")
    mesh = makeBox(sx, sy, sz, opId)
  of "cyl":
    if idx + 2 > tokens.len:
      raise newException(
        ParseError, "line " & $line & ": cyl requires r h [segs] [ax]")
    let r = compactParseF(tokens[idx], line)
    let h = compactParseF(tokens[idx + 1], line)
    idx += 2
    if not r.isFinite or not h.isFinite or r <= 1e-9 or h <= 1e-9:
      raise newException(
        ParseError,
        "line " & $line & ": cyl requires positive radius and height (r=" &
          rustFloat(r) & ", h=" & rustFloat(h) & ")")
    var segs = 32
    if idx < tokens.len and not isOptKw(tokens[idx]) and not isAxisTok(tokens[idx]):
      segs = rustUsize(compactParseF(tokens[idx], line))
      inc idx
    if idx < tokens.len and isAxisTok(tokens[idx]):
      axis = tokens[idx][0]
      inc idx
    mesh = makeCylinder(r, h, segs, opId)
  of "cone":
    if idx + 3 > tokens.len:
      raise newException(
        ParseError, "line " & $line & ": cone requires r0 r1 h [segs] [ax]")
    let r0 = compactParseF(tokens[idx], line)
    let r1 = compactParseF(tokens[idx + 1], line)
    let h = compactParseF(tokens[idx + 2], line)
    idx += 3
    if not h.isFinite or h <= 1e-9 or not r0.isFinite or not r1.isFinite or
        r0 < 0.0 or r1 < 0.0 or max(r0, r1) <= 1e-9:
      raise newException(
        ParseError,
        "line " & $line &
          ": cone requires positive height and at least one positive radius")
    var segs = 32
    if idx < tokens.len and not isOptKw(tokens[idx]) and not isAxisTok(tokens[idx]):
      segs = rustUsize(compactParseF(tokens[idx], line))
      inc idx
    if idx < tokens.len and isAxisTok(tokens[idx]):
      axis = tokens[idx][0]
      inc idx
    mesh = makeCone(r0, r1, h, segs, opId)
  of "sph", "sphere":
    if idx >= tokens.len:
      raise newException(ParseError, "line " & $line & ": sph requires r")
    let r = compactParseF(tokens[idx], line)
    inc idx
    if not r.isFinite or r <= 1e-9:
      raise newException(
        ParseError,
        "line " & $line & ": sphere requires positive radius (r=" &
          rustFloat(r) & ")")
    var segs = 32
    if idx < tokens.len and not isOptKw(tokens[idx]):
      segs = rustUsize(compactParseF(tokens[idx], line))
      inc idx
    mesh = makeSphere(r, segs, max(segs div 2, 12), opId)
  of "tor", "torus":
    if idx + 2 > tokens.len:
      raise newException(ParseError, "line " & $line & ": tor requires R r")
    let maj = compactParseF(tokens[idx], line)
    let mnr = compactParseF(tokens[idx + 1], line)
    idx += 2
    if not maj.isFinite or not mnr.isFinite or maj <= 1e-9 or mnr <= 1e-9:
      raise newException(
        ParseError,
        "line " & $line & ": torus requires positive major and minor radii")
    mesh = makeTorus(maj, mnr, 32, 16, opId)
  of "rev":
    if idx + 3 > tokens.len:
      raise newException(
        ParseError, "line " & $line & ": rev requires segs r0,z0 r1,z1 ...")
    let segs = rustUsize(compactParseF(tokens[idx], line))
    inc idx
    var prof: seq[(float, float)] = @[]
    while idx < tokens.len and not isOptKw(tokens[idx]):
      prof.add compactParsePair(tokens[idx], line)
      inc idx
    try:
      mesh = makeRevolve(prof, segs, opId)
    except DrawingbadgerError as e:
      raise newException(ParseError, "line " & $line & ": " & e.msg)
  of "arc":
    if idx + 8 > tokens.len:
      raise newException(
        ParseError, "line " & $line & ": arc requires cx cy cz rx rz a0 a1 r [segs]")
    let c = vec3(
      compactParseF(tokens[idx], line), compactParseF(tokens[idx + 1], line),
      compactParseF(tokens[idx + 2], line))
    let rx = compactParseF(tokens[idx + 3], line)
    let rz = compactParseF(tokens[idx + 4], line)
    let a0 = compactParseF(tokens[idx + 5], line)
    let a1 = compactParseF(tokens[idx + 6], line)
    let r = compactParseF(tokens[idx + 7], line)
    idx += 8
    var segs = 16
    if idx < tokens.len and not isOptKw(tokens[idx]):
      segs = rustUsize(compactParseF(tokens[idx], line))
      inc idx
    try:
      mesh = makeArcTube(c, rx, rz, a0, a1, r, segs, 12, opId)
    except DrawingbadgerError as e:
      raise newException(ParseError, "line " & $line & ": " & e.msg)
  of "tube":
    if idx + 3 > tokens.len:
      raise newException(
        ParseError, "line " & $line & ": tube requires r x0,y0,z0 x1,y1,z1 ...")
    let r = compactParseF(tokens[idx], line)
    inc idx
    var pts: seq[Vec3] = @[]
    while idx < tokens.len and not isOptKw(tokens[idx]):
      pts.add compactParseTriple(tokens[idx], line)
      inc idx
    try:
      mesh = makeTube(pts, r, 12, false, opId)
    except DrawingbadgerError as e:
      raise newException(ParseError, "line " & $line & ": " & e.msg)
  of "ext2":
    if idx + 5 > tokens.len:
      raise newException(
        ParseError,
        "line " & $line & ": ext2 requires z0 z1 x0,y0 x1,y1 x2,y2 ...")
    let z0 = compactParseF(tokens[idx], line)
    let z1 = compactParseF(tokens[idx + 1], line)
    idx += 2
    var pts: seq[(float, float)] = @[]
    while idx < tokens.len and not isOptKw(tokens[idx]):
      pts.add compactParsePair(tokens[idx], line)
      inc idx
    try:
      mesh = makeExtrude2d(pts, z0, z1, opId)
    except DrawingbadgerError as e:
      raise newException(ParseError, "line " & $line & ": " & e.msg)
  else:
    raise newException(
      ParseError, "line " & $line & ": unknown primitive '" & kind & "'")

  var placements: seq[Vec3] = @[]
  var z0Opt = none(float)
  var rotOpt = none(Vec3)
  while idx < tokens.len:
    case tokens[idx]
    of "ax":
      inc idx
      if idx >= tokens.len:
        raise newException(ParseError, "line " & $line & ": ax requires x|y|z")
      let a = parseAxisTok(tokens[idx])
      if a.isNone:
        raise newException(
          ParseError,
          "line " & $line & ": ax: invalid axis '" & tokens[idx] &
            "' (usage: ax x|y|z)")
      axis = a.get
      inc idx
    of "rot":
      if idx + 4 > tokens.len:
        raise newException(ParseError, "line " & $line & ": rot requires rx ry rz")
      rotOpt = some(vec3(
        compactParseF(tokens[idx + 1], line),
        compactParseF(tokens[idx + 2], line),
        compactParseF(tokens[idx + 3], line)))
      idx += 4
    of "z0":
      if idx + 2 > tokens.len:
        raise newException(ParseError, "line " & $line & ": z0 requires value")
      z0Opt = some(compactParseF(tokens[idx + 1], line))
      idx += 2
    of "@":
      inc idx
      var rest = ""
      if idx < tokens.len:
        rest = tokens[idx..^1].join(" ")
      idx = tokens.len
      for group in rest.split(','):
        let g = group.splitWhitespace()
        if g.len == 0:
          continue
        if g.len != 3:
          raise newException(
            ParseError,
            "line " & $line & ": '@' placement expects 'x y z', got '" & group & "'")
        placements.add vec3(
          compactParseF(g[0], line), compactParseF(g[1], line),
          compactParseF(g[2], line))
    else:
      raise newException(
        ParseError,
        "line " & $line & ": unexpected trailing token '" & tokens[idx] & "'")

  case axis.toLowerAscii()
  of 'x': mesh.rotateDeg(0.0, 90.0, 0.0)
  of 'y': mesh.rotateDeg(90.0, 0.0, 0.0)
  else: discard
  if rotOpt.isSome:
    let r = rotOpt.get
    mesh.rotateDeg(r.x, r.y, r.z)
  if z0Opt.isSome:
    let bb = mesh.aabb()
    if bb.isValid:
      mesh.translate(vec3(0.0, 0.0, z0Opt.get - bb.min.z))
  if placements.len == 0:
    placements.add Vec3Zero
  (mesh: mesh, next: idx, placements: placements)

## Evaluate a Drawingbadger-DSL (compact) script against an existing scene.
proc evalCompact(scene: LangScene, src: string) =
  var stmts = 0
  let allLines: seq[string] = src.splitLines()
  for li, rawLine in allLines:
    let line = li + 1
    let stripped = rawLine.split('#')[0].strip()
    if stripped.len == 0:
      continue
    inc stmts
    if scene.maxStatements > 0 and stmts > scene.maxStatements:
      raise newException(
        ParseError,
        "script exceeds maximum statement limit (" & $scene.maxStatements & ")")
    let normalized = stripped.replace(" ,", ",").replace(", ", " , ")
    let tokens = normalized.splitWhitespace()
    if tokens.len == 0:
      continue
    let cmd = tokens[0]
    scene.currentStmtLine = line
    scene.currentOpText = some(cmd)
    var fixedArity = none((int, string))
    case cmd
    of "bev": fixedArity = some((5, "bev ID edge_sel w [segs]"))
    of "shl": fixedArity = some((4, "shl ID t [open|closed]"))
    of "ext": fixedArity = some((4, "ext ID face_sel d"))
    of "ins": fixedArity = some((5, "ins ID face_sel a [d]"))
    of "subdiv": fixedArity = some((3, "subdiv ID n"))
    of "mov": fixedArity = some((5, "mov ID dx dy dz"))
    of "rot": fixedArity = some((5, "rot ID rx ry rz"))
    of "scl": fixedArity = some((5, "scl ID sx sy sz"))
    of "z0": fixedArity = some((3, "z0 ID z"))
    of "mir": fixedArity = some((3, "mir ID x|y|z"))
    of "del": fixedArity = some((2, "del ID"))
    of "ckpt": fixedArity = some((2, "ckpt ID"))
    of "rb": fixedArity = some((2, "rb ID"))
    of "undo": fixedArity = some((1, "undo"))
    of "units": fixedArity = some((2, "units m|cm|mm|um|in|ft"))
    else: discard
    if fixedArity.isSome and tokens.len > fixedArity.get[0]:
      raise newException(
        ParseError,
        "line " & $line & ": " & cmd & ": unexpected trailing token '" &
          tokens[fixedArity.get[0]] & "' (usage: " & fixedArity.get[1] & ")")
    if cmd == "shl" and tokens.len > 3 and tokens[3] notin ["open", "closed"]:
      raise newException(
        ParseError,
        "line " & $line & ": shl: expected open or closed, got '" & tokens[3] &
          "' (usage: shl ID t [open|closed])")
    if cmd == "mir" and tokens.len > 2 and tokens[2] notin ["x", "y", "z"]:
      raise newException(
        ParseError,
        "line " & $line & ": mir: invalid axis '" & tokens[2] &
          "' (usage: mir ID x|y|z)")
    if cmd in ["bev", "subdiv"]:
      let idx = if cmd == "subdiv": 2 else: 4
      let what = if cmd == "subdiv": "n" else: "segs"
      if idx < tokens.len:
        let v = compactParseF(tokens[idx], line)
        if not (v >= 0.0 and v <= 1024.0 and v.fractOf() == 0.0):
          raise newException(
            ParseError,
            "line " & $line & ": " & cmd & ": " & what &
              " must be a whole number >= 0 (got " & tokens[idx] & ")")
    case cmd
    of "new":
      if tokens.len < 3:
        raise newException(ParseError, "line " & $line & ": new requires ID prim...")
      let id = tokens[1]
      var (mesh, _, placements) = parseCompactPrim(scene, tokens, 2, line)
      if placements[0].lenSq > 1e-12:
        mesh.translate(placements[0])
      try:
        discard scene.setPart(id, mesh)
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "add", "sub", "int":
      if tokens.len < 3:
        raise newException(
          ParseError, "line " & $line & ": " & cmd & " requires TARGET (PART | prim...)")
      let target = tokens[1]
      let opKind =
        case cmd
        of "add": boUnion
        of "sub": boDifference
        else: boIntersect
      if isPrimKw(tokens[2]):
        let (primMesh, _, placements) = parseCompactPrim(scene, tokens, 2, line)
        var cur: PolyMesh
        try:
          cur = scene.getPart(target)
        except SceneError as e:
          raise newException(SceneError, "line " & $line & ": " & e.msg)
        for pl in placements:
          var inst = primMesh
          if pl.lenSq > 1e-12:
            inst.translate(pl)
          let opId = scene.nextOp()
          cur = booleanOp(cur, inst, opKind, none(string), opId)
        try:
          discard scene.setPart(target, cur)
        except SceneError as e:
          raise newException(SceneError, "line " & $line & ": " & e.msg)
      else:
        let other = tokens[2]
        try:
          let a = scene.getPart(target)
          let b = scene.getPart(other)
          let opId = scene.nextOp()
          let res = booleanOp(a, b, opKind, some(other), opId)
          discard scene.setPart(target, res)
          # `Scene::boolean_parts` drops only the part entry; groups,
          # instances and consumed marks for `other` stay as they were.
          if target != other:
            scene.parts.del(other)
        except SceneError as e:
          raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "bev":
      if tokens.len < 4:
        raise newException(
          ParseError, "line " & $line & ": bev requires ID edge_sel width [segs]")
      var sel: EdgeSelector
      try:
        sel = parseEdgeSelector(tokens[2])
      except DrawingbadgerError as e:
        raise newException(ParseError, "line " & $line & ": " & e.msg)
      let w = compactParseF(tokens[3], line)
      let segs = if tokens.len > 4: rustUsize(compactParseF(tokens[4], line)) else: 1
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      let (res, warn) = bevelEdgesWithWarning(m, sel, w, segs, scene.nextOp())
      if warn.isSome:
        scene.pushWarning(warn.get)
      try:
        discard scene.setPart(tokens[1], res)
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "shl":
      if tokens.len < 3:
        raise newException(
          ParseError, "line " & $line & ": shl requires ID thickness [open|closed]")
      let t = compactParseF(tokens[2], line)
      let openTop = if tokens.len > 3: tokens[3] != "closed" else: true
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      try:
        discard scene.setPart(tokens[1], shellSolid(m, t, openTop, scene.nextOp()))
      except DrawingbadgerError as e:
        raise newException(DrawingbadgerError, "line " & $line & ": " & e.msg)
    of "ext":
      if tokens.len < 4:
        raise newException(
          ParseError, "line " & $line & ": ext requires ID face_sel dist")
      var sel: FaceSelector
      try:
        sel = parseFaceSelector(tokens[2])
      except DrawingbadgerError as e:
        raise newException(ParseError, "line " & $line & ": " & e.msg)
      let dist = compactParseF(tokens[3], line)
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      try:
        discard scene.setPart(
          tokens[1], extrudeFaces(m, sel, dist, none(Vec3), scene.nextOp()))
      except DrawingbadgerError as e:
        raise newException(DrawingbadgerError, "line " & $line & ": " & e.msg)
    of "ins":
      if tokens.len < 4:
        raise newException(
          ParseError, "line " & $line & ": ins requires ID face_sel amt [depth]")
      var sel: FaceSelector
      try:
        sel = parseFaceSelector(tokens[2])
      except DrawingbadgerError as e:
        raise newException(ParseError, "line " & $line & ": " & e.msg)
      let amt = compactParseF(tokens[3], line)
      let depth = if tokens.len > 4: compactParseF(tokens[4], line) else: 0.0
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      try:
        discard scene.setPart(
          tokens[1], insetFaces(m, sel, amt, depth, scene.nextOp()))
      except DrawingbadgerError as e:
        raise newException(DrawingbadgerError, "line " & $line & ": " & e.msg)
    of "subdiv":
      if tokens.len < 3:
        raise newException(ParseError, "line " & $line & ": subdiv requires ID levels")
      let lv = rustUsize(compactParseF(tokens[2], line))
      warnIfClamped(scene, "subsurf", "levels", lv, 0, 4)
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      try:
        discard scene.setPart(
          tokens[1], subsurfCatmullClark(m, lv, scene.nextOp()))
      except DrawingbadgerError as e:
        raise newException(DrawingbadgerError, "line " & $line & ": " & e.msg)
    of "mov":
      if tokens.len < 5:
        raise newException(ParseError, "line " & $line & ": mov requires ID dx dy dz")
      let v = vec3(
        compactParseF(tokens[2], line), compactParseF(tokens[3], line),
        compactParseF(tokens[4], line))
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      m.translate(v)
      try:
        discard scene.setPart(tokens[1], m)
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "rot":
      if tokens.len < 5:
        raise newException(ParseError, "line " & $line & ": rot requires ID rx ry rz")
      let r = vec3(
        compactParseF(tokens[2], line), compactParseF(tokens[3], line),
        compactParseF(tokens[4], line))
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      m.rotateDeg(r.x, r.y, r.z)
      try:
        discard scene.setPart(tokens[1], m)
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "scl":
      if tokens.len < 5:
        raise newException(ParseError, "line " & $line & ": scl requires ID sx sy sz")
      let sv = vec3(
        compactParseF(tokens[2], line), compactParseF(tokens[3], line),
        compactParseF(tokens[4], line))
      if not sv.x.isFinite or not sv.y.isFinite or not sv.z.isFinite or
          abs(sv.x) <= 1e-9 or abs(sv.y) <= 1e-9 or abs(sv.z) <= 1e-9:
        raise newException(
          SceneError,
          "line " & $line & ": operation failed: scale requires non-zero " &
            "finite axes (sx=" & rustFloat(sv.x) & ", sy=" & rustFloat(sv.y) &
            ", sz=" & rustFloat(sv.z) & ")")
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      m.scale(sv)
      try:
        discard scene.setPart(tokens[1], m)
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "z0":
      if tokens.len < 3:
        raise newException(ParseError, "line " & $line & ": z0 requires ID z")
      let z = compactParseF(tokens[2], line)
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      let bb = m.aabb()
      if bb.isValid:
        m.translate(vec3(0.0, 0.0, z - bb.min.z))
      try:
        discard scene.setPart(tokens[1], m)
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "mir":
      if tokens.len < 3:
        raise newException(ParseError, "line " & $line & ": mir requires ID x|y|z")
      let ax = tokens[2][0]
      var m: PolyMesh
      try:
        m = scene.getPart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
      let opId = scene.nextOp()
      let res = mirrorMesh(m, ax, true, opId)
      try:
        discard scene.setPart(tokens[1], res)
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "del":
      if tokens.len < 2:
        raise newException(ParseError, "line " & $line & ": del requires ID")
      try:
        scene.removePart(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "ckpt":
      if tokens.len < 2:
        raise newException(ParseError, "line " & $line & ": ckpt requires TAG")
      scene.checkpoint(tokens[1])
    of "rb":
      if tokens.len < 2:
        raise newException(ParseError, "line " & $line & ": rb requires TAG")
      try:
        scene.rollback(tokens[1])
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "undo":
      try:
        scene.undo()
      except SceneError as e:
        raise newException(SceneError, "line " & $line & ": " & e.msg)
    of "units":
      if tokens.len < 2:
        raise newException(
          ParseError,
          "line " & $line & ": units requires NAME (m, cm, mm, um, in, ft)")
      try:
        scene.unit = parseUnit(tokens[1])
      except DrawingbadgerError as e:
        raise newException(ParseError, "line " & $line & ": " & e.msg)
    else:
      if isPrimKw(cmd):
        if tokens.len < 2:
          raise newException(
            ParseError, "line " & $line & ": " & cmd & " requires ID ...")
        let id = tokens[1]
        var reordered = @[cmd]
        if tokens.len > 2:
          reordered.add tokens[2..^1]
        var (mesh, _, placements) = parseCompactPrim(scene, reordered, 0, line)
        if placements[0].lenSq > 1e-12:
          mesh.translate(placements[0])
        try:
          discard scene.setPart(id, mesh)
        except SceneError as e:
          raise newException(SceneError, "line " & $line & ": " & e.msg)
      else:
        raise newException(
          ParseError,
          "line " & $line & ": unknown command '" & cmd &
            "' (accepted: new, add, sub, int, bev, shl, ext, ins, subdiv, mov, rot, scl, z0, mir, del, ckpt, rb, undo, units)")
