## Seed of the Sculta-Pipe front end: lexer, parser, and evaluator for the
## core declarative subset (primitives, pipe chains, add/cut/intersect,
## transforms, materials, units).
##
## This is an incremental port of `sculta-lang/src/pipeline.rs`; unsupported
## constructs raise a clear error instead of guessing.

import std/[json, math, options, strutils, tables]
import ../core/[boolean, errors, invariants, mesh, primitives, selector, units, vecmath]

type
  TokenKind = enum
    tkIdent, tkNumber, tkString, tkLParen, tkRParen, tkLBracket, tkRBracket,
    tkComma, tkEq, tkPipe, tkMinus, tkNewline, tkEOF

  Token = object
    kind: TokenKind
    text: string
    num: float

  Arg = object
    name: string
    value: Expr

  ExprKind = enum
    ekCall, ekIdent, ekNumber, ekString, ekTuple, ekList, ekPipe

  Expr = ref object
    case kind: ExprKind
    of ekCall:
      callee: string
      args: seq[Arg]
    of ekIdent:
      ident: string
    of ekNumber:
      num: float
    of ekString:
      str: string
    of ekTuple, ekList:
      items: seq[Expr]
    of ekPipe:
      lhs: Expr
      rhs: Expr

  Stmt = object
    target: string
    expr: Expr

  ValueKind = enum
    vkPart, vkNum, vkStr, vkTuple, vkList, vkVoid

  Value = object
    case kind: ValueKind
    of vkPart:
      part: PolyMesh
    of vkNum:
      numVal: float
    of vkStr:
      strVal: string
    of vkTuple, vkList:
      vals: seq[Value]
    of vkVoid:
      discard

  Evaluator* = object
    env: Table[string, Value]
    parts*: OrderedTable[string, PolyMesh]
    unit*: Unit
    opId: uint32

# ---------------------------------------------------------------------------
# Lexer
# ---------------------------------------------------------------------------

proc tokenize(src: string): seq[Token] =
  var i = 0
  while i < src.len:
    let ch = src[i]
    if ch in {' ', '\t', '\r'}:
      inc i
    elif ch == '#':
      while i < src.len and src[i] != '\n':
        inc i
    elif ch == '\n':
      result.add Token(kind: tkNewline)
      inc i
    elif ch.isDigit or (ch == '.' and i + 1 < src.len and src[i + 1].isDigit):
      let start = i
      while i < src.len and (src[i].isDigit or src[i] == '.'):
        inc i
      if i < src.len and src[i] in {'e', 'E'}:
        inc i
        if i < src.len and src[i] in {'+', '-'}:
          inc i
        while i < src.len and src[i].isDigit:
          inc i
      let text = src[start..<i]
      result.add Token(kind: tkNumber, text: text, num: parseFloat(text))
    elif ch.isAlphaAscii or ch == '_':
      let start = i
      while i < src.len and (src[i].isAlphaNumeric or src[i] == '_'):
        inc i
      result.add Token(kind: tkIdent, text: src[start..<i])
    elif ch == '"':
      inc i
      var s = ""
      while i < src.len and src[i] != '"':
        if src[i] == '\\' and i + 1 < src.len:
          inc i
        s.add src[i]
        inc i
      inc i
      result.add Token(kind: tkString, text: s)
    elif ch == '(':
      result.add Token(kind: tkLParen)
      inc i
    elif ch == ')':
      result.add Token(kind: tkRParen)
      inc i
    elif ch == '[':
      result.add Token(kind: tkLBracket)
      inc i
    elif ch == ']':
      result.add Token(kind: tkRBracket)
      inc i
    elif ch == ',':
      result.add Token(kind: tkComma)
      inc i
    elif ch == '=':
      result.add Token(kind: tkEq)
      inc i
    elif ch == '|':
      result.add Token(kind: tkPipe)
      inc i
    elif ch == '-':
      result.add Token(kind: tkMinus)
      inc i
    else:
      raise newException(ParseError, "unexpected character '" & ch & "'")
  result.add Token(kind: tkEOF)

# ---------------------------------------------------------------------------
# Parser
# ---------------------------------------------------------------------------

type
  Parser = object
    tokens: seq[Token]
    pos: int

proc peek(p: Parser): Token =
  p.tokens[p.pos]

proc peekAt(p: Parser, off: int): Token =
  if p.pos + off < p.tokens.len: p.tokens[p.pos + off] else: Token(kind: tkEOF)

proc advance(p: var Parser): Token =
  result = p.tokens[p.pos]
  inc p.pos

proc skipNewlines(p: var Parser) =
  while p.peek.kind == tkNewline:
    inc p.pos

proc parseExpr(p: var Parser): Expr

proc parsePrimary(p: var Parser): Expr =
  case p.peek.kind
  of tkNumber:
    let t = p.advance()
    Expr(kind: ekNumber, num: t.num)
  of tkString:
    let t = p.advance()
    Expr(kind: ekString, str: t.text)
  of tkIdent:
    let name = p.advance().text
    if p.peek.kind == tkLParen:
      discard p.advance()
      p.skipNewlines()
      var args: seq[Arg] = @[]
      if p.peek.kind != tkRParen:
        while true:
          p.skipNewlines()
          var argName = ""
          if p.peek.kind == tkIdent and p.peekAt(1).kind == tkEq:
            argName = p.advance().text
            discard p.advance()
          let v = p.parseExpr()
          args.add Arg(name: argName, value: v)
          p.skipNewlines()
          if p.peek.kind == tkComma:
            discard p.advance()
            p.skipNewlines()
            if p.peek.kind == tkRParen:
              break
          else:
            break
      p.skipNewlines()
      if p.peek.kind != tkRParen:
        raise newException(ParseError, "expected ')' after arguments of '" & name & "'")
      discard p.advance()
      Expr(kind: ekCall, callee: name, args: args)
    else:
      Expr(kind: ekIdent, ident: name)
  of tkLParen:
    discard p.advance()
    p.skipNewlines()
    var items: seq[Expr] = @[]
    items.add p.parseExpr()
    p.skipNewlines()
    while p.peek.kind == tkComma:
      discard p.advance()
      p.skipNewlines()
      if p.peek.kind == tkRParen:
        break
      items.add p.parseExpr()
      p.skipNewlines()
    if p.peek.kind != tkRParen:
      raise newException(ParseError, "expected ')'")
    discard p.advance()
    if items.len == 1: items[0]
    else: Expr(kind: ekTuple, items: items)
  of tkLBracket:
    discard p.advance()
    p.skipNewlines()
    var items: seq[Expr] = @[]
    if p.peek.kind != tkRBracket:
      while true:
        items.add p.parseExpr()
        p.skipNewlines()
        if p.peek.kind == tkComma:
          discard p.advance()
          p.skipNewlines()
          if p.peek.kind == tkRBracket:
            break
        else:
          break
    if p.peek.kind != tkRBracket:
      raise newException(ParseError, "expected ']'")
    discard p.advance()
    Expr(kind: ekList, items: items)
  else:
    raise newException(ParseError, "unexpected token while parsing expression")

proc parseUnary(p: var Parser): Expr =
  if p.peek.kind == tkMinus:
    discard p.advance()
    let e = p.parseUnary()
    if e.kind != ekNumber:
      raise newException(ParseError, "unary '-' is only supported on numbers")
    Expr(kind: ekNumber, num: -e.num)
  else:
    p.parsePrimary()

proc parseExpr(p: var Parser): Expr =
  result = p.parseUnary()
  while true:
    if p.peek.kind == tkPipe:
      discard p.advance()
      p.skipNewlines()
      let rhs = p.parseUnary()
      result = Expr(kind: ekPipe, lhs: result, rhs: rhs)
    elif p.peek.kind == tkNewline and p.peekAt(1).kind == tkPipe:
      discard p.advance()
    else:
      break

proc parseProgram(p: var Parser): seq[Stmt] =
  while true:
    p.skipNewlines()
    if p.peek.kind == tkEOF:
      break
    if p.peek.kind == tkIdent and p.peekAt(1).kind == tkEq:
      let name = p.advance().text
      discard p.advance()
      result.add Stmt(target: name, expr: p.parseExpr())
    else:
      result.add Stmt(target: "", expr: p.parseExpr())
    if p.peek.kind notin {tkNewline, tkEOF}:
      raise newException(ParseError, "expected end of statement")

# ---------------------------------------------------------------------------
# Values
# ---------------------------------------------------------------------------

proc partValue(m: PolyMesh): Value = Value(kind: vkPart, part: m)
proc numValue(x: float): Value = Value(kind: vkNum, numVal: x)
proc strValue(s: string): Value = Value(kind: vkStr, strVal: s)

proc asPart(v: Value): PolyMesh =
  if v.kind != vkPart:
    raise newException(OpError, "expected a mesh, got a non-mesh value")
  v.part

proc asNum(v: Value): float =
  if v.kind != vkNum:
    raise newException(OpError, "expected a number")
  v.numVal

proc asSeq(v: Value): seq[Value] =
  if v.kind notin {vkTuple, vkList}:
    raise newException(OpError, "expected a tuple or list")
  v.vals

proc positionsFrom(v: Value): seq[Vec3] =
  if v.kind == vkTuple:
    if v.vals.len < 3:
      raise newException(OpError, "position tuple needs 3 numbers")
    return @[vec3(v.vals[0].asNum, v.vals[1].asNum, v.vals[2].asNum)]
  if v.kind == vkList:
    for item in v.vals:
      result.add positionsFrom(item)
    return
  raise newException(OpError, "expected a position or list of positions")

# ---------------------------------------------------------------------------
# Evaluator
# ---------------------------------------------------------------------------

proc evalExpr(e: Expr, ev: var Evaluator, piped: Option[Value] = none(Value)): Value

proc positional(evArgs: seq[(string, Value)]): seq[Value] =
  for (name, v) in evArgs:
    if name.len == 0:
      result.add v

func at(pa: seq[Value], i: int): Value =
  if i >= pa.len:
    raise newException(OpError, "missing positional argument #" & $i)
  pa[i]

proc named(evArgs: seq[(string, Value)], name: string): Option[Value] =
  for (n, v) in evArgs:
    if n == name:
      return some(v)
  none(Value)

proc applyAt(m0: PolyMesh, atVal: Value): PolyMesh =
  let positions = positionsFrom(atVal)
  if positions.len == 1:
    result = m0
    result.translate(positions[0])
    return
  result = newPolyMesh()
  var first = true
  for pos in positions:
    var copy = m0
    copy.translate(pos)
    if first:
      result = copy
      first = false
    else:
      result.appendMesh(copy)

proc colorFrom(v: Value): array[4, float32] =
  let items = v.asSeq()
  if items.len < 3:
    raise newException(OpError, "color needs 3 or 4 components")
  result = [0.78'f32, 0.80'f32, 0.84'f32, 1.0'f32]
  for i in 0..<min(items.len, 4):
    result[i] = float32(items[i].asNum)

proc makePrimitive(name: string, evArgs: seq[(string, Value)], ev: var Evaluator): Value =
  let pa = positional(evArgs)
  proc pnum(i: int, default: float = 0.0): float =
    if i < pa.len: pa[i].asNum else: default
  proc pstr(i: int, default: string = ""): string =
    if i < pa.len and pa[i].kind == vkStr: pa[i].strVal else: default
  var opId = ev.opId
  inc ev.opId
  var m: PolyMesh
  case name
  of "box":
    m = makeBox(pnum(0), pnum(1), pnum(2), opId)
  of "cyl", "cylinder":
    let segs = if named(evArgs, "segs").isSome: int(named(evArgs, "segs").get.asNum) else: 32
    m = makeCylinder(pnum(0), pnum(1), segs, opId)
    let axis = named(evArgs, "axis")
    if axis.isSome and axis.get.kind == vkStr:
      case axis.get.strVal
      of "y": m.rotateDeg(90, 0, 0)
      of "x": m.rotateDeg(0, 90, 0)
      else: discard
  of "cone":
    let segs = if named(evArgs, "segs").isSome: int(named(evArgs, "segs").get.asNum) else: 32
    m = makeCone(pnum(0), pnum(1), pnum(2), segs, opId)
  of "sphere":
    let segs = if named(evArgs, "segs").isSome: int(named(evArgs, "segs").get.asNum) else: 32
    let rings = if named(evArgs, "rings").isSome: int(named(evArgs, "rings").get.asNum) else: 16
    m = makeSphere(pnum(0), segs, rings, opId)
  of "torus":
    let segs = if named(evArgs, "segs").isSome: int(named(evArgs, "segs").get.asNum) else: 32
    let rings = if named(evArgs, "rings").isSome: int(named(evArgs, "rings").get.asNum) else: 16
    m = makeTorus(pnum(0), pnum(1), segs, rings, opId)
  else:
    raise newException(OpError, "unsupported primitive '" & name & "' (partial port)")
  if named(evArgs, "rot").isSome:
    let r = named(evArgs, "rot").get.asSeq()
    if r.len >= 3:
      m.rotateDeg(r[0].asNum, r[1].asNum, r[2].asNum)
  if named(evArgs, "z0").isSome:
    let z0 = named(evArgs, "z0").get.asNum
    m.translate(vec3(0, 0, z0 - m.aabb().min.z))
  if named(evArgs, "at").isSome:
    m = applyAt(m, named(evArgs, "at").get)
  partValue(m)

proc evalCall(
    name: string, args: seq[Arg], ev: var Evaluator, piped: Option[Value]): Value =
  var evArgs: seq[(string, Value)] = @[]
  for a in args:
    evArgs.add((a.name, evalExpr(a.value, ev)))
  let pa = positional(evArgs)

  case name
  of "box", "cyl", "cylinder", "cone", "sphere", "torus":
    makePrimitive(name, evArgs, ev)
  of "cut", "add", "union", "intersect":
    var target: PolyMesh
    var tool: PolyMesh
    if piped.isSome and piped.get.kind == vkPart:
      target = piped.get.part
      if pa.len < 1:
        raise newException(OpError, name & " needs a tool")
      tool = pa[0].asPart
    elif pa.len >= 2:
      target = pa[0].asPart
      tool = pa[1].asPart
    else:
      raise newException(OpError, name & " needs two meshes")
    if named(evArgs, "at").isSome:
      tool = applyAt(tool, named(evArgs, "at").get)
    let op =
      case name
      of "cut": boDifference
      of "intersect": boIntersect
      else: boUnion
    partValue(booleanOp(target, tool, op))
  of "move", "translate":
    if piped.isNone:
      raise newException(OpError, name & " must be piped into a mesh")
    var m = piped.get.asPart
    m.translate(vec3(pa.at(0).asNum, pa.at(1).asNum, pa.at(2).asNum))
    partValue(m)
  of "rot", "rotate":
    if piped.isNone:
      raise newException(OpError, name & " must be piped into a mesh")
    var m = piped.get.asPart
    m.rotateDeg(pa.at(0).asNum, pa.at(1).asNum, pa.at(2).asNum)
    partValue(m)
  of "scale":
    if piped.isNone:
      raise newException(OpError, name & " must be piped into a mesh")
    var m = piped.get.asPart
    m.scale(vec3(pa.at(0).asNum, pa.at(1).asNum, pa.at(2).asNum))
    partValue(m)
  of "mat", "color":
    if piped.isNone:
      raise newException(OpError, name & " must be piped into a mesh")
    var m = piped.get.asPart
    let matName = if pa.len > 0 and pa[0].kind == vkStr: pa[0].strVal else: "default"
    var color = [0.78'f32, 0.80'f32, 0.84'f32, 1.0'f32]
    if named(evArgs, "color").isSome:
      color = colorFrom(named(evArgs, "color").get)
    if named(evArgs, "alpha").isSome:
      color[3] = float32(named(evArgs, "alpha").get.asNum)
    let metallic =
      if named(evArgs, "metallic").isSome: float32(named(evArgs, "metallic").get.asNum)
      else: 0.0'f32
    let roughness =
      if named(evArgs, "roughness").isSome: float32(named(evArgs, "roughness").get.asNum)
      else: 0.5'f32
    m.assignMaterial(material(matName, color, metallic, roughness))
    partValue(m)
  of "smooth":
    if piped.isNone:
      raise newException(OpError, "smooth must be piped into a mesh")
    var m = piped.get.asPart
    let angle =
      if named(evArgs, "angle").isSome: named(evArgs, "angle").get.asNum
      elif pa.len > 0: pa[0].asNum
      else: 35.0
    m.smoothAngleDeg = some(angle)
    partValue(m)
  of "flat":
    if piped.isNone:
      raise newException(OpError, "flat must be piped into a mesh")
    var m = piped.get.asPart
    m.smoothAngleDeg = none(float)
    partValue(m)
  of "units":
    if pa.len < 1 or pa[0].kind != vkStr:
      raise newException(OpError, "units needs a unit string")
    ev.unit = parseUnit(pa[0].strVal)
    Value(kind: vkVoid)
  else:
    raise newException(OpError, "unsupported op '" & name & "' (partial port)")

proc evalExpr(e: Expr, ev: var Evaluator, piped: Option[Value] = none(Value)): Value =
  case e.kind
  of ekNumber: numValue(e.num)
  of ekString: strValue(e.str)
  of ekIdent:
    if ev.env.hasKey(e.ident):
      ev.env[e.ident]
    else:
      raise newException(OpError, "unknown identifier '" & e.ident & "'")
  of ekTuple, ekList:
    var vals: seq[Value] = @[]
    for item in e.items:
      vals.add evalExpr(item, ev)
    if e.kind == ekTuple:
      Value(kind: vkTuple, vals: vals)
    else:
      Value(kind: vkList, vals: vals)
  of ekPipe:
    if e.rhs.kind != ekCall:
      raise newException(ParseError, "the right side of '|' must be an op call")
    let left = evalExpr(e.lhs, ev)
    evalCall(e.rhs.callee, e.rhs.args, ev, some(left))
  of ekCall:
    evalCall(e.callee, e.args, ev, piped)

## Parse and evaluate a script.
proc evaluate*(script: string, unit: Unit = DefaultUnit): Evaluator =
  result.env = initTable[string, Value]()
  result.parts = initOrderedTable[string, PolyMesh]()
  result.unit = unit
  result.opId = 1
  var p = Parser(tokens: tokenize(script))
  let stmts = p.parseProgram()
  for st in stmts:
    let v = evalExpr(st.expr, result)
    if st.target.len > 0:
      result.env[st.target] = v
      if v.kind == vkPart:
        result.parts[st.target] = v.part
    else:
      if v.kind == vkPart:
        result.parts["part"] = v.part

# ---------------------------------------------------------------------------
# Observation
# ---------------------------------------------------------------------------

proc invariantsJson(inv: MeshInvariants): JsonNode =
  var tags = newJObject()
  for k, v in inv.tags:
    tags[k] = %v
  %*{
    "verts": inv.verts,
    "edges": inv.edges,
    "faces": inv.faces,
    "tris": inv.tris,
    "euler": inv.euler,
    "genus": inv.genus,
    "watertight": inv.watertight,
    "consistent_winding": inv.consistentWinding,
    "non_manifold_edges": inv.nonManifoldEdges,
    "non_manifold_verts": inv.nonManifoldVerts,
    "boundary_edges": inv.boundaryEdges,
    "degenerate_faces": inv.degenerateFaces,
    "nan_verts": inv.nanVerts,
    "components": inv.components,
    "signed_volume": inv.signedVolume,
    "volume": inv.volume,
    "surface_area": inv.surfaceArea,
    "bbox_min": @[inv.bboxMin[0], inv.bboxMin[1], inv.bboxMin[2]],
    "bbox_max": @[inv.bboxMax[0], inv.bboxMax[1], inv.bboxMax[2]],
    "size": @[inv.size[0], inv.size[1], inv.size[2]],
    "tags": tags,
  }

## Structured observation in the reference JSON shape.
proc observationJson*(ev: Evaluator, elapsedMs: float): JsonNode =
  var parts = newJObject()
  var textLines: seq[string] = @[]
  var diffParts: seq[string] = @[]
  for name, m in ev.parts:
    let inv = compute(m)
    parts[name] = invariantsJson(inv)
    textLines.add summaryLine(inv, name)
    diffParts.add "+" & name & " (vol=" & displayVolume(inv.volume) & ")"
  var text = "OK [" & formatFloat(elapsedMs, ffDecimal, 2) & "ms] parts=" & $ev.parts.len
  if textLines.len > 0:
    text.add "\n" & textLines.join("\n")
  if diffParts.len > 0:
    text.add "\ndiff: " & diffParts.join(" ")
  %*{
    "ok": true,
    "elapsed_ms": elapsedMs,
    "parts": parts,
    "diff": diffParts.join(" "),
    "warnings": [],
    "text": text,
  }

## Human-readable observation.
proc observationText*(ev: Evaluator, elapsedMs: float): string =
  let j = observationJson(ev, elapsedMs)
  j["text"].getStr()
