## ISO 10303-21 STEP AP203/AP214/AP242 parser, inspector, and analytic importer.
##
## Port of `drawingbadger-cad/src/step_import.rs`. Reads STEP Part 21 files to extract:
## - Model length unit (`SI_UNIT` / `CONVERSION_BASED_UNIT`)
## - `PRODUCT` & `NEXT_ASSEMBLY_USAGE_OCCURRENCE` assembly hierarchy
## - `COLOUR_RGB` / `PRESENTATION_STYLE_ASSIGNMENT` / `STYLED_ITEM` materials
## - Analytic surfaces (`PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`,
##   `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `B_SPLINE_SURFACE_WITH_KNOTS`) and
##   boundary curves (`LINE`, `CIRCLE`, `ELLIPSE`, `B_SPLINE_CURVE_WITH_KNOTS`)
## - Reconstructed `Scene` with named parts, AP214 materials, and
##   `AnalyticSurface` provenance preserved on tessellated faces.

import std/[algorithm, math, options, strutils, tables]
import ../core/[analytic, errors, mesh, scene, units, vecmath]
import ./[errors, nurbs, rustfmt]

type
  ## RGB color extracted from STEP AP214 `COLOUR_RGB` / `STYLED_ITEM`.
  StepColor* = object
    name*: string
    rgb*: array[3, float]

  ## One node in the STEP `PRODUCT` / `NEXT_ASSEMBLY_USAGE_OCCURRENCE` tree.
  StepAssemblyNode* = object
    parent*: string
    child*: string
    instanceName*: string

  ## Summary of one `MANIFOLD_SOLID_BREP` solid in a STEP file.
  StepSolidSummary* = object
    name*: string
    faceCount*: int
    surfaces*: Table[string, int]
    curves*: Table[string, int]
    color*: Option[StepColor]

  ## Complete structural summary returned by `inspectStepBytes`.
  StepDocumentSummary* = object
    schema*: string
    unit*: string
    entityCount*: int
    products*: seq[string]
    assembly*: seq[StepAssemblyNode]
    colors*: seq[StepColor]
    solids*: seq[StepSolidSummary]
    totalSurfaces*: Table[string, int]
    totalCurves*: Table[string, int]

  ## Result of `importStepBytes`: a ready-to-use scene plus STEP metadata.
  StepImportedScene* = object
    summary*: StepDocumentSummary
    scene*: Scene

  ParsedAdvancedFace = tuple[bounds: seq[(uint64, bool)], surfId: uint64, sameSense: bool]
  HoleLoop2d = tuple[pts: seq[(float, float)], vids: seq[int]]

  ConicFrame = object
    center: Vec3
    xAx: Vec3
    yAx: Vec3
    ra: float
    rb: float

  RawEntity = object
    kind: string
    args: string

  ParsedStep = object
    schema: string
    unit: Unit
    entities: Table[uint64, RawEntity]

# ---------------------------------------------------------------------------
# String helpers
# ---------------------------------------------------------------------------

func sortedIds(entities: Table[uint64, RawEntity]): seq[uint64] =
  for k in entities.keys:
    result.add(k)
  result.sort()

func stripParens(s: string): string =
  let t = s.strip()
  if t.len >= 2 and t[0] == '(' and t[^1] == ')':
    t[1 .. ^2]
  else:
    t

## Rust `str::strip_suffix`.
func stripSuffix(s, suffix: string): Option[string] =
  if suffix.len > 0 and s.len >= suffix.len and s.endsWith(suffix):
    some(s[0 ..< s.len - suffix.len])
  else:
    none(string)

## Rust `x.trim().parse::<f64>()` (rejects Nim-only forms like `1_000.5`).
func parseStepF64(s: string): Option[float] =
  parseRustF64(s.strip())

## Rust `x.trim().parse::<usize>()` (rejects `1_000`, negatives, spaces),
## narrowed to Nim `int` for values that must fit it (knot multiplicities
## and degrees). Entity ids use the full-range `parseRustUsize` directly.
func parseStepUsize(s: string): Option[int] =
  let v = parseRustUsize(s.strip())
  if v.isSome and v.get <= uint64(high(int)):
    some(int(v.get))
  else:
    none(int)

# ---------------------------------------------------------------------------
# Lexing / splitting
# ---------------------------------------------------------------------------

func stripStepComments(input: string): string =
  result = newStringOfCap(input.len)
  let bytes = input
  var i = 0
  var inStr = false
  while i < bytes.len:
    if not inStr and i + 1 < bytes.len and bytes[i] == '/' and bytes[i + 1] == '*':
      i += 2
      while i + 1 < bytes.len and not (bytes[i] == '*' and bytes[i + 1] == '/'):
        inc i
      i = min(i + 2, bytes.len)
      continue
    let ch = bytes[i]
    if ch == '\'':
      inStr = not inStr
    result.add(ch)
    inc i

func splitStepStatements(data: string): seq[string] =
  var start = 0
  var inStr = false
  for i, ch in data:
    if ch == '\'':
      inStr = not inStr
    elif ch == ';' and not inStr:
      result.add(data[start ..< i])
      start = i + 1

func splitTopLevel(args: string): seq[string] =
  var depth = 0
  var inStr = false
  var start = 0
  for i, ch in args:
    if ch == '\'':
      inStr = not inStr
    elif not inStr:
      case ch
      of '(':
        inc depth
      of ')':
        depth = max(depth - 1, 0)
      of ',':
        if depth == 0:
          result.add(args[start ..< i].strip())
          start = i + 1
      else:
        discard
  if start <= args.len:
    let tail = args[start .. ^1].strip()
    if tail.len > 0:
      result.add(tail)

func extractHeaderSchema(s: string): Option[string] =
  let idx = s.find("FILE_SCHEMA")
  if idx < 0:
    return none(string)
  let rest = s[idx .. ^1]
  let q1 = rest.find('\'')
  if q1 < 0:
    return none(string)
  let after = rest[q1 + 1 .. ^1]
  let q2 = after.find('\'')
  if q2 < 0:
    return none(string)
  some(after[0 ..< q2])

func detectStepUnit(entities: Table[uint64, RawEntity]): Unit =
  for id in sortedIds(entities):
    let upper = entities[id].args.toUpperAscii()
    if upper.contains("CONVERSION_BASED_UNIT") and upper.contains("'INCH'"):
      return Unit.Inch
    if upper.contains("CONVERSION_BASED_UNIT") and upper.contains("'FOOT'"):
      return Unit.Foot
    if upper.contains("LENGTH_UNIT") and upper.contains("SI_UNIT"):
      if upper.contains(".MILLI."):
        return Unit.Millimeter
      if upper.contains(".CENTI."):
        return Unit.Centimeter
      if upper.contains(".MICRO."):
        return Unit.Micrometer
      return Unit.Meter
  Unit.Meter

func unquoteStep(s: string): string =
  let t = s.strip()
  var inner = t
  if t.len >= 2 and t[0] == '\'' and t[^1] == '\'':
    inner = t[1 .. ^2]
  inner.replace("''", "'")

func parseRef(s: string): Option[uint64] =
  # Rust: `s.trim().strip_prefix('#')?.parse::<usize>()` — no trim after `#`.
  let t = s.strip()
  if t.len < 2 or t[0] != '#':
    return none(uint64)
  parseRustUsize(t[1 .. ^1])

func parseStepBool(s: string): Option[bool] =
  case s.strip().toUpperAscii()
  of ".T.": some(true)
  of ".F.": some(false)
  else: none(bool)

func parseRefList(s: string): seq[uint64] =
  let inner = stripParens(s)
  for piece in inner.split(','):
    let r = parseRef(piece)
    if r.isSome:
      result.add(r.get)

func parseNestedRefLists(s: string): seq[seq[uint64]] =
  let inner = stripParens(s)
  for piece in splitTopLevel(inner):
    result.add(parseRefList(piece))

func parseF64List(s: string): seq[float] =
  let inner = stripParens(s)
  for piece in inner.split(','):
    let v = parseStepF64(piece)
    if v.isSome:
      result.add(v.get)

func parseUsizeList(s: string): seq[int] =
  let inner = stripParens(s)
  for piece in inner.split(','):
    let v = parseStepUsize(piece)
    if v.isSome:
      result.add(v.get)

func extractAllRefs(s: string): seq[uint64] =
  var i = 0
  while i < s.len:
    if s[i] == '#':
      let start = i + 1
      var finish = start
      while finish < s.len and s[finish] in {'0' .. '9'}:
        inc finish
      if finish > start:
        let id = parseRustUsize(s[start ..< finish])
        if id.isSome:
          result.add(id.get)
      i = finish
    else:
      inc i

# ---------------------------------------------------------------------------
# Parsed document
# ---------------------------------------------------------------------------

proc parseStep(text: string): ParsedStep =
  let stripped = stripStepComments(text)
  if not stripped.contains("ISO-10303-21") or not stripped.contains("DATA;"):
    raise newException(
      StepParseError, "missing ISO-10303-21 header or DATA section"
    )

  let schema =
    if extractHeaderSchema(stripped).isSome: extractHeaderSchema(stripped).get
    else: "UNKNOWN"
  let dataStart = stripped.find("DATA;") + 5
  let dataBody = stripped[dataStart .. ^1]
  let dataEnd = dataBody.find("ENDSEC;")
  let dataSection =
    if dataEnd >= 0: dataBody[0 ..< dataEnd] else: dataBody

  var entities = initTable[uint64, RawEntity]()
  for stmt in splitStepStatements(dataSection):
    let trimmed = stmt.strip()
    if trimmed.len == 0 or trimmed[0] != '#':
      continue
    let eq = trimmed.find('=')
    if eq < 0:
      continue
    let lhs = trimmed[0 ..< eq]
    let rhsRaw = trimmed[eq + 1 .. ^1]
    if lhs.strip().len < 2:
      continue
    # Rust: `lhs.trim()[1..].parse::<usize>()` — no trim after `#`.
    let idOpt = parseRustUsize(lhs.strip()[1 .. ^1])
    if idOpt.isNone:
      continue
    let id = idOpt.get
    let rhs = rhsRaw.strip()
    if rhs.len > 0 and rhs[0] == '(':
      entities[id] = RawEntity(kind: "COMPLEX", args: rhs)
    else:
      let open = rhs.find('(')
      if open >= 0:
        let kind = rhs[0 ..< open].strip().toUpperAscii()
        let argsRaw = rhs[open + 1 .. ^1].strip()
        let args =
          if stripSuffix(argsRaw, ")").isSome: stripSuffix(argsRaw, ")").get
          else: argsRaw
        entities[id] = RawEntity(kind: kind, args: args)

  if entities.len == 0:
    raise newException(StepParseError, "no entities found in DATA section")

  ParsedStep(schema: schema, unit: detectStepUnit(entities), entities: entities)

# ---------------------------------------------------------------------------
# Entity accessors
# ---------------------------------------------------------------------------

proc cartesianPoint(doc: ParsedStep, id: uint64): Option[Vec3] =
  if not doc.entities.hasKey(id):
    return none(Vec3)
  let ent = doc.entities[id]
  if ent.kind != "CARTESIAN_POINT":
    return none(Vec3)
  let parts = splitTopLevel(ent.args)
  if parts.len < 2:
    return none(Vec3)
  let coords = parseF64List(parts[1])
  if coords.len >= 3:
    some(vec3(coords[0], coords[1], coords[2]))
  else:
    none(Vec3)

proc direction(doc: ParsedStep, id: uint64): Option[Vec3] =
  if not doc.entities.hasKey(id):
    return none(Vec3)
  let ent = doc.entities[id]
  if ent.kind != "DIRECTION":
    return none(Vec3)
  let parts = splitTopLevel(ent.args)
  if parts.len < 2:
    return none(Vec3)
  let coords = parseF64List(parts[1])
  if coords.len >= 3:
    let v = vec3(coords[0], coords[1], coords[2])
    if v.lenSq() > 1e-24: some(v.normalized()) else: none(Vec3)
  else:
    none(Vec3)

proc vertexPoint(doc: ParsedStep, id: uint64): Option[Vec3] =
  if not doc.entities.hasKey(id):
    return none(Vec3)
  let ent = doc.entities[id]
  if ent.kind != "VERTEX_POINT":
    return none(Vec3)
  let parts = splitTopLevel(ent.args)
  if parts.len < 2:
    return none(Vec3)
  let r = parseRef(parts[1])
  if r.isSome: doc.cartesianPoint(r.get) else: none(Vec3)

proc axis2(doc: ParsedStep, id: uint64): Option[(Vec3, Vec3, Vec3)] =
  if not doc.entities.hasKey(id):
    return none((Vec3, Vec3, Vec3))
  let ent = doc.entities[id]
  if ent.kind != "AXIS2_PLACEMENT_3D":
    return none((Vec3, Vec3, Vec3))
  let parts = splitTopLevel(ent.args)
  if parts.len < 2:
    return none((Vec3, Vec3, Vec3))
  let originRef = parseRef(parts[1])
  if originRef.isNone:
    return none((Vec3, Vec3, Vec3))
  let originOpt = doc.cartesianPoint(originRef.get)
  if originOpt.isNone:
    return none((Vec3, Vec3, Vec3))
  let origin = originOpt.get
  var z = Vec3Z
  if parts.len >= 3:
    let zr = parseRef(parts[2])
    if zr.isSome:
      let zd = doc.direction(zr.get)
      if zd.isSome:
        z = zd.get
  var xRaw: Vec3
  if parts.len >= 4:
    let xr = parseRef(parts[3])
    if xr.isSome:
      let xd = doc.direction(xr.get)
      if xd.isSome:
        xRaw = xd.get
      else:
        xRaw = if abs(z.x) < 0.9: Vec3X else: Vec3Y
    else:
      xRaw = if abs(z.x) < 0.9: Vec3X else: Vec3Y
  else:
    xRaw = if abs(z.x) < 0.9: Vec3X else: Vec3Y
  let ortho = xRaw - z * xRaw.dot(z)
  let x =
    if ortho.lenSq() > 1e-20:
      ortho.normalized()
    else:
      let fb = if abs(z.x) < 0.9: Vec3X else: Vec3Y
      z.cross(fb).normalized()
  some((origin, z, x))

proc shellFaces(doc: ParsedStep, shellId: uint64): seq[uint64] =
  if not doc.entities.hasKey(shellId):
    return @[]
  let ent = doc.entities[shellId]
  let parts = splitTopLevel(ent.args)
  if parts.len >= 2: parseRefList(parts[1]) else: @[]

proc parseAdvancedFace(doc: ParsedStep, fid: uint64): Option[ParsedAdvancedFace] =
  if not doc.entities.hasKey(fid):
    return none(ParsedAdvancedFace)
  let ent = doc.entities[fid]
  if ent.kind != "ADVANCED_FACE":
    return none(ParsedAdvancedFace)
  let parts = splitTopLevel(ent.args)
  if parts.len < 4:
    return none(ParsedAdvancedFace)
  let boundRefs = parseRefList(parts[1])
  var bounds: seq[(uint64, bool)] = @[]
  for bid in boundRefs:
    var isOuter = false
    if doc.entities.hasKey(bid):
      isOuter = doc.entities[bid].kind == "FACE_OUTER_BOUND"
    bounds.add((bid, isOuter))
  let surfIdOpt = parseRef(parts[2])
  if surfIdOpt.isNone:
    return none(ParsedAdvancedFace)
  var sameSense = true
  let ss = parseStepBool(parts[3])
  if ss.isSome:
    sameSense = ss.get
  some((bounds: bounds, surfId: surfIdOpt.get, sameSense: sameSense))

proc boundEdges(doc: ParsedStep, boundId: uint64): seq[(uint64, bool)] =
  if not doc.entities.hasKey(boundId):
    return @[]
  let bent = doc.entities[boundId]
  let bparts = splitTopLevel(bent.args)
  if bparts.len < 2:
    return @[]
  let loopRef = parseRef(bparts[1])
  if loopRef.isNone:
    return @[]
  let loopId = loopRef.get
  var boundSense = true
  if bparts.len >= 3:
    let bs = parseStepBool(bparts[2])
    if bs.isSome:
      boundSense = bs.get
  if not doc.entities.hasKey(loopId):
    return @[]
  let lent = doc.entities[loopId]
  if lent.kind != "EDGE_LOOP":
    return @[]
  let lparts = splitTopLevel(lent.args)
  let oeRefs =
    if lparts.len >= 2: parseRefList(lparts[1]) else: @[]
  for oeId in oeRefs:
    if doc.entities.hasKey(oeId):
      let oent = doc.entities[oeId]
      if oent.kind == "ORIENTED_EDGE":
        let op = splitTopLevel(oent.args)
        if op.len >= 4:
          let ecRef = parseRef(op[3])
          if ecRef.isSome:
            var ss = true
            if op.len >= 5:
              let ssb = parseStepBool(op[4])
              if ssb.isSome:
                ss = ssb.get
            result.add((ecRef.get, ss == boundSense))
  if not boundSense:
    result.reverse()

proc parseEdgeCurve(doc: ParsedStep, ecId: uint64): Option[(uint64, uint64, uint64)] =
  if not doc.entities.hasKey(ecId):
    return none((uint64, uint64, uint64))
  let ent = doc.entities[ecId]
  if ent.kind != "EDGE_CURVE":
    return none((uint64, uint64, uint64))
  let parts = splitTopLevel(ent.args)
  if parts.len < 4:
    return none((uint64, uint64, uint64))
  let a = parseRef(parts[1])
  let b = parseRef(parts[2])
  let c = parseRef(parts[3])
  if a.isNone or b.isNone or c.isNone:
    return none((uint64, uint64, uint64))
  some((a.get, b.get, c.get))

# ---------------------------------------------------------------------------
# Curve sampling
# ---------------------------------------------------------------------------

proc sampleConicArc(
    frame: ConicFrame, start, finish: Vec3, sameSense: bool, segs: int
): seq[Vec3] =
  let ang = proc(p: Vec3): float =
    let d = p - frame.center
    arctan2(d.dot(frame.yAx) / max(frame.rb, 1e-12), d.dot(frame.xAx) / max(frame.ra, 1e-12))
  let a0 = ang(start)
  let closed = (start - finish).len <= 1e-6 * max(max(frame.ra, frame.rb), 1.0)
  var sweep: float
  if closed:
    sweep = if sameSense: TAU else: -TAU
  else:
    var da = ang(finish) - a0
    if sameSense:
      while da <= 0.0:
        da += TAU
    else:
      while da >= 0.0:
        da -= TAU
    sweep = da
  let steps = clamp(int(ceil(abs(sweep) / TAU * float(segs))), 4, 64)
  for i in 0 .. steps:
    let a = a0 + sweep * (float(i) / float(steps))
    let (sa, ca) = (sin(a), cos(a))
    result.add(frame.center + frame.xAx * (frame.ra * ca) + frame.yAx * (frame.rb * sa))

proc sampleEdgeCurve(doc: ParsedStep, ecId: uint64, sameSense: bool): seq[Vec3] =
  let parsed = doc.parseEdgeCurve(ecId)
  if parsed.isNone:
    return @[]
  let (vp0, vp1, cid) = parsed.get
  let p0Opt = doc.vertexPoint(vp0)
  let p1Opt = doc.vertexPoint(vp1)
  if p0Opt.isNone or p1Opt.isNone:
    return @[]
  let (p0, p1) = (p0Opt.get, p1Opt.get)
  let (start, finish) = if sameSense: (p0, p1) else: (p1, p0)
  if not doc.entities.hasKey(cid):
    return @[start, finish]
  let cent = doc.entities[cid]
  case cent.kind
  of "LINE":
    @[start, finish]
  of "CIRCLE":
    let parts = splitTopLevel(cent.args)
    if parts.len < 3:
      return @[start, finish]
    let axRef = parseRef(parts[1])
    if axRef.isNone:
      return @[start, finish]
    let rOpt = parseStepF64(parts[2])
    if rOpt.isNone:
      return @[start, finish]
    let frameOpt = doc.axis2(axRef.get)
    if frameOpt.isNone:
      return @[start, finish]
    let (c, z, x) = frameOpt.get
    let y = z.cross(x).normalized()
    sampleConicArc(
      ConicFrame(center: c, xAx: x, yAx: y, ra: rOpt.get, rb: rOpt.get),
      start, finish, sameSense, 24)
  of "ELLIPSE":
    let parts = splitTopLevel(cent.args)
    if parts.len < 4:
      return @[start, finish]
    let axRef = parseRef(parts[1])
    if axRef.isNone:
      return @[start, finish]
    let aOpt = parseStepF64(parts[2])
    let bOpt = parseStepF64(parts[3])
    if aOpt.isNone or bOpt.isNone:
      return @[start, finish]
    let frameOpt = doc.axis2(axRef.get)
    if frameOpt.isNone:
      return @[start, finish]
    let (c, z, x) = frameOpt.get
    let y = z.cross(x).normalized()
    sampleConicArc(
      ConicFrame(center: c, xAx: x, yAx: y, ra: aOpt.get, rb: bOpt.get),
      start, finish, sameSense, 24)
  of "B_SPLINE_CURVE_WITH_KNOTS":
    let parts = splitTopLevel(cent.args)
    let ctrlRefs =
      if parts.len >= 3: parseRefList(parts[2]) else: @[]
    var pts: seq[Vec3] = @[]
    for id in ctrlRefs:
      let p = doc.cartesianPoint(id)
      if p.isSome:
        pts.add(p.get)
    if not sameSense:
      pts.reverse()
    if pts.len >= 2: pts else: @[start, finish]
  else:
    @[start, finish]

proc collectFaceLoops(
    doc: ParsedStep, bounds: seq[(uint64, bool)]
): seq[(seq[Vec3], bool)] =
  for bound in bounds:
    let bid = bound[0]
    let isOuter = bound[1]
    var pts: seq[Vec3] = @[]
    for (ecId, ss) in doc.boundEdges(bid):
      let seg = doc.sampleEdgeCurve(ecId, ss)
      for p in seg:
        if pts.len == 0 or (p - pts[^1]).len > 1e-7:
          pts.add(p)
    if pts.len >= 2 and (pts[0] - pts[^1]).len <= 1e-7:
      pts.setLen(pts.len - 1)
    if pts.len >= 3:
      result.add((pts, isOuter))

# ---------------------------------------------------------------------------
# Surface parsing
# ---------------------------------------------------------------------------

proc surfaceKindName(doc: ParsedStep, surfId: uint64): string =
  if not doc.entities.hasKey(surfId):
    return "Unknown"
  let ent = doc.entities[surfId]
  if ent.kind == "COMPLEX" and ent.args.contains("B_SPLINE_SURFACE"):
    return "BSplineSurface"
  case ent.kind
  of "PLANE": "Plane"
  of "CYLINDRICAL_SURFACE": "Cylinder"
  of "CONICAL_SURFACE": "Cone"
  of "SPHERICAL_SURFACE": "Sphere"
  of "TOROIDAL_SURFACE": "Torus"
  of "B_SPLINE_SURFACE_WITH_KNOTS": "BSplineSurface"
  else: ent.kind

proc curveKindName(doc: ParsedStep, cid: uint64): string =
  if not doc.entities.hasKey(cid):
    return "Unknown"
  let ent = doc.entities[cid]
  case ent.kind
  of "LINE": "Line"
  of "CIRCLE": "Circle"
  of "ELLIPSE": "Ellipse"
  of "B_SPLINE_CURVE_WITH_KNOTS": "BSpline"
  else: ent.kind

proc parseAnalyticSurface(doc: ParsedStep, id: uint64): Option[AnalyticSurface] =
  if not doc.entities.hasKey(id):
    return none(AnalyticSurface)
  let ent = doc.entities[id]
  let parts = splitTopLevel(ent.args)
  case ent.kind
  of "PLANE":
    if parts.len < 2:
      return none(AnalyticSurface)
    let axRef = parseRef(parts[1])
    if axRef.isNone:
      return none(AnalyticSurface)
    let frame = doc.axis2(axRef.get)
    if frame.isNone:
      return none(AnalyticSurface)
    let (origin, normal, refDir) = frame.get
    some(AnalyticSurface(
      kind: skPlane, planeOrigin: origin, planeNormal: normal,
      planeRefDir: refDir))
  of "CYLINDRICAL_SURFACE":
    if parts.len < 3:
      return none(AnalyticSurface)
    let axRef = parseRef(parts[1])
    if axRef.isNone:
      return none(AnalyticSurface)
    let frame = doc.axis2(axRef.get)
    if frame.isNone:
      return none(AnalyticSurface)
    let rOpt = parseStepF64(parts[2])
    if rOpt.isNone:
      return none(AnalyticSurface)
    let (origin, axis, refDir) = frame.get
    some(AnalyticSurface(
      kind: skCylinder, cylOrigin: origin, cylAxis: axis, cylRefDir: refDir,
      cylRadius: rOpt.get))
  of "CONICAL_SURFACE":
    if parts.len < 4:
      return none(AnalyticSurface)
    let axRef = parseRef(parts[1])
    if axRef.isNone:
      return none(AnalyticSurface)
    let frame = doc.axis2(axRef.get)
    if frame.isNone:
      return none(AnalyticSurface)
    let rOpt = parseStepF64(parts[2])
    let aOpt = parseStepF64(parts[3])
    if rOpt.isNone or aOpt.isNone:
      return none(AnalyticSurface)
    let (origin, axis, refDir) = frame.get
    some(AnalyticSurface(
      kind: skCone, coneOrigin: origin, coneAxis: axis, coneRefDir: refDir,
      coneBaseRadius: rOpt.get, coneSemiAngle: aOpt.get))
  of "SPHERICAL_SURFACE":
    if parts.len < 3:
      return none(AnalyticSurface)
    let axRef = parseRef(parts[1])
    if axRef.isNone:
      return none(AnalyticSurface)
    let frame = doc.axis2(axRef.get)
    if frame.isNone:
      return none(AnalyticSurface)
    let rOpt = parseStepF64(parts[2])
    if rOpt.isNone:
      return none(AnalyticSurface)
    let (center, axis, refDir) = frame.get
    some(AnalyticSurface(
      kind: skSphere, sphereCenter: center, sphereAxis: axis,
      sphereRefDir: refDir, sphereRadius: rOpt.get))
  of "TOROIDAL_SURFACE":
    if parts.len < 4:
      return none(AnalyticSurface)
    let axRef = parseRef(parts[1])
    if axRef.isNone:
      return none(AnalyticSurface)
    let frame = doc.axis2(axRef.get)
    if frame.isNone:
      return none(AnalyticSurface)
    let majOpt = parseStepF64(parts[2])
    let minOpt = parseStepF64(parts[3])
    if majOpt.isNone or minOpt.isNone:
      return none(AnalyticSurface)
    let (center, axis, refDir) = frame.get
    some(AnalyticSurface(
      kind: skTorus, torusCenter: center, torusAxis: axis,
      torusRefDir: refDir, torusMajorRadius: majOpt.get,
      torusMinorRadius: minOpt.get))
  else:
    none(AnalyticSurface)

proc parseNurbsSurface(doc: ParsedStep, id: uint64): Option[NurbsSurface] =
  if not doc.entities.hasKey(id):
    return none(NurbsSurface)
  let ent = doc.entities[id]
  if ent.kind != "B_SPLINE_SURFACE_WITH_KNOTS":
    return none(NurbsSurface)
  let parts = splitTopLevel(ent.args)
  if parts.len < 12:
    return none(NurbsSurface)
  let degUOpt = parseStepUsize(parts[1])
  let degVOpt = parseStepUsize(parts[2])
  if degUOpt.isNone or degVOpt.isNone:
    return none(NurbsSurface)
  let rows = parseNestedRefLists(parts[3])
  var ctrlPts: seq[seq[Vec3]] = @[]
  for row in rows:
    var pts: seq[Vec3] = @[]
    for pid in row:
      let cp = doc.cartesianPoint(pid)
      if cp.isSome:
        pts.add(cp.get)
    if pts.len == 0:
      return none(NurbsSurface)
    ctrlPts.add(pts)
  let multsU = parseUsizeList(parts[8])
  let multsV = parseUsizeList(parts[9])
  let knotsU = parseF64List(parts[10])
  let knotsV = parseF64List(parts[11])
  try:
    some(fromStepKnots(
      degUOpt.get, degVOpt.get, multsU, knotsU, multsV, knotsV, ctrlPts))
  except NurbsError:
    none(NurbsSurface)

# ---------------------------------------------------------------------------
# Face tessellators
# ---------------------------------------------------------------------------

func signedArea2d(pts: seq[(float, float)]): float =
  let n = pts.len
  var a = 0.0
  for i in 0 ..< n:
    let (x0, y0) = pts[i]
    let (x1, y1) = pts[(i + 1) mod n]
    a = a + (x0 * y1 - x1 * y0)
  0.5 * a

func cross2d(a, b, c: (float, float)): float =
  (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

func near2d(a, b: (float, float)): bool =
  abs(a[0] - b[0]) < 1e-9 and abs(a[1] - b[1]) < 1e-9

proc earClipSimple(poly: seq[(float, float)], vids: seq[int]): seq[array[3, int]] =
  var rem: seq[int] = @[]
  for i in 0 ..< poly.len:
    rem.add(i)
  var tris: seq[array[3, int]] = @[]
  var guard = poly.len * poly.len + 16
  while rem.len > 3 and guard > 0:
    dec guard
    let m = rem.len
    var clipped = false
    for i in 0 ..< m:
      let ip = rem[(i + m - 1) mod m]
      let ic = rem[i]
      let inx = rem[(i + 1) mod m]
      let (a, b, c) = (poly[ip], poly[ic], poly[inx])
      if cross2d(a, b, c) <= 1e-11:
        continue
      var anyIn = false
      for k in rem:
        if k == ip or k == ic or k == inx:
          continue
        let p = poly[k]
        if near2d(p, a) or near2d(p, b) or near2d(p, c):
          continue
        if cross2d(a, b, p) >= -1e-10 and cross2d(b, c, p) >= -1e-10 and
            cross2d(c, a, p) >= -1e-10:
          anyIn = true
          break
      if not anyIn:
        if vids[ip] != vids[ic] and vids[ic] != vids[inx] and vids[inx] != vids[ip]:
          tris.add([vids[ip], vids[ic], vids[inx]])
        rem.delete(i)
        clipped = true
        break
    if not clipped:
      var bestI = 0
      var bestVal = cross2d(
        poly[rem[(0 + m - 1) mod m]], poly[rem[0]], poly[rem[(0 + 1) mod m]])
      for i in 1 ..< m:
        let ai = cross2d(
          poly[rem[(i + m - 1) mod m]], poly[rem[i]], poly[rem[(i + 1) mod m]])
        if ai >= bestVal: # max_by keeps the last maximum
          bestVal = ai
          bestI = i
      let ip = rem[(bestI + m - 1) mod m]
      let ic = rem[bestI]
      let inx = rem[(bestI + 1) mod m]
      if vids[ip] != vids[ic] and vids[ic] != vids[inx] and vids[inx] != vids[ip]:
        tris.add([vids[ip], vids[ic], vids[inx]])
      rem.delete(bestI)
  if rem.len == 3:
    let (a, b, c) = (vids[rem[0]], vids[rem[1]], vids[rem[2]])
    if a != b and b != c and c != a:
      tris.add([a, b, c])
  tris

proc tessellatePlanarFace(
    mesh: var PolyMesh,
    origin, normal: Vec3,
    loops: seq[(seq[Vec3], bool)],
    sr: SurfaceRef,
    matId: uint16,
    opId: uint32,
) =
  if loops.len == 0:
    return
  let fbU = if abs(normal.x) < 0.9: Vec3X else: Vec3Y
  let u = normal.cross(fbU).normalized()
  let v = normal.cross(u).normalized()
  let proj = proc(p: Vec3): (float, float) =
    ((p - origin).dot(u), (p - origin).dot(v))

  var outerIdx = 0
  for i, lp in loops:
    let isOut = lp[1]
    if isOut:
      outerIdx = i
      break
  var outer2d: seq[(float, float)] = @[]
  for p in loops[outerIdx][0]:
    outer2d.add(proj(p))
  var outer3d = loops[outerIdx][0]
  if signedArea2d(outer2d) < 0.0:
    outer2d.reverse()
    outer3d.reverse()
  var outerVids: seq[int] = @[]
  for p in outer3d:
    outerVids.add(mesh.addVert(p))

  if loops.len == 1:
    for tri in earClipSimple(outer2d, outerVids):
      let fi = mesh.addFace(@[tri[0], tri[1], tri[2]], opId, some("step_plane"))
      mesh.faces[fi].surface = some(sr)
      mesh.faces[fi].matId = matId
    return

  var stitched2d = outer2d
  var stitchedV = outerVids
  var holes: seq[HoleLoop2d] = @[]
  for li, lp in loops:
    let pts = lp[0]
    if li == outerIdx:
      continue
    var h2: seq[(float, float)] = @[]
    for p in pts:
      h2.add(proj(p))
    var h3 = pts
    if signedArea2d(h2) > 0.0:
      h2.reverse()
      h3.reverse()
    var hv: seq[int] = @[]
    for p in h3:
      hv.add(mesh.addVert(p))
    holes.add((pts: h2, vids: hv))
  holes.sort(proc(a, b: HoleLoop2d): int =
    var ma = NegInf
    for p in a.pts:
      ma = max(ma, p[0])
    var mb = NegInf
    for p in b.pts:
      mb = max(mb, p[0])
    result = totalCmp(mb, ma)
  )

  for hole in holes:
    let h2 = hole.pts
    let hv = hole.vids
    if h2.len == 0:
      continue
    var hStart = 0
    var bestX = h2[0][0]
    for i in 1 ..< h2.len: # max_by keeps the last maximum
      if h2[i][0] >= bestX:
        bestX = h2[i][0]
        hStart = i
    let hp = h2[hStart]
    var bestOi = 0
    var bestDist = hypot(stitched2d[0][0] - hp[0], stitched2d[0][1] - hp[1])
    for i in 1 ..< stitched2d.len: # min_by keeps the first minimum
      let d = hypot(stitched2d[i][0] - hp[0], stitched2d[i][1] - hp[1])
      if d < bestDist:
        bestDist = d
        bestOi = i
    var next2d: seq[(float, float)] = @[]
    var nextV: seq[int] = @[]
    for i in 0 .. bestOi:
      next2d.add(stitched2d[i])
      nextV.add(stitchedV[i])
    for k in 0 .. h2.len:
      let idx = (hStart + k) mod h2.len
      next2d.add(h2[idx])
      nextV.add(hv[idx])
    next2d.add(stitched2d[bestOi])
    nextV.add(stitchedV[bestOi])
    for i in bestOi + 1 ..< stitched2d.len:
      next2d.add(stitched2d[i])
      nextV.add(stitchedV[i])
    stitched2d = next2d
    stitchedV = nextV

  for tri in earClipSimple(stitched2d, stitchedV):
    let fi = mesh.addFace(@[tri[0], tri[1], tri[2]], opId, some("step_plane"))
    mesh.faces[fi].surface = some(sr)
    mesh.faces[fi].matId = matId

func angularSpan(angles: seq[float]): (float, float, bool) =
  if angles.len < 2:
    return (0.0, TAU, true)
  var sorted = angles
  sorted.sort(proc(a, b: float): int = totalCmp(a, b))
  var maxGap = 0.0
  var maxI = 0
  for i in 0 ..< sorted.len:
    let gap =
      if i + 1 < sorted.len: sorted[i + 1] - sorted[i]
      else: TAU + sorted[0] - sorted[i]
    if gap > maxGap:
      maxGap = gap
      maxI = i
  if maxGap < 0.7:
    (0.0, TAU, true)
  else:
    let start = sorted[(maxI + 1) mod sorted.len]
    let sweep = max(TAU - maxGap, 0.05)
    (start, sweep, false)

proc tessellateCylinderFace(
    mesh: var PolyMesh,
    origin, axis: Vec3,
    radius: float,
    sameSense: bool,
    loops: seq[(seq[Vec3], bool)],
    sr: SurfaceRef,
    matId: uint16,
    opId: uint32,
) =
  var allPts: seq[Vec3] = @[]
  for lp in loops:
    let l = lp[0]
    allPts.add(l)
  if allPts.len == 0:
    return
  let ax = axis.normalized()
  let fbU = if abs(ax.x) < 0.9: Vec3X else: Vec3Y
  let u = ax.cross(fbU).normalized()
  let v = ax.cross(u).normalized()

  var zMin = Inf
  var zMax = NegInf
  var angles: seq[float] = @[]
  for p in allPts:
    let d = p - origin
    let z = d.dot(ax)
    zMin = fmin(zMin, z)
    zMax = fmax(zMax, z)
    angles.add(arctan2(d.dot(v), d.dot(u)))
  if zMax - zMin <= 1e-9:
    return

  let (aStart, sweep, isFull) = angularSpan(angles)
  let segs = clamp(int(ceil(sweep / TAU * 24.0)), 6, 32)
  var ring0: seq[int] = @[]
  var ring1: seq[int] = @[]
  let count = if isFull: segs else: segs + 1
  for i in 0 ..< count:
    let a = aStart + sweep * (float(i) / float(segs))
    let (sa, ca) = (sin(a), cos(a))
    let rad = u * (radius * ca) + v * (radius * sa)
    ring0.add(mesh.addVert(origin + ax * zMin + rad))
    ring1.add(mesh.addVert(origin + ax * zMax + rad))
  for i in 0 ..< segs:
    let ni = if isFull: (i + 1) mod segs else: i + 1
    var quad: seq[int] = @[]
    if sameSense:
      quad = @[ring0[i], ring0[ni], ring1[ni], ring1[i]]
    else:
      quad = @[ring0[i], ring1[i], ring1[ni], ring0[ni]]
    let fi = mesh.addFace(quad, opId, some("step_cyl"))
    mesh.faces[fi].surface = some(sr)
    mesh.faces[fi].matId = matId

proc tessellateConeFace(
    mesh: var PolyMesh,
    origin, axis: Vec3,
    baseRadius, semiAngle: float,
    sameSense: bool,
    loops: seq[(seq[Vec3], bool)],
    sr: SurfaceRef,
    matId: uint16,
    opId: uint32,
) =
  var allPts: seq[Vec3] = @[]
  for lp in loops:
    let l = lp[0]
    allPts.add(l)
  if allPts.len == 0:
    return
  let ax = axis.normalized()
  let fbU = if abs(ax.x) < 0.9: Vec3X else: Vec3Y
  let u = ax.cross(fbU).normalized()
  let v = ax.cross(u).normalized()
  let tanA = tan(semiAngle)

  var zMin = Inf
  var zMax = NegInf
  for p in allPts:
    let z = (p - origin).dot(ax)
    zMin = fmin(zMin, z)
    zMax = fmax(zMax, z)
  if zMax - zMin <= 1e-6 and abs(tanA) > 1e-9:
    let zApex = -baseRadius / tanA
    zMin = fmin(zMin, zApex)
    zMax = fmax(zMax, zApex)
  if zMax - zMin <= 1e-9:
    return
  let r0 = max(baseRadius + zMin * tanA, 0.0)
  let r1 = max(baseRadius + zMax * tanA, 0.0)
  let segs = 24
  var ring0: seq[int] = @[]
  var ring1: seq[int] = @[]
  for i in 0 ..< segs:
    let a = TAU * (float(i) / float(segs))
    let (sa, ca) = (sin(a), cos(a))
    ring0.add(mesh.addVert(origin + ax * zMin + u * (r0 * ca) + v * (r0 * sa)))
    ring1.add(mesh.addVert(origin + ax * zMax + u * (r1 * ca) + v * (r1 * sa)))
  for i in 0 ..< segs:
    let ni = (i + 1) mod segs
    var quad: seq[int] = @[]
    if sameSense:
      quad = @[ring0[i], ring0[ni], ring1[ni], ring1[i]]
    else:
      quad = @[ring0[i], ring1[i], ring1[ni], ring0[ni]]
    let fi = mesh.addFace(quad, opId, some("step_cone"))
    mesh.faces[fi].surface = some(sr)
    mesh.faces[fi].matId = matId

proc tessellateSphereFace(
    mesh: var PolyMesh,
    center, axis, refDir: Vec3,
    radius: float,
    sameSense: bool,
    loops: seq[(seq[Vec3], bool)],
    sr: SurfaceRef,
    matId: uint16,
    opId: uint32,
) =
  let z = axis.normalized()
  let x = (refDir - z * refDir.dot(z)).normalized()
  let y = z.cross(x).normalized()
  var latMin = -PI / 2.0
  var latMax = PI / 2.0
  if loops.len > 0:
    let lp = loops[0][0]
    var avgZ = 0.0
    for p in lp:
      avgZ = avgZ + (p - center).dot(z)
    avgZ = avgZ / float(max(lp.len, 1))
    if abs(avgZ) < 1e-4 * radius:
      var sweep = 0.0
      for i in 0 ..< max(lp.len - 1, 0):
        sweep = sweep + (lp[i] - center).cross(lp[i + 1] - center).dot(z)
      if (sweep >= 0.0) == sameSense:
        latMin = 0.0
      else:
        latMax = 0.0
  let uSegs = 24
  let vSegs = 8
  var rings: seq[seq[int]] = @[]
  for j in 0 .. vSegs:
    let phi = latMin + (latMax - latMin) * (float(j) / float(vSegs))
    let (sp, cp) = (sin(phi), cos(phi))
    var ring: seq[int] = @[]
    for i in 0 ..< uSegs:
      let theta = TAU * (float(i) / float(uSegs))
      let (st, ct) = (sin(theta), cos(theta))
      let p = center + (x * (cp * ct) + y * (cp * st) + z * sp) * radius
      ring.add(mesh.addVert(p))
    rings.add(ring)
  for j in 0 ..< vSegs:
    for i in 0 ..< uSegs:
      let ni = (i + 1) mod uSegs
      var quad: seq[int] = @[]
      if sameSense:
        quad = @[rings[j][i], rings[j][ni], rings[j + 1][ni], rings[j + 1][i]]
      else:
        quad = @[rings[j][i], rings[j + 1][i], rings[j + 1][ni], rings[j][ni]]
      let fi = mesh.addFace(quad, opId, some("step_sphere"))
      mesh.faces[fi].surface = some(sr)
      mesh.faces[fi].matId = matId

proc tessellateTorusFace(
    mesh: var PolyMesh,
    center, axis, refDir: Vec3,
    majorR, minorR: float,
    sameSense: bool,
    loops: seq[(seq[Vec3], bool)],
    sr: SurfaceRef,
    matId: uint16,
    opId: uint32,
) =
  let z = axis.normalized()
  let x = (refDir - z * refDir.dot(z)).normalized()
  let y = z.cross(x).normalized()
  var allPts: seq[Vec3] = @[]
  for lp in loops:
    let l = lp[0]
    allPts.add(l)
  var uAngles: seq[float] = @[]
  for p in allPts:
    let d = p - center
    uAngles.add(arctan2(d.dot(y), d.dot(x)))
  var uStart, uSweep: float
  var uFull: bool
  if uAngles.len == 0:
    (uStart, uSweep, uFull) = (0.0, TAU, true)
  else:
    (uStart, uSweep, uFull) = angularSpan(uAngles)
  let uSegs = clamp(int(ceil(uSweep / TAU * 24.0)), 6, 32)
  let vSegs = 16
  let uCnt = if uFull: uSegs else: uSegs + 1
  var rings: seq[seq[int]] = @[]
  for i in 0 ..< uCnt:
    let u = uStart + uSweep * (float(i) / float(uSegs))
    let (su, cu) = (sin(u), cos(u))
    let rad = x * cu + y * su
    let rc = center + rad * majorR
    var ring: seq[int] = @[]
    for j in 0 ..< vSegs:
      let v = TAU * (float(j) / float(vSegs))
      let (sv, cv) = (sin(v), cos(v))
      ring.add(mesh.addVert(rc + rad * (minorR * cv) + z * (minorR * sv)))
    rings.add(ring)
  for i in 0 ..< uSegs:
    let ni = if uFull: (i + 1) mod uSegs else: i + 1
    for j in 0 ..< vSegs:
      let nj = (j + 1) mod vSegs
      var quad: seq[int] = @[]
      if sameSense:
        quad = @[rings[i][j], rings[ni][j], rings[ni][nj], rings[i][nj]]
      else:
        quad = @[rings[i][j], rings[i][nj], rings[ni][nj], rings[ni][j]]
      let fi = mesh.addFace(quad, opId, some("step_torus"))
      mesh.faces[fi].surface = some(sr)
      mesh.faces[fi].matId = matId

# ---------------------------------------------------------------------------
# Colors
# ---------------------------------------------------------------------------

proc findColorRecursive(
    doc: ParsedStep, id: uint64, colours: Table[uint64, StepColor], depth: int
): Option[StepColor] =
  if depth > 8:
    return none(StepColor)
  if colours.hasKey(id):
    return some(colours[id])
  if not doc.entities.hasKey(id):
    return none(StepColor)
  let ent = doc.entities[id]
  for child in extractAllRefs(ent.args):
    let c = doc.findColorRecursive(child, colours, depth + 1)
    if c.isSome:
      return c
  none(StepColor)

proc extractItemColors(doc: ParsedStep): Table[uint64, StepColor] =
  var colourRgb = initTable[uint64, StepColor]()
  for id in sortedIds(doc.entities):
    let ent = doc.entities[id]
    if ent.kind == "COLOUR_RGB":
      let parts = splitTopLevel(ent.args)
      if parts.len >= 4:
        let r = parseStepF64(parts[1])
        let g = parseStepF64(parts[2])
        let b = parseStepF64(parts[3])
        if r.isSome and g.isSome and b.isSome:
          colourRgb[id] = StepColor(
            name: unquoteStep(parts[0]),
            rgb: [
              clamp(r.get, 0.0, 1.0),
              clamp(g.get, 0.0, 1.0),
              clamp(b.get, 0.0, 1.0),
            ],
          )

  var psaColor = initTable[uint64, StepColor]()
  for id in sortedIds(doc.entities):
    if doc.entities[id].kind == "PRESENTATION_STYLE_ASSIGNMENT":
      let col = doc.findColorRecursive(id, colourRgb, 0)
      if col.isSome:
        psaColor[id] = col.get

  for id in sortedIds(doc.entities):
    let ent = doc.entities[id]
    if ent.kind == "STYLED_ITEM":
      let parts = splitTopLevel(ent.args)
      if parts.len >= 3:
        let styleRefs = parseRefList(parts[1])
        let target = parseRef(parts[2])
        if target.isSome:
          for sr in styleRefs:
            var col: Option[StepColor] = none(StepColor)
            if psaColor.hasKey(sr):
              col = some(psaColor[sr])
            else:
              col = doc.findColorRecursive(sr, colourRgb, 0)
            if col.isSome:
              result[target.get] = col.get
              break

# ---------------------------------------------------------------------------
# Summary
# ---------------------------------------------------------------------------

proc summarize(doc: ParsedStep): StepDocumentSummary =
  var products: seq[string] = @[]
  var prodById = initTable[uint64, string]()
  var pdfToProd = initTable[uint64, uint64]()
  var pdToProd = initTable[uint64, uint64]()

  let ids = sortedIds(doc.entities)
  for id in ids:
    let ent = doc.entities[id]
    if ent.kind == "PRODUCT":
      let parts = splitTopLevel(ent.args)
      var name = ""
      if parts.len > 0:
        name = unquoteStep(parts[0])
      if name.len == 0:
        name = "product_" & $id
      prodById[id] = name
      products.add(name)
  for id in ids:
    let ent = doc.entities[id]
    if ent.kind == "PRODUCT_DEFINITION_FORMATION" or
        ent.kind == "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE":
      let parts = splitTopLevel(ent.args)
      if parts.len > 2:
        let pid = parseRef(parts[2])
        if pid.isSome:
          pdfToProd[id] = pid.get
  for id in ids:
    let ent = doc.entities[id]
    if ent.kind == "PRODUCT_DEFINITION":
      let parts = splitTopLevel(ent.args)
      if parts.len > 2:
        let pdfId = parseRef(parts[2])
        if pdfId.isSome and pdfToProd.hasKey(pdfId.get):
          pdToProd[id] = pdfToProd[pdfId.get]

  var assembly: seq[StepAssemblyNode] = @[]
  for id in ids:
    let ent = doc.entities[id]
    if ent.kind == "NEXT_ASSEMBLY_USAGE_OCCURRENCE":
      let parts = splitTopLevel(ent.args)
      var inst = ""
      if parts.len > 1:
        inst = unquoteStep(parts[1])
      elif parts.len > 0:
        inst = unquoteStep(parts[0])
      var parentName = ""
      if parts.len > 3:
        let pd = parseRef(parts[3])
        if pd.isSome and pdToProd.hasKey(pd.get) and prodById.hasKey(pdToProd[pd.get]):
          parentName = prodById[pdToProd[pd.get]]
      var childName = ""
      if parts.len > 4:
        let pd = parseRef(parts[4])
        if pd.isSome and pdToProd.hasKey(pd.get) and prodById.hasKey(pdToProd[pd.get]):
          childName = prodById[pdToProd[pd.get]]
      assembly.add(StepAssemblyNode(
        parent: parentName, child: childName, instanceName: inst))

  let itemColors = extractItemColors(doc)
  var uniqueColors: seq[StepColor] = @[]
  # Rust iterates a HashMap (arbitrary order); first-appearance in entity order
  # is the deterministic equivalent.
  for id in ids:
    let ent = doc.entities[id]
    if ent.kind != "STYLED_ITEM":
      continue
    let parts = splitTopLevel(ent.args)
    if parts.len < 3:
      continue
    let target = parseRef(parts[2])
    if target.isNone or not itemColors.hasKey(target.get):
      continue
    let c = itemColors[target.get]
    var dup = false
    for u in uniqueColors:
      if u.name == c.name and abs(u.rgb[0] - c.rgb[0]) < 1e-4 and
          abs(u.rgb[1] - c.rgb[1]) < 1e-4 and abs(u.rgb[2] - c.rgb[2]) < 1e-4:
        dup = true
        break
    if not dup:
      uniqueColors.add(c)

  var solids: seq[StepSolidSummary] = @[]
  var totalSurfaces = initTable[string, int]()
  var totalCurves = initTable[string, int]()

  for id in ids:
    let ent = doc.entities[id]
    if ent.kind != "MANIFOLD_SOLID_BREP":
      continue
    let parts = splitTopLevel(ent.args)
    var name = ""
    if parts.len > 0:
      name = unquoteStep(parts[0])
    if name.len == 0:
      name = "solid_" & $id
    if parts.len < 2:
      continue
    let shellRef = parseRef(parts[1])
    if shellRef.isNone:
      continue
    let faceIds = doc.shellFaces(shellRef.get)
    var surfs = initTable[string, int]()
    var curves = initTable[string, int]()
    var seenEdges = initTable[uint64, bool]()

    for fid in faceIds:
      let parsed = doc.parseAdvancedFace(fid)
      if parsed.isSome:
        let af = parsed.get
        let sname = doc.surfaceKindName(af.surfId)
        surfs[sname] = surfs.getOrDefault(sname, 0) + 1
        totalSurfaces[sname] = totalSurfaces.getOrDefault(sname, 0) + 1
        for bound in af.bounds:
          let bid = bound[0]
          for edge in doc.boundEdges(bid):
            let ecId = edge[0]
            if not seenEdges.hasKey(ecId):
              seenEdges[ecId] = true
              let ec = doc.parseEdgeCurve(ecId)
              if ec.isSome:
                let cname = doc.curveKindName(ec.get[2])
                curves[cname] = curves.getOrDefault(cname, 0) + 1
                totalCurves[cname] = totalCurves.getOrDefault(cname, 0) + 1
    var color: Option[StepColor] = none(StepColor)
    if itemColors.hasKey(id):
      color = some(itemColors[id])
    elif faceIds.len > 0 and itemColors.hasKey(faceIds[0]):
      color = some(itemColors[faceIds[0]])
    solids.add(StepSolidSummary(
      name: name, faceCount: faceIds.len, surfaces: surfs, curves: curves,
      color: color))

  StepDocumentSummary(
    schema: doc.schema,
    unit: doc.unit.symbol(),
    entityCount: doc.entities.len,
    products: products,
    assembly: assembly,
    colors: uniqueColors,
    solids: solids,
    totalSurfaces: totalSurfaces,
    totalCurves: totalCurves,
  )

# ---------------------------------------------------------------------------
# Tessellation of one solid
# ---------------------------------------------------------------------------

func fmt4(x: float): string = formatFloat(x, ffDecimal, 4)

proc getMat(
    mesh: var PolyMesh, cache: var Table[string, uint16], col: Option[StepColor]
): uint16 =
  if col.isNone:
    return 0
  let c = col.get
  let key = c.name & ":" & fmt4(c.rgb[0]) & "," & fmt4(c.rgb[1]) & "," &
    fmt4(c.rgb[2])
  if cache.hasKey(key):
    return cache[key]
  let name = if c.name.len == 0: "step_mat_" & $cache.len else: c.name
  let id = mesh.addMaterial(material(
    name = name,
    color = [
      float32(c.rgb[0]), float32(c.rgb[1]), float32(c.rgb[2]), 1.0'f32
    ],
    metallic = 0.25'f32,
    roughness = 0.45'f32,
  ))
  cache[key] = id
  id

proc tessellateSolid(
    doc: ParsedStep, msbId, shellId: uint64, itemColors: Table[uint64, StepColor]
): PolyMesh =
  result = newPolyMesh()
  var matCache = initTable[string, uint16]()
  let solidColor =
    if itemColors.hasKey(msbId): some(itemColors[msbId]) else: none(StepColor)

  if solidColor.isSome:
    discard getMat(result, matCache, solidColor)

  let faceIds = doc.shellFaces(shellId)
  for fiIdx, fid in faceIds:
    let parsed = doc.parseAdvancedFace(fid)
    if parsed.isNone:
      continue
    let af = parsed.get
    var col: Option[StepColor] = solidColor
    if itemColors.hasKey(fid):
      col = some(itemColors[fid])
    let matId = getMat(result, matCache, col)
    let opId = uint32(fiIdx) + 1'u32

    let analytic = doc.parseAnalyticSurface(af.surfId)
    if analytic.isSome:
      let surf = analytic.get
      let sId = result.addSurface(surf)
      let sr = newSurfaceRef(sId, af.sameSense)
      let loops = doc.collectFaceLoops(af.bounds)
      case surf.kind
      of skPlane:
        let effN = if af.sameSense: surf.planeNormal else: -surf.planeNormal
        tessellatePlanarFace(
          result, surf.planeOrigin, effN, loops, sr, matId, opId)
      of skCylinder:
        tessellateCylinderFace(
          result, surf.cylOrigin, surf.cylAxis, surf.cylRadius, af.sameSense,
          loops, sr, matId, opId)
      of skCone:
        tessellateConeFace(
          result, surf.coneOrigin, surf.coneAxis, surf.coneBaseRadius,
          surf.coneSemiAngle, af.sameSense, loops, sr, matId, opId)
      of skSphere:
        tessellateSphereFace(
          result, surf.sphereCenter, surf.sphereAxis, surf.sphereRefDir,
          surf.sphereRadius, af.sameSense, loops, sr, matId, opId)
      of skTorus:
        tessellateTorusFace(
          result, surf.torusCenter, surf.torusAxis, surf.torusRefDir,
          surf.torusMajorRadius, surf.torusMinorRadius, af.sameSense, loops, sr,
          matId, opId)
    else:
      let nurbsOpt = doc.parseNurbsSurface(af.surfId)
      if nurbsOpt.isSome:
        let patch = tessellate(
          nurbsOpt.get,
          NurbsTessOptions(uSegs: 16, vSegs: 16, opId: opId),
        )
        let vOff = result.verts.len
        result.verts.add(patch.verts)
        for f in patch.faces:
          var verts: seq[int] = @[]
          for v in f.verts:
            verts.add(v + vOff)
          if not af.sameSense:
            verts.reverse()
          let idx = result.addFace(verts, opId, some("nurbs"))
          result.faces[idx].matId = matId

  if result.verts.len > 0:
    let weldEps = clamp(result.aabb().size().len() * 1e-6, 1e-9, 1e-4)
    result.weldAndClean(weldEps)

# ---------------------------------------------------------------------------
# Scene construction
# ---------------------------------------------------------------------------

func hasPart(s: Scene, name: string): bool =
  name in s.partNames()

proc buildScene(doc: ParsedStep): Scene =
  let itemColors = extractItemColors(doc)
  result = newScene()
  result.strictManifold = false
  result.unit = doc.unit

  var added = 0
  for id in sortedIds(doc.entities):
    let ent = doc.entities[id]
    if ent.kind != "MANIFOLD_SOLID_BREP":
      continue
    let parts = splitTopLevel(ent.args)
    var name = ""
    if parts.len > 0:
      name = unquoteStep(parts[0])
    if name.len == 0:
      name = "solid_" & $id
    if result.hasPart(name):
      name = name & "_" & $id
    if parts.len < 2:
      continue
    let shellRef = parseRef(parts[1])
    if shellRef.isNone:
      continue
    let m = doc.tessellateSolid(id, shellRef.get, itemColors)
    if m.faces.len > 0:
      # Rust `scene.set_part(...)?` surfaces failures as `CadError::Scene`.
      try:
        discard result.setPart(name, m)
      except DrawingbadgerError as e:
        raise newException(CadSceneError, e.msg)
      inc added

  if added == 0:
    for id in sortedIds(doc.entities):
      let ent = doc.entities[id]
      if ent.kind == "B_SPLINE_SURFACE_WITH_KNOTS" or
          (ent.kind == "COMPLEX" and ent.args.contains("B_SPLINE_SURFACE_WITH_KNOTS")):
        let nurbsOpt = doc.parseNurbsSurface(id)
        if nurbsOpt.isSome:
          let m = tessellate(nurbsOpt.get, defaultNurbsTessOptions())
          try:
            discard result.setPart("nurbs_" & $id, m)
          except DrawingbadgerError as e:
            raise newException(CadSceneError, e.msg)
          inc added

  if added == 0:
    raise newException(
      StepParseError, "STEP file contained no importable solids or surfaces")

# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

proc checkUtf8(bytes: string, what: string) =
  # Rust `str::from_utf8` rejects malformed UTF-8; Nim strings are byte
  # buffers, so validate explicitly (with Rust's `Utf8Error` message text).
  let utf8Err = rustUtf8Error(bytes)
  if utf8Err.len > 0:
    raise newException(StepParseError, what & " is not valid UTF-8: " & utf8Err)

## Inspect an ISO 10303-21 STEP file without tessellating geometry.
proc inspectStepBytes*(bytes: string): StepDocumentSummary =
  checkUtf8(bytes, "STEP input")
  let doc = parseStep(bytes)
  doc.summarize()

## Import an ISO 10303-21 STEP file into a scene with named parts, AP214
## colors, declared model units, and preserved `AnalyticSurface` tags.
proc importStepBytes*(bytes: string): StepImportedScene =
  checkUtf8(bytes, "STEP input")
  let doc = parseStep(bytes)
  let summary = doc.summarize()
  let scene = doc.buildScene()
  StepImportedScene(summary: summary, scene: scene)
