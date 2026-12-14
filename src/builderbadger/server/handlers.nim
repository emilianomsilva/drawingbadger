## Route handlers for `POST /v1/eval` and `POST /v1/process`.
##
## Port of `handle_eval` / `handle_process` in
## `crates/drawingbadger-server/src/main.rs`. Script evaluation runs on the
## language layer's `LangScene` (the Rust `eval_script` surface); binary
## formats are produced through the kernel `Scene` the language scene is
## mirrored into, the same bridge the MCP session uses for exports
## (`mcp/session.nim`), because the kernel exporters need the scene's
## unit, pivot and smooth settings. Handlers run in forked worker
## processes (see `server.nim`), so the kernel renderer's shared
## module-level framebuffer pool (`core/render.nim`) is per-worker and
## needs no locking.

import std/[algorithm, json, math, options, strutils, tables, times]

import ../core/[assembly, errors, exporters, importers, invariants, mesh, ops,
  render, units, vecmath]
import ../core/scene as coreScene
import ../lang/[pipe, scene, specs]
import ../mcp/jsoncodec
import ./base64
import ./httpio

proc round2(ms: float): float =
  (ms * 100.0).round() / 100.0

proc execMsHeader(ms: float): string =
  formatFloat(ms, ffDecimal, 2)

# ---------------------------------------------------------------------------
# serde_json `Value::as_*` accessors (see `mcp/session.nim`)
# ---------------------------------------------------------------------------

proc field(req: JsonNode, key: string): Option[JsonNode] =
  if req.kind == JObject and req.hasKey(key):
    some(req[key])
  else:
    none(JsonNode)

proc strField(req: JsonNode, key: string): Option[string] =
  let f = field(req, key)
  if f.isSome and f.get.kind == JString and not jsoncodec.isBigU64(f.get):
    some(f.get.getStr())
  else:
    none(string)

proc boolField(req: JsonNode, key: string, default: bool): bool =
  let f = field(req, key)
  if f.isSome and f.get.kind == JBool: f.get.getBool() else: default

proc u64Of(node: JsonNode): Option[uint64] =
  if node.kind == JInt and node.getInt() >= 0:
    some(uint64(node.getInt()))
  elif node.kind == JString:
    jsoncodec.asBigU64(node)
  else:
    none(uint64)

proc u64Field(req: JsonNode, key: string): Option[uint64] =
  let f = field(req, key)
  if f.isSome: u64Of(f.get) else: none(uint64)

proc f64Of(node: JsonNode): Option[float] =
  case node.kind
  of JInt: some(float(node.getInt()))
  of JFloat: some(node.getFloat())
  of JString:
    let big = jsoncodec.asBigU64(node)
    if big.isSome: some(float(big.get)) else: none(float)
  else:
    none(float)

proc f64Field(req: JsonNode, key: string): Option[float] =
  let f = field(req, key)
  if f.isSome: f64Of(f.get) else: none(float)

proc strListField(req: JsonNode, key: string): seq[string] =
  let f = field(req, key)
  if f.isSome and f.get.kind == JArray:
    for item in f.get.elems:
      if item.kind == JString and not jsoncodec.isBigU64(item):
        result.add item.getStr()

proc sizeOf(req: JsonNode): int =
  let v = u64Field(req, "size").get(512'u64)
  if v > uint64(high(int)): high(int) else: int(v)

proc trimLeadingDots(s: string): string =
  s.strip(leading = true, trailing = false, chars = {'.'})

# ---------------------------------------------------------------------------
# Language scene -> kernel scene bridge (mirrors `mcp/session.nim`)
# ---------------------------------------------------------------------------

proc toCoreScene(scene: LangScene): coreScene.Scene =
  result = coreScene.newScene()
  result.unit = scene.unit
  result.exportSettings.pivot = scene.exportSettings.pivot
  result.exportSettings.smoothDeg = scene.exportSettings.smoothDeg
  var names = scene.partNames()
  let last = scene.lastPartName()
  if last.isSome:
    var ordered: seq[string] = @[]
    for n in names:
      if n != last.get:
        ordered.add n
    ordered.add last.get
    names = ordered
  for name in names:
    discard coreScene.setPart(result, name, scene.parts[name].mesh)
  for name, group in scene.partGroups:
    coreScene.setPartGroup(result, name, group)
  for name, value in scene.scalars:
    coreScene.setScalar(result, name, value)
  for name in scene.consumed:
    coreScene.markConsumedOperand(result, name)
  for setName, entries in scene.instances:
    if entries.len == 0:
      continue
    let proto = entries[0].mesh
    if proto.verts.len == 0 and proto.faces.len == 0:
      continue
    var transforms: seq[Trs] = @[]
    for entry in entries:
      transforms.add entry.trs
    var group = none(string)
    if entries[0].group.isSome:
      group = entries[0].group
    discard coreScene.addInstances(result, setName, proto, transforms, group)

proc renderPng(mesh: PolyMesh, size: int): seq[byte] =
  renderQuadPngBytes(mesh, size)

## The kernel SVG writer escapes attribute quotes; every existing
## surface (CLI, MCP) unescapes them at the boundary, and the reference
## server returns the plain form, so do the same here.
proc blueprintSvg(mesh: PolyMesh, title: string, unit: Unit): seq[byte] =
  bytesOf(renderBlueprintSvgStringWithUnit(mesh, title, unit).replace("\\\"", "\""))

proc binaryResponse(t0: float, fmt: string, body: seq[byte],
    inv: MeshInvariants): HttpResponse =
  HttpResponse(
    status: 200,
    reason: "OK",
    contentType: contentTypeFor(fmt),
    headers: @[
      ("X-Drawingbadger-Exec-Ms", execMsHeader((epochTime() - t0) * 1000.0)),
      ("X-Drawingbadger-Watertight", $inv.watertight),
      ("X-Drawingbadger-NonManifold", $inv.nonManifoldEdges),
      ("X-Drawingbadger-Verts", $inv.verts),
      ("X-Drawingbadger-Faces", $inv.faces),
    ],
    body: body)

# ---------------------------------------------------------------------------
# POST /v1/eval
# ---------------------------------------------------------------------------

proc handleEval*(body: seq[byte]): HttpResponse =
  let t0 = epochTime()
  var req: JsonNode
  try:
    req = parseJsonLine(stringOf(body))
  except JsonParseError as e:
    return errorResponse(400, "Bad Request", "invalid JSON: " & e.msg)

  let code = strField(req, "code")
  if code.isNone:
    return errorResponse(400, "Bad Request", "missing 'code' string")
  let strict = boolField(req, "strict", true)
  let dialectName = strField(req, "dialect").get("pipe")
  var dialect: Dialect
  try:
    dialect = parseDialect(dialectName)
  except DrawingbadgerError as e:
    return errorResponse(400, "Bad Request", e.msg)
  let format = trimLeadingDots(
    strField(req, "format").get("json")).toLowerAscii()
  let size = sizeOf(req)
  let part = strField(req, "part")

  var scene = newLangScene()
  scene.strictManifold = strict
  let unitField = strField(req, "unit")
  if unitField.isSome:
    try:
      scene.unit = parseUnit(unitField.get)
    except DrawingbadgerError as e:
      return errorResponse(400, "Bad Request", e.msg)
  scene.allowFsImport = false
  scene.maxStatements = 1024

  let assetsField = field(req, "assets")
  if assetsField.isSome and assetsField.get.kind == JObject:
    var keys: seq[string] = @[]
    for k in assetsField.get.keys:
      keys.add k
    keys.sort()
    for k in keys:
      let v = assetsField.get[k]
      if v.kind == JString and not jsoncodec.isBigU64(v):
        var bytes: seq[byte]
        try:
          bytes = base64Decode(v.getStr())
        except ValueError as e:
          return errorResponse(400, "Bad Request",
            "asset '" & k & "' base64 decode: " & e.msg)
        scene.insertAsset(k, bytes)

  let prevInv = scene.invariantsMap()
  let tEval = epochTime()
  try:
    evalScript(scene, dialect, code.get)
  except CatchableError as e:
    return errorResponse(422, "Unprocessable Entity", e.msg)
  let evalMs = (epochTime() - tEval) * 1000.0

  # Opt-in assembly fixes after a successful eval, matching the MCP
  # `eval` parameters. The script stays the source of truth: moves/fuses
  # live only in this request's scene and ride along as report lines.
  var solveReport: Option[SolveReport]
  var fuseReport: Option[FuseReport]
  var assemblyLines: seq[string] = @[]
  try:
    if boolField(req, "fix_collisions", false) or
        boolField(req, "seat_gaps", false):
      var sopts = defaultSolveOptions()
      sopts.seatGaps = boolField(req, "seat_gaps", false)
      sopts.pinned = strListField(req, "pinned")
      let clearance = f64Field(req, "solve_clearance").get(0.0)
      if not clearance.isFinite or clearance < 0.0:
        return errorResponse(400, "Bad Request",
          "solve_clearance must be a non-negative number")
      sopts.clearance = clearance
      let rep = scene.solveSceneCollisions(sopts)
      solveReport = some(rep)
      assemblyLines.add summary(rep)
    if boolField(req, "fuse_touching", false):
      if format == "ifc":
        assemblyLines.add("fuse skipped for .ifc export " &
          "(IFC keeps one element per part)")
      else:
        let rep = scene.fuseSceneParts(@[], defaultFuseOptions())
        fuseReport = some(rep)
        assemblyLines.add summary(rep)
  except CatchableError as e:
    return errorResponse(422, "Unprocessable Entity", e.msg)

  var obs = scene.observe(evalMs, some(prevInv))
  for line in assemblyLines:
    obs.text.add "\n" & line
  let ms = (epochTime() - t0) * 1000.0

  if format == "text":
    var resp = textResponse(200, "OK", obs.text)
    resp.headers.add ("X-Drawingbadger-Exec-Ms", execMsHeader(ms))
    return resp
  if format == "json":
    var parts = newJObject()
    for name, inv in obs.parts:
      parts[name] = invariantsJson(inv)
    var warns = newJArray()
    for w in obs.warnings:
      warns.add %w
    var payload = %*{
      "ok": obs.ok,
      "elapsed_ms": round2(ms),
      "text": obs.text,
      "parts": parts,
      "diff": obs.diff,
      "warnings": warns,
    }
    if solveReport.isSome:
      payload["solve"] = solveReportJson(solveReport.get)
    if fuseReport.isSome:
      payload["fuse"] = fuseReportJson(fuseReport.get)
    var resp = jsonResponse(200, "OK", payload)
    resp.headers.add ("X-Drawingbadger-Exec-Ms", execMsHeader(ms))
    return resp

  var core: coreScene.Scene
  var mesh: PolyMesh
  try:
    core = toCoreScene(scene)
    mesh = coreScene.mergedMesh(core, part)
  except CatchableError as e:
    return errorResponse(422, "Unprocessable Entity", e.msg)
  let inv = compute(mesh)
  var outBytes: seq[byte]
  try:
    if format == "png":
      outBytes = renderPng(mesh, size)
    elif format == "svg":
      let title = if part.isSome: part.get else: "DRAWINGBADGER PART"
      outBytes = blueprintSvg(mesh, title, scene.unit)
    else:
      outBytes = coreScene.exportMeshBytes(core, mesh, format)
  except CatchableError as e:
    return errorResponse(400, "Bad Request", e.msg)
  binaryResponse(t0, format, outBytes, inv)

# ---------------------------------------------------------------------------
# POST /v1/process
# ---------------------------------------------------------------------------

proc handleProcess*(body: seq[byte]): HttpResponse =
  let t0 = epochTime()
  var req: JsonNode
  try:
    req = parseJsonLine(stringOf(body))
  except JsonParseError as e:
    return errorResponse(400, "Bad Request", "invalid JSON: " & e.msg)

  let b64 = strField(req, "asset_base64")
  if b64.isNone:
    return errorResponse(400, "Bad Request", "missing 'asset_base64'")
  let inFmt = strField(req, "input_format").get("glb")
  let outFmt = trimLeadingDots(
    strField(req, "output_format").get("glb")).toLowerAscii()
  let size = sizeOf(req)

  var raw: seq[byte]
  try:
    raw = base64Decode(b64.get)
  except ValueError as e:
    return errorResponse(400, "Bad Request", e.msg)
  let yup = field(req, "yup")
  let yupOpt =
    if yup.isSome and yup.get.kind == JBool: some(yup.get.getBool())
    else: none(bool)
  var mesh: PolyMesh
  try:
    mesh = importMeshBytesWithOpts(raw, inFmt, yupOpt)
  except CatchableError as e:
    return errorResponse(422, "Unprocessable Entity", e.msg)

  var outUnit = DefaultUnit
  let unitField = strField(req, "unit")
  if unitField.isSome:
    try:
      outUnit = parseUnit(unitField.get)
    except DrawingbadgerError as e:
      return errorResponse(400, "Bad Request", e.msg)
  # glTF positions are always metres (and `.glb` export scales back to
  # metres), so convert them to the requested unit like `load()` does.
  # `.obj`/`.stl` carry no unit and are read as model units.
  let k = metersPerUnit(outUnit)
  if trimLeadingDots(inFmt).toLowerAscii() == "glb" and k != 1.0:
    let s = 1.0 / k
    mesh.scale(vec3(s, s, s))

  let scaleField = field(req, "scale")
  if scaleField.isSome:
    let node = scaleField.get
    var scaleVec: Option[(float, float, float)]
    let single = f64Of(node)
    if single.isSome:
      scaleVec = some((single.get, single.get, single.get))
    elif node.kind == JArray and node.len == 3:
      let sx = f64Of(node[0])
      let sy = f64Of(node[1])
      let sz = f64Of(node[2])
      if sx.isSome and sy.isSome and sz.isSome:
        scaleVec = some((sx.get, sy.get, sz.get))
    if scaleVec.isNone:
      return errorResponse(400, "Bad Request",
        "'scale' must be a non-zero number or 3-element array [sx, sy, sz]")
    let (sx, sy, sz) = scaleVec.get
    if not sx.isFinite or not sy.isFinite or not sz.isFinite or
        abs(sx) <= 1e-9 or abs(sy) <= 1e-9 or abs(sz) <= 1e-9:
      return errorResponse(400, "Bad Request",
        "'scale' values must be finite and non-zero")
    mesh.scale(vec3(sx, sy, sz))

  if boolField(req, "center_z0", false):
    let bb = mesh.aabb()
    let c = bb.center()
    mesh.translate(vec3(-c.x, -c.y, -bb.min.z))

  let decimateRatio = f64Field(req, "decimate")
  let targetFaces = u64Field(req, "target_faces")
  if decimateRatio.isSome or targetFaces.isSome:
    let ratio = if decimateRatio.isSome: decimateRatio.get else: 1.0
    let goal =
      if targetFaces.isSome:
        let v = targetFaces.get
        some(if v > uint64(high(int)): high(int) else: int(v))
      else:
        none(int)
    try:
      mesh = decimateMesh(mesh, ratio, goal, 1'u32)
    except CatchableError as e:
      return errorResponse(422, "Unprocessable Entity", e.msg)

  let inv = compute(mesh)
  var outBytes: seq[byte]
  try:
    if outFmt == "png":
      outBytes = renderPng(mesh, size)
    elif outFmt == "svg":
      outBytes = blueprintSvg(mesh, "PROCESSED ITEM", outUnit)
    else:
      outBytes = exportMeshBytesWithUnit(mesh, outFmt, outUnit)
  except CatchableError as e:
    return errorResponse(400, "Bad Request", e.msg)
  binaryResponse(t0, outFmt, outBytes, inv)
