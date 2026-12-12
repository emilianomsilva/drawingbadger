## JSON-RPC 2.0 stdio MCP server for the CAD companion crate.
##
## Port of `drawingbadger-cad/src/mcp.rs`. Exposes six focused mechanical CAD tools:
## `cad_inspect_step`, `cad_import_step`, `cad_cnc_check`, `cad_iso_fit`,
## `cad_params`, and `cad_probe`.

import std/[algorithm, json, options, os, strutils, tables]
import ./
  [cnc_dfm, errors, fits, json_ser, loader, params, spatial, step_import]
import ../core/[errors, fs_roots, scene]
# Leaf serde-faithful JSON codec from the sibling MCP surface crate. It
# imports only `std/*`, so cad -> mcp/jsoncodec is a one-way dependency
# with no cycle (nothing in `mcp/` imports `cad/` through this module).
import ../mcp/jsoncodec

const CadVersion* = "0.1.0"

type
  ## A tool failure: rendered as `{ "error": msg }` with `isError: true`.
  McpToolError* = object of CatchableError

# ---------------------------------------------------------------------------
# Tool list
# ---------------------------------------------------------------------------

func toolsListJson*(): JsonNode =
  %*[
    {
      "name": "cad_inspect_step",
      "description": "Inspect a STEP (.step/.stp) file or inline STEP text: schema, units, assembly hierarchy, AP214 colors, and analytic/NURBS surface counts.",
      "inputSchema": {
        "type": "object",
        "properties": {
          "input": {"type": "string", "description": "Path to .step/.stp file or inline ISO-10303-21 text"}
        },
        "required": ["input"]
      }
    },
    {
      "name": "cad_import_step",
      "description": "Import a STEP (.step/.stp) file into Drawingbadger geometry (preserving analytic surfaces & colors) and optionally export to .glb/.png/.svg/.3mf/.stl/.obj/.step.",
      "inputSchema": {
        "type": "object",
        "properties": {
          "input": {"type": "string"},
          "out": {"type": "string", "description": "Optional output file path (.glb, .png, .svg, .3mf, .stl, .obj, .step)"},
          "view": {"type": "string", "enum": ["quad", "iso", "front", "back", "right", "left", "top"]},
          "size": {"type": "integer"}
        },
        "required": ["input"]
      }
    },
    {
      "name": "cad_cnc_check",
      "description": "Audit CNC machinability (6 analytic checks: watertight, bore L/D, internal corners, thin walls, standard drills, setups) on .drawingbadger/.step/.glb/.obj/.stl or inline Drawingbadger-Pipe.",
      "inputSchema": {
        "type": "object",
        "properties": {
          "input": {"type": "string"},
          "machine": {"type": "string", "enum": ["3axis", "5axis", "lathe"]},
          "material": {"type": "string", "enum": ["alu6061", "steel304", "brass360", "delrin"]},
          "min_endmill_radius_mm": {"type": "number"},
          "scale_to_mm": {"type": "number"}
        },
        "required": ["input"]
      }
    },
    {
      "name": "cad_iso_fit",
      "description": "Compute an ISO 286-1/2 hole/shaft fit (e.g. nominal_mm=20, hole='H7', shaft='g6') or look up ISO metric fastener clearance/tap/counterbore dims (fastener='M3' or 'all').",
      "inputSchema": {
        "type": "object",
        "properties": {
          "nominal_mm": {"type": "number"},
          "hole": {"type": "string"},
          "shaft": {"type": "string"},
          "fastener": {"type": "string", "description": "Optional metric fastener size (M2..M12 or 'all')"}
        }
      }
    },
    {
      "name": "cad_params",
      "description": "Extract slider parameter schema from a .drawingbadger script, apply bounded overrides, compute variant drift, and optionally evaluate/export updated geometry.",
      "inputSchema": {
        "type": "object",
        "properties": {
          "input": {"type": "string", "description": "Path to .drawingbadger file or inline Drawingbadger-Pipe script"},
          "overrides": {"type": "object", "additionalProperties": {"type": "number"}},
          "enforce_bounds": {"type": "boolean"},
          "out": {"type": "string", "description": "Optional output path (.glb, .step, .3mf, .stl, .svg, .png)"},
          "view": {"type": "string"},
          "size": {"type": "integer"}
        },
        "required": ["input"]
      }
    },
    {
      "name": "cad_probe",
      "description": "Probe the closest analytic surface (Plane, Cylinder diameter/axis, Cone, Sphere, Torus) to a 3D point, or verify persistent Named Spot anchors after a rebuild.",
      "inputSchema": {
        "type": "object",
        "properties": {
          "input": {"type": "string"},
          "point": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
          "part": {"type": "string"},
          "anchors": {
            "type": "array",
            "items": {
              "type": "object",
              "properties": {
                "name": {"type": "string"},
                "part": {"type": "string"},
                "point": {"type": "array", "items": {"type": "number"}},
                "expected_normal": {"type": "array", "items": {"type": "number"}}
              },
              "required": ["name", "point"]
            }
          },
          "pos_tol": {"type": "number"},
          "detach_tol": {"type": "number"},
          "normal_tol_deg": {"type": "number"}
        },
        "required": ["input"]
      }
    }
  ]

# ---------------------------------------------------------------------------
# Request helpers
# ---------------------------------------------------------------------------

func asObj(n: JsonNode): JsonNode =
  if n.kind == JObject: n else: newJObject()

proc reqStr(args: JsonNode, key: string): string =
  if args.kind == JObject and args.hasKey(key) and args[key].kind == JString:
    args[key].getStr
  else:
    raise newException(
      McpToolError, "missing required string argument '" & key & "'")

proc optStr(args: JsonNode, key: string): Option[string] =
  if args.kind == JObject and args.hasKey(key) and args[key].kind == JString:
    some(args[key].getStr)
  else:
    none(string)

proc optFloat(args: JsonNode, key: string): Option[float] =
  if args.kind == JObject and args.hasKey(key) and
      args[key].kind in {JInt, JFloat}:
    some(args[key].getFloat)
  else:
    none(float)

## Rust `std::io::Error` display text: "{os message} (os error {code})".
## Nim's `readFile` raises `IOError` (not `OSError`), so recover the errno
## via `osLastError` while it is still valid in the handler.
proc ioErrorDisplay(e: ref CatchableError): string =
  let code = osLastError()
  if int(code) != 0:
    osErrorMsg(code) & " (os error " & $int(code) & ")"
  else:
    e.msg

proc checkRoot(roots: seq[string], p, what: string) =
  try:
    checkInsideRoots(roots, p, what)
  except DrawingbadgerError as e:
    raise newException(McpToolError, e.msg)

proc loadStepBytesArg(args: JsonNode, roots: seq[string]): string =
  let input = reqStr(args, "input")
  let trimmed = input.strip()
  if trimmed.startsWith("ISO-10303-21;"):
    return trimmed
  checkRoot(roots, trimmed, "input path")
  try:
    readFile(trimmed)
  except IOError as e:
    raise newException(
      McpToolError, "failed to read '" & trimmed & "': " & ioErrorDisplay(e))

proc loadScriptTextArg(args: JsonNode, roots: seq[string]): string =
  let input = reqStr(args, "input")
  let trimmed = input.strip()
  if not trimmed.contains('\n'):
    if fileExists(trimmed):
      checkRoot(roots, trimmed, "input path")
      try:
        return readFile(trimmed)
      except IOError as e:
        raise newException(
          McpToolError, "failed to read '" & trimmed & "': " & ioErrorDisplay(e))
  input

# ---------------------------------------------------------------------------
# Tools
# ---------------------------------------------------------------------------

proc toolInspectStep(args: JsonNode, roots: seq[string]): JsonNode =
  let bytes = loadStepBytesArg(args, roots)
  try:
    toJson(inspectStepBytes(bytes))
  except CadError as e:
    raise newException(McpToolError, cadErrorMessage(e))

proc toolImportStep(args: JsonNode, roots: seq[string]): JsonNode =
  let outStr = optStr(args, "out")
  if outStr.isSome:
    checkRoot(roots, outStr.get, "output path")
  let bytes = loadStepBytesArg(args, roots)
  var imported: StepImportedScene
  try:
    imported = importStepBytes(bytes)
  except CadError as e:
    raise newException(McpToolError, cadErrorMessage(e))
  let parts = imported.scene.partNames()
  var exported = newJNull()
  if outStr.isSome:
    let view = (if optStr(args, "view").isSome: optStr(args, "view").get else: "iso")
    let size =
      if args.kind == JObject and args.hasKey("size") and args["size"].kind == JInt and
          args["size"].getInt >= 0:
        int(args["size"].getInt)
      else:
        512
    try:
      let written = exportSceneToPath(imported.scene, outStr.get, view, size)
      exported = %*{"out": outStr.get, "bytes": written}
    except CadError as e:
      raise newException(McpToolError, cadErrorMessage(e))
  %*{
    "summary": toJson(imported.summary),
    "parts": parts,
    "exported": exported,
  }

proc toolCncCheck(args: JsonNode, roots: seq[string]): JsonNode =
  let input = reqStr(args, "input")
  var opts = defaultCncOptions()
  let machine = optStr(args, "machine")
  if machine.isSome:
    try:
      opts.machine = parseMachine(machine.get)
    except InvalidOptionError as e:
      raise newException(McpToolError, cadErrorMessage(e))
  let materialArg = optStr(args, "material")
  if materialArg.isSome:
    try:
      opts.material = parseMaterial(materialArg.get)
    except InvalidOptionError as e:
      raise newException(McpToolError, cadErrorMessage(e))
  let minR = optFloat(args, "min_endmill_radius_mm")
  if minR.isSome:
    opts.minEndmillRadiusMm = minR.get
  let scale = optFloat(args, "scale_to_mm")
  if scale.isSome:
    opts.scaleToMm = scale.get
  var loaded: LoadedCadInput
  try:
    loaded = loadCadPathOrInlineWithRoots(input, roots)
  except CadError as e:
    raise newException(McpToolError, cadErrorMessage(e))
  var reports: seq[CncReport] = @[]
  try:
    case loaded.kind
    of lkMesh:
      reports.add(auditCncMesh("part", loaded.mesh, opts))
    of lkScene:
      reports = auditCncScene(loaded.scene, opts)
  except CadError as e:
    raise newException(McpToolError, cadErrorMessage(e))
  var machinable = true
  for r in reports:
    if r.overall == ccsFail:
      machinable = false
      break
  var partsArr = newJArray()
  for r in reports:
    partsArr.add(toJson(r))
  %*{"machinable": machinable, "parts": partsArr}

proc toolIsoFit(args: JsonNode): JsonNode =
  let fastener = optStr(args, "fastener")
  if fastener.isSome:
    if cmpIgnoreCase(fastener.get, "all") == 0:
      var arr = newJArray()
      for spec in listMetricFasteners():
        arr.add(toJson(spec))
      return %*{"fasteners": arr}
    try:
      return toJson(lookupMetricFastener(fastener.get))
    except InvalidFitError as e:
      raise newException(McpToolError, cadErrorMessage(e))
  let nominal = optFloat(args, "nominal_mm")
  if nominal.isNone:
    raise newException(
      McpToolError,
      "provide either 'fastener' or ('nominal_mm', 'hole', 'shaft')")
  let hole = reqStr(args, "hole")
  let shaft = reqStr(args, "shaft")
  try:
    toJson(computeIsoFit(nominal.get, hole, shaft))
  except InvalidFitError as e:
    raise newException(McpToolError, cadErrorMessage(e))

proc toolParams(args: JsonNode, roots: seq[string]): JsonNode =
  let outStr = optStr(args, "out")
  if outStr.isSome:
    checkRoot(roots, outStr.get, "output path")
  let script = loadScriptTextArg(args, roots)
  let baseline = extractParams(script)
  var overrides = initTable[string, float]()
  if args.kind == JObject and args.hasKey("overrides") and
      args["overrides"].kind == JObject:
    # Rust iterates a `BTreeMap`, so the first bad override (sorted key
    # order) is the one reported.
    var keys: seq[string] = @[]
    for k in args["overrides"].keys:
      keys.add(k)
    keys.sort()
    for k in keys:
      let v = args["overrides"][k]
      if v.kind notin {JInt, JFloat}:
        raise newException(McpToolError, "override '" & k & "' must be a number")
      overrides[k] = v.getFloat
  var enforceBounds = true
  if args.kind == JObject and args.hasKey("enforce_bounds") and
      args["enforce_bounds"].kind == JBool:
    enforceBounds = args["enforce_bounds"].getBool

  if overrides.len == 0 and outStr.isNone:
    return %*{"schema": toJson(baseline), "deltas": newJArray()}

  let deltas = diffParams(baseline, overrides)
  var evalRes: ParamEvalResult
  try:
    evalRes = evalWithParamsWithRoots(
      script, overrides, enforceBounds, false, roots)
  except CadError as e:
    raise newException(McpToolError, cadErrorMessage(e))
  var deltasArr = newJArray()
  for d in deltas:
    deltasArr.add(toJson(d))
  var exported = newJNull()
  if outStr.isSome:
    let view = (if optStr(args, "view").isSome: optStr(args, "view").get else: "iso")
    let size =
      if args.kind == JObject and args.hasKey("size") and args["size"].kind == JInt and
          args["size"].getInt >= 0:
        int(args["size"].getInt)
      else:
        512
    try:
      let written = exportSceneToPath(evalRes.scene, outStr.get, view, size)
      exported = %*{"out": outStr.get, "bytes": written}
    except CadError as e:
      raise newException(McpToolError, cadErrorMessage(e))
  %*{
    "schema": toJson(evalRes.schema),
    "deltas": deltasArr,
    "parts": evalRes.scene.partNames(),
    "exported": exported,
  }

proc toolProbe(args: JsonNode, roots: seq[string]): JsonNode =
  let input = reqStr(args, "input")
  var loaded: LoadedCadInput
  try:
    loaded = loadCadPathOrInlineWithRoots(input, roots)
  except CadError as e:
    raise newException(McpToolError, cadErrorMessage(e))

  if args.kind == JObject and args.hasKey("anchors"):
    var anchors: seq[NamedAnchor] = @[]
    if args["anchors"].kind != JArray:
      raise newException(McpToolError, "invalid anchors: expected an array")
    for item in args["anchors"]:
      try:
        anchors.add(namedAnchorFromJson(item))
      except ValueError as e:
        raise newException(McpToolError, "invalid anchors: " & e.msg)
    let posTol =
      if optFloat(args, "pos_tol").isSome: optFloat(args, "pos_tol").get else: 0.25
    let detachTol =
      if optFloat(args, "detach_tol").isSome: optFloat(args, "detach_tol").get else: 5.0
    let normalTolDeg =
      if optFloat(args, "normal_tol_deg").isSome:
        optFloat(args, "normal_tol_deg").get
      else:
        10.0
    var s: Scene
    case loaded.kind
    of lkScene:
      s = loaded.scene
    of lkMesh:
      s = newScene()
      s.strictManifold = false
      # Rust `.map_err(|e| e.to_string())` on `set_part` (SceneError text).
      try:
        discard s.setPart("part", loaded.mesh)
      except DrawingbadgerError as e:
        raise newException(McpToolError, e.msg)
    let results = verifyAnchors(s, anchors, posTol, detachTol, normalTolDeg)
    var arr = newJArray()
    for r in results:
      arr.add(toJson(r))
    return %*{"anchors": arr}

  if args.kind != JObject or not args.hasKey("point") or
      args["point"].kind != JArray:
    raise newException(
      McpToolError, "provide either 'point': [x,y,z] or 'anchors': [...]")
  let ptArr = args["point"]
  if ptArr.len != 3:
    raise newException(
      McpToolError, "'point' must be an array of 3 numbers [x, y, z]")
  var point: array[3, float]
  for i in 0 .. 2:
    if ptArr[i].kind notin {JInt, JFloat}:
      raise newException(McpToolError, "point[" & $i & "] must be a number")
    point[i] = ptArr[i].getFloat
  let partFilter = optStr(args, "part")
  try:
    case loaded.kind
    of lkScene:
      return toJson(probeSceneSurface(loaded.scene, point, partFilter))
    of lkMesh:
      let name = if partFilter.isSome: partFilter.get else: "part"
      return toJson(probeMeshSurface(name, loaded.mesh, point))
  except CadError as e:
    raise newException(McpToolError, cadErrorMessage(e))

proc dispatchTool(name: string, args: JsonNode, roots: seq[string]): JsonNode =
  case name
  of "cad_inspect_step": toolInspectStep(args, roots)
  of "cad_import_step": toolImportStep(args, roots)
  of "cad_cnc_check": toolCncCheck(args, roots)
  of "cad_iso_fit": toolIsoFit(args)
  of "cad_params": toolParams(args, roots)
  of "cad_probe": toolProbe(args, roots)
  else: raise newException(McpToolError, "unknown tool '" & name & "'")

# ---------------------------------------------------------------------------
# JSON-RPC 2.0
# ---------------------------------------------------------------------------

proc handleRequestWithRoots*(
    req: JsonNode, roots: seq[string]
): Option[JsonNode] =
  if req.kind != JObject or not req.hasKey("id"):
    return none(JsonNode) # notifications get no response
  let meth =
    if req.hasKey("method") and req["method"].kind == JString:
      req["method"].getStr
    else:
      ""
  if meth.startsWith("notifications/"):
    return none(JsonNode)
  let id = req["id"]

  var resp: JsonNode
  case meth
  of "initialize":
    resp = %*{
      "jsonrpc": "2.0",
      "id": id,
      "result": {
        "protocolVersion": "2024-11-05",
        "capabilities": {"tools": {}},
        "serverInfo": {"name": "drawingbadger-cad", "version": CadVersion},
      },
    }
  of "ping":
    resp = %*{"jsonrpc": "2.0", "id": id, "result": {}}
  of "tools/list":
    resp = %*{"jsonrpc": "2.0", "id": id, "result": {"tools": toolsListJson()}}
  of "tools/call":
    var paramsObj = newJObject()
    if req.hasKey("params") and req["params"].kind == JObject:
      paramsObj = req["params"]
    let toolName =
      if paramsObj.hasKey("name") and paramsObj["name"].kind == JString:
        paramsObj["name"].getStr
      else:
        ""
    let args =
      if paramsObj.hasKey("arguments"): paramsObj["arguments"]
      else: newJObject()
    var payload: JsonNode
    var isError = false
    try:
      payload = dispatchTool(toolName, args, roots)
    except McpToolError as e:
      payload = %*{"error": e.msg}
      isError = true
    except CadError as e:
      payload = %*{"error": cadErrorMessage(e)}
      isError = true
    except CatchableError as e:
      payload = %*{"error": e.msg}
      isError = true
    let text = sortKeys(payload).pretty
    resp = %*{
      "jsonrpc": "2.0",
      "id": id,
      "result": {
        "content": [{"type": "text", "text": text}],
        "isError": isError,
      },
    }
  else:
    resp = %*{
      "jsonrpc": "2.0",
      "id": id,
      "error": {"code": -32601, "message": "Method not found: " & meth},
    }
  some(sortKeys(resp))

## Handle a single JSON-RPC 2.0 request (unrestricted filesystem access).
proc handleRequest*(req: JsonNode): Option[JsonNode] =
  handleRequestWithRoots(req, @[])

## Handle one raw stdio line and return the serialized response line (no
## trailing newline), or `none` for blank lines and notifications. Parsing
## uses the shared serde-faithful codec (`mcp/jsoncodec.parseJsonLine`), so
## malformed frames answer with Rust `serde_json` error text and columns;
## responses serialize with the same codec (`toJsonString`: sorted keys,
## ryu-style floats, raw big-u64 integers), matching Rust's
## `writeln!(out, "{resp}")` on a serde_json `Value`.
proc handleLineWithRoots*(line: string, roots: seq[string]): Option[string] =
  let trimmed = line.strip()
  if trimmed.len == 0:
    return none(string)
  var req: JsonNode
  try:
    req = parseJsonLine(trimmed)
  except JsonParseError as e:
    let err = %*{
      "jsonrpc": "2.0",
      "id": newJNull(),
      "error": {"code": -32700, "message": "Parse error: " & e.msg},
    }
    return some(toJsonString(err))
  let resp = handleRequestWithRoots(req, roots)
  if resp.isSome:
    some(toJsonString(resp.get))
  else:
    none(string)

## Handle one raw stdio line without filesystem restrictions.
proc handleLine*(line: string): Option[string] =
  handleLineWithRoots(line, @[])

## Run the JSON-RPC 2.0 MCP server on stdin/stdout until EOF.
proc runStdioServerWithRoots*(roots: seq[string]) =
  for line in stdin.lines:
    let resp = handleLineWithRoots(line, roots)
    if resp.isSome:
      stdout.write(resp.get & "\n")
      stdout.flushFile()

## Run the stdio server without root restrictions.
proc runStdioServer*() =
  runStdioServerWithRoots(@[])
