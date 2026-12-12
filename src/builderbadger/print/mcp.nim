## Opt-in JSON-RPC 2.0 stdio MCP server for `drawingbadger-print`.
##
## Port of `drawingbadger-print/src/mcp.rs`: four tools (`print_check`,
## `print_prep`, `print_export`, `print_profiles`) over newline-delimited
## JSON-RPC. Framing here is line-based exactly like the Rust server (no
## Content-Length headers); parsing/rendering reuse `mcp/jsoncodec` for
## serde_json-compatible numbers, big-u64 ids, and sorted-key output.
##
## Exposure (Rust parity): the print MCP surface is a mode of its own
## binary, NOT part of the shared `drawingbadger-mcp` server. In the reference,
## `crates/drawingbadger-print/Cargo.toml:7-9` declares `[[bin]] drawingbadger-print`
## and `crates/drawingbadger-print/src/main.rs:793-799` dispatches the first-arg
## `"--mcp"` branch to `mcp::run_mcp_stdio_with_roots`
## (`crates/drawingbadger-print/src/mcp.rs:555`). The `drawingbadger-mcp` crate serves
## only `eval`/`inspect`/`tx`/`export` (`crates/drawingbadger-mcp/src/main.rs:85`
## `tools_schema`) and contains no `print_*` tools, so these tools must
## not be wired into `src/builderbadger/mcp/` — doing so would break that
## server's byte-identical 4-tool parity. `src/drawingbadger_print.nim:586-595`
## mirrors the Rust `--mcp` branch exactly.

import std/[algorithm, json, options, os, strutils, tables]

import ../core/[errors, fs_roots, vecmath]
import ../mcp/jsoncodec
import ./[dfm, errors, export_3mf, lib, orient, profiles, units]

const PrintVersion* = "0.1.0"

type
  McpToolError* = object of CatchableError

proc toolFail(msg: string) {.noreturn.} =
  raise newException(McpToolError, msg)

proc toolsListJson*(): JsonNode =
  %*[
    {
      "name": "print_check",
      "description": "Audit 3D printability (9 DFM checks) on .drawingbadger/.stl/.obj/.glb or Drawingbadger-Pipe script; optional heatmap PNG.",
      "inputSchema": {
        "type": "object",
        "properties": {
          "input": {"type": "string"},
          "printer": {"type": "string"},
          "material": {"type": "string"},
          "unit": {"type": "string", "enum": ["auto", "m", "mm"]},
          "scale": {"type": "number"},
          "heatmap_out": {"type": "string"},
        },
        "required": ["input"],
      },
    },
    {
      "name": "print_prep",
      "description": "Auto-orient part for minimal overhangs/islands and bed stability; optional oriented mesh or heatmap PNG.",
      "inputSchema": {
        "type": "object",
        "properties": {
          "input": {"type": "string"},
          "printer": {"type": "string"},
          "material": {"type": "string"},
          "unit": {"type": "string", "enum": ["auto", "m", "mm"]},
          "scale": {"type": "number"},
          "out": {"type": "string"},
          "heatmap_out": {"type": "string"},
        },
        "required": ["input"],
      },
    },
    {
      "name": "print_export",
      "description": "Export mm-scaled Deflate .3mf (slicer configs + thumbnail), .step, .stl, .obj, or .glb.",
      "inputSchema": {
        "type": "object",
        "properties": {
          "input": {"type": "string"},
          "out": {"type": "string"},
          "printer": {"type": "string"},
          "material": {"type": "string"},
          "unit": {"type": "string", "enum": ["auto", "m", "mm"]},
          "scale": {"type": "number"},
          "orient": {"type": "boolean"},
        },
        "required": ["input", "out"],
      },
    },
    {
      "name": "print_profiles",
      "description": "List built-in FDM/MSLA/SLS printers, materials, and M2-M5 heat-set inserts.",
      "inputSchema": {
        "type": "object",
        "properties": {
          "tech": {"type": "string",
            "enum": ["fdm", "sla", "msla", "sls"]},
        },
      },
    },
  ]

func jsonNum(x: float): JsonNode =
  if x != x or x == Inf or x == NegInf: newJNull() else: %x

# ---------------------------------------------------------------------------
# serde_json::to_string_pretty rendering with Ryu floats
# ---------------------------------------------------------------------------
#
# Tool payloads in the reference are typed structs serialized with
# `serde_json::to_string_pretty`: declaration field order, 2-space indent,
# and ryu float text. Nim's std/json `pretty()` would render floats with
# `$float` semantics, so pretty printing goes through a small local
# renderer that delegates every float to `mcp/jsoncodec.formatJsonFloat`
# (the same verified serde/ryu formatter the envelope `toJsonString`
# uses). Object key order is the JsonNode insertion order, matching the
# Rust struct field order of each payload.

proc escapeJsonStringLocal(s: string): string =
  result = "\""
  for c in s:
    case c
    of '"': result.add "\\\""
    of '\\': result.add "\\\\"
    of '\b': result.add "\\b"
    of '\f': result.add "\\f"
    of '\n': result.add "\\n"
    of '\r': result.add "\\r"
    of '\t': result.add "\\t"
    else:
      if ord(c) < 0x20:
        result.add "\\u00" & toHex(ord(c), 2).toLowerAscii()
      else:
        result.add c
  result.add '"'

proc appendPretty(node: JsonNode, level: int, outp: var string) =
  let indentInner = repeat("  ", level + 1)
  let indentOuter = repeat("  ", level)
  case node.kind
  of JNull:
    outp.add "null"
  of JBool:
    outp.add(if node.getBool(): "true" else: "false")
  of JInt:
    outp.add($node.getInt())
  of JFloat:
    outp.add(formatJsonFloat(node.getFloat()))
  of JString:
    if isBigU64(node):
      outp.add(node.getStr()[BigU64Prefix.len..^1])
    else:
      outp.add(escapeJsonStringLocal(node.getStr()))
  of JArray:
    if node.len == 0:
      outp.add "[]"
    else:
      outp.add("[\n")
      for i in 0..<node.len:
        if i > 0:
          outp.add(",\n")
        outp.add(indentInner)
        appendPretty(node[i], level + 1, outp)
      outp.add("\n" & indentOuter & "]")
  of JObject:
    if node.len == 0:
      outp.add "{}"
    else:
      outp.add("{\n")
      var first = true
      for k in node.keys:
        if not first:
          outp.add(",\n")
        first = false
        outp.add(indentInner)
        outp.add(escapeJsonStringLocal(k))
        outp.add(": ")
        appendPretty(node[k], level + 1, outp)
      outp.add("\n" & indentOuter & "}")

proc sortJsonKeys(node: JsonNode): JsonNode =
  ## Rebuild with alphabetically sorted object keys, matching how the
  ## reference's `json!` macro materializes structs into sorted
  ## serde_json `Value` maps (used by `print_profiles` only; the typed
  ## struct payloads keep declaration order).
  case node.kind
  of JObject:
    result = newJObject()
    var keys: seq[string] = @[]
    for k in node.keys:
      keys.add(k)
    keys.sort()
    for k in keys:
      result[k] = sortJsonKeys(node[k])
  of JArray:
    result = newJArray()
    for item in node.items:
      result.add(sortJsonKeys(item))
  else:
    result = node

proc prettyJsonRyu*(node: JsonNode): string =
  ## `serde_json::to_string_pretty` equivalent: 2-space indent, struct
  ## field (insertion) order, ryu float rendering via `formatJsonFloat`.
  result = ""
  appendPretty(node, 0, result)

proc optStrArg(
    args: JsonNode, keys: openArray[string]
): Option[string] =
  for k in keys:
    if args.hasKey(k):
      let v = args[k]
      if v.kind == JNull:
        continue
      if v.kind != JString or isBigU64(v):
        toolFail("'" & k & "' must be a string")
      return some(v.getStr())
  none(string)

proc optNonemptyStrArg(
    args: JsonNode, keys: openArray[string], fieldName: string
): Option[string] =
  let v = optStrArg(args, keys)
  if v.isSome and v.get.strip().len == 0:
    toolFail("'" & fieldName & "' must not be empty")
  v

proc optF64Arg(args: JsonNode, key: string): Option[float] =
  if not args.hasKey(key) or args[key].kind == JNull:
    return none(float)
  let v = args[key]
  if v.kind == JInt:
    let n = float(v.getInt())
    if not n.isFinite or n <= 0.0:
      toolFail("'" & key & "' must be finite and > 0, got " &
        rustFloat(n))
    return some(n)
  if v.kind == JFloat:
    let n = v.getFloat()
    if not n.isFinite or n <= 0.0:
      toolFail("'" & key & "' must be finite and > 0, got " &
        rustFloat(n))
    return some(n)
  toolFail("'" & key & "' must be a positive finite number")

proc optBoolArg(args: JsonNode, key: string,
    defaultVal: bool): bool =
  if not args.hasKey(key) or args[key].kind == JNull:
    return defaultVal
  let v = args[key]
  if v.kind != JBool:
    toolFail("'" & key & "' must be a boolean")
  v.getBool()

type
  CommonResolved = object
    loadedMm: LoadedInput
    unitScale: UnitScale
    printer: PrinterProfile
    material: MaterialProfile

proc resolveCommon(
    args: JsonNode, roots: seq[string]
): CommonResolved =
  let inputOpt = optStrArg(args, ["input", "path", "file", "code", "script"])
  if inputOpt.isNone:
    toolFail("missing 'input' string")
  let input = inputOpt.get
  let printerId = optStrArg(args,
    ["printer", "printer_id", "profile"]).get(DefaultPrinterId)
  let printerOpt = getPrinter(printerId)
  if printerOpt.isNone:
    unknownPrinter(printerId)
  let printer = printerOpt.get
  let materialOpt = optStrArg(args,
    ["material", "material_id", "filament"])
  let material =
    if materialOpt.isSome:
      let m = getMaterial(materialOpt.get)
      if m.isNone:
        unknownMaterial(materialOpt.get)
      m.get
    else:
      defaultMaterialForPrinter(printer)
  let unitMode =
    block:
      let uo = optStrArg(args, ["unit", "units"])
      if uo.isSome: parseUnitMode(uo.get) else: umAuto
  let scaleMult = optF64Arg(args, "scale")
  let loaded = loadInputOrInlineWithRoots(input, roots)
  let unitScale = loaded.resolveUnitsAndScale(unitMode, scaleMult)
  let loadedMm = loaded.tryScaledToMm(unitScale.scaleToMm)
  CommonResolved(
    loadedMm: loadedMm, unitScale: unitScale,
    printer: printer, material: material)

proc checkOutPaths(roots: seq[string], paths: seq[Option[string]]) =
  for p in paths:
    if p.isSome:
      try:
        checkInsideRoots(roots, p.get, "output path")
      except DrawingbadgerError as e:
        toolFail(e.msg)

func rustIoReasonText(code: int): string =
  case code
  of 2: "No such file or directory (os error 2)"
  of 13: "Permission denied (os error 13)"
  of 17: "File exists (os error 17)"
  of 20: "Not a directory (os error 20)"
  of 21: "Is a directory (os error 21)"
  of 24: "Too many open files (os error 24)"
  of 28: "No space left on device (os error 28)"
  of 30: "Read-only file system (os error 30)"
  of 32: "Broken pipe (os error 32)"
  of 36: "File name too long (os error 36)"
  of 40: "Too many levels of symbolic links (os error 40)"
  else: "os error " & $code

proc writeOutFile(path: string, bytes: seq[byte], what: string) =
  try:
    var s = newString(bytes.len)
    for i, b in bytes:
      s[i] = char(b)
    writeFile(path, s)
  except IOError:
    let code = int(osLastError())
    let reason =
      if dirExists(path): "Is a directory (os error 21)"
      else: rustIoReasonText(code)
    if what.len > 0:
      toolFail("failed writing " & what & " '" & path & "': " & reason)
    toolFail("failed writing '" & path & "': " & reason)

proc checkOutputJson(
    report: DfmReport, partCount: int, unitScale: UnitScale,
    heatmapOut: Option[string],
): JsonNode =
  let compact = compactReport(report)
  var issues = newJArray()
  for iss in compact.issues:
    issues.add(toJson(iss))
  var checksNode = newJObject()
  var checkKeys: seq[string] = @[]
  for k in compact.checks.keys:
    checkKeys.add(k)
  checkKeys.sort()
  for k in checkKeys:
    checksNode[k] = %compact.checks[k].checkStatusName()
  result = %*{
    "printable": report.printable,
    "printer_id": report.printerId,
    "material_id": report.materialId,
    "part_count": partCount,
    "unit_scale": toJson(unitScale),
    "checks": checksNode,
    "issues": issues,
    "stats": toJson(report.stats),
    "ams_swaps": report.stats.amsSwapCount,
    "purge_grams": jsonNum(report.stats.purgeMassG),
  }
  if heatmapOut.isSome:
    result["heatmap_out"] = %heatmapOut.get

proc handlePrintCheck(args: JsonNode, roots: seq[string]): string =
  let heatmapOut = optNonemptyStrArg(args, ["heatmap_out"], "heatmap_out")
  checkOutPaths(roots, @[heatmapOut])
  let resolved = resolveCommon(args, roots)
  let report = resolved.loadedMm.auditLoaded(
    resolved.printer, resolved.material, defaultDfmOptions())
  if heatmapOut.isSome:
    let png = resolved.loadedMm.renderHeatmapPngLoaded(report, 512)
    writeOutFile(heatmapOut.get, png, "heatmap")
  let outJson = checkOutputJson(report,
    resolved.loadedMm.partCount(), resolved.unitScale, heatmapOut)
  prettyJsonRyu(outJson)

proc handlePrintPrep(args: JsonNode, roots: seq[string]): string =
  let outPath = optNonemptyStrArg(
    args, ["out", "output", "out_path"], "out")
  let heatmapOut = optNonemptyStrArg(args, ["heatmap_out"], "heatmap_out")
  checkOutPaths(roots, @[outPath, heatmapOut])
  let resolved = resolveCommon(args, roots)
  var (oriented, orientRes) = resolved.loadedMm.autoOrientMm(
    resolved.printer, resolved.material, defaultDfmOptions())
  if outPath.isSome:
    let ext = splitFile(outPath.get).ext
    let extLow =
      if ext.len > 0: ext[1..^1] else: ""
    var opts = defaultExport3mfOptions()
    opts.partName = oriented.sourceLabel
    opts.scaleToMm = 1.0
    let bytes = oriented.exportToFormatBytes(extLow,
      resolved.printer, resolved.material, opts)
    writeOutFile(outPath.get, bytes, "")
  if heatmapOut.isSome:
    let png = oriented.renderHeatmapPngLoaded(orientRes.report, 512)
    writeOutFile(heatmapOut.get, png, "heatmap")
  var topCandidates: seq[OrientCandidate] = @[]
  for cand in orientRes.candidates:
    if topCandidates.len >= 5:
      break
    topCandidates.add(cand)
  orientRes.candidates = @[]
  let reportJson = checkOutputJson(orientRes.report,
    oriented.partCount(), resolved.unitScale, heatmapOut)
  var topArr = newJArray()
  for cand in topCandidates:
    topArr.add(toJson(cand))
  var outJson = %*{
    "rotated_from_input": orientRes.rotatedFromInput,
    "candidates_evaluated": orientRes.candidatesEvaluated,
    "best": toJson(orientRes.best),
    "top_candidates": topArr,
    "report": reportJson,
  }
  if outPath.isSome:
    outJson["out"] = %outPath.get
  if heatmapOut.isSome:
    outJson["heatmap_out"] = %heatmapOut.get
  prettyJsonRyu(outJson)

proc handlePrintExport(args: JsonNode, roots: seq[string]): string =
  let outPathOpt = optNonemptyStrArg(
    args, ["out", "output", "out_path"], "out")
  if outPathOpt.isNone:
    toolFail("missing 'out' path")
  let outPath = outPathOpt.get
  checkOutPaths(roots, @[some(outPath)])
  let orientFlag = optBoolArg(args, "orient", false)
  let resolved = resolveCommon(args, roots)
  var target: LoadedInput
  if orientFlag:
    let (oriented, _) = resolved.loadedMm.autoOrientMm(
      resolved.printer, resolved.material, defaultDfmOptions())
    target = oriented
  else:
    target = resolved.loadedMm
  let extRaw = splitFile(outPath).ext
  let ext =
    if extRaw.len > 0: extRaw[1..^1].toLowerAscii() else: ""
  var opts = defaultExport3mfOptions()
  opts.partName = target.sourceLabel
  opts.scaleToMm = 1.0
  let bytes = target.exportToFormatBytes(ext,
    resolved.printer, resolved.material, opts)
  writeOutFile(outPath, bytes, "")
  let bb = target.loadedAabb()
  let sz = bb.size()
  let outJson = %*{
    "ok": true,
    "out": outPath,
    "format": ext,
    "output_unit": exportFormatOutputUnit(ext),
    "bytes": bytes.len,
    "printer_id": resolved.printer.id,
    "material_id": resolved.material.id,
    "oriented": orientFlag,
    "unit_scale": toJson(resolved.unitScale),
    "parts": target.partCount(),
    "bbox_min_mm": [jsonNum(bb.min.x), jsonNum(bb.min.y), jsonNum(bb.min.z)],
    "bbox_max_mm": [jsonNum(bb.max.x), jsonNum(bb.max.y), jsonNum(bb.max.z)],
    "size_mm": [jsonNum(sz.x), jsonNum(sz.y), jsonNum(sz.z)],
  }
  prettyJsonRyu(outJson)

proc handlePrintProfiles(args: JsonNode): string =
  let techOpt = optStrArg(args, ["tech", "technology"])
  var tech: Option[Tech] = none(Tech)
  if techOpt.isSome:
    tech = some(parseTech(techOpt.get))
  var printers = newJArray()
  for p in listPrinters(tech):
    printers.add(toJson(p))
  var materials = newJArray()
  for m in listMaterials(tech):
    materials.add(toJson(m))
  var inserts = newJArray()
  for h in listHeatInserts():
    inserts.add(toJson(h))
  # The reference builds this payload with the `json!` macro, i.e. a
  # serde_json `Value`: every object (top level and nested profiles)
  # serializes with sorted keys.
  let payload = %*{
    "heat_inserts": inserts,
    "materials": materials,
    "printers": printers,
  }
  prettyJsonRyu(sortJsonKeys(payload))

proc handleToolCallRaw(
    name: string, args: JsonNode, roots: seq[string]
): string =
  if args.kind != JObject:
    toolFail("'arguments' must be an object")
  case name
  of "print_check": handlePrintCheck(args, roots)
  of "print_prep": handlePrintPrep(args, roots)
  of "print_export": handlePrintExport(args, roots)
  of "print_profiles": handlePrintProfiles(args)
  else: toolFail("unknown tool '" & name & "'")

proc handleToolCallJsonRpc*(
    name: string, args: JsonNode, roots: seq[string]
): string =
  ## Tool dispatch returning the result text or an `ERR: ...` string.
  ## Only reached from this crate's own `--mcp` stdio loop; the shared
  ## `drawingbadger-mcp` server does not serve `print_*` tools (see header).
  try:
    handleToolCallRaw(name, args, roots)
  except McpToolError as e:
    "ERR: " & e.msg
  except PrintError as e:
    "ERR: " & e.msg
  except CatchableError as e:
    "ERR: " & e.msg

proc errorNode(code: int, message: string): JsonNode =
  %*{
    "jsonrpc": "2.0",
    "id": newJNull(),
    "error": {"code": code, "message": message},
  }

proc handleJsonRpcValueWithRoots*(
    req: JsonNode, roots: seq[string]
): Option[JsonNode] =
  if req.kind != JObject:
    return some(errorNode(-32600,
      "invalid request: expected JSON object"))
  if not req.hasKey("id"):
    return none(JsonNode)
  let id = req["id"]
  var methodName = ""
  if req.hasKey("method") and req["method"].kind == JString and
      not isBigU64(req["method"]):
    methodName = req["method"].getStr()
  case methodName
  of "initialize":
    some(%*{
      "jsonrpc": "2.0",
      "id": id,
      "result": {
        "protocolVersion": "2024-11-05",
        "capabilities": {"tools": {}},
        "serverInfo": {
          "name": "drawingbadger-print-mcp",
          "version": PrintVersion,
        },
      },
    })
  of "ping":
    some(%*{"jsonrpc": "2.0", "id": id, "result": {}})
  of "tools/list":
    some(%*{
      "jsonrpc": "2.0",
      "id": id,
      "result": {"tools": toolsListJson()},
    })
  of "tools/call":
    var params: JsonNode = newJNull()
    if req.hasKey("params"):
      params = req["params"]
    if params.kind != JObject:
      return some(%*{
        "jsonrpc": "2.0",
        "id": id,
        "error": {
          "code": -32602,
          "message": "invalid params: expected object",
        },
      })
    var toolName = ""
    var nameOk = false
    if params.hasKey("name") and params["name"].kind == JString and
        not isBigU64(params["name"]):
      toolName = params["name"].getStr()
      nameOk = toolName.strip().len > 0
    if not nameOk:
      return some(%*{
        "jsonrpc": "2.0",
        "id": id,
        "error": {
          "code": -32602,
          "message": "invalid params: missing non-empty tool 'name'",
        },
      })
    var args: JsonNode = newJObject()
    if params.hasKey("arguments") and
        params["arguments"].kind != JNull:
      args = params["arguments"]
    let text = handleToolCallJsonRpc(toolName, args, roots)
    let isError = text.startsWith("ERR:")
    some(%*{
      "jsonrpc": "2.0",
      "id": id,
      "result": {
        "content": [{"type": "text", "text": text}],
        "isError": isError,
      },
    })
  else:
    some(%*{
      "jsonrpc": "2.0",
      "id": id,
      "error": {
        "code": -32601,
        "message": "method not found: " & methodName,
      },
    })

proc handleJsonRpcValue*(req: JsonNode): Option[JsonNode] =
  handleJsonRpcValueWithRoots(req, @[])

proc handleJsonRpcRequestWithRoots*(
    line: string, roots: seq[string]
): Option[string] =
  let trimmed = line.strip()
  if trimmed.len == 0:
    return none(string)
  var req: JsonNode
  try:
    req = parseJsonLine(trimmed)
  except JsonParseError as e:
    return some(toJsonString(errorNode(-32700, "parse error: " & e.msg)))
  let resp = handleJsonRpcValueWithRoots(req, roots)
  if resp.isSome:
    some(toJsonString(resp.get))
  else:
    none(string)

proc handleJsonRpcRequest*(line: string): Option[string] =
  handleJsonRpcRequestWithRoots(line, @[])

proc runMcpStdioWithRoots*(roots: seq[string]) =
  ## Run the stdio server until EOF. Raises `IoPrintError` on stream
  ## failures, mirroring `run_mcp_stdio_with_roots`.
  try:
    for line in stdin.lines:
      let resp = handleJsonRpcRequestWithRoots(line, roots)
      if resp.isSome:
        stdout.writeLine(resp.get)
        stdout.flushFile()
  except IOError as e:
    ioError(e.msg)

proc runMcpStdio*() =
  runMcpStdioWithRoots(@[])

