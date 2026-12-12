## `drawingbadger-print`: CLI and opt-in MCP binary for 3D printing DFM audit,
## orientation, diagnostic heatmaps, and slicer-ready `.3mf` / `.step` export.
##
## Port of `drawingbadger-print/src/main.rs`: subcommand dispatch, flags, exit
## codes (0 success, 1 runtime error, 2 usage error, 3 DFM fail) and output
## formatting.

import std/[algorithm, json, math, options, os, strutils, tables]

import builderbadger/cli/format
import builderbadger/core/[errors, fs_roots, vecmath]
import builderbadger/print/[dfm, errors, export_3mf, lib, mcp, orient,
  profiles, units]

const PrintVersion = "0.1.0"

type
  CliError = object of CatchableError
    code: int

proc usageErr(msg: string) {.noreturn.} =
  let e = newException(CliError, msg)
  e.code = 2
  raise e

proc cliErrFromPrint(e: ref PrintError): ref CliError =
  let code =
    if e of UnknownPrinterError or e of UnknownMaterialError or
        e of UnknownHeatInsertError or e of InvalidUnitError:
      2
    else:
      1
  result = newException(CliError, e.msg)
  result.code = code

proc helpText(): string =
  "drawingbadger-print " & PrintVersion &
    " — pure-Nim 3D printing DFM audit, orientation & .3mf/.step export\n" &
    "\n" &
    "USAGE:\n" &
    "drawingbadger-print check <input|-> [--printer <id>] [--material <id>] [--unit m|mm|auto] [--scale <f64>] [--heatmap <path.png>] [--skip-wall-thickness] [--layer-height <f64>] [--nozzle <f64>] [--json] [--detail summary|compact|full] [--include-faces]\n" &
    "drawingbadger-print orient <input|-> [--printer <id>] [--material <id>] [--unit m|mm|auto] [--scale <f64>] [--layer-height <f64>] [--nozzle <f64>] [--out <path>] [--json] [--detail summary|compact|full] [--include-faces]\n" &
    "drawingbadger-print export <input|-> --out <path.(3mf|step|stl|obj|glb)> [--printer <id>] [--material <id>] [--unit m|mm|auto] [--scale <f64>] [--layer-height <f64>] [--nozzle <f64>] [--orient] [--no-thumbnail] [--modifier <part>] [--json]\n" &
    "drawingbadger-print profiles [--tech fdm|sla|msla|sls] [--json]\n" &
    "drawingbadger-print --mcp [--root DIR]...   (or DRAWINGBADGER_MCP_ROOT=DIR[:DIR]) limit MCP file access to DIR\n" &
    "drawingbadger-print --version\n" &
    "drawingbadger-print --help"

type
  JsonDetail = enum
    jdSummary, jdCompact, jdFull

  CommonFlags = object
    input: Option[string]
    printer: string
    material: Option[string]
    unit: UnitMode
    scale: Option[float]
    json: bool
    layerHeight: Option[float]
    nozzle: Option[float]

func defaultCommonFlags(): CommonFlags =
  CommonFlags(
    input: none(string), printer: DefaultPrinterId,
    material: none(string), unit: umAuto, scale: none(float),
    json: false, layerHeight: none(float), nozzle: none(float))

func splitFlag(arg: string): (string, Option[string]) =
  let eqIdx = arg.find('=')
  if eqIdx >= 0:
    (arg[0..<eqIdx], some(arg[eqIdx + 1..^1]))
  else:
    (arg, none(string))

proc nextValue(
    args: seq[string], idx: var int, inline: Option[string], flag: string
): string =
  if inline.isSome:
    idx += 1
    return inline.get
  if idx + 1 >= args.len:
    usageErr(flag & " requires a value")
  let val = args[idx + 1]
  idx += 2
  val

proc parseRustF64(s: string): Option[float] =
  ## Rust `f64::from_str` grammar (no underscores).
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
    some(parseFloat(s))
  except ValueError:
    none(float)

proc parsePosF64(raw: string, flag: string): float =
  let parsed = parseRustF64(raw)
  if parsed.isNone:
    usageErr(flag & " requires a valid number, got '" & raw & "'")
  let val = parsed.get
  if not val.isFinite or val <= 0.0:
    usageErr(flag & " must be finite and > 0, got " & raw)
  val

proc parseBoundedF64(
    raw: string, flag: string, minV: float, maxV: float
): float =
  let val = parsePosF64(raw, flag)
  if val < minV or val > maxV:
    usageErr(flag & " must be in [" & rustFloat(minV) & ", " &
      rustFloat(maxV) & "] mm, got " & raw)
  val

proc parseCommonFlag(
    flag: string, inline: Option[string], args: seq[string],
    idx: var int, common: var CommonFlags,
): bool =
  case flag
  of "--printer":
    common.printer = nextValue(args, idx, inline, flag)
    true
  of "--material":
    common.material = some(nextValue(args, idx, inline, flag))
    true
  of "--unit":
    let v = nextValue(args, idx, inline, flag)
    common.unit = parseUnitMode(v)
    true
  of "--scale":
    let v = nextValue(args, idx, inline, flag)
    common.scale = some(parsePosF64(v, flag))
    true
  of "--layer-height":
    let v = nextValue(args, idx, inline, flag)
    common.layerHeight = some(parseBoundedF64(v, flag, 0.005, 1.2))
    true
  of "--nozzle":
    let v = nextValue(args, idx, inline, flag)
    common.nozzle = some(parseBoundedF64(v, flag, 0.05, 5.0))
    true
  of "--json":
    if inline.isSome:
      usageErr("--json does not take a value")
    common.json = true
    idx += 1
    true
  else:
    false

proc parseDetail(raw: string): JsonDetail =
  case raw.strip().toLowerAscii()
  of "summary": jdSummary
  of "compact": jdCompact
  of "full": jdFull
  else:
    usageErr("--detail must be summary, compact, or full (got '" &
      raw.strip().toLowerAscii() & "')")

proc resolvePrinterAndMaterial(
    printerId: string, materialId: Option[string]
): (PrinterProfile, MaterialProfile) =
  let printerOpt = getPrinter(printerId)
  if printerOpt.isNone:
    unknownPrinter(printerId)
  let printer = printerOpt.get
  let material =
    if materialId.isSome:
      let m = getMaterial(materialId.get)
      if m.isNone:
        unknownMaterial(materialId.get)
      m.get
    else:
      defaultMaterialForPrinter(printer)
  (printer, material)

func statusTag(status: DfmCheckStatus): string =
  status.checkStatusName()

func fmt1(v: float): string = formatFloat(v, ffDecimal, 1)
func fmt2(v: float): string = formatFloat(v, ffDecimal, 2)
func fmt3(v: float): string = formatFloat(v, ffDecimal, 3)
func fmt0(v: float): string =
  result = formatFloat(v, ffDecimal, 0)
  if result.endsWith("."):
    result = result[0..^2]

func boolText(b: bool): string =
  if b: "true" else: "false"

proc checkJsonPayload(
    report: DfmReport, detail: JsonDetail, unit: UnitScale
): JsonNode =
  var base: JsonNode
  case detail
  of jdSummary: base = toJson(summaryReport(report))
  of jdCompact: base = toJson(compactReport(report))
  of jdFull: base = toJson(report)
  base["unit"] = toJson(unit)
  base["ams_swaps"] = %report.stats.amsSwapCount
  base["purge_grams"] = %report.stats.purgeMassG
  base

proc orientJsonPayload(
    printer: PrinterProfile, material: MaterialProfile, unit: UnitScale,
    res: OrientResult, detail: JsonDetail, outPath: Option[string],
): JsonNode =
  var reportNode: JsonNode
  case detail
  of jdSummary: reportNode = toJson(summaryReport(res.report))
  of jdCompact: reportNode = toJson(compactReport(res.report))
  of jdFull: reportNode = toJson(res.report)
  var candidates = newJArray()
  for cand in res.candidates:
    candidates.add(toJson(cand))
  result = %*{
    "printer_id": printer.id,
    "material_id": material.id,
    "unit": toJson(unit),
    "rotated_from_input": res.rotatedFromInput,
    "candidates_evaluated": res.candidatesEvaluated,
    "best": toJson(res.best),
    "report": reportNode,
    "ams_swaps": res.report.stats.amsSwapCount,
    "purge_grams": res.report.stats.purgeMassG,
  }
  if outPath.isSome:
    result["out_path"] = %outPath.get
  result["candidates"] = candidates

proc runCheck(args: seq[string]): int =
  var common = defaultCommonFlags()
  var heatmapPath: Option[string] = none(string)
  var skipWallThickness = false
  var detail = jdCompact
  var i = 0
  while i < args.len:
    let raw = args[i]
    let (flag, inline) = splitFlag(raw)
    if parseCommonFlag(flag, inline, args, i, common):
      continue
    case flag
    of "--heatmap":
      heatmapPath = some(nextValue(args, i, inline, flag))
    of "--skip-wall-thickness":
      if inline.isSome:
        usageErr("--skip-wall-thickness does not take a value")
      skipWallThickness = true
      i += 1
    of "--detail":
      let v = nextValue(args, i, inline, flag)
      detail = parseDetail(v)
    of "--include-faces":
      if inline.isSome:
        usageErr("--include-faces does not take a value")
      detail = jdFull
      i += 1
    else:
      if raw != "-" and raw.startsWith("-"):
        usageErr("unknown flag '" & raw & "' for check")
      if common.input.isSome:
        usageErr("unexpected positional argument '" & raw & "'")
      common.input = some(raw)
      i += 1
  if common.input.isNone:
    usageErr("missing <input> path (or '-' for stdin)")
  let inputArg = common.input.get
  let (printer, material) =
    resolvePrinterAndMaterial(common.printer, common.material)
  let loaded = loadInputPath(inputArg)
  let unit = loaded.resolveUnitsAndScale(common.unit, common.scale)
  let mmInput = loaded.tryScaledToMm(unit.scaleToMm)
  var opts = defaultDfmOptions()
  opts.layerHeightMm = common.layerHeight
  opts.nozzleMm = common.nozzle
  opts.skipWallThickness = skipWallThickness
  let report = mmInput.auditLoaded(printer, material, opts)
  if heatmapPath.isSome:
    let png = mmInput.renderHeatmapPngLoaded(report, 512)
    writeFileBytesRaw(heatmapPath.get, png)
  if common.json:
    let payload = checkJsonPayload(report, detail, unit)
    stdout.writeLine(payload.pretty())
  else:
    let verdict = if report.printable: "PASS" else: "FAIL"
    stdout.writeLine(verdict &
      " printer=" & report.printerId &
      " material=" & report.materialId &
      " size=" & fmt1(report.stats.sizeMm[0]) & "x" &
      fmt1(report.stats.sizeMm[1]) & "x" &
      fmt1(report.stats.sizeMm[2]) & "mm" &
      " vol=" & fmt2(report.stats.volumeCm3) & "cm3" &
      " mass=" & fmt1(report.stats.totalMassG) & "g" &
      " time=" & fmt1(report.stats.totalTimeMin) & "min" &
      " swaps=" & $report.stats.amsSwapCount &
      " purge=" & fmt2(report.stats.purgeMassG) & "g")
    var checkKeys: seq[string] = @[]
    for k in report.checks.keys:
      checkKeys.add(k)
    checkKeys.sort()
    for name in checkKeys:
      stdout.writeLine("  check " & name & ": " &
        statusTag(report.checks[name]))
    for iss in report.issues:
      stdout.writeLine("  [" & iss.severity.severityName() & "] " &
        iss.check & ": " & iss.message)
    if heatmapPath.isSome:
      stdout.writeLine("  heatmap: " & heatmapPath.get)
  if report.printable: 0 else: 3

proc runOrient(args: seq[string]): int =
  var common = defaultCommonFlags()
  var outPath: Option[string] = none(string)
  var detail = jdCompact
  var i = 0
  while i < args.len:
    let raw = args[i]
    let (flag, inline) = splitFlag(raw)
    if parseCommonFlag(flag, inline, args, i, common):
      continue
    case flag
    of "--out", "-o":
      outPath = some(nextValue(args, i, inline, flag))
    of "--detail":
      let v = nextValue(args, i, inline, flag)
      detail = parseDetail(v)
    of "--include-faces":
      if inline.isSome:
        usageErr("--include-faces does not take a value")
      detail = jdFull
      i += 1
    else:
      if raw != "-" and raw.startsWith("-"):
        usageErr("unknown flag '" & raw & "' for orient")
      if common.input.isSome:
        usageErr("unexpected positional argument '" & raw & "'")
      common.input = some(raw)
      i += 1
  if common.input.isNone:
    usageErr("missing <input> path (or '-' for stdin)")
  let inputArg = common.input.get
  let (printer, material) =
    resolvePrinterAndMaterial(common.printer, common.material)
  let loaded = loadInputPath(inputArg)
  let unit = loaded.resolveUnitsAndScale(common.unit, common.scale)
  let mmInput = loaded.tryScaledToMm(unit.scaleToMm)
  var dfmOpts = defaultDfmOptions()
  dfmOpts.layerHeightMm = common.layerHeight
  dfmOpts.nozzleMm = common.nozzle
  let (oriented, orientRes) =
    mmInput.autoOrientMm(printer, material, dfmOpts)
  if outPath.isSome:
    let p = outPath.get
    let extRaw = splitFile(p).ext
    let ext = if extRaw.len > 0: extRaw[1..^1] else: ""
    var opts3mf = defaultExport3mfOptions()
    opts3mf.partName = oriented.sourceLabel
    opts3mf.scaleToMm = 1.0
    opts3mf.layerHeightMm = common.layerHeight
    opts3mf.nozzleMm = common.nozzle
    let bytes = oriented.exportToFormatBytes(ext, printer, material,
      opts3mf)
    writeFileBytesRaw(p, bytes)
  if common.json:
    let payload = orientJsonPayload(
      printer, material, unit, orientRes, detail, outPath)
    stdout.writeLine(payload.pretty())
  else:
    stdout.writeLine(
      "ORIENT printer=" & printer.id &
      " material=" & material.id &
      " rotated=" & boolText(orientRes.rotatedFromInput) &
      " source=" & orientRes.best.source &
      " score=" & fmt3(orientRes.best.score) &
      " rot_deg=[" & fmt1(orientRes.best.rotationDeg[0]) & "," &
      fmt1(orientRes.best.rotationDeg[1]) & "," &
      fmt1(orientRes.best.rotationDeg[2]) & "]" &
      " overhang_mm2=" & fmt2(orientRes.best.overhangAreaMm2) &
      " bed_mm2=" & fmt2(orientRes.best.bedContactAreaMm2) &
      " printable=" & boolText(orientRes.report.printable))
    if outPath.isSome:
      stdout.writeLine("  out: " & outPath.get)
  0

proc runExport(args: seq[string]): int =
  var common = defaultCommonFlags()
  var outPath: Option[string] = none(string)
  var orientFlag = false
  var includeThumbnail = true
  var modifierParts: seq[string] = @[]
  var i = 0
  while i < args.len:
    let raw = args[i]
    let (flag, inline) = splitFlag(raw)
    if parseCommonFlag(flag, inline, args, i, common):
      continue
    case flag
    of "--out", "-o":
      outPath = some(nextValue(args, i, inline, flag))
    of "--orient":
      if inline.isSome:
        usageErr("--orient does not take a value")
      orientFlag = true
      i += 1
    of "--no-thumbnail":
      if inline.isSome:
        usageErr("--no-thumbnail does not take a value")
      includeThumbnail = false
      i += 1
    of "--modifier":
      modifierParts.add(nextValue(args, i, inline, flag))
    else:
      if raw != "-" and raw.startsWith("-"):
        usageErr("unknown flag '" & raw & "' for export")
      if common.input.isSome:
        usageErr("unexpected positional argument '" & raw & "'")
      common.input = some(raw)
      i += 1
  if common.input.isNone:
    usageErr("missing <input> path (or '-' for stdin)")
  if outPath.isNone:
    usageErr("export requires --out <path>")
  let inputArg = common.input.get
  let outStr = outPath.get
  let (printer, material) =
    resolvePrinterAndMaterial(common.printer, common.material)
  let loaded = loadInputPath(inputArg)
  let unit = loaded.resolveUnitsAndScale(common.unit, common.scale)
  let mmInput = loaded.tryScaledToMm(unit.scaleToMm)
  var target: LoadedInput
  if orientFlag:
    var dfmOpts = defaultDfmOptions()
    dfmOpts.layerHeightMm = common.layerHeight
    dfmOpts.nozzleMm = common.nozzle
    let (oriented, _) = mmInput.autoOrientMm(printer, material, dfmOpts)
    target = oriented
  else:
    target = mmInput
  let extRaw = splitFile(outStr).ext
  let ext =
    if extRaw.len > 0: extRaw[1..^1].toLowerAscii() else: ""
  var opts3mf = defaultExport3mfOptions()
  opts3mf.partName = target.sourceLabel
  opts3mf.scaleToMm = 1.0
  opts3mf.layerHeightMm = common.layerHeight
  opts3mf.nozzleMm = common.nozzle
  opts3mf.modifierParts = modifierParts
  opts3mf.includeThumbnail = includeThumbnail
  let bytes = target.exportToFormatBytes(ext, printer, material, opts3mf)
  writeFileBytesRaw(outStr, bytes)
  let bb = target.loadedAabb()
  let sz = bb.size()
  if common.json:
    let payload = %*{
      "ok": true,
      "out": outStr,
      "format": ext,
      "output_unit": exportFormatOutputUnit(ext),
      "bytes": bytes.len,
      "printer_id": printer.id,
      "material_id": material.id,
      "oriented": orientFlag,
      "unit": toJson(unit),
      "parts": target.partCount(),
      "bbox_min_mm": [bb.min.x, bb.min.y, bb.min.z],
      "bbox_max_mm": [bb.max.x, bb.max.y, bb.max.z],
      "size_mm": [sz.x, sz.y, sz.z],
    }
    stdout.writeLine(payload.pretty())
  else:
    stdout.writeLine(
      "OK exported '" & outStr & "' (" & $bytes.len &
      " bytes, format=" & ext &
      ", parts=" & $target.partCount() &
      ", size=" & fmt1(sz.x) & "x" & fmt1(sz.y) & "x" &
      fmt1(sz.z) & "mm, oriented=" & boolText(orientFlag) & ")")
  0

proc runProfiles(args: seq[string]): int =
  var tech: Option[Tech] = none(Tech)
  var asJson = false
  var i = 0
  while i < args.len:
    let raw = args[i]
    let (flag, inline) = splitFlag(raw)
    case flag
    of "--tech":
      let v = nextValue(args, i, inline, flag)
      tech = some(parseTech(v))
    of "--json":
      if inline.isSome:
        usageErr("--json does not take a value")
      asJson = true
      i += 1
    else:
      usageErr("unknown argument '" & raw & "' for profiles")
  let printers = listPrinters(tech)
  let materials = listMaterials(tech)
  let inserts = listHeatInserts()
  if asJson:
    var printersArr = newJArray()
    for p in printers:
      printersArr.add(toJson(p))
    var materialsArr = newJArray()
    for m in materials:
      materialsArr.add(toJson(m))
    var insertsArr = newJArray()
    for h in inserts:
      insertsArr.add(toJson(h))
    let payload = %*{
      "printers": printersArr,
      "materials": materialsArr,
      "heat_inserts": insertsArr,
    }
    stdout.writeLine(payload.pretty())
  else:
    stdout.writeLine("Printers (" & $printers.len & "):")
    for p in printers:
      let idPadded = p.id & repeat(' ', max(22 - p.id.len, 0))
      stdout.writeLine("  " & idPadded & " " &
        p.tech.techDebugName() & " " &
        p.kinematics.kinematicsDebugName() & " " &
        fmt1(p.buildVolumeMm[0]) & "x" & fmt1(p.buildVolumeMm[1]) &
        "x" & fmt1(p.buildVolumeMm[2]) & "mm nozzle=" &
        fmt2(p.defaultNozzleMm) & "mm")
    stdout.writeLine("Materials (" & $materials.len & "):")
    for m in materials:
      let idPadded = m.id & repeat(' ', max(12 - m.id.len, 0))
      stdout.writeLine("  " & idPadded & " " &
        m.tech.techDebugName() & " density=" &
        fmt2(m.densityGCm3) & "g/cm3 overhang<=" &
        fmt0(m.maxOverhangDeg) &
        "deg min_wall=" & fmt2(m.minWallMm) & "mm")
    stdout.writeLine("Heat-Set Inserts (" & $inserts.len & "):")
    for h in inserts:
      let idPadded = h.id & repeat(' ', max(10 - h.id.len, 0))
      stdout.writeLine("  " & idPadded & " pilot=" &
        fmt1(h.pilotHoleMm) & "mm depth=" & fmt1(h.blindDepthMm) &
        "mm min_boss=" & fmt1(h.minBossOdMm) & "mm")
  0

proc runCli(args: seq[string]): int =
  if args.len == 0 or args[0] in ["-h", "--help", "help"]:
    stdout.writeLine(helpText())
    return 0
  case args[0]
  of "-V", "--version", "version":
    stdout.writeLine("drawingbadger-print " & PrintVersion)
    0
  of "--mcp":
    var envRoot: Option[string] = none(string)
    if existsEnv(RootEnv):
      envRoot = some(getEnv(RootEnv))
    var roots: seq[string] = @[]
    try:
      roots = parseMcpRootArgs(args[1..^1], envRoot)
    except DrawingbadgerError as e:
      usageErr(e.msg)
    runMcpStdioWithRoots(roots)
    0
  of "check":
    runCheck(args[1..^1])
  of "orient":
    runOrient(args[1..^1])
  of "export":
    runExport(args[1..^1])
  of "profiles":
    runProfiles(args[1..^1])
  else:
    usageErr("unknown subcommand '" & args[0] &
      "'. Run `drawingbadger-print --help`.")

proc main() =
  let args = commandLineParams()
  try:
    let code = runCli(args)
    if code != 0:
      quit(code)
  except CliError as e:
    stderr.writeLine("ERR: " & normalizeGotFloats(e.msg))
    quit(e.code)
  except PrintError as e:
    let wrapped = cliErrFromPrint(e)
    stderr.writeLine("ERR: " & normalizeGotFloats(wrapped.msg))
    quit(wrapped.code)
  except DrawingbadgerError as e:
    stderr.writeLine("ERR: " & normalizeGotFloats(e.msg))
    quit(1)
  except CatchableError as e:
    stderr.writeLine("ERR: " & normalizeGotFloats(e.msg))
    quit(1)

when isMainModule:
  main()
