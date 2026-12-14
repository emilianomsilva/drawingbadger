## Command-line surface for the CAD companion crate.
##
## Port of `drawingbadger-cad/src/main.rs`: inspect-step, import-step, cnc-check, fit,
## hardware, params, probe, and the opt-in `--mcp` stdio server.

import std/[algorithm, json, math, options, os, strutils, tables]
import ./
  [cnc_dfm, errors, fits, json_ser, loader, mcp, params, rustfmt, spatial,
   step_import]
import ../core/[errors, fs_roots, scene]

const CliVersion = "0.1.0"

type
  ## CLI failure carrying the process exit code.
  CliErr = object of CatchableError
    exitCode: int

const
  ExitOk = 0
  ExitRuntimeErr = 1
  ExitUsageErr = 2
  ExitDfmFail = 3

## Output sinks: tests redirect these to capture CLI text/JSON.
var cliOut*: File = stdout
var cliErr*: File = stderr

proc usageErr(msg: string): ref CliErr =
  result = newException(CliErr, msg)
  result.exitCode = ExitUsageErr

proc runtimeErr(msg: string): ref CliErr =
  result = newException(CliErr, msg)
  result.exitCode = ExitRuntimeErr

proc fromCadError(e: ref CatchableError): ref CliErr =
  let msg = cadErrorMessage(e)
  var code = ExitRuntimeErr
  if e of InvalidOptionError or e of InvalidFitError:
    code = ExitUsageErr
  result = newException(CliErr, msg)
  result.exitCode = code

# ---------------------------------------------------------------------------
# Rust-compatible formatting helpers
# ---------------------------------------------------------------------------

proc fmtF(x: float, prec: int): string =
  formatFloat(x, ffDecimal, prec)

proc padRight(s: string, width: int): string =
  if s.len >= width: s else: s & spaces(width - s.len)

proc padLeft(s: string, width: int): string =
  if s.len >= width: s else: spaces(width - s.len) & s

proc debugFitClass(c: FitClass): string =
  case c
  of fitClearance: "Clearance"
  of fitTransition: "Transition"
  of fitInterference: "Interference"

proc debugCheckStatus(s: CncCheckStatus): string =
  case s
  of ccsPass: "Pass"
  of ccsWarn: "Warn"
  of ccsFail: "Fail"

# ---------------------------------------------------------------------------
# Help
# ---------------------------------------------------------------------------

proc printHelp() =
  cliOut.writeLine "drawingbadger-cad " & CliVersion &
    " — pure-Nim STEP/NURBS import, CNC DFM, ISO 286 fits, parametric schemas & spatial probing"
  cliOut.writeLine ""
  cliOut.writeLine "USAGE:"
  cliOut.writeLine "  drawingbadger-cad inspect-step <file.step> [--json]"
  cliOut.writeLine "  drawingbadger-cad import-step <file.step> [--out <path.(glb|step|3mf|stl|obj|svg|png)>] [--view quad|iso|front|top] [--size <px>] [--json]"
  cliOut.writeLine "  drawingbadger-cad cnc-check <file.(drawingbadger|step|glb|obj|stl)> [--machine 3axis|5axis|lathe] [--material alu6061|steel304|brass360|delrin] [--min-endmill-r <mm>] [--scale <f64>] [--json]"
  cliOut.writeLine "  drawingbadger-cad fit <nominal_mm> <hole_band> <shaft_band> [--json]"
  cliOut.writeLine "  drawingbadger-cad hardware [<M2..M12>] [--json]"
  cliOut.writeLine "  drawingbadger-cad params <script.dbadger> [--set <name>=<val>]... [--no-bounds] [--out <path>] [--view <v>] [--size <px>] [--json]"
  cliOut.writeLine "  drawingbadger-cad probe <file.(drawingbadger|step|glb|obj|stl)> --point <x,y,z> [--part <name>] [--json]"
  cliOut.writeLine "  drawingbadger-cad --mcp [--root DIR]...   (or DRAWINGBADGER_MCP_ROOT=DIR[:DIR]) limit MCP file access to DIR"
  cliOut.writeLine "  drawingbadger-cad --version"
  cliOut.writeLine "  drawingbadger-cad --help"

# ---------------------------------------------------------------------------
# Subcommands
# ---------------------------------------------------------------------------

proc osErrLastText(): string =
  let code = osLastError()
  osErrorMsg(code) & " (os error " & $int(code) & ")"

proc ioErrText(e: ref OSError): string =
  let code = e.errorCode
  osErrorMsg(OSErrorCode(code)) & " (os error " & $int(code) & ")"

proc parseUsizeArg(s: string, flag: string): int =
  # Rust `parse::<usize>()`: whole string, no underscores/whitespace. The
  # parser spans the full u64 range; values above the Nim `int` range
  # saturate (the renderer clamps its size to 128..2048 anyway), exactly
  # like the main CLI's parser.
  let v = parseRustUsize(s)
  if v.isNone:
    raise usageErr("invalid " & flag & " '" & s & "'")
  if v.get > uint64(high(int)):
    high(int)
  else:
    int(v.get)

proc parseF64Arg(s: string, what: string): float =
  # Rust `parse::<f64>()`: whole string, no underscores/whitespace.
  let v = parseRustF64(s)
  if v.isNone:
    raise usageErr("invalid " & what & " '" & s & "'")
  v.get

proc cmdInspectStep(args: seq[string]): int =
  var input = ""
  var haveInput = false
  var jsonOut = false
  for a in args:
    if a == "--json":
      jsonOut = true
    elif a.startsWith("-"):
      raise usageErr("unknown flag '" & a & "'")
    elif not haveInput:
      input = a
      haveInput = true
    else:
      raise usageErr("unexpected argument '" & a & "'")
  if not haveInput:
    raise usageErr("missing <file.step>")
  var bytes: string
  try:
    bytes = readFile(input)
  except IOError:
    raise runtimeErr("read '" & input & "': " & osErrLastText())
  except OSError as e:
    raise runtimeErr("read '" & input & "': " & ioErrText(e))
  var summary: StepDocumentSummary
  try:
    summary = inspectStepBytes(bytes)
  except CadError as e:
    raise fromCadError(e)
  if jsonOut:
    cliOut.writeLine toJson(summary).pretty
  else:
    cliOut.writeLine "STEP " & summary.schema & "  unit=" & summary.unit & "  entities=" &
      $summary.entityCount & "  solids=" & $summary.solids.len &
      "  assembly_links=" & $summary.assembly.len & "  colors=" &
      $summary.colors.len
    for s in summary.solids:
      var keys: seq[string] = @[]
      for k in s.surfaces.keys:
        keys.add(k)
      keys.sort()
      var surfs: seq[string] = @[]
      for k in keys:
        surfs.add(k & "=" & $s.surfaces[k])
      var col = ""
      if s.color.isSome:
        let c = s.color.get
        col = " color=(" & fmtF(c.rgb[0], 2) & "," & fmtF(c.rgb[1], 2) &
          "," & fmtF(c.rgb[2], 2) & ")"
      cliOut.writeLine "  - " & s.name & " (faces=" & $s.faceCount & col & "): " &
        surfs.join(", ")
  ExitOk

proc cmdImportStep(args: seq[string]): int =
  var input = ""
  var haveInput = false
  var outPath: Option[string] = none(string)
  var view = "iso"
  var size = 512
  var jsonOut = false
  var i = 0
  while i < args.len:
    case args[i]
    of "--json":
      jsonOut = true
    of "--out":
      inc i
      if i >= args.len:
        raise usageErr("--out requires a path")
      outPath = some(args[i])
    of "--view":
      inc i
      if i >= args.len:
        raise usageErr("--view requires a value")
      view = args[i]
    of "--size":
      inc i
      if i >= args.len:
        raise usageErr("--size requires a pixel integer")
      size = parseUsizeArg(args[i], "--size")
    else:
      if args[i].startsWith("-"):
        raise usageErr("unknown flag '" & args[i] & "'")
      if not haveInput:
        input = args[i]
        haveInput = true
      else:
        raise usageErr("unexpected argument '" & args[i] & "'")
    inc i
  if not haveInput:
    raise usageErr("missing <file.step>")
  var bytes: string
  try:
    bytes = readFile(input)
  except IOError:
    raise runtimeErr("read '" & input & "': " & osErrLastText())
  except OSError as e:
    raise runtimeErr("read '" & input & "': " & ioErrText(e))
  var imported: StepImportedScene
  try:
    imported = importStepBytes(bytes)
  except CadError as e:
    raise fromCadError(e)
  let partNames = imported.scene.partNames()
  var exported: Option[(string, int)] = none((string, int))
  if outPath.isSome:
    try:
      let written = exportSceneToPath(imported.scene, outPath.get, view, size)
      exported = some((outPath.get, written))
    except CadError as e:
      raise fromCadError(e)
  if jsonOut:
    var payload = %*{
      "summary": toJson(imported.summary),
      "parts": %partNames,
      "exported": newJNull(),
    }
    if exported.isSome:
      payload["exported"] = %*{"out": exported.get[0], "bytes": exported.get[1]}
    cliOut.writeLine sortKeys(payload).pretty
  else:
    cliOut.writeLine "Imported " & $partNames.len & " part(s) from '" & input & "' (unit=" &
      imported.summary.unit & "): " & partNames.join(", ")
    if exported.isSome:
      cliOut.writeLine "Wrote " & exported.get[0] & " (" & $exported.get[1] & " bytes)"
  ExitOk

proc cmdCncCheck(args: seq[string]): int =
  var input = ""
  var haveInput = false
  var opts = defaultCncOptions()
  var jsonOut = false
  var i = 0
  while i < args.len:
    case args[i]
    of "--json":
      jsonOut = true
    of "--machine":
      inc i
      if i >= args.len:
        raise usageErr("--machine requires a value")
      try:
        opts.machine = parseMachine(args[i])
      except CadError as e:
        raise fromCadError(e)
    of "--material":
      inc i
      if i >= args.len:
        raise usageErr("--material requires a value")
      try:
        opts.material = parseMaterial(args[i])
      except CadError as e:
        raise fromCadError(e)
    of "--min-endmill-r":
      inc i
      if i >= args.len:
        raise usageErr("--min-endmill-r requires mm")
      opts.minEndmillRadiusMm = parseF64Arg(args[i], "--min-endmill-r")
    of "--scale":
      inc i
      if i >= args.len:
        raise usageErr("--scale requires a number")
      opts.scaleToMm = parseF64Arg(args[i], "--scale")
    else:
      if args[i].startsWith("-"):
        raise usageErr("unknown flag '" & args[i] & "'")
      if not haveInput:
        input = args[i]
        haveInput = true
      else:
        raise usageErr("unexpected argument '" & args[i] & "'")
    inc i
  if not haveInput:
    raise usageErr("missing <file>")
  var loaded: LoadedCadInput
  try:
    loaded = loadCadPath(input)
  except CadError as e:
    raise fromCadError(e)
  var reports: seq[CncReport] = @[]
  try:
    case loaded.kind
    of lkMesh:
      reports.add(auditCncMesh("part", loaded.mesh, opts))
    of lkScene:
      reports = auditCncScene(loaded.scene, opts)
  except CadError as e:
    raise fromCadError(e)
  var allMachinable = true
  for r in reports:
    if r.overall == ccsFail:
      allMachinable = false
  if jsonOut:
    var partsArr = newJArray()
    for r in reports:
      partsArr.add(toJson(r))
    cliOut.writeLine sortKeys(%*{"machinable": allMachinable, "parts": partsArr}).pretty
  else:
    for report in reports:
      cliOut.writeLine "CNC DFM [" & report.partName & " | " & report.machine.label() &
        " / " & report.material.debugName & "]  overall=" &
        debugCheckStatus(report.overall) & "  setups=" & $report.estimatedSetups &
        "  size=[" & fmtF(report.sizeMm[0], 1) & " x " & fmtF(report.sizeMm[1], 1) &
        " x " & fmtF(report.sizeMm[2], 1) & " mm]"
      for c in report.checks:
        let badge =
          case c.status
          of ccsPass: "PASS"
          of ccsWarn: "WARN"
          of ccsFail: "FAIL"
        cliOut.writeLine "  [" & badge & "] " & c.id & ": " & c.summary
        if c.hint.isSome:
          cliOut.writeLine "         hint: " & c.hint.get
  if allMachinable: ExitOk else: ExitDfmFail

proc cmdFit(args: seq[string]): int =
  var pos: seq[string] = @[]
  var jsonOut = false
  for a in args:
    if a == "--json":
      jsonOut = true
    elif a.startsWith("-"):
      raise usageErr("unknown flag '" & a & "'")
    else:
      pos.add(a)
  if pos.len != 3:
    raise usageErr("usage: drawingbadger-cad fit <nominal_mm> <hole_band> <shaft_band> [--json]")
  let nominal = parseF64Arg(pos[0], "nominal diameter")
  var fit: IsoFitResult
  try:
    fit = computeIsoFit(nominal, pos[1], pos[2])
  except CadError as e:
    raise fromCadError(e)
  if jsonOut:
    cliOut.writeLine toJson(fit).pretty
  else:
    cliOut.writeLine "ISO 286 " & fit.fitDesignation & " (" & fmtF(fit.nominalMm, 3) &
      " mm): " & debugFitClass(fit.fitClass)
    cliOut.writeLine "  Hole  " & fit.hole.symbol & ": " & signedF64(fit.hole.lowerUm, 1) &
      " .. " & signedF64(fit.hole.upperUm, 1) & " um (" &
      fmtF(fit.hole.minMm, 4) & " .. " & fmtF(fit.hole.maxMm, 4) & " mm)"
    cliOut.writeLine "  Shaft " & fit.shaft.symbol & ": " & signedF64(fit.shaft.lowerUm, 1) &
      " .. " & signedF64(fit.shaft.upperUm, 1) & " um (" &
      fmtF(fit.shaft.minMm, 4) & " .. " & fmtF(fit.shaft.maxMm, 4) & " mm)"
    cliOut.writeLine "  Clearance: min " & signedF64(fit.minClearanceUm, 1) & " um .. max " &
      signedF64(fit.maxClearanceUm, 1) & " um"
  ExitOk

proc cmdHardware(args: seq[string]): int =
  var size: Option[string] = none(string)
  var jsonOut = false
  for a in args:
    if a == "--json":
      jsonOut = true
    elif a.startsWith("-"):
      raise usageErr("unknown flag '" & a & "'")
    elif size.isNone:
      size = some(a)
    else:
      raise usageErr("unexpected argument '" & a & "'")
  if size.isSome:
    var spec: MetricFastenerSpec
    try:
      spec = lookupMetricFastener(size.get)
    except CadError as e:
      raise fromCadError(e)
    if jsonOut:
      cliOut.writeLine toJson(spec).pretty
    else:
      cliOut.writeLine spec.size & " (pitch " & fmtF(spec.pitchMm, 2) & " mm): tap=" &
        fmtF(spec.tapDrillMm, 2) & " mm, clearance(close/norm/loose)=" &
        fmtF(spec.clearanceCloseMm, 1) & "/" & fmtF(spec.clearanceNormalMm, 1) &
        "/" & fmtF(spec.clearanceLooseMm, 1) & " mm, SHCS cbore=O" &
        fmtF(spec.shcsCounterboreDiaMm, 1) & "x" &
        fmtF(spec.shcsCounterboreDepthMm, 1) & " mm, hex nut AF=" &
        fmtF(spec.hexNutAcrossFlatsMm, 1) & "x" &
        fmtF(spec.hexNutThicknessMm, 1) & " mm"
  else:
    let all = listMetricFasteners()
    if jsonOut:
      var arr = newJArray()
      for spec in all:
        arr.add(toJson(spec))
      cliOut.writeLine arr.pretty
    else:
      for spec in all:
        cliOut.writeLine padRight(spec.size, 4) & " tap=" & padLeft(fmtF(spec.tapDrillMm, 2), 4) &
          "  clear=" & fmtF(spec.clearanceCloseMm, 1) & "/" &
          fmtF(spec.clearanceNormalMm, 1) & "/" &
          fmtF(spec.clearanceLooseMm, 1) & "  cbore=O" &
          fmtF(spec.shcsCounterboreDiaMm, 1) & "x" &
          fmtF(spec.shcsCounterboreDepthMm, 1) & "  nut_AF=" &
          fmtF(spec.hexNutAcrossFlatsMm, 1)
  ExitOk

proc cmdParams(args: seq[string]): int =
  var input = ""
  var haveInput = false
  var overrides = initTable[string, float]()
  var enforceBounds = true
  var outPath: Option[string] = none(string)
  var view = "iso"
  var size = 512
  var jsonOut = false
  var i = 0
  while i < args.len:
    case args[i]
    of "--json":
      jsonOut = true
    of "--no-bounds":
      enforceBounds = false
    of "--set":
      inc i
      if i >= args.len:
        raise usageErr("--set requires <name>=<value>")
      let kv = args[i]
      let eq = kv.find('=')
      if eq < 0:
        raise usageErr("invalid --set '" & kv & "' (use name=val)")
      let k = kv[0 ..< eq]
      let v = kv[eq + 1 .. ^1]
      let val = parseRustF64(v)
      if val.isNone:
        raise usageErr("invalid number '" & v & "' for '" & k & "'")
      overrides[k.strip()] = val.get
    of "--out":
      inc i
      if i >= args.len:
        raise usageErr("--out requires a path")
      outPath = some(args[i])
    of "--view":
      inc i
      if i >= args.len:
        raise usageErr("--view requires a value")
      view = args[i]
    of "--size":
      inc i
      if i >= args.len:
        raise usageErr("--size requires a pixel integer")
      size = parseUsizeArg(args[i], "--size")
    else:
      if args[i].startsWith("-"):
        raise usageErr("unknown flag '" & args[i] & "'")
      if not haveInput:
        input = args[i]
        haveInput = true
      else:
        raise usageErr("unexpected argument '" & args[i] & "'")
    inc i
  if not haveInput:
    raise usageErr("missing <script.dbadger>")
  var script: string
  try:
    script = readFile(input)
  except IOError:
    raise runtimeErr("read '" & input & "': " & osErrLastText())
  except OSError as e:
    raise runtimeErr("read '" & input & "': " & ioErrText(e))
  let baseline = extractParams(script)
  let deltas = diffParams(baseline, overrides)

  if overrides.len == 0 and outPath.isNone:
    if jsonOut:
      cliOut.writeLine toJson(baseline).pretty
    else:
      for p in baseline.params:
        cliOut.writeLine "  " & padRight(p.name, 16) & " = " &
          padRight(displayF64(p.value), 8) & " [" &
          debugF64(p.min.get(0.0)) & ".." & debugF64(p.max.get(0.0)) & "] " &
          (if p.unit.isSome: p.unit.get else: "")
    return ExitOk

  var evalRes: ParamEvalResult
  try:
    evalRes = evalWithParams(script, overrides, enforceBounds, false)
  except CadError as e:
    raise fromCadError(e)
  var exported: Option[(string, int)] = none((string, int))
  if outPath.isSome:
    try:
      let written = exportSceneToPath(evalRes.scene, outPath.get, view, size)
      exported = some((outPath.get, written))
    except CadError as e:
      raise fromCadError(e)
  if jsonOut:
    var deltasArr = newJArray()
    for d in deltas:
      deltasArr.add(toJson(d))
    var payload = %*{
      "schema": toJson(evalRes.schema),
      "deltas": deltasArr,
      "parts": %evalRes.scene.partNames(),
      "exported": newJNull(),
    }
    if exported.isSome:
      payload["exported"] = %*{"out": exported.get[0], "bytes": exported.get[1]}
    cliOut.writeLine sortKeys(payload).pretty
  else:
    cliOut.writeLine "Evaluated " & $evalRes.scene.partNames().len & " part(s) with " &
      $deltas.len & " override(s)"
    for d in deltas:
      cliOut.writeLine "  " & d.name & " : " & displayF64(d.baseline) & " -> " &
        displayF64(d.current) & " (" & signedF64(d.delta, 3) & ")"
    if exported.isSome:
      cliOut.writeLine "Wrote " & exported.get[0] & " (" & $exported.get[1] & " bytes)"
  ExitOk

proc cmdProbe(args: seq[string]): int =
  var input = ""
  var haveInput = false
  var point: Option[array[3, float]] = none(array[3, float])
  var part: Option[string] = none(string)
  var jsonOut = false
  var i = 0
  while i < args.len:
    case args[i]
    of "--json":
      jsonOut = true
    of "--part":
      inc i
      if i >= args.len:
        raise usageErr("--part requires a part name")
      part = some(args[i])
    of "--point":
      inc i
      if i >= args.len:
        raise usageErr("--point requires x,y,z")
      let s = args[i]
      var coords: seq[float] = @[]
      var parseOk = true
      for c in s.split(','):
        let v = parseRustF64(c.strip())
        if v.isNone:
          parseOk = false
          break
        coords.add(v.get)
      if not parseOk:
        raise usageErr("invalid --point '" & s & "' (use x,y,z)")
      if coords.len != 3:
        raise usageErr("--point requires 3 comma-separated floats")
      point = some([coords[0], coords[1], coords[2]])
    else:
      if args[i].startsWith("-"):
        raise usageErr("unknown flag '" & args[i] & "'")
      if not haveInput:
        input = args[i]
        haveInput = true
      else:
        raise usageErr("unexpected argument '" & args[i] & "'")
    inc i
  if not haveInput:
    raise usageErr("missing <file>")
  if point.isNone:
    raise usageErr("missing --point <x,y,z>")
  let pt = point.get
  var loaded: LoadedCadInput
  try:
    loaded = loadCadPath(input)
  except CadError as e:
    raise fromCadError(e)
  var hit: SurfaceProbeResult
  try:
    case loaded.kind
    of lkScene:
      hit = probeSceneSurface(loaded.scene, pt, part)
    of lkMesh:
      let name = if part.isSome: part.get else: "part"
      hit = probeMeshSurface(name, loaded.mesh, pt)
  except CadError as e:
    raise fromCadError(e)
  if jsonOut:
    cliOut.writeLine toJson(hit).pretty
  else:
    var surfDesc = ""
    case hit.surface.kind
    of pkPlane:
      let n = hit.surface.planeNormal
      surfDesc = "Plane n=(" & fmtF(n[0], 2) & "," & fmtF(n[1], 2) & "," &
        fmtF(n[2], 2) & ")"
    of pkCylinder:
      surfDesc = "Cylinder " &
        (if hit.surface.cylConcaveBore: "bore" else: "boss") & " O" &
        fmtF(hit.surface.cylDiameter, 3)
    of pkCone:
      surfDesc = "Cone half_angle=" & fmtF(hit.surface.coneHalfAngleDeg, 2) & " deg"
    of pkSphere:
      surfDesc = "Sphere O" & fmtF(hit.surface.sphereDiameter, 3)
    of pkTorus:
      surfDesc = "Torus O" & fmtF(hit.surface.torusMajorDiameter, 3) & "/O" &
        fmtF(hit.surface.torusMinorDiameter, 3)
    of pkFreeform:
      surfDesc = "Freeform"
    cliOut.writeLine "part=" & hit.part & " face=" & $hit.faceIndex & " dist=" &
      fmtF(hit.distance, 4) & " pt=(" & fmtF(hit.closestPoint[0], 3) & "," &
      fmtF(hit.closestPoint[1], 3) & "," & fmtF(hit.closestPoint[2], 3) &
      ") surface=" & surfDesc
  ExitOk

# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

## Run the CAD CLI over `args` (without the program name) and return the exit code.
proc mainCad*(args: seq[string]): int =
  if args.len == 0 or args[0] in ["-h", "--help", "help"]:
    printHelp()
    return ExitOk
  if args[0] in ["-V", "--version"]:
    cliOut.writeLine "drawingbadger-cad " & CliVersion
    return ExitOk
  if args[0] == "--mcp":
    var envRoot: Option[string] = none(string)
    if existsEnv(RootEnv):
      envRoot = some(getEnv(RootEnv))
    var roots: seq[string] = @[]
    try:
      roots = parseMcpRootArgs(args[1 .. ^1], envRoot)
    except DrawingbadgerError as e:
      cliErr.writeLine("error: " & e.msg)
      return ExitUsageErr
    try:
      runStdioServerWithRoots(roots)
    except IOError as e:
      cliErr.writeLine("error: MCP stdio I/O failed: " & e.msg)
      return ExitRuntimeErr
    return ExitOk
  try:
    case args[0]
    of "inspect-step":
      return cmdInspectStep(args[1 .. ^1])
    of "import-step":
      return cmdImportStep(args[1 .. ^1])
    of "cnc-check":
      return cmdCncCheck(args[1 .. ^1])
    of "fit":
      return cmdFit(args[1 .. ^1])
    of "hardware":
      return cmdHardware(args[1 .. ^1])
    of "params":
      return cmdParams(args[1 .. ^1])
    of "probe":
      return cmdProbe(args[1 .. ^1])
    else:
      raise usageErr("unknown subcommand '" & args[0] & "' (run `drawingbadger-cad --help`)")
  except CliErr as e:
    cliErr.writeLine("error: " & e.msg)
    return e.exitCode
  except DrawingbadgerError as e:
    # Safety net for any core-boundary error not yet wrapped as a `CadError`:
    # Rust surfaces every `CadError` from these commands as a runtime error.
    cliErr.writeLine("error: " & e.msg)
    return ExitRuntimeErr

when isMainModule:
  quit(mainCad(commandLineParams()))
