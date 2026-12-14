## Command-line parsing for the `drawingbadger` CLI.
##
## Port of the argument handling in `drawingbadger-cli/src/main.rs`: every flag,
## value, error message and exit-code decision lives here so the entry point
## stays a thin driver. Usage errors raise `CliError`; the driver prints
## `ERR: <message>` and exits with code 2.

import std/[options, os, strutils]

import ../core/[invariants, mesh, units, vecmath]
import ../lang/specs

type
  ## Subcommand selected by the first argument.
  Command* = enum
    cmdEval
    cmdLint
    cmdRender
    cmdDraw
    cmdInspect
    cmdSpec
    cmdVersion
    cmdHelp

  ## Invalid CLI usage or flag value (exit code 2).
  CliError* = object of CatchableError

  ## Options shared by `eval`, `lint`, `render` and `draw`.
  CommonOptions* = object
    command*: Command
    dialect*: Dialect
    unit*: Option[Unit]
    strict*: bool
    allowFsImport*: bool
    fsImportRoot*: Option[string]
    critique*: bool
    lintProfile*: LintProfile
    includeRawBox*: bool
    contactTolerance*: Option[float]
    reportDisjoint*: bool
    fixCollisions*: bool
    seatGaps*: bool
    fuseTouching*: bool
    pinned*: seq[string]
    solveClearance*: float
    asJson*: bool
    exportScene*: bool
    outPath*: Option[string]
    renderPath*: Option[string]
    drawPath*: Option[string]
    renderSize*: int
    renderView*: string
    cameraPath*: Option[string]
    pivot*: Pivot
    smoothDeg*: Option[float]
    inFile*: Option[string]

  ## Options for `drawingbadger inspect`.
  InspectOptions* = object
    unit*: Unit
    asJson*: bool
    yup*: Option[bool]
    meshFile*: Option[string]

  ## Options for `drawingbadger spec`.
  SpecOptions* = object
    dialect*: Dialect
    gbnf*: bool
    topic*: Option[string]

proc usageError(msg: string) {.noreturn.} =
  raise newException(CliError, msg)

## Classify the first argument into a subcommand, mirroring main.rs dispatch.
func classifyCommand*(args: seq[string]): Command =
  if args.len == 0 or args[0] in ["-h", "--help", "help"]:
    return cmdHelp
  case args[0]
  of "version", "--version", "-V": cmdVersion
  of "spec": cmdSpec
  of "inspect": cmdInspect
  of "eval": cmdEval
  of "lint": cmdLint
  of "render": cmdRender
  of "draw": cmdDraw
  else:
    usageError("unknown subcommand '" & args[0] & "'. Run `drawingbadger --help`.")

## Rust `str::parse::<usize>()`: optional `+`, decimal digits only, no sign.
## Values above the Nim `int` range saturate (the renderer clamps to 2048).
func parseUsize(s: string): int =
  var t = s
  if t.len > 0 and t[0] == '+':
    t = t[1 .. ^1]
  if t.len == 0:
    raise newException(ValueError, "invalid integer")
  var v = 0'u64
  for ch in t:
    if ch notin {'0' .. '9'}:
      raise newException(ValueError, "invalid integer")
    let digit = uint64(ord(ch) - ord('0'))
    if v > (high(uint64) - digit) div 10:
      raise newException(ValueError, "integer overflow")
    v = v * 10 + digit
  if v > uint64(high(int)):
    high(int)
  else:
    int(v)

## Parse a non-negative finite angle; rejects garbage like Rust's `.parse().ok()`.
func parseAngle(s: string): Option[float] =
  try:
    let d = parseFloat(s)
    if d.isFinite and d >= 0.0:
      return some(min(d, 180.0))
  except ValueError:
    discard
  none(float)

## Parse a non-negative finite length (solver clearance).
func parseNonNegativeLength(s: string): Option[float] =
  try:
    let t = parseFloat(s)
    if t.isFinite and t >= 0.0:
      return some(t)
  except ValueError:
    discard
  none(float)

## Parse a positive finite length (contact tolerance).
func parsePositiveLength(s: string): Option[float] =
  try:
    let t = parseFloat(s)
    if t.isFinite and t > 0.0:
      return some(t)
  except ValueError:
    discard
  none(float)

## Extension of a path (without the dot, as written), or "" when absent.
func extensionOf(path: string): string =
  let (_, _, ext) = splitFile(path)
  if ext.len > 0 and ext[0] == '.':
    ext[1 .. ^1]
  else:
    ext

## Exit with a usage error unless `path` ends in `.{ext}` (any case).
proc requireExtension*(flag: string, path: string, ext: string) =
  if extensionOf(path).toLowerAscii() != ext:
    usageError(flag & " expects a ." & ext & " path (got '" & path & "')")

## Parse the flags of `eval`, `lint`, `render` and `draw`.
proc parseCommon*(args: seq[string], command: Command): CommonOptions =
  result.command = command
  result.dialect = dkPipe
  result.strict = true
  result.allowFsImport = true
  result.critique = command == cmdLint
  result.lintProfile = lpGeneral
  result.renderSize = 512
  result.renderView = "quad"
  result.pivot = Pivot(kind: pkOrigin)
  let isRenderCmd = command == cmdRender
  let isDrawCmd = command == cmdDraw
  var presetOption = false
  var i = 1
  while i < args.len:
    let arg = args[i]
    case arg
    of "--dialect", "-d":
      if i + 1 >= args.len:
        usageError("--dialect requires value (pipe|compact)")
      result.dialect = parseDialect(args[i + 1])
      i += 2
    of "--unit", "-u":
      if i + 1 >= args.len:
        usageError("--unit requires value (m|cm|mm|um|in|ft)")
      result.unit = some(parseUnit(args[i + 1]))
      i += 2
    of "--out", "-o":
      if i + 1 >= args.len:
        usageError("--out requires path")
      if isRenderCmd:
        result.renderPath = some(args[i + 1])
      elif isDrawCmd:
        result.drawPath = some(args[i + 1])
      else:
        result.outPath = some(args[i + 1])
      i += 2
    of "--render":
      if i + 1 >= args.len:
        usageError("--render requires PNG path")
      result.renderPath = some(args[i + 1])
      i += 2
    of "--draw":
      if i + 1 >= args.len:
        usageError("--draw requires SVG path")
      result.drawPath = some(args[i + 1])
      i += 2
    of "--camera":
      if isRenderCmd:
        if i + 1 >= args.len:
          usageError("--camera requires a JSON file")
        result.cameraPath = some(args[i + 1])
        i += 2
      else:
        usageError("unknown flag '" & arg & "'. Run `drawingbadger --help`.")
    of "--size":
      presetOption = true
      if i + 1 >= args.len:
        usageError("--size requires pixel integer")
      try:
        result.renderSize = parseUsize(args[i + 1])
      except ValueError:
        usageError("invalid --size '" & args[i + 1] & "': expected positive integer")
      if result.renderSize == 0:
        usageError("invalid --size '0': expected positive integer")
      i += 2
    of "--view":
      presetOption = true
      if i + 1 >= args.len:
        usageError("--view requires value (quad|front|back|right|left|top|iso)")
      result.renderView = args[i + 1]
      i += 2
    of "--strict":
      result.strict = true
      inc i
    of "--no-strict":
      result.strict = false
      inc i
    of "--no-fs":
      result.allowFsImport = false
      inc i
    of "--allow-import-dir", "--fs-root":
      if i + 1 >= args.len:
        usageError(arg & " requires a directory path")
      result.fsImportRoot = some(args[i + 1])
      i += 2
    of "--critique":
      result.critique = true
      inc i
    of "--profile":
      if i + 1 >= args.len:
        usageError("--profile requires value (general|mechanical|print)")
      result.lintProfile = parseLintProfile(args[i + 1])
      result.critique = true
      i += 2
    of "--raw-box":
      result.includeRawBox = true
      inc i
    of "--contact-tolerance":
      if i + 1 >= args.len:
        usageError("--contact-tolerance requires a length in model units")
      let t = parsePositiveLength(args[i + 1])
      if t.isNone:
        usageError(
          "--contact-tolerance must be a positive finite length (got '" &
            args[i + 1] & "')"
        )
      result.contactTolerance = t
      i += 2
    of "--report-disjoint":
      result.reportDisjoint = true
      inc i
    of "--fix-collisions":
      result.fixCollisions = true
      inc i
    of "--seat-gaps":
      result.seatGaps = true
      result.fixCollisions = true
      inc i
    of "--fuse-touching":
      result.fuseTouching = true
      inc i
    of "--pinned":
      if i + 1 >= args.len:
        usageError("--pinned requires a comma-separated part list")
      for name in args[i + 1].split(','):
        let trimmed = name.strip()
        if trimmed.len > 0 and trimmed notin result.pinned:
          result.pinned.add trimmed
      i += 2
    of "--solve-clearance":
      if i + 1 >= args.len:
        usageError("--solve-clearance requires a length in model units")
      let v = parseNonNegativeLength(args[i + 1])
      if v.isNone:
        usageError(
          "--solve-clearance must be a non-negative finite length (got '" &
            args[i + 1] & "')"
        )
      result.solveClearance = v.get()
      i += 2
    of "--json":
      result.asJson = true
      inc i
    of "--scene":
      result.exportScene = true
      inc i
    of "--pivot":
      if i + 1 >= args.len:
        usageError("--pivot requires value (origin|center|base)")
      result.pivot = parsePivot(args[i + 1])
      i += 2
    of "--smooth":
      let deg = if i + 1 < args.len: parseAngle(args[i + 1]) else: none(float)
      if deg.isNone:
        usageError("--smooth requires an angle in degrees (e.g. 35; 0 = flat)")
      result.smoothDeg = deg
      i += 2
    else:
      if arg.len > 0 and arg[0] == '-' and arg != "-":
        usageError("unknown flag '" & arg & "'. Run `drawingbadger --help`.")
      if result.inFile.isSome:
        usageError(
          "unexpected extra input file '" & arg &
            "' (only one script file is accepted)"
        )
      result.inFile = some(arg)
      inc i

  if isRenderCmd and result.renderPath.isNone:
    usageError("`drawingbadger render` requires `--out preview.png`")
  if presetOption and result.cameraPath.isSome:
    usageError("--camera supplies both view and image dimensions")
  if isDrawCmd and result.drawPath.isNone:
    usageError("`drawingbadger draw` requires `--out blueprint.svg`")
  if result.renderPath.isSome:
    requireExtension(
      if isRenderCmd: "--out" else: "--render", result.renderPath.get, "png"
    )
  if result.drawPath.isSome:
    requireExtension(
      if isDrawCmd: "--out" else: "--draw", result.drawPath.get, "svg"
    )

## Parse the flags of `drawingbadger inspect`.
proc parseInspect*(args: seq[string]): InspectOptions =
  result.unit = DefaultUnit
  var i = 1
  while i < args.len:
    let arg = args[i]
    case arg
    of "--unit", "-u":
      if i + 1 >= args.len:
        usageError("--unit requires value (m|cm|mm|um|in|ft)")
      result.unit = parseUnit(args[i + 1])
      i += 2
    of "--json":
      result.asJson = true
      inc i
    of "--yup":
      result.yup = some(true)
      inc i
    of "--no-yup":
      result.yup = some(false)
      inc i
    else:
      if arg.len > 0 and arg[0] == '-':
        usageError(
          "unknown flag '" & arg & "' for `drawingbadger inspect`. Run `drawingbadger --help`."
        )
      if result.meshFile.isSome:
        usageError("unexpected extra argument '" & arg & "' for `drawingbadger inspect`")
      result.meshFile = some(arg)
      inc i
  if result.meshFile.isNone:
    usageError("`drawingbadger inspect` requires a mesh file (.glb, .obj, or .stl)")

## Parse the flags of `drawingbadger spec`.
proc parseSpec*(args: seq[string]): SpecOptions =
  result.dialect = dkPipe
  var i = 1
  while i < args.len:
    let arg = args[i]
    case arg
    of "--dialect", "-d":
      if i + 1 >= args.len:
        usageError("--dialect requires value (pipe|compact)")
      result.dialect = parseDialect(args[i + 1])
      i += 2
    of "--topic", "-t":
      if i + 1 >= args.len:
        usageError("--topic requires value (deform|curves|uv|remesh|scene|bim|assembly)")
      result.topic = some(args[i + 1])
      i += 2
    of "--gbnf":
      result.gbnf = true
      inc i
    else:
      if arg.len > 0 and arg[0] == '-':
        usageError("unknown flag '" & arg & "' for `drawingbadger spec`. Run `drawingbadger --help`.")
      if result.topic.isSome:
        usageError(
          "unexpected argument '" & arg & "' for `drawingbadger spec`. Run `drawingbadger --help`."
        )
      result.topic = some(arg)
      inc i
