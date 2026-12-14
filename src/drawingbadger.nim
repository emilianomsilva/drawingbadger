## `drawingbadger` CLI - native command-line surface.
##
## Port of `drawingbadger-cli/src/main.rs`: subcommand dispatch, flags, exit codes
## (0 success, 1 script/I/O/export error, 2 usage error, 3 strict invariant
## failure) and output formatting.

import std/[algorithm, json, options, os, strutils, unicode]

import builderbadger/cli/[argv, engine, exporting, format, help, inspect, ioerr,
  lint, render]
import builderbadger/core/[assembly, errors, invariants]
import builderbadger/lang/[scene, specs]

## Version reported by the CLI (tracks the reference crate version).
const Version = "0.1.0"

proc errLine(msg: string) =
  try:
    stderr.writeLine("ERR: " & msg)
    stderr.flushFile()
  except IOError:
    # Rust `eprintln!` panics when stderr itself cannot be written.
    quit(101)

proc noteLine(msg: string) =
  try:
    stderr.writeLine(msg)
    stderr.flushFile()
  except IOError:
    quit(101)

proc cFflush(f: pointer): cint {.importc: "fflush", header: "<stdio.h>".}

## Write one line to stdout, returning `false` when a downstream pipe closed
## (`BrokenPipe`, errno 32). Any other failure mirrors Rust: report
## `stdout write failed: <reason>` on stderr and exit 1. Nim's `flushFile`
## discards `fflush` errors, so check the C return value explicitly.
proc writeStdoutLine(line: string): bool =
  var failed = false
  try:
    stdout.writeLine(line)
    if cFflush(cast[pointer](stdout)) != 0:
      failed = true
  except IOError:
    failed = true
  if failed:
    if int(osLastError()) == 32:
      return false
    errLine("stdout write failed: " & rustIoReason())
    quit(1)
  true

## Rebuild a JSON value with object keys sorted, matching serde_json's
## BTreeMap-backed `Value` output (used when the CLI merges lint into the
## observation through `serde_json::to_value`).
proc sortedJson(node: JsonNode): JsonNode =
  case node.kind
  of JObject:
    result = newJObject()
    var keys: seq[string] = @[]
    for k in node.keys:
      keys.add k
    keys.sort()
    for k in keys:
      result[k] = sortedJson(node[k])
  of JArray:
    result = newJArray()
    for item in node:
      result.add sortedJson(item)
  else:
    result = node

proc writeRawBytes(path: string, bytes: seq[byte]) =
  var f = open(path, fmWrite)
  try:
    if bytes.len > 0:
      discard f.writeBuffer(unsafeAddr bytes[0], bytes.len)
  finally:
    f.close()

## Print an error in the requested output mode (`{"ok":false,...}` for --json).
proc failJsonOrText(asJson: bool, msg: string) =
  let msg = normalizeGotFloats(msg)
  if asJson:
    discard writeStdoutLine($(%*{"error": msg, "ok": false}))
  else:
    errLine(msg)

proc runSpec(args: seq[string]) =
  var opts: SpecOptions
  try:
    opts = parseSpec(args)
  except CliError as e:
    errLine(e.msg)
    quit(2)
  except DrawingbadgerError as e:
    errLine(e.msg)
    quit(2)
  if opts.topic.isSome:
    try:
      discard writeStdoutLine(specTopic(opts.topic.get))
    except DrawingbadgerError as e:
      errLine(e.msg)
      quit(2)
  elif opts.gbnf:
    discard writeStdoutLine(SPEC_PIPE_GBNF)
  elif opts.dialect == dkPipe:
    discard writeStdoutLine(SPEC_PIPE)
  else:
    discard writeStdoutLine(SPEC_COMPACT)

proc runInspect(args: seq[string]) =
  var opts: InspectOptions
  try:
    opts = parseInspect(args)
  except CliError as e:
    errLine(e.msg)
    quit(2)
  except DrawingbadgerError as e:
    errLine(e.msg)
    quit(2)
  try:
    let report = inspectMesh(opts.meshFile.get, opts.unit, opts.yup)
    if opts.asJson:
      discard writeStdoutLine($report.json)
    else:
      discard writeStdoutLine(report.text)
  except DrawingbadgerError as e:
    if opts.asJson:
      discard writeStdoutLine($(%*{"error": normalizeGotFloats(e.msg), "ok": false}))
    else:
      errLine(normalizeGotFloats(e.msg))
    quit(1)
  except CatchableError as e:
    if opts.asJson:
      discard writeStdoutLine($(%*{"error": normalizeGotFloats(e.msg), "ok": false}))
    else:
      errLine(normalizeGotFloats(e.msg))
    quit(1)

## Apply `--fix-collisions` to the live evaluated scene (parts + instances)
## and return the solver report. Going through `solveSceneCollisions` keeps
## CLI behaviour identical to MCP/server; `resyncOutcome` re-derives the
## outcome and re-observes so text/JSON describe the fixed scene.
proc applyCliSolve(outcome: var EvalOutcome, opts: CommonOptions): SolveReport =
  var sopts = defaultSolveOptions()
  sopts.pinned = opts.pinned
  sopts.clearance = opts.solveClearance
  sopts.seatGaps = opts.seatGaps
  sopts.contactTolerance = opts.contactTolerance
  result = outcome.scene.solveSceneCollisions(sopts)
  resyncOutcome(outcome)

## Apply export-time `--fuse-touching` to the evaluated parts and placed
## instances through the same `fuseSceneParts` used by the in-script
## `fuse()` op: compatibility keys come from BIM attrs + group, instances
## only fuse with their own set, and merged components become normal parts.
proc applyCliFuse(outcome: var EvalOutcome, opts: CommonOptions): FuseReport =
  var fopts = defaultFuseOptions()
  fopts.contactTolerance = opts.contactTolerance
  result = outcome.scene.fuseSceneParts(@[], fopts)
  resyncOutcome(outcome)

proc runEval(args: seq[string], command: Command) =
  var opts: CommonOptions
  try:
    opts = parseCommon(args, command)
  except CliError as e:
    errLine(e.msg)
    quit(2)
  except DrawingbadgerError as e:
    errLine(e.msg)
    quit(2)

  let asJson = opts.asJson

  # Read the script (stdin for no file or "-").
  var src = ""
  if opts.inFile.isNone or opts.inFile.get == "-":
    try:
      src = stdin.readAll()
    except IOError:
      if int(osLastError()) == 9:
        # A closed stdin reads as empty (the Rust runtime sanitizes std fds).
        src = ""
      else:
        failJsonOrText(asJson, "stdin read failed: " & rustIoReason())
        quit(1)
    if src.len > 0 and validateUtf8(src) != -1:
      failJsonOrText(asJson, "stdin read failed: stream did not contain valid UTF-8")
      quit(1)
  else:
    let path = opts.inFile.get
    try:
      src = readFile(path)
    except IOError:
      failJsonOrText(asJson, "cannot read '" & path & "': " & rustIoReasonForPath(path))
      quit(1)
    if validateUtf8(src) != -1:
      failJsonOrText(
        asJson, "cannot read '" & path & "': stream did not contain valid UTF-8"
      )
      quit(1)

  var outcome: EvalOutcome
  try:
    outcome = evaluateScript(
      src,
      EvalSettings(
        dialect: opts.dialect,
        unit: opts.unit,
        strict: opts.strict,
        allowFsImport: opts.allowFsImport,
        fsImportRoot: opts.fsImportRoot,
        pivot: opts.pivot,
        smoothDeg: opts.smoothDeg,
      ),
    )
  except DrawingbadgerError as e:
    failJsonOrText(asJson, normalizeImportGuardMessage(e.msg))
    if opts.strict and isInvariantViolation(e):
      quit(3)
    quit(1)
  except CatchableError as e:
    failJsonOrText(asJson, e.msg)
    quit(1)

  var obs = outcome.observation
  var totalObjs = outcome.objectCount
  var solveReport: Option[SolveReport] = none(SolveReport)
  var fuseReport: Option[FuseReport] = none(FuseReport)
  if opts.fixCollisions or opts.seatGaps:
    try:
      solveReport = some(applyCliSolve(outcome, opts))
    except DrawingbadgerError as e:
      failJsonOrText(asJson, e.msg)
      quit(1)
    if not asJson:
      noteLine(summary(solveReport.get))
  if opts.fuseTouching:
    let outExt = if opts.outPath.isSome:
      splitFile(opts.outPath.get).ext.toLowerAscii() else: ""
    if outExt == ".ifc":
      if not asJson:
        noteLine("NOTE: --fuse-touching skipped for .ifc export " &
          "(IFC keeps one element per part)")
    else:
      try:
        fuseReport = some(applyCliFuse(outcome, opts))
      except DrawingbadgerError as e:
        failJsonOrText(asJson, e.msg)
        quit(1)
      if not asJson:
        noteLine(summary(fuseReport.get))
  # Fixes mutate the live scene; re-read the observation/counts they changed.
  obs = outcome.observation
  totalObjs = outcome.objectCount
  # --scene renders/draws/exports include placed instances as well.
  let sceneParts =
    if opts.exportScene: sceneMeshTable(outcome.parts, outcome.instances)
    else: outcome.parts
  let wroteAny = opts.outPath.isSome or opts.renderPath.isSome or opts.drawPath.isSome
  if not opts.exportScene and wroteAny and totalObjs > 1:
    noteLine(
      "NOTE: scene has " & $totalObjs & " objects, but exported/rendered only the last " &
        "part ('" & outcome.lastPart & "') because --scene was not set. Pass --scene to " &
        "export/render all " & $totalObjs & " objects together."
    )
  if opts.exportScene and wroteAny and outcome.consumedHelpers.len > 0:
    noteLine(
      "NOTE: --scene includes " & $outcome.consumedHelpers.len &
        " consumed helper part(s) [" & outcome.consumedHelpers.join(", ") &
        "]; prefix helpers with '_' or call del() to omit them from multi-part exports."
    )

  proc failOutput(msg: string) =
    failJsonOrText(asJson, msg)
    quit(1)

  if opts.outPath.isSome:
    let path = opts.outPath.get
    let ext = splitFile(path).ext.toLowerAscii()
    if ext == ".ifc":
      try:
        if opts.exportScene:
          writeIfcScene(outcome.parts, outcome.instances, path, outcome.unit,
            outcome.partAttrs, outcome.partGroups)
        else:
          writeIfcLast(outcome.parts, path, outcome.unit,
            outcome.partAttrs, outcome.partGroups)
      except DrawingbadgerError as e:
        failOutput(
          (if opts.exportScene: "scene export failed: " else: "export failed: ") & e.msg
        )
      except CatchableError as e:
        failOutput(
          (if opts.exportScene: "scene export failed: " else: "export failed: ") & e.msg
        )
    elif opts.exportScene and ext in [".png", ".svg"]:
      # --scene export to an image format goes through the renderer with the
      # default 512px quad view (the reference export path ignores --size/--view).
      try:
        if ext == ".png":
          writeRawBytes(path, renderPreviewBytes(sceneParts, 512, "quad", true))
        else:
          writeFile(path, blueprintSvgText(sceneParts, outcome.unit, true))
      except DrawingbadgerError as e:
        failOutput("scene export failed: " & e.msg)
      except IOError:
        failOutput("scene export failed: operation failed: " & rustIoReasonForPath(path))
    else:
      try:
        if opts.exportScene:
          exportScene(
            outcome.parts, outcome.instances, path, outcome.unit, outcome.exportPivot,
            outcome.exportSmoothDeg, outcome.partGroups,
          )
        else:
          exportLast(
            outcome.parts, path, outcome.unit, outcome.exportPivot,
            outcome.exportSmoothDeg,
          )
      except DrawingbadgerError as e:
        failOutput(
          (if opts.exportScene: "scene export failed: " else: "export failed: ") & e.msg
        )
      except CatchableError as e:
        failOutput(
          (if opts.exportScene: "scene export failed: " else: "export failed: ") & e.msg
        )

  if opts.renderPath.isSome:
    try:
      if opts.cameraPath.isSome:
        renderCamera(sceneParts, opts.cameraPath.get, opts.renderPath.get, opts.exportScene)
      else:
        renderPreview(
          sceneParts, opts.renderPath.get, opts.renderSize, opts.renderView,
          opts.exportScene,
        )
    except DrawingbadgerError as e:
      failOutput("render failed: " & e.msg)

  if opts.drawPath.isSome:
    try:
      drawBlueprint(sceneParts, opts.drawPath.get, outcome.unit, opts.exportScene)
    except DrawingbadgerError as e:
      failOutput("draw failed: " & e.msg)

  var lintReport: Option[LintReport] = none(LintReport)
  if opts.critique:
    var lintOpts = forProfile(opts.lintProfile)
    lintOpts.includeRawBox = opts.includeRawBox
    lintOpts.contactTolerance = opts.contactTolerance
    lintOpts.reportDisjoint = opts.reportDisjoint
    lintReport = some(lintScene(outcome.parts, outcome.instances, lintOpts))

  if command == cmdLint:
    let rep = lintReport.get
    if asJson:
      var node = lintJson(rep)
      if solveReport.isSome:
        node["solve"] = solveReportJson(solveReport.get)
      if fuseReport.isSome:
        node["fuse"] = fuseReportJson(fuseReport.get)
      discard writeStdoutLine($node)
    else:
      discard writeStdoutLine(fullText(rep))
  elif asJson:
    var node = obs.toJson()
    if solveReport.isSome:
      node["solve"] = solveReportJson(solveReport.get)
    if fuseReport.isSome:
      node["fuse"] = fuseReportJson(fuseReport.get)
    if lintReport.isSome:
      node["lint"] = lintJson(lintReport.get)
      node = sortedJson(node)
    elif solveReport.isSome or fuseReport.isSome:
      node = sortedJson(node)
    normalizeObservationJson(node)
    discard writeStdoutLine($node)
  else:
    if writeStdoutLine(normalizeRustExp(obs.text)):
      if lintReport.isSome:
        let crit = critiqueText(lintReport.get)
        if crit.isSome:
          discard writeStdoutLine(normalizeRustExp(crit.get))

  if opts.strict and not obs.ok:
    quit(3)

## Rust-Debug-style escaping of a non-UTF-8 argument for the panic message.
proc escapeArgBytes(a: string): string =
  const hex = "0123456789ABCDEF"
  for ch in a:
    let b = ord(ch)
    if ch == '"':
      result.add "\\\""
    elif ch == '\\':
      result.add "\\\\"
    elif b >= 0x20 and b < 0x7F:
      result.add ch
    else:
      result.add "\\x" & hex[b shr 4] & hex[b and 0xF]

proc main() =
  let args = commandLineParams()
  # Rust `env::args()` panics (exit 101) on the first non-UTF-8 argument.
  for a in args:
    if validateUtf8(a) != -1:
      try:
        stderr.write(
          "\nthread 'main' (" & $getCurrentProcessId() &
          ") panicked at library/std/src/env.rs:875:51:\n" &
          "called `Result::unwrap()` on an `Err` value: \"" & escapeArgBytes(a) &
          "\"\nnote: run with `RUST_BACKTRACE=1` environment variable to display a backtrace\n"
        )
        stderr.flushFile()
      except IOError:
        discard
      quit(101)
  var command: Command
  try:
    command = classifyCommand(args)
  except CliError as e:
    errLine(e.msg)
    quit(2)
  case command
  of cmdHelp:
    discard writeStdoutLine(HelpText)
  of cmdVersion:
    discard writeStdoutLine("drawingbadger " & Version)
  of cmdSpec:
    runSpec(args)
  of cmdInspect:
    runInspect(args)
  of cmdEval, cmdLint, cmdRender, cmdDraw:
    runEval(args, command)

main()
