## Differential parity harness: run a corpus of `.sculta` scripts through a
## reference binary and a candidate binary, then compare exit codes and
## structured observations.
##
## Numbers are compared with a relative tolerance (the port keeps its own full
## f64 precision, it is not required to be byte-identical). Timing strings are
## normalized away. Use `--exact-numbers` to require bit-identical output.
##
## Usage:
##   nim c -r tools/parity.nim [--ref BIN] [--candidate BIN] [--filter SUBSTR]
##                              [--tol 1e-9] [--exact-numbers] [--verbose]

import std/[algorithm, json, os, osproc, parseopt, sequtils, strutils]

type
  Config = object
    refBin: string
    candidateBin: string
    filter: string
    tol: float
    exactNumbers: bool
    ignoreText: bool
    timeoutSec: int
    verbose: bool

proc setOpt(c: var Config, key, val: string) =
  case key
  of "ref": c.refBin = val
  of "candidate": c.candidateBin = val
  of "filter": c.filter = val
  of "tol": c.tol = parseFloat(val)
  of "timeout": c.timeoutSec = parseInt(val)
  else: quit("unknown option --" & key, 2)

proc parseArgs(): Config =
  result = Config(
    refBin: "references/sculta-main/target/release/sculta",
    candidateBin: "",
    filter: "",
    tol: 1e-9,
    exactNumbers: false,
    ignoreText: false,
    timeoutSec: 60,
    verbose: false,
  )
  var p = initOptParser()
  var wantValue = ""
  for kind, key, val in p.getopt():
    case kind
    of cmdLongOption:
      wantValue = ""
      case key
      of "exact-numbers": result.exactNumbers = true
      of "ignore-text": result.ignoreText = true
      of "verbose": result.verbose = true
      of "ref", "candidate", "filter", "tol", "timeout":
        if val.len > 0:
          result.setOpt(key, val)
        else:
          wantValue = key
      else: quit("unknown option --" & key, 2)
    of cmdArgument:
      if wantValue.len > 0:
        result.setOpt(wantValue, key)
        wantValue = ""
      else:
        quit("unexpected argument: " & key, 2)
    else: discard
  if result.candidateBin.len == 0:
    result.candidateBin = result.refBin

proc normalizeText(s: string): string =
  ## Replace bracketed timing tokens (`[0.25ms]`, `[3.1s]`, `[5us]`) with `[<t>]`.
  var i = 0
  while i < s.len:
    if s[i] == '[':
      var j = i + 1
      var sawDigit = false
      while j < s.len and (s[j].isDigit or s[j] == '.'):
        if s[j].isDigit:
          sawDigit = true
        inc j
      if sawDigit:
        var k = j
        while k < s.len and s[k] != ']' and k - j <= 2:
          inc k
        if k < s.len and s[k] == ']' and k > j and s[k - 1] == 's':
          result.add "[<t>]"
          i = k + 1
          continue
    result.add s[i]
    inc i
  result = result.replace("\r\n", "\n").strip()

proc run(binPath, script: string, timeoutSec: int): tuple[output: string, exitCode: int] =
  let absScript = absolutePath(script)
  let cmd = "timeout " & $timeoutSec & " " & quoteShell(binPath) &
    " eval --strict --json " & quoteShell(absScript)
  execCmdEx(cmd, options = {poStdErrToStdOut, poUsePath}, workingDir = parentDir(absScript))

proc numberEqual(a, b: float, tol: float, exact: bool): bool =
  if exact:
    return cast[uint64](a) == cast[uint64](b)
  if a == b:
    return true
  let scale = max(abs(a), abs(b))
  if scale == 0.0:
    return true
  abs(a - b) / scale <= tol

proc compareNodes(
    a, b: JsonNode,
    path: string,
    tol: float,
    exact: bool,
    ignoreText: bool,
    diffs: var seq[string],
) =
  if a.kind in {JInt, JFloat} and b.kind in {JInt, JFloat}:
    if not numberEqual(a.getFloat, b.getFloat, tol, exact):
      diffs.add(path & ": " & $a.getFloat & " != " & $b.getFloat)
    return
  if a.kind != b.kind:
    diffs.add(path & ": kind " & $a.kind & " != " & $b.kind)
    return
  case a.kind
  of JObject:
    for k, v in a:
      if k == "elapsed_ms":
        continue
      if ignoreText and k in ["text", "diff"]:
        continue
      if not b.hasKey(k):
        diffs.add(path & "." & k & ": missing in candidate")
      else:
        compareNodes(v, b[k], path & "." & k, tol, exact, ignoreText, diffs)
    for k in b.keys:
      if not a.hasKey(k):
        diffs.add(path & "." & k & ": extra in candidate")
  of JArray:
    if a.len != b.len:
      diffs.add(path & ": array length " & $a.len & " != " & $b.len)
      return
    for i in 0..<a.len:
      compareNodes(a[i], b[i], path & "[" & $i & "]", tol, exact, ignoreText, diffs)
  of JInt, JFloat:
    discard # numeric kinds are handled before the kind switch
  of JString:
    let sa = normalizeText(a.getStr)
    let sb = normalizeText(b.getStr)
    if sa != sb:
      diffs.add(path & ": \"" & sa & "\" != \"" & sb & "\"")
  of JBool:
    if a.getBool != b.getBool:
      diffs.add(path & ": " & $a.getBool & " != " & $b.getBool)
  of JNull:
    discard

proc compareOutput(refOut, candOut: string, tol: float, exact: bool, ignoreText: bool): seq[string] =
  var ja, jb: JsonNode
  var parsed = true
  try:
    ja = parseJson(refOut)
  except JsonParsingError:
    parsed = false
  if parsed:
    try:
      jb = parseJson(candOut)
    except JsonParsingError:
      parsed = false
  if parsed:
    compareNodes(ja, jb, "$", tol, exact, ignoreText, result)
  else:
    let a = normalizeText(refOut)
    let b = normalizeText(candOut)
    if a != b:
      result.add("raw output differs:\n--- ref ---\n" & a & "\n--- candidate ---\n" & b)

proc collectScripts(root: string): seq[string] =
  for path in walkDirRec(root):
    if path.endsWith(".sculta"):
      result.add(path)
  result.sort()

proc main() =
  let cfg = parseArgs()
  let refBin = absolutePath(cfg.refBin)
  let candBin = absolutePath(cfg.candidateBin)
  if not fileExists(refBin):
    quit("reference binary not found: " & refBin & "\nbuild it with: cargo build --release (in references/sculta-main)", 2)
  if not fileExists(candBin):
    quit("candidate binary not found: " & candBin, 2)

  var scripts = collectScripts("references/sculta-main")
  if cfg.filter.len > 0:
    scripts = scripts.filterIt(it.contains(cfg.filter))
  if scripts.len == 0:
    quit("no corpus scripts found", 2)

  var passed = 0
  var failed = 0
  for script in scripts:
    let rel = script
    let refRun = run(refBin, script, cfg.timeoutSec)
    let candRun = run(candBin, script, cfg.timeoutSec)
    var problems: seq[string] = @[]
    if refRun.exitCode == 124 or candRun.exitCode == 124:
      problems.add "timeout (ref=" & $refRun.exitCode & ", candidate=" & $candRun.exitCode & ")"
    elif refRun.exitCode != candRun.exitCode:
      problems.add("exit code " & $refRun.exitCode & " != " & $candRun.exitCode)
    if refRun.exitCode != 124 and candRun.exitCode != 124 and
        refRun.exitCode == candRun.exitCode:
      problems.add compareOutput(
        refRun.output, candRun.output, cfg.tol, cfg.exactNumbers, cfg.ignoreText)
    if problems.len == 0:
      inc passed
      if cfg.verbose:
        echo "PASS ", rel
    else:
      inc failed
      echo "FAIL ", rel
      for p in problems:
        echo "  ", p.replace("\n", "\n  ")

  echo ""
  echo "parity: ", passed, " passed, ", failed, " failed, ", scripts.len, " total"
  if failed > 0:
    quit(1)

main()
