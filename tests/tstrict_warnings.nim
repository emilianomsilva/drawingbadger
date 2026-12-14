## Gate test for the strict compiler profile: every warning the active
## Nim compiler knows must be promoted to an error by `config.nims`, and
## an actual warning must fail the build.

import std/[algorithm, os, osproc, sequtils, strutils, unittest]

const repoRoot = currentSourcePath().parentDir.parentDir

proc configWarningNames(): seq[string] =
  var inList = false
  for line in readFile(repoRoot / "config.nims").splitLines():
    if not inList:
      if "const warningsAsErrors = [" in line:
        inList = true
      continue
    if line.strip() == "]":
      break
    let first = line.find('"')
    if first < 0:
      continue
    let last = line.rfind('"')
    if last > first:
      result.add line[first + 1 ..< last]
  result.sort()

proc compilerWarningNames(nimExe: string): seq[string] =
  let probeDir = getTempDir() / ("strict_warnings_" & $getCurrentProcessId())
  createDir(probeDir)
  let probe = probeDir / "probe.nim"
  writeFile(probe, "echo 1\n")
  let (output, code) = execCmdEx(
    quoteShell(nimExe) & " c --hints:off --warnings:list " & quoteShell(probe),
    workingDir = probeDir)
  removeDir(probeDir)
  check code == 0
  for line in output.splitLines():
    let stripped = line.strip()
    if stripped.len < 5 or stripped[0] != '[' or stripped[2] != ']':
      continue
    if stripped[1] notin {'x', ' '}:
      continue
    let name = stripped[3 .. ^1].strip()
    if name.len > 0:
      result.add name
  result.sort()
  result = result.deduplicate()

suite "strict warnings":
  test "config promotes every compiler warning":
    let nimExe = findExe("nim")
    check nimExe.len > 0
    check configWarningNames() == compilerWarningNames(nimExe)

  test "a warning fails the build":
    # Compiled from inside the repo so `config.nims` applies.
    let probeDir = repoRoot / "build"
    createDir(probeDir)
    let probe = probeDir / ("warn_probe_" & $getCurrentProcessId() & ".nim")
    writeFile(probe, "import std/strutils\necho 1\n")
    let (output, code) = execCmdEx(
      quoteShell(findExe("nim")) & " c --hints:off --outdir:" &
        quoteShell(probeDir) & " " & quoteShell(probe),
      workingDir = repoRoot)
    removeFile(probe)
    removeFile(probeDir / probe.splitFile.name)
    check code != 0
    check "imported and not used" in output
    check "Error:" in output
