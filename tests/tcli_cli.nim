## End-to-end CLI driver: compiles `src/drawingbadger.nim`, then checks a matrix of
## invocations against goldens captured from the reference CLI.
##
## Run with: nim c -r --path:src tests/tcli_cli.nim
## (Not part of `nimble test`; it builds the binary itself and takes a few
## seconds. Timing tokens are normalized before comparison.)

import std/[os, osproc, strutils, unittest]

import builderbadger/cli/help
import builderbadger/lang/specs

const repoRoot = currentSourcePath().parentDir.parentDir

let workDir = getTempDir() / ("tcli_cli_" & $getCurrentProcessId())
let cliBin = workDir / "drawingbadger"

proc normalize(s: string): string =
  ## Replace bracketed timings (`[0.25ms]`) and `"elapsed_ms":N` with tokens.
  var i = 0
  while i < s.len:
    if s[i] == '[':
      var j = i + 1
      var sawDigit = false
      while j < s.len and (s[j].isDigit or s[j] == '.'):
        if s[j].isDigit:
          sawDigit = true
        inc j
      if sawDigit and j + 2 < s.len and s[j] == 'm' and s[j + 1] == 's' and s[j + 2] == ']':
        result.add "[<t>]"
        i = j + 3
        continue
    elif s.continuesWith("\"elapsed_ms\":", i):
      result.add "\"elapsed_ms\":<t>"
      i += "\"elapsed_ms\":".len
      while i < s.len and (s[i].isDigit or s[i] in {'.', 'e', 'E', '+', '-'}):
        inc i
      continue
    result.add s[i]
    inc i

proc buildCli() =
  createDir(workDir)
  let cmd = "nim c --path:src --outdir:" & quoteShell(workDir) &
    " -o:" & quoteShell(cliBin) & " src/drawingbadger.nim"
  let (output, code) = execCmdEx(cmd, workingDir = repoRoot)
  if code != 0:
    echo output
  doAssert code == 0, "failed to build CLI"

type Case = object
  name: string
  args: seq[string]
  input: string
  code: int
  stdout: string
  stderr: string

proc runCli(args: seq[string], input: string): tuple[code: int, stdout, stderr: string] =
  let errFile = workDir / "stderr.txt"
  var cmd = quoteShell(cliBin)
  for a in args:
    cmd.add " " & quoteShell(a)
  cmd.add " 2>" & quoteShell(errFile)
  let (output, code) = execCmdEx(cmd, input = input, workingDir = repoRoot)
  result = (code, output, readFile(errFile))

suite "CLI driver":
  once:
    buildCli()

  test "help, version and spec":
    block:
      let r = runCli(@["--help"], "")
      check r.code == 0
      check r.stdout == HelpText & "\n"
      check r.stderr == ""
    block:
      let r = runCli(@["--version"], "")
      check r.code == 0
      check r.stdout == "drawingbadger 0.1.0\n"
    block:
      let r = runCli(@["spec"], "")
      check r.code == 0
      check r.stdout == SPEC_PIPE & "\n"
    block:
      let r = runCli(@["spec", "--gbnf"], "")
      check r.code == 0
      check r.stdout == SPEC_PIPE_GBNF & "\n"
    block:
      let r = runCli(@["spec", "--topic", "uv"], "")
      check r.code == 0
      check r.stdout == specTopic("uv") & "\n"

  test "usage errors exit 2":
    block:
      let r = runCli(@["eval", "--bogus"], "")
      check r.code == 2
      check r.stderr == "ERR: unknown flag '--bogus'. Run `drawingbadger --help`.\n"
    block:
      let r = runCli(@["bogus"], "")
      check r.code == 2
      check r.stderr == "ERR: unknown subcommand 'bogus'. Run `drawingbadger --help`.\n"
    block:
      let r = runCli(@["render", "--out", "r.jpg"], "")
      check r.code == 2
      check r.stderr.contains("--out expects a .png path (got 'r.jpg')")

  test "eval observation":
    let r = runCli(@["eval", "--strict", "-"], "a = box(1,1,1)\n")
    check r.code == 0
    check r.stderr == ""
    let norm = normalize(r.stdout)
    check norm.startsWith("OK [<t>] parts=1\n")
    check norm.contains("- a: V=8 F=6 WT=ok")
    check norm.contains("diff: +a (vol=1.000)")

  test "eval JSON observation":
    let r = runCli(@["eval", "--strict", "--json", "-"], "a = box(1,1,1)\n")
    check r.code == 0
    check r.stderr == ""
    let norm = normalize(r.stdout)
    check norm.contains("\"ok\":true")
    check norm.contains("\"diff\":\"+a (vol=1.000)\"")

  test "assembly fix flags":
    block:
      # --fix-collisions separates the overlap before linting: clean.
      let r = runCli(
        @["lint", "--json", "--fix-collisions", "--pinned", "a", "-"],
        "a = box(1,1,1)\nb = box(1,1,1) | translate(0.5, 0, 0)\n",
      )
      check r.code == 0
      check r.stderr == ""
      check r.stdout.contains("\"clean\":true")
      check r.stdout.contains("\"converged\":true")
      check r.stdout.contains("\"part\":\"b\"")
    block:
      # Without the flag the same scene lints dirty.
      let r = runCli(
        @["lint", "--json", "-"],
        "a = box(1,1,1)\nb = box(1,1,1) | translate(0.5, 0, 0)\n",
      )
      check r.code == 0
      check r.stdout.contains("\"clean\":false")
      check not r.stdout.contains("\"solve\"")
    block:
      # --fuse-touching reports the merged flush pair in JSON.
      let r = runCli(
        @["eval", "--json", "--fuse-touching", "-"],
        "a = box(1,1,1)\nb = box(1,1,1) | translate(1, 0, 0)\n",
      )
      check r.code == 0
      check r.stdout.contains("\"fuse\":{\"components\":[{\"members\":[\"a\",\"b\"],\"name\":\"a\"}]")
    block:
      # Instance meshes take part too (even with an anonymous prototype),
      # and the merged component becomes a normal part.
      let r = runCli(
        @["eval", "--json", "--fuse-touching", "-"],
        "inst(box(1,1,1), at=[(0,0,0),(1,0,0)], name=\"tiles\")\n",
      )
      check r.code == 0
      check r.stdout.contains(
        "\"fuse\":{\"components\":[{\"members\":[\"tiles_0\",\"tiles_1\"],\"name\":\"tiles_0\"}]")

  test "script errors exit 1":
    block:
      let r = runCli(@["eval", "-"], "a = box(1,\n")
      check r.code == 1
      check r.stderr.startsWith("ERR: ")
    block:
      let r = runCli(@["eval", "--json", "-"], "a = box(1,\n")
      check r.code == 1
      check r.stderr == ""
      check r.stdout.contains("\"ok\":false")

  test "strict invariant failures exit 3":
    block:
      let r = runCli(
        @["eval", "--strict", "-"], "a = box(1,1,1) | cut(box(2,2,2))\n"
      )
      check r.code == 3
      check r.stderr.contains("invariant violation")
    block:
      let r = runCli(@["eval", "--strict", "-"], "a = torus(0.5, 1)\n")
      check r.code == 3
      check r.stderr.contains("invariant violation")
    block:
      let r = runCli(@["eval", "--strict", "--json", "-"], "a = torus(0.5, 1)\n")
      check r.code == 3
      check r.stdout.contains("\"ok\":false")
    block:
      # A syntax error stays exit 1 even in strict mode.
      let r = runCli(@["eval", "--strict", "-"], "a = box(1,\n")
      check r.code == 1
    block:
      # Unknown flags stay exit 2.
      let r = runCli(@["eval", "--bogus-flag"], "")
      check r.code == 2

  test "missing script file":
    block:
      let r = runCli(@["eval", workDir / "missing.dbadger"], "")
      check r.code == 1
      check r.stdout == ""
      check r.stderr.startsWith("ERR: cannot read ")
    block:
      let r = runCli(@["eval", "--json", workDir / "missing.dbadger"], "")
      check r.code == 1
      check r.stderr == ""
      check r.stdout.contains("cannot read")

  test "filesystem import guard":
    let proj = workDir / "project"
    let elsewhere = workDir / "elsewhere"
    createDir(proj)
    createDir(elsewhere)
    let objText = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n" &
      "f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n"
    let inside = proj / "inside.obj"
    let outside = elsewhere / "outside.obj"
    writeFile(inside, objText)
    writeFile(outside, objText)
    block:
      let r = runCli(
        @["eval", "--strict", "--no-fs", "-"], "a = load(\"" & inside & "\")\n"
      )
      check r.code == 1
      check r.stderr.contains("filesystem import disabled")
    block:
      let r = runCli(
        @["eval", "--strict", "--allow-import-dir", proj, "-"],
        "a = load(\"" & inside & "\")\n",
      )
      check r.code == 0
    block:
      let r = runCli(
        @["eval", "--strict", "--allow-import-dir", proj, "-"],
        "a = load(\"" & outside & "\")\n",
      )
      check r.code == 1
      check r.stderr.contains("escapes allowed directory")

  test "scene export includes instances":
    let objPath = workDir / "inst.obj"
    let r = runCli(
      @["eval", "--scene", "--out", objPath, "-"],
      "p = box(1,1,1)\ninst(p, at=[(0,0,0),(3,0,0)])\n",
    )
    check r.code == 0
    let text = readFile(objPath)
    check text.contains("o p\n")
    check text.contains("o p_0\n")
    check text.contains("o p_1\n")

  test "camera JSON errors match serde":
    let camPath = workDir / "badcam.json"
    writeFile(camPath, "{\"eye\":[0,-5,0]}")
    let r = runCli(
      @["render", "--camera", camPath, "--out", workDir / "x.png", "-"],
      "a = box(1,1,1)\n",
    )
    check r.code == 1
    check r.stderr.contains("missing field `target` at line 1 column 16")

  test "directory and unwritable-path errors match Rust text":
    block:
      let r = runCli(@["inspect", workDir], "")
      check r.code == 1
      check r.stderr == "ERR: read " & workDir &
        ": Is a directory (os error 21)\n"
    block:
      let r = runCli(@["eval", workDir], "")
      check r.code == 1
      check r.stderr == "ERR: cannot read '" & workDir &
        "': Is a directory (os error 21)\n"
    block:
      let outPath = workDir / "no-such-dir" / "part.glb"
      let r = runCli(@["eval", "--out", outPath, "-"], "a = box(1,1,1)\n")
      check r.code == 1
      check r.stderr == "ERR: export failed: operation failed: create " &
        outPath & ": No such file or directory (os error 2)\n"
    block:
      let afile = workDir / "afile"
      writeFile(afile, "x")
      let r = runCli(
        @["eval", "--out", afile / "part.blend", "-"], "a = box(1,1,1)\n"
      )
      check r.code == 1
      check r.stderr == "ERR: export failed: operation failed: " &
        "create output dir " & afile & ": File exists (os error 17)\n"
    block:
      let r = runCli(
        @["render", "--camera", workDir, "--out", workDir / "x.png", "-"],
        "a = box(1,1,1)\n",
      )
      check r.code == 1
      check r.stderr.contains("read " & workDir &
        ": Is a directory (os error 21)")

  test "float values in error text use Rust Display":
    let r = runCli(
      @["eval", "-"], "a = box(1,1,1) | vcolor(color=(1,0,0), ambient=2)\n"
    )
    check r.code == 1
    check r.stderr.contains("(got 2)")
    check not r.stderr.contains("(got 2.0)")

  test "stdout write failure to a full device exits 1":
    let hasFull = block:
      try:
        let f = open("/dev/full", fmWrite)
        f.close()
        true
      except IOError:
        false
    if hasFull:
      let errFile = workDir / "full-stderr.txt"
      let cmd = quoteShell(cliBin) & " --help > /dev/full 2>" & quoteShell(errFile)
      let (_, code) = execCmdEx(cmd, workingDir = repoRoot)
      check code == 1
      check readFile(errFile) ==
        "ERR: stdout write failed: No space left on device (os error 28)\n"

  test "non-UTF-8 inputs match Rust handling":
    block:
      let badPath = workDir / "bad-utf8.dbadger"
      writeFile(badPath, "a = box(1,1,1)\n\xFF\xFE\n")
      let r = runCli(@["eval", badPath], "")
      check r.code == 1
      check r.stderr == "ERR: cannot read '" & badPath &
        "': stream did not contain valid UTF-8\n"
    block:
      let r = runCli(@["eval", "--json", "-"], "\xFF\xFE box\n")
      check r.code == 1
      check r.stdout.contains("stream did not contain valid UTF-8")
    block:
      let r = runCli(@["\xFF\xFE"], "")
      check r.code == 101
      check r.stderr.contains("panicked at library/std/src/env.rs")

  test "exports":
    block:
      let objPath = workDir / "part.obj"
      let r = runCli(@["eval", "--out", objPath, "-"], "a = box(1,1,1)\n")
      check r.code == 0
      check fileExists(objPath)
      check readFile(objPath).contains("f 5 6 7 8")
    block:
      let svgPath = workDir / "part.svg"
      let r = runCli(@["eval", "--draw", svgPath, "-"], "a = box(1,1,1)\n")
      check r.code == 0
      check readFile(svgPath).contains("<svg")
    block:
      let pngPath = workDir / "part.png"
      let r = runCli(@["eval", "--render", pngPath, "--size", "128", "-"], "a = box(1,1,1)\n")
      check r.code == 0
      let bytes = readFile(pngPath)
      check bytes.len > 500
      check bytes[1] == 'P'
