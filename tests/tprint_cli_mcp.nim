## End-to-end `drawingbadger-print` CLI and MCP stdio tests.
##
## Builds `src/drawingbadger_print.nim` into a private temp dir, then checks exit
## codes, JSON shapes, heatmap/export files, and the JSON-RPC surface
## (adapted from `drawingbadger-print/tests/cli_and_mcp.rs`).

import std/[algorithm, json, math, os, osproc, strutils, unittest]

import builderbadger/print/mcp

const repoRoot = currentSourcePath().parentDir.parentDir

let workDir = getTempDir() / ("tprint_cli_" & $getCurrentProcessId())
let cliBin = workDir / "drawingbadger_print"

proc buildCli() =
  createDir(workDir)
  let cmd = "nim c --path:src --outdir:" & quoteShell(workDir) &
    " -o:" & quoteShell(cliBin) & " src/drawingbadger_print.nim"
  let (output, code) = execCmdEx(cmd, workingDir = repoRoot)
  if code != 0:
    echo output
  doAssert code == 0, "failed to build drawingbadger-print CLI"

proc runCli(args: seq[string], input: string): tuple[code: int,
    stdout, stderr: string] =
  let errFile = workDir / "stderr.txt"
  var cmd = quoteShell(cliBin)
  for a in args:
    cmd.add(" " & quoteShell(a))
  cmd.add(" 2>" & quoteShell(errFile))
  let (output, code) = execCmdEx(cmd, input = input,
    workingDir = repoRoot)
  result = (code, output, readFile(errFile))

proc writeFixture(name: string, content: string): string =
  result = workDir / name
  writeFile(result, content)

suite "drawingbadger-print CLI/MCP":
  once:
    buildCli()

  test "help, version and usage errors":
    let help = runCli(@["--help"], "")
    check help.code == 0
    check help.stdout.contains("check")
    check help.stdout.contains("orient")
    check help.stdout.contains("export")
    check help.stdout.contains("drawingbadger-print 0.1.0")
    let ver = runCli(@["--version"], "")
    check ver.code == 0
    check ver.stdout.contains("drawingbadger-print 0.1.0")
    check runCli(@["bogus_cmd"], "").code == 2
    let badFlag = runCli(@["check", "--unknown-flag", "foo.drawingbadger"], "")
    check badFlag.code == 2
    check badFlag.stderr.contains("unknown flag")

  test "profiles subcommand":
    let all = runCli(@["profiles", "--json"], "")
    check all.code == 0
    let v = parseJson(all.stdout)
    check v["printers"].len == 18
    check v["materials"].len == 9
    check v["heat_inserts"].len == 6
    for (tech, expected) in [("fdm", 14), ("sla", 3), ("msla", 3),
        ("sls", 1)]:
      let outp = runCli(@["profiles", "--tech", tech, "--json"], "")
      check outp.code == 0
      check parseJson(outp.stdout)["printers"].len == expected
    check runCli(@["profiles", "--tech=invalid"], "").code == 2
    let text = runCli(@["profiles"], "")
    check text.stdout.contains("Printers (18):")
    check text.stdout.contains("bambu_p1s")
    check text.stdout.contains("Heat-Set Inserts (6):")

  test "check formats units heatmap exit codes":
    let drawingbadgerPath = writeFixture("box.drawingbadger",
      "p = box(0.04, 0.03, 0.02, z0=0)")
    let ok = runCli(@["check", drawingbadgerPath, "--printer", "bambu_x1c",
      "--material", "PLA", "--json"], "")
    check ok.code == 0
    check parseJson(ok.stdout)["printable"].getBool
    let scaled = runCli(@["check", drawingbadgerPath, "--unit", "m",
      "--scale", "2.0", "--json"], "")
    check scaled.code == 0
    let sz = parseJson(scaled.stdout)["stats"]["size_mm"]
    var dims = @[sz[0].getFloat, sz[1].getFloat, sz[2].getFloat]
    dims.sort()
    check abs(dims[0] - 40.0) < 0.1 and abs(dims[1] - 60.0) < 0.1 and
      abs(dims[2] - 80.0) < 0.1
    # Text mode.
    let textMode = runCli(@["check", drawingbadgerPath,
      "--printer", "bambu_x1c"], "")
    check textMode.code == 0
    check textMode.stdout.startsWith("PASS printer=bambu_x1c")
    check textMode.stdout.contains("check watertight: pass")
    # Stdin multi-color swaps.
    let amsScript = "combo = (box(0.03, 0.03, 0.01, z0=0) | " &
      "mat(\"r\", color=(0.9,0.1,0.1))) | add(box(0.02, 0.02, 0.01, " &
      "z0=0.009) | mat(\"b\", color=(0.1,0.2,0.9)))"
    let stdinChk = runCli(@["check", "-", "--printer=bambu_x1c",
      "--json"], amsScript)
    check stdinChk.code == 0
    let stdinJson = parseJson(stdinChk.stdout)
    check stdinJson["ams_swaps"].getInt > 0
    check stdinJson["purge_grams"].getFloat > 0.0
    # DFM failure -> exit 3 and heatmap written.
    let failPath = writeFixture("fail_t.drawingbadger",
      "p = box(0.012, 0.030, 0.030, z0=0) | " &
      "add(box(0.060, 0.060, 0.008, z0=0.028))")
    let hmPath = workDir / "fail_heatmap.png"
    let fail = runCli(@["check", failPath, "--heatmap", hmPath,
      "--json"], "")
    check fail.code == 3
    check not parseJson(fail.stdout)["printable"].getBool
    check fileExists(hmPath)
    let hmBytes = readFile(hmPath)
    check hmBytes.len >= 33 and hmBytes[0] == '\x89' and
      hmBytes[12] == 'I'
    # Usage errors exit 2.
    for badArgs in [
        @["check", drawingbadgerPath, "--printer", "no_such_printer"],
        @["check", drawingbadgerPath, "--material", "no_such_mat"],
        @["check", drawingbadgerPath, "--unit", "km"],
        @["check", drawingbadgerPath, "--scale", "-1.0"],
        @["check", drawingbadgerPath, "--scale", "0"],
        @["check", drawingbadgerPath, "--scale", "abc"],
        @["check", drawingbadgerPath, "--detail", "verbose"],
        @["check"]]:
      check runCli(badArgs, "").code == 2
    # Runtime errors exit 1 without panics.
    let missing = runCli(@["check", workDir / "missing.stl"], "")
    check missing.code == 1
    check not missing.stderr.toLowerAscii().contains("panicked")
    let emptyStl = writeFixture("empty.stl", "")
    check runCli(@["check", emptyStl], "").code == 1
    let badHm = runCli(@["check", drawingbadgerPath, "--heatmap",
      workDir / "nonexistent_subdir/hm.png"], "")
    check badHm.code == 1
    # Bounded flags.
    check runCli(@["check", drawingbadgerPath, "--layer-height", "1000"],
      "").code == 2
    check runCli(@["check", drawingbadgerPath, "--layer-height", "0.005",
      "--json"], "").code == 0
    check runCli(@["check", drawingbadgerPath, "--nozzle", "5.01"], "").code == 2
    check runCli(@["check", drawingbadgerPath, "--nozzle", "0.05",
      "--json"], "").code == 0

  test "detail modes":
    let sphereSrc = "units(\"mm\")\ns = sphere(20, segs=64, z0=0)\n"
    let compact = runCli(@["check", "-", "--json"], sphereSrc)
    check compact.code == 3
    let compactJson = parseJson(compact.stdout)
    check not compactJson.hasKey("face_severities")
    let full = runCli(@["check", "-", "--json", "--include-faces"],
      sphereSrc)
    check full.code == 3
    check parseJson(full.stdout)["face_severities"].len > 100
    let summary = runCli(@["check", "-", "--json", "--detail",
      "summary"], sphereSrc)
    check summary.code == 3
    let summaryJson = parseJson(summary.stdout)
    check not summaryJson["printable"].getBool
    check summaryJson["issue_count"].getInt >= 1
    check not summaryJson.hasKey("issues")

  test "orient and export all formats":
    let tPath = writeFixture("upside_down_t.drawingbadger",
      "p = box(0.012, 0.030, 0.030, z0=0) | " &
      "add(box(0.060, 0.060, 0.008, z0=0.028))")
    for ext in ["stl", "glb", "3mf", "step"]:
      let outFile = workDir / ("oriented." & ext)
      let res = runCli(@["orient", tPath, "--out", outFile,
        "--json"], "")
      check res.code == 0
      let j = parseJson(res.stdout)
      check j["rotated_from_input"].getBool
      check j["report"]["printable"].getBool
      check fileExists(outFile)
    let recheck = runCli(@["check", workDir / "oriented.stl",
      "--unit", "mm", "--json"], "")
    check recheck.code == 0
    let multiPath = writeFixture("multi.drawingbadger",
      "base = box(0.060, 0.040, 0.015, at=(-0.04, 0, 0), z0=0) | " &
      "mat(\"a\", color=(0.2,0.3,0.8))\n" &
      "modbox = box(0.020, 0.020, 0.010, at=(0.04, 0, 0), z0=0) | " &
      "mat(\"b\", color=(0.9,0.2,0.2))")
    let out3mf = workDir / "multi.3mf"
    let exp3mf = runCli(@["export", multiPath, "--orient",
      "--modifier", "modbox", "--out", out3mf, "--json"], "")
    check exp3mf.code == 0
    let ej = parseJson(exp3mf.stdout)
    check ej["parts"].getInt == 2
    check ej["oriented"].getBool
    check ej["output_unit"].getStr == "mm"
    let threeMfBytes = readFile(out3mf)
    check threeMfBytes.contains("[Content_Types].xml")
    check threeMfBytes.contains("Metadata/plate_1.png")
    let outNoThumb = workDir / "no_thumb.3mf"
    let expNt = runCli(@["export", multiPath, "--no-thumbnail",
      "--out", outNoThumb, "--json"], "")
    check expNt.code == 0
    check not readFile(outNoThumb).contains("plate_1.png")
    let outStep = workDir / "multi.step"
    check runCli(@["export", multiPath, "--out", outStep,
      "--json"], "").code == 0
    check readFile(outStep).contains("SI_UNIT(.MILLI.,.METRE.)")
    check runCli(@["export", multiPath], "").code == 2
    let badExt = runCli(@["export", multiPath, "--out",
      workDir / "bad.xyz"], "")
    check badExt.code == 1
    check badExt.stderr.contains("unsupported output format '.xyz'")
    let noExt = runCli(@["export", multiPath, "--out",
      workDir / "noext"], "")
    check noExt.code == 1
    check noExt.stderr.contains("unsupported output format '<none>'")

  test "stdin sniffing regressions":
    # Open triangle OBJ via stdin -> watertight fail exit 3.
    let openObj = "v 0 0 0 # pt (0,0,0)\nv 10 0 0 # x=10\n" &
      "v 0 10 0 # y=10\nf 1 2 3\n"
    let res = runCli(@["check", "-", "--unit", "mm", "--json"], openObj)
    check res.code == 3
    check parseJson(res.stdout)["checks"]["watertight"].getStr == "fail"
    # Uppercase ASCII STL.
    let upperStl = "SOLID cube\n  FACET normal 0 0 -1\n" &
      "    outer loop\n      vertex 0 0 0\n      vertex 20 20 0\n" &
      "      vertex 20 0 0\n    endloop\n  endfacet\nENDSOLID cube\n"
    let upperRes = runCli(@["check", "-", "--unit", "mm", "--json"],
      upperStl)
    check upperRes.code == 3
    # Drawingbadger-Pipe script starting with v = still evaluates as script.
    let scriptRes = runCli(@["check", "-", "--json"],
      "v = box(0.02, 0.02, 0.02, z0=0)\nv")
    check scriptRes.code == 0

  test "MCP stdio tools and protocol boundaries":
    let tPath = writeFixture("mcp_t.drawingbadger",
      "p = box(0.012, 0.030, 0.030, z0=0) | " &
      "add(box(0.060, 0.060, 0.008, z0=0.028))")
    let multiPath = writeFixture("mcp_multi.drawingbadger",
      "base = box(0.04, 0.04, 0.01, at=(-0.03, 0, 0), z0=0) | " &
      "mat(\"a\", color=(0.2,0.4,0.9))\n" &
      "lid = box(0.04, 0.04, 0.01, at=(0.03, 0, 0), z0=0) | " &
      "mat(\"b\", color=(0.9,0.5,0.1))")
    let hmMcp = workDir / "mcp_hm.png"
    let prepOut = workDir / "prep.3mf"
    let prepHm = workDir / "prep_hm.png"
    let exp3mf = workDir / "exp.3mf"
    let expStep = workDir / "exp.step"
    proc callObj(id: int, name: string, arguments: JsonNode): string =
      $(%*{"jsonrpc": "2.0", "id": id, "method": "tools/call",
        "params": {"name": name, "arguments": arguments}})
    var inputLines: seq[string] = @[
      """{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05"}}""",
      """{"jsonrpc":"2.0","method":"notifications/initialized"}""",
      """{"jsonrpc":"2.0","id":2,"method":"ping"}""",
      """{"jsonrpc":"2.0","id":3,"method":"tools/list"}""",
      "{not json",
      """{"jsonrpc":"2.0","id":4,"method":"nope/method"}""",
      """[1,2,3]""",
      callObj(5, "bogus", newJObject()),
      callObj(6, "print_check", newJObject()),
      callObj(7, "print_check",
        %*{"input": "x = box(0.02,0.02,0.02)", "scale": "bad"}),
      callObj(8, "print_profiles", %*{"tech": "sla"}),
      callObj(9, "print_check", %*{
        "input": "p = box(0.04, 0.03, 0.02, z0=0)",
        "printer": "bambu_x1c", "material": "PLA"}),
      callObj(10, "print_check", %*{
        "input": tPath, "heatmap_out": hmMcp}),
      callObj(11, "print_prep", %*{
        "input": tPath, "printer": "bambu_x1c",
        "out": prepOut, "heatmap_out": prepHm}),
      callObj(12, "print_export", %*{
        "input": multiPath, "out": exp3mf, "orient": true}),
      callObj(13, "print_export", %*{
        "input": multiPath, "out": expStep}),
      callObj(14, "print_check", %*{
        "input": "box(0.02, 0.02, 0.02, z0=0)", "printer": "",
        }),
      callObj(15, "print_check", %*{
        "input": "box(1,1,1).stl"}),
    ]
    let input = inputLines.join("\n") & "\n"
    let res = runCli(@["--mcp"], input)
    check res.code == 0
    var responses: seq[JsonNode] = @[]
    for line in res.stdout.splitLines():
      if line.strip().len > 0:
        responses.add(parseJson(line))
    # Notifications produce no response: initialize, ping, list, parse
    # error, method error, non-object, then tool calls 5..15.
    check responses.len == 17
    check responses[0]["result"]["protocolVersion"].getStr ==
      "2024-11-05"
    check responses[0]["result"]["serverInfo"]["name"].getStr ==
      "drawingbadger-print-mcp"
    check responses[1]["id"].getInt == 2
    let tools = responses[2]["result"]["tools"]
    check tools.len == 4
    check tools[0]["name"].getStr == "print_check"
    check tools[1]["name"].getStr == "print_prep"
    check tools[2]["name"].getStr == "print_export"
    check tools[3]["name"].getStr == "print_profiles"
    check responses[3]["error"]["code"].getInt == -32700
    check responses[4]["error"]["code"].getInt == -32601
    check responses[5]["error"]["code"].getInt == -32600
    check responses[5]["id"].kind == JNull
    check responses[6]["result"]["isError"].getBool
    check responses[7]["result"]["isError"].getBool
    check responses[8]["result"]["isError"].getBool
    let profResp = responses[9]
    check not profResp["result"]["isError"].getBool
    let profJson = parseJson(
      profResp["result"]["content"][0]["text"].getStr)
    check profJson["printers"].len == 3
    let inlineResp = responses[10]
    check not inlineResp["result"]["isError"].getBool
    let inlineRep = parseJson(
      inlineResp["result"]["content"][0]["text"].getStr)
    check inlineRep["printable"].getBool
    check not inlineRep.hasKey("face_severities")
    let failResp = responses[11]
    check not failResp["result"]["isError"].getBool
    let failRep = parseJson(
      failResp["result"]["content"][0]["text"].getStr)
    check not failRep["printable"].getBool
    check fileExists(hmMcp)
    let prepResp = responses[12]
    check not prepResp["result"]["isError"].getBool
    let prepJson = parseJson(
      prepResp["result"]["content"][0]["text"].getStr)
    check prepJson["rotated_from_input"].getBool
    check prepJson["report"]["printable"].getBool
    check fileExists(prepOut)
    check fileExists(prepHm)
    let expResp = responses[13]
    check not expResp["result"]["isError"].getBool
    let expJson = parseJson(
      expResp["result"]["content"][0]["text"].getStr)
    check expJson["parts"].getInt == 2
    check fileExists(exp3mf)
    let stepResp = responses[14]
    check not stepResp["result"]["isError"].getBool
    check readFile(expStep).contains("SI_UNIT(.MILLI.,.METRE.)")
    let emptyPrinter = responses[15]
    check emptyPrinter["result"]["isError"].getBool
    check emptyPrinter["result"]["content"][0]["text"].getStr
      .contains("unknown printer profile ''")
    let missingPath = responses[16]
    check missingPath["result"]["isError"].getBool
    check missingPath["result"]["content"][0]["text"].getStr
      .contains("I/O error")

  test "pretty JSON renders serde/Ryu float text":
    # Literals verified against the Rust reference (serde_json/ryu):
    # 1e20 -> "1e+20", 1e-7 -> "1e-7", 5.0 -> "5.0".
    let node = %*{
      "big": 1e20,
      "small": 1e-7,
      "five": 5.0,
      "arr": [1e20, 5.0],
      "empty_obj": newJObject(),
      "empty_arr": newJArray(),
      "text": "a\"b\nc",
    }
    let expected =
      "{\n" &
      "  \"big\": 1e+20,\n" &
      "  \"small\": 1e-7,\n" &
      "  \"five\": 5.0,\n" &
      "  \"arr\": [\n" &
      "    1e+20,\n" &
      "    5.0\n" &
      "  ],\n" &
      "  \"empty_obj\": {},\n" &
      "  \"empty_arr\": [],\n" &
      "  \"text\": \"a\\\"b\\nc\"\n" &
      "}"
    check prettyJsonRyu(node) == expected

  test "--mcp is this binary's own mode with Ryu extremes":
    # Rust mechanism: `drawingbadger-print --mcp` (main.rs:793-799) runs the
    # print MCP stdio server; the shared drawingbadger-mcp server serves no
    # print_* tools. This exercises that exact entry path.
    let outStl = workDir / "huge_mcp.stl"
    let req = $(%*{
      "jsonrpc": "2.0", "id": 1, "method": "tools/call",
      "params": {"name": "print_export", "arguments": {
        "input": "units(\"mm\")\np=box(200000000000000000000, 1, 1, z0=0)",
        "out": outStl}}})
    let initReq =
      """{"jsonrpc":"2.0","id":0,"method":"initialize"}"""
    let res = runCli(@["--mcp"], initReq & "\n" & req & "\n")
    check res.code == 0
    var responses: seq[JsonNode] = @[]
    for line in res.stdout.splitLines():
      if line.strip().len > 0:
        responses.add(parseJson(line))
    check responses.len == 2
    check responses[0]["result"]["serverInfo"]["name"].getStr ==
      "drawingbadger-print-mcp"
    let text = responses[1]["result"]["content"][0]["text"].getStr
    check text.contains("\"bbox_min_mm\": [\n    -1e+20,")
    check text.contains("\"size_mm\": [\n    2e+20,")
    check text.contains("\"scale_to_mm\": 1.0")
    check fileExists(outStl)
    # A mistyped root flag fails fast (usage) instead of starting an
    # unrestricted server, mirroring parse_mcp_root_args.
    let typo = runCli(@["--mcp", "--roots", workDir], "")
    check typo.code == 2
    check typo.stderr.contains("--root")
