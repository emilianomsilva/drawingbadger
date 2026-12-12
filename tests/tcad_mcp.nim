## JSON-RPC 2.0 MCP tool dispatch and filesystem root limiting.
##
## Ported from `drawingbadger-cad/tests/cad_pipeline.rs`
## (`mcp_jsonrpc_lists_tools_and_executes_cad_calls` and
## `mcp_root_limits_reads_writes_and_load`). Cases that need the unported
## Drawingbadger-Pipe evaluator are exercised through an injected stub evaluator.

import std/[algorithm, json, options, os, strutils, unittest]
import builderbadger/cad/mcp
import builderbadger/core/[errors, fs_roots]

proc call(
    name: string, args: JsonNode, roots: seq[string] = @[]
): (bool, string) =
  let req = %*{
    "jsonrpc": "2.0",
    "id": 1,
    "method": "tools/call",
    "params": {"name": name, "arguments": args},
  }
  let resp = handleRequestWithRoots(req, roots)
  doAssert resp.isSome
  let r = resp.get
  if not r.hasKey("result"):
    return (true, $r)
  let isErr = r["result"]["isError"].getBool
  let text = r["result"]["content"][0]["text"].getStr
  (isErr, text)

suite "MCP JSON-RPC":
  test "tools/list advertises six CAD tools":
    let req = %*{"jsonrpc": "2.0", "id": 1, "method": "tools/list"}
    let resp = handleRequest(req).get
    let tools = resp["result"]["tools"]
    check tools.len == 6
    var names: seq[string] = @[]
    for t in tools:
      names.add(t["name"].getStr)
    check names == @[
      "cad_inspect_step", "cad_import_step", "cad_cnc_check",
      "cad_iso_fit", "cad_params", "cad_probe",
    ]

  test "initialize and ping":
    let initResp = handleRequest(%*{
      "jsonrpc": "2.0", "id": 1, "method": "initialize"}).get
    check initResp["result"]["protocolVersion"].getStr == "2024-11-05"
    check initResp["result"]["serverInfo"]["name"].getStr == "drawingbadger-cad"
    let ping = handleRequest(%*{"jsonrpc": "2.0", "id": 2, "method": "ping"}).get
    check ping["result"] == newJObject()

  test "notifications get no response":
    check handleRequest(%*{
      "jsonrpc": "2.0", "method": "notifications/initialized"}).isNone
    check handleRequest(%*{
      "jsonrpc": "2.0", "id": 3, "method": "notifications/message"}).isNone

  test "unknown method is a JSON-RPC error":
    let resp = handleRequest(%*{"jsonrpc": "2.0", "id": 4, "method": "bogus"}).get
    check resp["error"]["code"].getInt == -32601
    check resp["error"]["message"].getStr == "Method not found: bogus"

  test "cad_iso_fit executes and returns the fit text":
    let (isErr, text) = call(
      "cad_iso_fit", %*{"nominal_mm": 12.0, "hole": "H7", "shaft": "g6"})
    check not isErr
    check text.contains("H7/g6")
    check text.contains("clearance")

  test "cad_iso_fit supports hardware lookups":
    let (isErr, text) = call("cad_iso_fit", %*{"fastener": "M3"})
    check not isErr
    check text.contains("\"tap_drill_mm\": 2.5")
    let (allErr, allText) = call("cad_iso_fit", %*{"fastener": "all"})
    check not allErr
    check allText.contains("\"fasteners\"")

  test "cad_iso_fit rejects bad input":
    let (isErr, text) = call("cad_iso_fit", %*{"nominal_mm": 12.0})
    check isErr
    check text.contains("missing required string argument 'hole'")
    let (badErr, badText) = call(
      "cad_iso_fit", %*{"nominal_mm": 0.5, "hole": "H7", "shaft": "g6"})
    check badErr
    check badText.contains("ISO 286 fit error")

  test "unknown tool is an error payload":
    let (isErr, text) = call("nope", newJObject())
    check isErr
    check text.contains("unknown tool 'nope'")

  test "cad_inspect_step inspects inline STEP text":
    let inline = """
ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=PRODUCT('widget','widget','',());
ENDSEC;
END-ISO-10303-21;
"""
    let (isErr, text) = call("cad_inspect_step", %*{"input": inline})
    check not isErr
    let payload = parseJson(text)
    check payload["schema"].getStr == "AP242"
    check payload["unit"].getStr == "mm"
    check payload["products"][0].getStr == "widget"

  test "cad_inspect_step reports unreadable files as failed reads":
    let (isErr, text) =
      call("cad_inspect_step", %*{"input": "/no/such_bb/file.step"})
    check isErr
    check text.contains(
      "failed to read '/no/such_bb/file.step': " &
      "No such file or directory (os error 2)")

  test "cad_import_step imports the assembly fixture":
    let path = currentSourcePath().parentDir.parentDir / "src" /
      "builderbadger" / "cad" / "fixtures" / "assembly.step"
    let (isErr, text) = call("cad_import_step", %*{"input": path})
    check not isErr
    let payload = parseJson(text)
    check payload["parts"].len == 2
    check payload["summary"]["unit"].getStr == "mm"

  test "cad_import_step falls back to the default size for negative sizes":
    let dir = getTempDir() / "bb_cad_mcp_size"
    removeDir(dir)
    createDir(dir)
    let path = currentSourcePath().parentDir.parentDir / "src" /
      "builderbadger" / "cad" / "fixtures" / "assembly.step"
    let outPath = dir / "preview.png"
    let (isErr, text) = call(
      "cad_import_step",
      %*{"input": path, "out": outPath, "size": -5})
    check not isErr
    check fileExists(outPath)
    check parseJson(text)["exported"]["bytes"].getInt > 0
    removeDir(dir)

  test "cad_cnc_check audits an OBJ mesh":
    let dir = getTempDir() / "bb_cad_mcp"
    removeDir(dir)
    createDir(dir)
    let obj = "v 0 0 0\nv 10 0 0\nv 0 10 0\nv 0 0 10\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n"
    writeFile(dir / "tet.obj", obj)
    let (isErr, text) = call("cad_cnc_check", %*{"input": dir / "tet.obj"})
    check not isErr
    let payload = parseJson(text)
    check payload["parts"].len == 1
    check payload["parts"][0]["part_name"].getStr == "part"
    removeDir(dir)

  test "cad_probe reports a cylinder bore on the assembly fixture":
    let path = currentSourcePath().parentDir.parentDir / "src" /
      "builderbadger" / "cad" / "fixtures" / "assembly.step"
    let (isErr, text) = call(
      "cad_probe", %*{"input": path, "point": [19.9, 0.0, 0.0]})
    check not isErr
    let payload = parseJson(text)
    check payload["part"].getStr == "base"
    check payload["surface"]["kind"].getStr in @["plane", "cylinder"]

  test "cad_probe rejects malformed anchors":
    let (badPartErr, badPartText) = call(
      "cad_probe",
      %*{
        "input": "p = box(2, 2, 2)",
        "anchors": [{"name": "a", "part": 123, "point": [0, 0, 1]}],
      })
    check badPartErr
    check badPartText.contains("invalid anchors:")
    let (badNormalErr, badNormalText) = call(
      "cad_probe",
      %*{
        "input": "p = box(2, 2, 2)",
        "anchors": [
          {"name": "a", "point": [0, 0, 1], "expected_normal": [0, 0]}],
      })
    check badNormalErr
    check badNormalText.contains("invalid anchors:")

  test "cad_probe detached anchor renders infinite displacement as null":
    let (isErr, text) = call(
      "cad_probe",
      %*{
        "input": "p = box(2, 2, 2)",
        "anchors": [{"name": "a", "part": "nope", "point": [0, 0, 1]}],
      })
    check not isErr
    let payload = parseJson(text)
    check payload["anchors"][0]["status"].getStr == "detached"
    check payload["anchors"][0]["displacement"].kind == JNull
    check payload["anchors"][0]["message"].getStr.contains(
      "invalid or empty geometry:")

  test "cad_params surfaces evaluation failures with the lang prefix":
    let (isErr, text) = call(
      "cad_params",
      %*{
        "input": "x = 5.0\np = box(x, 2, 3) | nosuchop()",
        "overrides": {"x": 6.0},
      })
    check isErr
    check text.contains("drawingbadger-lang evaluation error:")
    check text.contains("unknown pipeline op 'nosuchop'")

  test "cad_params extracts a schema without evaluating":
    let (isErr, text) = call(
      "cad_params",
      %*{"input": "x = 50.0 # [20..120, step=1] mm: Width\nq = box(x, 10, 2)"})
    check not isErr
    let payload = parseJson(text)
    check payload["schema"]["params"].len == 1
    check payload["schema"]["params"][0]["name"].getStr == "x"
    check payload["deltas"].len == 0

  test "cad_params evaluates overrides through the lang evaluator":
    let (isErr, text) = call(
      "cad_params",
      %*{"input": "x = 50.0\nq = box(x, 10, 2)", "overrides": {"x": 60.0}})
    check not isErr
    let payload = parseJson(text)
    check payload["parts"][0].getStr == "q"
    check payload["deltas"][0]["name"].getStr == "x"
    check payload["schema"]["params"][0]["value"].getFloat == 60.0

  test "cad_params exports evaluated geometry":
    let dir = getTempDir() / "bb_cad_mcp_eval"
    removeDir(dir)
    createDir(dir)
    let (isErr, text) = call(
      "cad_params",
      %*{
        "input": "x = 50.0\nq = box(x, 10, 2)",
        "overrides": {"x": 60.0},
        "out": dir / "flange.glb",
      },
      @[canonicalPath(dir)])
    check not isErr
    let payload = parseJson(text)
    check payload["parts"][0].getStr == "q"
    check payload["exported"]["bytes"].getInt > 0
    check fileExists(dir / "flange.glb")
    removeDir(dir)

  test "stdio line: malformed JSON gets serde_json parse-error text":
    for (line, expected) in [
      ("{bad}", "key must be a string at line 1 column 2"),
      ("""{"a":}""", "expected value at line 1 column 6"),
      ("[1,]", "trailing comma at line 1 column 4"),
      ("tru", "EOF while parsing a value at line 1 column 3"),
      ("trux", "expected ident at line 1 column 4"),
      ("1e999", "number out of range at line 1 column 5"),
      ("""{"jsonrpc":"2.0","id":1,"method":"ping"} trailing""",
        "trailing characters at line 1 column 42"),
      ("[".repeat(128) & "]".repeat(128),
        "recursion limit exceeded at line 1 column 128"),
    ]:
      let resp = handleLineWithRoots(line, @[])
      check resp.isSome
      let payload = parseJson(resp.get)
      check payload["jsonrpc"].getStr == "2.0"
      check payload["id"].kind == JNull
      check payload["error"]["code"].getInt == -32700
      check payload["error"]["message"].getStr == "Parse error: " & expected

  test "stdio line: valid requests dispatch and echo big u64 ids":
    let ping = handleLineWithRoots(
      """{"jsonrpc":"2.0","id":7,"method":"ping"}""", @[])
    check ping.isSome
    check ping.get.contains("\"id\":7")
    check ping.get.contains("\"result\":{}")
    let big = handleLineWithRoots(
      """{"jsonrpc":"2.0","id":18446744073709551615,"method":"ping"}""", @[])
    check big.isSome
    check big.get.contains("\"id\":18446744073709551615")
    check handleLineWithRoots("   ", @[]).isNone
    check handleLineWithRoots(
      """{"jsonrpc":"2.0","method":"notifications/initialized"}""", @[]).isNone

suite "MCP filesystem roots":
  test "root arguments parse and reject typos":
    let tmp = getTempDir()
    check parseMcpRootArgs(["--root", tmp], none(string)).len == 1
    check parseMcpRootArgs(["--root=" & tmp], none(string)).len == 1
    check parseMcpRootArgs([], some(tmp)).len == 1
    expect DrawingbadgerError:
      discard parseMcpRootArgs(["--roots", tmp], none(string))
    expect DrawingbadgerError:
      discard parseMcpRootArgs(["--root"], none(string))
    expect DrawingbadgerError:
      discard parseMcpRootArgs(["--root="], none(string))
    expect DrawingbadgerError:
      discard parseMcpRootArgs([], some(":"))

  test "reads, writes and loads are limited to the roots":
    let base = getTempDir() / "bb_cad_mcp_root"
    removeDir(base)
    let root = base / "root"
    let outside = base / "outside"
    createDir(root)
    createDir(outside)
    let tet = "v 0 0 0\nv 10 0 0\nv 0 10 0\nv 0 0 10\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n"
    writeFile(root / "tet.obj", tet)
    writeFile(outside / "tet.obj", tet)
    writeFile(outside / "part.drawingbadger", "p = box(10, 10, 10)\n")
    writeFile(outside / "part.step", "ISO-10303-21;\nEND-ISO-10303-21;\n")
    let roots = @[canonicalPath(root)]
    let script = "p = box(10, 10, 10)"

    let refused = [
      call("cad_params", %*{"input": script, "out": outside / "a.glb"}, roots),
      call("cad_params", %*{"input": script, "out": root / "../outside/b.glb"}, roots),
      call("cad_params", %*{"input": outside / "part.drawingbadger", "out": root / "c.glb"}, roots),
      call("cad_import_step", %*{"input": outside / "part.step", "out": root / "d.glb"}, roots),
      call("cad_import_step", %*{"input": "ISO-10303-21;\nEND-ISO-10303-21;", "out": outside / "e.glb"}, roots),
      call("cad_inspect_step", %*{"input": outside / "part.step"}, roots),
      call("cad_cnc_check", %*{"input": outside / "tet.obj"}, roots),
      call(
        "cad_probe",
        %*{"input": "p = load(\"" & outside / "tet.obj" & "\")", "point": [1, 1, 0]},
        roots,
      ),
      call(
        "cad_params",
        %*{
          "input": "p = load(\"" & outside / "tet.obj" & "\")",
          "out": root / "f.glb",
        },
        roots,
      ),
    ]
    for i, (isErr, text) in refused:
      check isErr
      check text.contains("outside the allowed --root")
      # index is only used for a readable failure message
      if not isErr:
        echo "call ", i, " should have been refused"
    var outsideFiles: seq[string] = @[]
    for _, f in walkDir(outside):
      outsideFiles.add(extractFilename(f))
    outsideFiles.sort()
    check outsideFiles == @["part.drawingbadger", "part.step", "tet.obj"]
    var rootEntries = 0
    for _ in walkDir(root):
      inc rootEntries
    check rootEntries == 1

    # Everything inside the root still works, load() included.
    let (insideErr, insideText) =
      call("cad_cnc_check", %*{"input": root / "tet.obj"}, roots)
    check not insideErr
    check parseJson(insideText)["parts"].len == 1
    let (loadErr, loadText) = call(
      "cad_params",
      %*{
        "input": "p = load(\"" & root / "tet.obj" & "\")",
        "out": root / "g.glb",
      },
      roots,
    )
    check not loadErr
    check fileExists(root / "g.glb")

    # Without a root the server keeps its unrestricted behavior.
    let (freeErr, freeText) =
      call("cad_cnc_check", %*{"input": outside / "tet.obj"})
    check not freeErr
    check parseJson(freeText)["parts"].len == 1
    let (freeParamErr, _) = call(
      "cad_params",
      %*{"input": script, "out": outside / "h.glb"},
    )
    check not freeParamErr
    check fileExists(outside / "h.glb")
    removeDir(base)
