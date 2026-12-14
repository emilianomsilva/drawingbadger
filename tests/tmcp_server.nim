import std/[json, math, options, os, strutils, tables, unittest]

import builderbadger/core/[mesh, vecmath]
import builderbadger/mcp/[framing, journal, jsoncodec, server, session]

proc tempDir(): string =
  let d = getTempDir() / ("builderbadger-mcp-server-" & $getCurrentProcessId())
  createDir(d)
  d

proc call(st: var ServerState, id: int, tool: string, args: JsonNode): JsonNode =
  let req = %*{
    "jsonrpc": "2.0",
    "id": id,
    "method": "tools/call",
    "params": {"name": tool, "arguments": args},
  }
  let resp = st.dispatch(req)
  check resp.isSome
  resp.get

proc toolText(resp: JsonNode): string =
  resp["result"]["content"][0]["text"].getStr()

proc isToolError(resp: JsonNode): bool =
  resp["result"]["isError"].getBool()

suite "MCP server dispatch":
  test "initialize":
    var st = newServerState()
    let req = %*{"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}}
    let resp = st.dispatch(req).get
    check resp["result"]["protocolVersion"].getStr() == "2024-11-05"
    check resp["result"]["serverInfo"]["name"].getStr() == "drawingbadger-mcp"
    check resp["result"]["serverInfo"]["version"].getStr() == "0.1.0"
    check resp["result"]["capabilities"].hasKey("tools")

  test "ping and unknown method":
    var st = newServerState()
    let ping = st.dispatch(%*{"jsonrpc": "2.0", "id": 2, "method": "ping"}).get
    check ping["result"] == newJObject()
    let bad = st.dispatch(%*{"jsonrpc": "2.0", "id": 3, "method": "nope"}).get
    check bad["error"]["code"].getInt() == -32601
    check bad["error"]["message"].getStr() == "method not found: nope"
    let noMethod = st.dispatch(%*{"jsonrpc": "2.0", "id": 4}).get
    check noMethod["error"]["message"].getStr() == "method not found: "

  test "notifications get no response":
    var st = newServerState()
    check st.dispatch(%*{"jsonrpc": "2.0", "method": "notifications/initialized"}).isNone
    check st.dispatch(%*[1, 2, 3]).isNone
    check st.dispatch(%*"hello").isNone
    check st.dispatch(newJNull()).isNone

  test "params edge cases do not crash":
    var st = newServerState()
    let noParams = st.dispatch(%*{"jsonrpc": "2.0", "id": 1, "method": "tools/call"}).get
    check noParams["result"]["isError"].getBool()
    check noParams["result"]["content"][0]["text"].getStr() ==
      "ERR: unknown tool '' (valid: eval, inspect, tx, export)"
    let paramsNull = st.dispatch(%*{
      "jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": newJNull(),
    }).get
    check paramsNull["result"]["isError"].getBool()
    let argsString = st.dispatch(%*{
      "jsonrpc": "2.0", "id": 3, "method": "tools/call",
      "params": {"name": "eval", "arguments": "nope"},
    }).get
    check argsString["result"]["content"][0]["text"].getStr() == "ERR: missing 'code' string"
    let idString = st.dispatch(%*{"jsonrpc": "2.0", "id": "abc", "method": "ping"}).get
    check idString["id"].getStr() == "abc"

  test "tool call notifications are ignored, not executed":
    var st = newServerState()
    discard st.dispatch(%*{
      "jsonrpc": "2.0", "method": "tools/call",
      "params": {"name": "eval", "arguments": {"code": "a = box(1,1,1)"}},
    })
    check st.session.scene.parts.len == 0
    check st.session.revision == 0

  test "null id is answered":
    var st = newServerState()
    let resp = st.dispatch(%*{"jsonrpc": "2.0", "id": newJNull(), "method": "ping"}).get
    check resp["id"].kind == JNull

  test "parse errors keep the session alive":
    var st = newServerState()
    let bad = st.handleLine("{bad}").get
    check bad["error"]["code"].getInt() == -32700
    check bad["error"]["message"].getStr() ==
      "parse error: key must be a string at line 1 column 2"
    check st.handleLine("   ").isNone
    let ping = st.handleLine("""{"jsonrpc":"2.0","id":9,"method":"ping"}""").get
    check ping["result"] == newJObject()

  test "unknown tool lists the valid names":
    var st = newServerState()
    let resp = st.call(1, "nope", newJObject())
    check resp.isToolError
    check resp.toolText == "ERR: unknown tool 'nope' (valid: eval, inspect, tx, export)"

  test "u64-max and minus-zero ids echo verbatim":
    var st = newServerState()
    let big = st.handleLine(
      """{"jsonrpc":"2.0","id":18446744073709551615,"method":"ping"}""").get
    check toJsonString(big).contains("\"id\":18446744073709551615")
    let negZero = st.handleLine(
      """{"jsonrpc":"2.0","id":-0,"method":"ping"}""").get
    check toJsonString(negZero).contains("\"id\":-0.0")

  test "inspect on a fresh scene":
    var st = newServerState()
    let resp = st.call(1, "inspect", newJObject())
    check not resp.isToolError
    check resp.toolText.startsWith("OK [")
    check resp.toolText.contains("parts=0")
    check resp.toolText.contains("sync: rev=r0 render=none export=none")

suite "MCP session lifecycle":
  test "eval persists parts and reports deltas":
    var st = newServerState()
    let first = st.call(1, "eval", %*{"code": "a = box(2,2,2)"})
    check not first.isToolError
    check first.toolText.contains("- a: V=8 F=6 WT=ok")
    check first.toolText.contains("diff: +a (vol=8.000)")
    check st.session.revision == 1
    let second = st.call(2, "eval", %*{"code": "b = box(1,1,1)"})
    check not second.isToolError
    check second.toolText.contains("diff: +b (vol=1.000)")
    check not second.toolText.contains("diff: +a")
    check st.session.revision == 2

  test "checkpoint rollback undo reset":
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "p = box(1,1,1)"})
    let ckpt = st.call(2, "tx", %*{"action": "checkpoint", "tag": "before"})
    check ckpt.toolText == "OK checkpoint 'before' saved (parts=1, rev=r1)"
    discard st.call(3, "eval", %*{"code": "q = sphere(3)"})
    check st.session.scene.parts.len == 2
    let rb = st.call(4, "tx", %*{"action": "rollback"})
    check not rb.isToolError
    check rb.toolText.startsWith("OK rolled back to 'before'\nOK [")
    check st.session.scene.parts.len == 1
    let un = st.call(5, "tx", %*{"action": "undo"})
    check un.toolText.startsWith("OK undo\nOK [")
    check st.session.scene.parts.len == 2
    let reset = st.call(6, "tx", %*{"action": "reset"})
    check reset.toolText == "OK scene reset"
    check st.session.revision == 0
    check st.session.scene.parts.len == 0

  test "reset clears history and staleness but keeps roots":
    let base = tempDir()
    let root = base / "root"
    createDir(root)
    var st = newServerState(@[root])
    discard st.call(1, "eval", %*{"code": "a = box(1,1,1)"})
    discard st.call(2, "export", %*{"path": root / "a.stl"})
    discard st.call(3, "tx", %*{"action": "checkpoint", "tag": "c"})
    discard st.call(4, "tx", %*{"action": "reset"})
    check st.session.revision == 0
    check not st.session.isStaleSinceExport
    let rb = st.call(5, "tx", %*{"action": "rollback"})
    check rb.toolText == "ERR: no checkpoints saved (save one with tx checkpoint, or use undo)"
    let outside = st.call(6, "export", %*{"path": base / "outside.stl"})
    check outside.isToolError
    check outside.toolText.contains("outside the allowed --root")

  test "checkpoint errors match the reference":
    var st = newServerState()
    let rb = st.call(1, "tx", %*{"action": "rollback"})
    check rb.isToolError
    check rb.toolText == "ERR: no checkpoints saved (save one with tx checkpoint, or use undo)"
    let undo = st.call(2, "tx", %*{"action": "undo"})
    check undo.toolText == "ERR: nothing to undo"
    discard st.call(3, "tx", %*{"action": "checkpoint", "tag": "x"})
    let unknown = st.call(4, "tx", %*{"action": "rollback", "tag": "nope"})
    check unknown.toolText == "ERR: unknown checkpoint 'nope' (existing checkpoints: x)"
    let bad = st.call(5, "tx", %*{"action": "wat"})
    check bad.toolText ==
      "ERR: unknown tx action 'wat' (valid: checkpoint, rollback, undo, reset)"

  test "strict eval rolls back on an empty boolean result":
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(2,2,2)"})
    let bad = st.call(2, "eval", %*{"code": "a = a | cut(box(10,10,10))", "strict": true})
    check bad.isToolError
    check bad.toolText.contains("invariant violation on 'a'")
    check bad.toolText.contains("empty result")
    check st.session.scene.parts.len == 1
    check st.session.revision == 1
    # Non-strict keeps the empty part and reports it as an error observation.
    let loose = st.call(3, "eval", %*{"code": "a = a | cut(box(10,10,10))", "strict": false})
    check not loose.isToolError
    check loose.toolText.startsWith("ERR [")
    check loose.toolText.contains("part 'a' is empty")

  test "failed eval leaves state and revision untouched":
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(2,2,2)"})
    let before = st.session.revision
    let failed = st.call(2, "eval", %*{"code": "a = bogus_op(1)"})
    check failed.isToolError
    check st.session.revision == before
    check st.session.scene.parts.len == 1

  test "inspect part appends compiled features":
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(2,2,2) | cut(cyl(0.5, 3))"})
    let insp = st.call(2, "inspect", %*{"part": "a"})
    check not insp.isToolError
    check insp.toolText.contains("features(a):")
    check insp.toolText.contains("bore axis=+z")
    check insp.toolText.contains("arc=360deg")
    check not insp.toolText.contains("360.deg")
    check insp.toolText.contains("sync: rev=r1")

  test "scalars persist across evals and roll back with checkpoints":
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "n = 3"})
    discard st.call(2, "tx", %*{"action": "checkpoint", "tag": "s"})
    let used = st.call(3, "eval", %*{"code": "p = box(n, n, 1)"})
    check not used.isToolError
    check used.toolText.contains("size=[3.00,3.00,1.00]")
    discard st.call(4, "tx", %*{"action": "rollback", "tag": "s"})
    let again = st.call(5, "eval", %*{"code": "q = box(n, n, 1)"})
    check again.toolText.contains("size=[3.00,3.00,1.00]")

suite "MCP staleness":
  test "render/export marks go stale after a mutating eval":
    let dir = tempDir()
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(1,1,1)"})
    let ex = st.call(2, "export", %*{"path": dir / "a.stl"})
    check not ex.isToolError
    check ex.toolText.startsWith("OK exported '")
    check not st.session.isStaleSinceExport
    let ev = st.call(3, "eval", %*{"code": "b = box(1,1,1)"})
    check ev.toolText.contains("sync: rev=r2 render=none export=r1(stale)")
    check st.session.isStaleSinceExport
    discard st.call(4, "export", %*{"path": dir / "b.stl"})
    check not st.session.isStaleSinceExport
    # Read-only eval does not advance the revision.
    let rev = st.session.revision
    let q = st.call(5, "eval", %*{"code": "a"})
    check not q.isToolError
    check st.session.revision == rev

  test "critique cache follows revision and resets with the scene":
    var st = newServerState()
    let bad = st.call(1, "eval", %*{
      "code": "a = box(2,2,2)\nb = box(2,2,2, at=(1,0,0))"})
    check not bad.isToolError
    check bad.toolText.contains("lint[WARN|PART_INTERSECTION]")
    # A read-only eval at the same revision reuses the cached critique.
    let again = st.call(2, "eval", %*{"code": "a"})
    check again.toolText.contains("lint[WARN|PART_INTERSECTION]")
    let lint = st.call(3, "inspect", %*{"lint": true})
    check lint.toolText.contains("PART_INTERSECTION")
    # Moving b apart bumps the revision; the stale finding must vanish.
    let fixed = st.call(4, "eval", %*{"code": "b = box(2,2,2, at=(5,0,0))"})
    check not fixed.toolText.contains("PART_INTERSECTION")
    # Reset restarts revision at 0: a clean scene at a previously cached
    # revision must not inherit the old critique.
    discard st.call(5, "tx", %*{"action": "reset"})
    let clean = st.call(6, "eval", %*{"code": "a = box(1,1,1)"})
    check not clean.toolText.contains("PART_INTERSECTION")

suite "MCP export":
  test "eval out exports in the same call":
    let dir = tempDir()
    var st = newServerState()
    let res = st.call(1, "eval", %*{"code": "a = box(1,1,1)", "out": [dir / "a.stl"]})
    check not res.isToolError
    check res.toolText.contains("- a: V=8 F=6 WT=ok")
    check res.toolText.contains("OK exported '" & dir & "/a.stl'")
    check fileExists(dir / "a.stl")
    check not st.session.isStaleSinceExport

  test "eval out accepts a string and de-duplicates":
    let dir = tempDir()
    var st = newServerState()
    let single = st.call(1, "eval", %*{"code": "a = box(1,1,1)", "out": dir & "/s.stl"})
    check not single.isToolError
    check single.toolText.count("OK exported") == 1
    let dedup = st.call(2, "eval", %*{
      "code": "b = box(1,1,1)",
      "out": [dir & "/d.stl", " " & dir & "/d.stl "],
    })
    check not dedup.isToolError
    check dedup.toolText.count("OK exported") == 1
    let empty = st.call(3, "eval", %*{"code": "c = box(1,1,1)", "out": []})
    check not empty.isToolError
    check not empty.toolText.contains("OK exported")
    let bad = st.call(4, "eval", %*{"code": "d = box(1,1,1)", "out": 3})
    check bad.isToolError
    check bad.toolText == "ERR: 'out' must be a path string or array of path strings"

  test "eval out partial failure preserves the observation":
    let dir = tempDir()
    var st = newServerState()
    let res = st.call(1, "eval", %*{
      "code": "a = box(1,1,1)",
      "out": [dir / "ok.stl", dir / "bad.xyz"],
    })
    check res.isToolError
    check fileExists(dir / "ok.stl")
    check res.toolText.contains("- a: V=8 F=6 WT=ok")
    check res.toolText.contains(
      "failed after eval succeeded (scene at r1): operation failed: unsupported export extension '.xyz'")
    # The eval itself stays committed.
    check st.session.scene.parts.len == 1

  test "eval out is confined to the roots before evaluating":
    let base = tempDir()
    let root = base / "root"
    createDir(root)
    var st = newServerState(@[root])
    let res = st.call(1, "eval", %*{"code": "a = box(1,1,1)", "out": [base / "x.stl"]})
    check res.isToolError
    check res.toolText.contains("outside the allowed --root")
    check st.session.scene.parts.len == 0

  test "png and svg exports render the current scene":
    let dir = tempDir()
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(2,2,2)"})
    let png = st.call(2, "export", %*{"path": dir / "a.png", "size": 64, "view": "iso"})
    check not png.isToolError
    check png.toolText.contains("OK rendered 128x128 iso preview")
    check fileExists(dir / "a.png")
    check readFile(dir / "a.png")[0..3] == "\x89PNG"
    check not st.session.isStaleSinceRender
    let svg = st.call(3, "export", %*{"path": dir / "a.svg"})
    check not svg.isToolError
    check svg.toolText.contains("OK drew engineering blueprint")
    check readFile(dir / "a.svg").startsWith("<svg")
    check not st.session.isStaleSinceExport
    let scenePng = st.call(4, "export", %*{"path": dir / "scene.png", "scene": true, "size": 64})
    check not scenePng.isToolError
    check scenePng.toolText.contains("OK rendered 128x128 scene quad preview")
    let badView = st.call(5, "export", %*{"path": dir / "bad.png", "view": "bottom_diagonal"})
    check badView.isToolError
    check badView.toolText ==
      "ERR: operation failed: unknown render view 'bottom_diagonal' (expected quad|front|back|right|left|top|iso)"

  test "eval out returns inline png blocks":
    let dir = tempDir()
    var st = newServerState()
    let res = st.call(1, "eval", %*{"code": "a = box(1,1,1)", "out": [dir / "a.png"]})
    check not res.isToolError
    let content = res["result"]["content"]
    check content.len == 2
    check content[1]["type"].getStr() == "image"
    check content[1]["mimeType"].getStr() == "image/png"
    check content[1]["data"].getStr().startsWith("iVBORw")
    check fileExists(dir / "a.png")

  test "step and 3mf exports write files":
    let dir = tempDir()
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(1,1,1)"})
    let step = st.call(2, "export", %*{"path": dir / "a.step"})
    check not step.isToolError
    check step.toolText.contains("V=8 F=6 WT=ok NM=0 vol=1.000")
    check readFile(dir / "a.step").startsWith("ISO-10303-21")
    let tmf = st.call(3, "export", %*{"path": dir / "a.3mf"})
    check not tmf.isToolError
    check readFile(dir / "a.3mf")[0..1] == "PK"
    let stp = st.call(4, "export", %*{"path": dir / "a.stp"})
    check not stp.isToolError
    check fileExists(dir / "a.stp")

  test "scene glb export is multi-node":
    let dir = tempDir()
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "base = box(1,1,1)\npin = cyl(0.2, 2, at=(3,0,0))"})
    let res = st.call(2, "export", %*{"path": dir / "scene.glb", "scene": true})
    check not res.isToolError
    check res.toolText.startsWith("OK exported multi-node scene ")
    check res.toolText.contains("parts=2)")
    let glb = readFile(dir / "scene.glb")
    check glb[0..3] == "glTF"
    check glb.contains("base")
    check glb.contains("pin")

  test "instance prototypes survive prototype-part edits":
    var st = newServerState()
    discard st.call(1, "eval", %*{
      "code": "a = box(2,2,2)\nc = box(2,2,2, at=(1,0,0))\nbars = inst(a, at=[(0,0,0)], name=\"bars\")",
    })
    let before = st.call(2, "inspect", %*{"lint": true})
    check before.toolText.contains("bars<->c=INTERSECTING")
    # Reassigning `a` must not change the instance prototype captured earlier.
    discard st.call(3, "eval", %*{"code": "a = box(0.1,0.1,0.1)"})
    let after = st.call(4, "inspect", %*{"lint": true})
    check after.toolText.contains("bars<->c=INTERSECTING")

  test "single-part exports and validation":
    let dir = tempDir()
    var st = newServerState()
    let empty = st.call(1, "export", %*{"path": dir / "x.stl"})
    check empty.isToolError
    check empty.toolText == "ERR: scene has no parts to export"
    discard st.call(2, "eval", %*{"code": "a = box(1,1,1)"})
    for ext in ["stl", "glb", "obj"]:
      let p = dir / ("a." & ext)
      let res = st.call(3, "export", %*{"path": p})
      check not res.isToolError
      check res.toolText.contains("V=8 F=6 WT=ok NM=0 vol=1.000")
      check fileExists(p)
    let badExt = st.call(4, "export", %*{"path": dir / "a.xyz"})
    check badExt.isToolError
    check badExt.toolText ==
      "ERR: operation failed: unsupported export extension '.xyz' (supported: .glb, .obj, .stl, .3mf, .step, .blend, .ifc)"
    let unknown = st.call(5, "export", %*{"path": dir / "a.stl", "part": "missing"})
    check unknown.isToolError
    check unknown.toolText == "ERR: unknown part 'missing' (existing parts: a)"
    let noPath = st.call(6, "export", newJObject())
    check noPath.toolText == "ERR: missing 'path' or non-empty 'paths'"
    let blank = st.call(7, "export", %*{"path": "  "})
    check blank.toolText == "ERR: 'path' must be a non-empty string"

  test "batch paths are de-duplicated and the multi-part note is emitted":
    let dir = tempDir()
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(1,1,1)\nb = box(2,2,2)"})
    let p = dir / "batch.stl"
    let res = st.call(2, "export", %*{"paths": [p, p]})
    check not res.isToolError
    check res.toolText.count("OK exported") == 1
    check res.toolText.contains("NOTE: exported last part 'b' only (parts=2); pass scene=true for all parts")
    let sceneRes = st.call(3, "export", %*{"path": dir / "scene.stl", "scene": true})
    check not sceneRes.isToolError
    check sceneRes.toolText.startsWith("OK exported multi-node scene ")
    check not sceneRes.toolText.contains("NOTE:")

  test "root confinement refuses outside paths":
    let base = tempDir()
    let root = base / "root"
    createDir(root)
    var st = newServerState(@[root])
    discard st.call(1, "eval", %*{"code": "a = box(1,1,1)"})
    let outside = st.call(2, "export", %*{"path": base / "outside.stl"})
    check outside.isToolError
    check outside.toolText.contains("outside the allowed --root")
    let inside = st.call(3, "export", %*{"path": root / "inside.stl"})
    check not inside.isToolError

suite "MCP journal":
  test "log path parsing":
    check parseLogPathFrom(["--log", "a.jsonl"], "").get == "a.jsonl"
    check parseLogPathFrom(["--log=a.jsonl"], "").get == "a.jsonl"
    check parseLogPathFrom(["--log=", "--log", " b.jsonl "], "").get == "b.jsonl"
    check parseLogPathFrom([], "/tmp/session.jsonl").get == "/tmp/session.jsonl"
    check parseLogPathFrom([], "  ").isNone
    check parseLogPathFrom(["--log"], "").isNone
    check parseLogPathFrom(["--root", "--log", "x.jsonl"], "").get == "x.jsonl"

  test "journal records carry rec ids and staleness flags":
    let dir = tempDir()
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(1,1,1)"})
    discard st.call(2, "export", %*{"path": dir / "a.stl"})
    discard st.call(3, "eval", %*{"code": "b = box(1,1,1)"})
    let logFile = dir / "session.jsonl"
    appendJournalRecord(logFile, 7, "eval", %*{"code": "b = box(1,1,1)"},
      st.session, ToolResult(isError: false, text: "OK first\nsecond", pngBlocks: @[]), 3.25)
    let logged = parseJson(readFile(logFile).strip())
    check logged["rec"].getStr() == "r7"
    check logged["tool"].getStr() == "eval"
    check logged["rev"].getInt() == 2
    check logged["ms"].getFloat() == 3.25
    check logged["ok"].getBool()
    check logged["stale_render"].getBool() == false
    check logged["stale_export"].getBool()
    check logged["images"].getInt() == 0
    check logged["args"]["code"].getStr() == "b = box(1,1,1)"
    check logged["summary"].getStr() == "OK first"
    check logged["text"].getStr() == "OK first\nsecond"

  test "journal failures never fail the request":
    let dir = tempDir() / "journalfileparent"
    createDir(dir)
    let blocker = dir / "afile"
    writeFile(blocker, "x")
    var st = newServerState()
    # Parent is a regular file: mkdir and open both fail; the reference
    # swallows journal errors entirely.
    appendJournalRecord(blocker / "sess.jsonl", 1, "eval", newJObject(),
      st.session, ToolResult(isError: false, text: "OK", pngBlocks: @[]), 1.0)
    appendJournalRecord(dir, 2, "eval", newJObject(),
      st.session, ToolResult(isError: false, text: "OK", pngBlocks: @[]), 1.0)

suite "MCP regressions":
  test "roots confine load() inside eval, including after tx reset":
    let base = tempDir() / "loadroots"
    let root = base / "root"
    let outside = base / "outside"
    createDir(root)
    createDir(outside)
    let obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n"
    writeFile(root / "in.obj", obj)
    writeFile(outside / "out.obj", obj)
    var st = newServerState(@[root])
    let blocked = st.call(1, "eval", %*{"code": "p = load(\"" & outside / "out.obj" & "\")"})
    check blocked.isToolError
    check blocked.toolText.contains("outside the allowed --root")
    check st.session.scene.parts.len == 0
    let allowed = st.call(2, "eval", %*{"code": "p = load(\"" & root / "in.obj" & "\")"})
    check not allowed.isToolError
    check st.session.scene.parts.len == 1
    discard st.call(3, "tx", %*{"action": "reset"})
    let afterReset = st.call(4, "eval", %*{"code": "q = load(\"" & outside / "out.obj" & "\")"})
    check afterReset.isToolError
    check afterReset.toolText.contains("outside the allowed --root")

  test "scene exports include computed-prototype instances":
    let dir = tempDir() / "instcomputed"
    createDir(dir)
    var st = newServerState()
    let created = st.call(1, "eval", %*{
      "code": "bolts = inst(box(0.5,0.5,2) | cut(cyl(0.1,3)), at=[(0,0,0),(3,0,0)], name=\"bolts\")"})
    check not created.isToolError
    let glb = st.call(2, "export", %*{"path": dir / "c.glb", "scene": true})
    check not glb.isToolError
    check glb.toolText.contains("parts=0")
    check fileExists(dir / "c.glb")
    check readFile(dir / "c.glb").contains("bolts")
    let stl = st.call(3, "export", %*{"path": dir / "c.stl", "scene": true})
    check not stl.isToolError
    check fileExists(dir / "c.stl")

  test "instances-only scene exports through single-part paths":
    let dir = tempDir() / "instonly"
    createDir(dir)
    var st = newServerState()
    discard st.call(1, "eval", %*{
      "code": "inst(box(1,1,1), at=[(0,0,0),(4,0,0)], name=\"solo\")"})
    let glb = st.call(2, "export", %*{"path": dir / "solo.glb", "scene": true})
    check not glb.isToolError
    check readFile(dir / "solo.glb").contains("solo")
    let stl = st.call(3, "export", %*{"path": dir / "solo.stl"})
    check not stl.isToolError
    check stl.toolText.contains("vol=2.000")
    let png = st.call(4, "export", %*{"path": dir / "solo.png", "size": 64})
    check not png.isToolError
    let svg = st.call(5, "export", %*{"path": dir / "solo.svg"})
    check not svg.isToolError
    check readFile(dir / "solo.svg").startsWith("<svg")

  test "pivot export settings mirror into exports and roll back":
    let dir = tempDir() / "pivotmirror"
    createDir(dir)
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(2,2,2) | bevel(vertical, 0.1, segs=1)"})
    discard st.call(2, "tx", %*{"action": "checkpoint", "tag": "base"})
    discard st.call(3, "export", %*{"path": dir / "orig.glb", "scene": true})
    discard st.call(4, "eval", %*{"code": "pivot(\"center\")"})
    discard st.call(5, "export", %*{"path": dir / "piv.glb", "scene": true})
    discard st.call(6, "tx", %*{"action": "rollback", "tag": "base"})
    discard st.call(7, "export", %*{"path": dir / "restored.glb", "scene": true})
    check readFile(dir / "piv.glb") != readFile(dir / "orig.glb")
    check readFile(dir / "restored.glb") == readFile(dir / "orig.glb")

  test "export io errors use Rust io error text":
    let dir = tempDir() / "ioerrors"
    createDir(dir / "x.stl")
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(1,1,1)"})
    discard st.call(2, "export", %*{"path": dir / "afile.stl"})
    let parentFile = st.call(3, "export", %*{"path": dir / "afile.stl/inner.stl"})
    check parentFile.isToolError
    check parentFile.toolText == "ERR: File exists (os error 17)"
    let partial = st.call(4, "eval", %*{
      "code": "b = box(1,1,1)",
      "out": [dir / "b.stl", dir / "b.stl/inner.stl"]})
    check partial.isToolError
    check partial.toolText.contains("- b:")
    check partial.toolText.contains(
      "failed after eval succeeded (scene at r2): File exists (os error 17)")
    let ontoDir = st.call(5, "export", %*{"path": dir / "x.stl"})
    check ontoDir.toolText ==
      "ERR: operation failed: create " & (dir / "x.stl") &
      ": Is a directory (os error 21)"
    let ro = dir / "ro"
    createDir(ro)
    setFilePermissions(ro, {fpUserRead, fpUserExec})
    var wroteThrough = false
    try:
      writeFile(ro / "probe.txt", "x")
      wroteThrough = true
    except IOError:
      let denied = st.call(6, "export", %*{"path": ro / "y.stl"})
      check denied.toolText ==
        "ERR: operation failed: create " & (ro / "y.stl") &
        ": Permission denied (os error 13)"
    if wroteThrough:
      skip() # running as root: permission bits do not block writes
    setFilePermissions(ro, {fpUserRead, fpUserWrite, fpUserExec})

  test "export error prefix is never doubled":
    let dir = tempDir() / "opfailedprefix"
    createDir(dir)
    var st = newServerState()
    discard st.call(1, "eval", %*{
      "code": "base = box(40, 30, 5, z0=0)\npin = cyl(2, 10, z0=5)\n_helper = box(1,1,1, at=(10,0,0))\nunionPart = base | add(_helper)\ndel(\"_helper\")"})
    let res = st.call(2, "export", %*{"path": dir / "s.glb", "scene": true})
    check not res.toolText.contains("operation failed: operation failed:")
    if res.isToolError:
      check res.toolText.startsWith("ERR: operation failed: ")

  test "huge size is clamped by the renderer like the reference":
    let dir = tempDir() / "hugesize"
    createDir(dir)
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(1,1,1)"})
    let args = parseJsonLine(
      """{"path":"""" & (dir / "huge.png") & """","size":18446744073709551615}""")
    let res = st.call(2, "export", args)
    check not res.isToolError
    check res.toolText.contains("OK rendered 2048x2048")

  test "a panic inside a tool becomes an error result, session survives":
    var st = newServerState()
    discard st.call(1, "eval", %*{"code": "a = box(1,1,1)"})
    st.session.scene.parts["a"].mesh.faces.add Face(verts: @[0, 1, 99])
    let res = st.call(2, "eval", %*{"code": "b = box(1,1,1)"})
    check res.isToolError
    check res.toolText.startsWith("ERR: internal panic in tool 'eval':")
    let ping = st.dispatch(%*{"jsonrpc": "2.0", "id": 3, "method": "ping"})
    check ping.isSome

suite "MCP serve loop":
  proc collect(input: string): seq[JsonNode] =
    var st = newServerState()
    var src = initStringSource(input)
    var captured: seq[JsonNode] = @[]
    let write = proc(payload: JsonNode): bool =
      captured.add payload
      true
    serve(st, src, write)
    captured

  test "frames are dispatched in order and notifications are silent":
    let lines = collect("""{"jsonrpc":"2.0","id":1,"method":"ping"}""" & "\n" &
      """{"jsonrpc":"2.0","method":"notifications/initialized"}""" & "\n" &
      """{"jsonrpc":"2.0","id":2,"method":"ping"}""" & "\n")
    check lines.len == 2
    check lines[0]["id"].getInt() == 1
    check lines[1]["id"].getInt() == 2

  test "oversized frame is reported and the session recovers":
    let input = 'x'.repeat(MaxFrameBytes + 1) & "\n" &
      """{"jsonrpc":"2.0","id":2,"method":"ping"}""" & "\n"
    let lines = collect(input)
    check lines.len == 2
    check lines[0]["error"]["code"].getInt() == -32600
    check lines[0]["error"]["message"].getStr() ==
      "request exceeds 16777216-byte frame limit"
    check lines[0]["id"].kind == JNull
    check lines[1]["id"].getInt() == 2

  test "parse error keeps the session alive":
    let lines = collect("{bad}" & "\n" & """{"jsonrpc":"2.0","id":2,"method":"ping"}""" & "\n")
    check lines.len == 2
    check lines[0]["error"]["code"].getInt() == -32700
    check lines[1]["id"].getInt() == 2

  test "invalid utf-8 ends the session silently":
    let lines = collect("\xff\xfe" & "\n" & """{"jsonrpc":"2.0","id":2,"method":"ping"}""" & "\n")
    check lines.len == 0

  test "cesu-8 and overlong utf-8 end the session silently":
    # Rust `String::from_utf8` rejects surrogate halves and code points
    # above U+10FFFF even though Nim's validateUtf8 accepts them.
    let cesu = collect("{\"id\":\"\xed\xa0\x80\",\"method\":\"ping\"}\n" &
      """{"jsonrpc":"2.0","id":2,"method":"ping"}""" & "\n")
    check cesu.len == 0
    let tooBig = collect("{\"id\":\"\xf4\x90\x80\x80\",\"method\":\"ping\"}\n" &
      """{"jsonrpc":"2.0","id":2,"method":"ping"}""" & "\n")
    check tooBig.len == 0

  test "eval assembly fix params":
    var st = newServerState()
    let resp = call(st, 1, "eval", %*{
      "code": "a = box(1,1,1)\nb = box(1,1,1) | translate(0.5, 0, 0)\n",
      "fix_collisions": true,
      "pinned": ["a"],
    })
    check not isToolError(resp)
    check "solve: converged=true" in toolText(resp)
    check abs(st.session.scene.parts["b"].mesh.aabb().center().x - 1.0) < 1e-5
    let resp2 = call(st, 2, "eval", %*{
      "code": "c = box(1,1,1) | translate(1, 0, 0)\n",
      "fuse_touching": true,
    })
    check not isToolError(resp2)
    check "fuse: components=1" in toolText(resp2)
    let badClearance = call(st, 3, "eval", %*{
      "code": "d = box(1,1,1)\n",
      "fix_collisions": true,
      "solve_clearance": -1.0,
    })
    check isToolError(badClearance)
    check "solve_clearance must be a non-negative number" in toolText(badClearance)
    let badPin = call(st, 4, "eval", %*{
      "code": "e = box(1,1,1)\n",
      "fix_collisions": true,
      "pinned": ["nope"],
    })
    check isToolError(badPin)
    check "unknown part 'nope'" in toolText(badPin)

  test "a broken writer stops the loop":
    var st = newServerState()
    var src = initStringSource("""{"jsonrpc":"2.0","id":1,"method":"ping"}""" & "\n" &
      """{"jsonrpc":"2.0","id":2,"method":"ping"}""" & "\n")
    var written = 0
    let write = proc(payload: JsonNode): bool =
      inc written
      false
    serve(st, src, write)
    check written == 1
