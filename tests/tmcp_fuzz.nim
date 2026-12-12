## Deterministic session state-machine fuzz, adapted from the reference
## `fuzz_250_mcp_session_state_machine_invariants` test in
## `drawingbadger-mcp/src/main.rs`: after every tool call the scene must keep its
## revision/staleness/parts invariants, strict evals must either commit
## exactly one revision or leave no trace, and surviving parts stay
## watertight & manifold.

import std/[json, os, options, strutils, tables, unittest]

import builderbadger/lang/scene
import builderbadger/mcp/[journal, server, session]

proc tempDir(): string =
  let d = getTempDir() / ("builderbadger-mcp-fuzz-" & $getCurrentProcessId())
  removeDir(d)
  createDir(d)
  d

proc call(st: var ServerState, id: int, tool: string, args: JsonNode): JsonNode =
  let req = %*{
    "jsonrpc": "2.0",
    "id": id,
    "method": "tools/call",
    "params": {"name": tool, "arguments": args},
  }
  st.dispatch(req).get

proc toolText(resp: JsonNode): string =
  resp["result"]["content"][0]["text"].getStr()

proc isToolError(resp: JsonNode): bool =
  resp["result"]["isError"].getBool()

suite "MCP session fuzz":
  test "state-machine invariants hold across mixed calls":
    let dir = tempDir()
    let logFile = dir / "fuzz_session.jsonl"
    var st = newServerState()
    var savedTags: seq[string] = @[]
    var recSeq = 0'u64
    var rng = 0x5A6E4721CAFEBEEF'u64
    let nextU64 = proc(): uint64 =
      rng = rng xor (rng shl 13)
      rng = rng xor (rng shr 7)
      rng = rng xor (rng shl 17)
      rng

    for step in 0..<120:
      let op = nextU64() mod 11
      let revBefore = st.session.revision
      let staleRBefore = st.session.isStaleSinceRender
      let staleEBefore = st.session.isStaleSinceExport
      let partsBefore = st.session.scene.partNames()

      var tool = ""
      var args = newJObject()
      var kind = ""
      case op
      of 0, 1:
        let pid = nextU64() mod 5
        let x = float(pid) * 3.0
        let sx = 1.0 + float(nextU64() mod 10) * 0.1
        let code =
          if nextU64() mod 2 == 0:
            "p" & $pid & " = box(" & $sx & ", 1.2, 1.0, at=(" & $x & ", 0, 0))"
          else:
            "p" & $pid & " = cyl(0.55, 1.2, segs=16, at=(" & $x & ", 0, 0)) | cut(cyl(0.2, 2.0, segs=12, at=(" & $x & ", 0, 0)))"
        tool = "eval"
        args = %*{"code": code, "strict": true}
        kind = "mut_eval"
      of 2:
        let pid = nextU64() mod 4
        let x = float(pid) * 3.0
        tool = "eval"
        args = %*{
          "code": "p" & $pid & " = box(1.2, 1.2, 1.0, at=(" & $x & ", 0, 0))",
          "strict": true,
          "out": [dir / ("s" & $step & ".stl")],
          "scene": true,
        }
        kind = "fused_eval"
      of 3:
        if partsBefore.len > 0:
          let p = partsBefore[0]
          tool = "eval"
          args = %*{"code": p & " = " & p & " | cut(box(100, 100, 100))", "strict": true}
        else:
          tool = "eval"
          args = %*{"code": "p0 = box(-1, 1, 1)", "strict": true}
        kind = "fail_eval"
      of 4:
        if partsBefore.len >= 2:
          tool = "eval"
          args = %*{"code": partsBefore[0]}
        elif partsBefore.len == 1:
          tool = "eval"
          args = %*{"code": partsBefore[0]}
        else:
          tool = "inspect"
          args = newJObject()
        kind = "readonly_eval"
      of 5:
        let mode = nextU64() mod 3
        tool = "inspect"
        if mode == 0 and partsBefore.len > 0:
          let p = partsBefore[int(nextU64() mod uint64(partsBefore.len))]
          args = %*{"part": p}
        elif mode == 1:
          let topics = ["deform", "curves", "uv", "normals", "remesh", "scene"]
          args = %*{"topic": topics[int(nextU64() mod uint64(topics.len))]}
        else:
          args = newJObject()
        kind = "inspect"
      of 6:
        let tag = "cp" & $(step mod 6)
        if tag notin savedTags:
          savedTags.add tag
        tool = "tx"
        args = %*{"action": "checkpoint", "tag": tag}
        kind = "checkpoint"
      of 7:
        tool = "tx"
        if savedTags.len > 0 and nextU64() mod 2 == 0:
          let tag = savedTags[int(nextU64() mod uint64(savedTags.len))]
          args = %*{"action": "rollback", "tag": tag}
          kind = "rollback"
        else:
          args = %*{"action": "undo"}
          kind = "undo"
      of 8, 9:
        tool = "export"
        args = %*{
          "path": dir / ("e" & $step & ".stl"),
          "scene": partsBefore.len > 0,
        }
        kind = "batch_export"
      else:
        if step > 0 and step mod 60 == 0:
          savedTags = @[]
          tool = "tx"
          args = %*{"action": "reset"}
          kind = "reset"
        else:
          tool = "export"
          args = %*{"path": dir / ("only" & $step & ".stl")}
          kind = "stl_export"

      inc recSeq
      let res = st.call(int(recSeq), tool, args)
      appendJournalRecord(logFile, recSeq, tool, args, st.session,
        ToolResult(isError: res.isToolError, text: res.toolText, pngBlocks: @[]), 0.5)

      case kind
      of "mut_eval":
        check not res.isToolError
        check st.session.revision == revBefore + 1
      of "fused_eval":
        check not res.isToolError
        check st.session.revision == revBefore + 1
        check not st.session.isStaleSinceExport
      of "fail_eval":
        check res.isToolError
        check st.session.revision == revBefore
        check st.session.isStaleSinceRender == staleRBefore
        check st.session.isStaleSinceExport == staleEBefore
        check st.session.scene.partNames() == partsBefore
      of "readonly_eval", "inspect", "checkpoint":
        check not res.isToolError
        check st.session.revision == revBefore
        check st.session.isStaleSinceRender == staleRBefore
        check st.session.isStaleSinceExport == staleEBefore
      of "batch_export":
        if partsBefore.len == 0:
          check res.isToolError
        else:
          check not res.isToolError
          check not st.session.isStaleSinceExport
      of "stl_export":
        if partsBefore.len == 0:
          check res.isToolError
        else:
          check not res.isToolError
          check not st.session.isStaleSinceExport
      of "reset":
        check not res.isToolError
        check st.session.revision == 0
        check st.session.scene.partNames().len == 0
      else:
        if not res.isToolError:
          check st.session.revision > revBefore

      # Every surviving part must stay watertight and manifold.
      for name in st.session.scene.partNames():
        let inv = st.session.scene.parts[name].inv
        check inv.watertight
        check inv.nonManifoldEdges == 0

    # Journal integrity: one record per step, sequential rec ids.
    var records: seq[JsonNode] = @[]
    for line in readFile(logFile).splitLines():
      if line.strip.len > 0:
        records.add parseJson(line)
    check records.len == 120
    check records[0]["rec"].getStr() == "r1"
    check records[^1]["rec"].getStr() == "r120"
    for i, rec in records:
      check rec["rec"].getStr() == "r" & $(i + 1)
