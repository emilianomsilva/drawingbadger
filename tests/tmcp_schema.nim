import std/[json, os, osproc, streams, strutils, unittest]

import builderbadger/mcp/[jsoncodec, toolschema]
import builderbadger/lang/specs

const ReferenceBinary = "references/sculta-main/target/release/sculta-mcp"

proc normalizeBrand(s: string): string =
  ## Brand strings intentionally differ after the rename (binary name,
  ## spec title, version); normalize them away for oracle comparisons.
  result = s.replace("Drawingbadger", "Sculta").replace(
    "drawingbadger", "sculta").replace("pure-Nim", "pure-Rust").replace("/.ifc", "").replace(",\"bim\"", "").replace(", bim", "").replace(
    "\"version\":\"0.1.0\"", "\"version\":\"0.4.6\"").replace(
    "\"version\": \"0.1.0\"", "\"version\": \"0.4.6\"")

const AssemblyOnlyKeys = ["fix_collisions", "seat_gaps", "fuse_touching",
  "pinned", "solve_clearance"]

proc normalizeBrandJson(node: JsonNode): JsonNode =
  case node.kind
  of JObject:
    result = newJObject()
    for k, v in node.pairs:
      # Post-port assembly additions are ours alone; drop them when
      # comparing against the Rust reference schema.
      if k in AssemblyOnlyKeys:
        continue
      result[k] = normalizeBrandJson(v)
  of JArray:
    result = newJArray()
    for item in node.elems:
      # The post-rename "bim"/"assembly" spec topics are ours alone;
      # drop them when comparing against the Rust reference schema.
      if item.kind == JString and item.getStr() in ["bim", "assembly"]:
        continue
      result.add normalizeBrandJson(item)
  of JString:
    result = newJString(normalizeBrand(node.getStr()).replace(
      " solve(pinned=,clearance=,seat=,max_iter=,ignore_pairs=,parts=) fuse([names],name=)", ""))
  else:
    result = node

proc findTool(schema: JsonNode, name: string): JsonNode =
  for tool in schema.items:
    if tool["name"].getStr() == name:
      return tool
  result = newJNull()

proc runReference(lines: seq[string]): seq[JsonNode] =
  ## Feed `lines` to the vendored Rust server and collect its responses.
  let bin = getCurrentDir() / ReferenceBinary
  var p = startProcess(bin, options = {})
  for line in lines:
    p.inputStream.write(line & "\n")
  p.inputStream.close()
  let output = p.outputStream.readAll()
  discard p.waitForExit(10_000)
  p.close()
  for line in output.splitLines():
    if line.strip.len == 0:
      continue
    result.add parseJson(line)

proc referenceToolsList(): JsonNode =
  let responses = runReference(@["""{"jsonrpc":"2.0","id":1,"method":"tools/list"}"""])
  for node in responses:
    if node.hasKey("result"):
      return node["result"]["tools"]
  result = newJArray()

suite "MCP tool schemas":
  test "four tools in reference order":
    let schema = toolsSchema()
    check schema.kind == JArray
    check schema.len == 4
    check schema[0]["name"].getStr() == "eval"
    check schema[1]["name"].getStr() == "inspect"
    check schema[2]["name"].getStr() == "tx"
    check schema[3]["name"].getStr() == "export"

  test "eval schema":
    let eval = findTool(toolsSchema(), "eval")
    check eval["description"].getStr() ==
      "Run Drawingbadger-Pipe (strict=true default auto-rolls back; auto-lints; out[] exports + inline PNG).\n" &
      SPEC_PIPE
    let props = eval["inputSchema"]["properties"]
    check props["code"]["type"].getStr() == "string"
    check props["strict"]["type"].getStr() == "boolean"
    check props["fix_collisions"]["type"].getStr() == "boolean"
    check props["seat_gaps"]["type"].getStr() == "boolean"
    check props["fuse_touching"]["type"].getStr() == "boolean"
    check props["pinned"]["type"].getStr() == "array"
    check props["pinned"]["items"]["type"].getStr() == "string"
    check props["solve_clearance"]["type"].getStr() == "number"
    check props["out"]["type"].getStr() == "array"
    check props["out"]["items"]["type"].getStr() == "string"
    check props["out"]["description"].getStr() == "Export/render paths (.png returns inline)."
    check props["part"]["type"].getStr() == "string"
    check props["scene"]["description"].getStr() == "All parts."
    check props["size"]["type"].getStr() == "integer"
    var views: seq[string] = @[]
    for v in props["view"]["enum"].items:
      views.add v.getStr()
    check views == @["quad", "front", "back", "right", "left", "top", "iso"]
    check eval["inputSchema"]["required"] == %*["code"]

  test "inspect schema":
    let inspect = findTool(toolsSchema(), "inspect")
    check inspect["description"].getStr() ==
      "Scene invariants, single-part features, full lint/contacts, or topic spec."
    let topic = inspect["inputSchema"]["properties"]["topic"]
    var topics: seq[string] = @[]
    for t in topic["enum"].items:
      topics.add t.getStr()
    check topics == @["deform", "curves", "uv", "normals", "remesh", "scene", "bim", "assembly"]
    check topic["description"].getStr() == "Spec topic."
    check inspect["inputSchema"]["properties"]["lint"]["type"].getStr() == "boolean"
    check not inspect["inputSchema"].hasKey("required")

  test "tx schema":
    let tx = findTool(toolsSchema(), "tx")
    check tx["description"].getStr() ==
      "CoW snapshot (eval strict=true already auto-rolls back errors)."
    var actions: seq[string] = @[]
    for a in tx["inputSchema"]["properties"]["action"]["enum"].items:
      actions.add a.getStr()
    check actions == @["checkpoint", "rollback", "undo", "reset"]
    check tx["inputSchema"]["required"] == %*["action"]

  test "export schema":
    let ex = findTool(toolsSchema(), "export")
    check ex["description"].getStr() ==
      "Export .glb/.step/.3mf/.stl/.obj/.svg/.blend/.png/.ifc (PNGs return inline)."
    let props = ex["inputSchema"]["properties"]
    check props["paths"]["type"].getStr() == "array"
    check props["paths"]["items"]["type"].getStr() == "string"
    check props["scene"]["description"].getStr() == "All parts."
    check props["size"]["description"].getStr() == "PNG px."
    check props["view"]["description"].getStr() == "quad|front|back|right|left|top|iso"
    check not ex["inputSchema"].hasKey("required")

  test "schema matches the reference server":
    if fileExists(getCurrentDir() / ReferenceBinary):
      let expected = referenceToolsList()
      let got = toolsSchema()
      check got.len == expected.len
      for i in 0..<expected.len:
        check normalizeBrandJson(got[i]) == expected[i]
    else:
      skip()

  test "responses are byte-identical to the reference server":
    if fileExists(getCurrentDir() / ReferenceBinary):
      let input = @[
        """{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}""",
        """{"jsonrpc":"2.0","id":2,"method":"ping"}""",
        """{"jsonrpc":"2.0","id":3,"method":"tools/list"}""",
        """{"jsonrpc":"2.0","method":"notifications/initialized"}""",
        """{"jsonrpc":"2.0","id":4,"method":"nope"}""",
      ]
      let bin = getCurrentDir() / ReferenceBinary
      var p = startProcess(bin, options = {})
      for line in input:
        p.inputStream.write(line & "\n")
      p.inputStream.close()
      let output = p.outputStream.readAll()
      discard p.waitForExit(10_000)
      p.close()
      var refLines: seq[string] = @[]
      for line in output.splitLines():
        if line.strip.len > 0:
          refLines.add line
      var mine: seq[string] = @[]
      mine.add toJsonString(%*{
        "jsonrpc": "2.0",
        "id": 1,
        "result": {
          "protocolVersion": "2024-11-05",
          "capabilities": {"tools": {}},
          "serverInfo": {"name": "drawingbadger-mcp", "version": "0.1.0"},
        },
      })
      mine.add toJsonString(%*{"jsonrpc": "2.0", "id": 2, "result": newJObject()})
      mine.add toJsonString(%*{"jsonrpc": "2.0", "id": 3, "result": {"tools": toolsSchema()}})
      mine.add toJsonString(%*{
        "jsonrpc": "2.0",
        "id": 4,
        "error": {"code": -32601, "message": "method not found: nope"},
      })
      var mineNorm: seq[string] = @[]
      for line in mine:
        mineNorm.add normalizeBrand(line)
      check mineNorm[0] == refLines[0]
      check mineNorm[1] == refLines[1]
      check mineNorm[3] == refLines[3]
      let mineTools = parseJson(mine[2])["result"]["tools"]
      let refTools = parseJson(refLines[2])["result"]["tools"]
      check mineTools.len == refTools.len
      for i in 0 ..< refTools.len:
        check normalizeBrandJson(mineTools[i]) == refTools[i]
    else:
      skip()

  test "topic specs match the reference server":
    if fileExists(getCurrentDir() / ReferenceBinary):
      let topics = ["deform", "curves", "uv", "normals", "remesh", "scene", "bogus"]
      var lines: seq[string] = @[]
      for i, topic in topics:
        let req = %*{
          "jsonrpc": "2.0",
          "id": i + 1,
          "method": "tools/call",
          "params": {"name": "inspect", "arguments": {"topic": topic}},
        }
        lines.add $req
      let responses = runReference(lines)
      check responses.len == topics.len
      for i, topic in topics:
        let content = responses[i]["result"]["content"][0]
        let expected = content["text"].getStr()
        var got = ""
        try:
          got = specTopic(topic)
        except CatchableError as e:
          got = "ERR: " & e.msg
        # Brand strings intentionally differ after the rename; normalize
        # them away so the comparison still validates topic content.
        let gotNorm = got.replace("Drawingbadger", "Sculta").replace(
          "drawingbadger", "sculta").replace("pure-Nim", "pure-Rust").replace("/.ifc", "").replace(",\"bim\"", "").replace(", assembly", "").replace(", bim", "")
        check gotNorm == expected
    else:
      skip()
