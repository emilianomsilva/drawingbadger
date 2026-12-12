## JSON-RPC 2.0 dispatch for the MCP stdio server.
##
## Port of the request loop in `drawingbadger-mcp/src/main.rs`: notifications get no
## response, `initialize` / `ping` / `tools/list` / `tools/call` are served,
## anything else answers `-32601`, malformed frames answer `-32700`, and an
## oversized frame answers `-32600` while the session keeps running.

import std/[json, options, times, unicode]

import ./[framing, journal, jsoncodec, session, toolschema]

const
  ServerName* = "drawingbadger-mcp"
  ServerVersion* = "0.1.0"
  ProtocolVersion* = "2024-11-05"

type
  ## Everything that survives between JSON-RPC frames.
  ServerState* = object
    session*: Session
    logPath*: Option[string]
    recSeq*: uint64

proc newServerState*(roots: seq[string] = @[], logPath: Option[string] = none(string)): ServerState =
  ServerState(session: newSession(roots), logPath: logPath, recSeq: 0)

proc errorResponse(id: JsonNode, code: int, message: string): JsonNode =
  %*{
    "jsonrpc": "2.0",
    "id": id,
    "error": {"code": code, "message": message},
  }

proc resultResponse(id: JsonNode, res: JsonNode): JsonNode =
  %*{"jsonrpc": "2.0", "id": id, "result": res}

proc toolCallContent(res: ToolResult): tuple[content: JsonNode, isErr: bool] =
  var content = newJArray()
  content.add %*{"type": "text", "text": res.text}
  if not res.isError:
    for png in res.pngBlocks:
      if png.len > 0:
        content.add %*{
          "type": "image",
          "data": base64Encode(png),
          "mimeType": "image/png",
        }
  (content, res.isError)

proc dispatch*(st: var ServerState, req: JsonNode): Option[JsonNode] =
  # Notifications (no `id` member) get no response. Non-object JSON has no id.
  if req.kind != JObject or not req.hasKey("id"):
    return none(JsonNode)
  let id = req["id"]
  let methodName =
    if req.hasKey("method") and req["method"].kind == JString and
        not isBigU64(req["method"]):
      req["method"].getStr()
    else: ""
  case methodName
  of "initialize":
    return some(resultResponse(id, %*{
      "protocolVersion": ProtocolVersion,
      "capabilities": {"tools": {}},
      "serverInfo": {"name": ServerName, "version": ServerVersion},
    }))
  of "ping":
    return some(resultResponse(id, newJObject()))
  of "tools/list":
    return some(resultResponse(id, %*{"tools": toolsSchema()}))
  of "tools/call":
    let params = if req.hasKey("params"): req["params"] else: newJObject()
    var name = ""
    var args = newJObject()
    if params.kind == JObject:
      if params.hasKey("name") and params["name"].kind == JString and
          not isBigU64(params["name"]):
        name = params["name"].getStr()
      if params.hasKey("arguments"):
        args = params["arguments"]
    inc st.recSeq
    let t0 = epochTime()
    let res = st.session.handleToolCall(name, args)
    let elapsedMs = (epochTime() - t0) * 1000.0
    if st.logPath.isSome:
      appendJournalRecord(st.logPath.get, st.recSeq, name, args, st.session, res, elapsedMs)
    let (content, isErr) = toolCallContent(res)
    return some(resultResponse(id, %*{"content": content, "isError": isErr}))
  else:
    return some(errorResponse(id, -32601, "method not found: " & methodName))

## Parse and dispatch one raw frame line. Empty/whitespace lines are ignored.
proc handleLine*(st: var ServerState, line: string): Option[JsonNode] =
  let trimmed = line.strip
  if trimmed.len == 0:
    return none(JsonNode)
  var req: JsonNode
  try:
    req = parseJsonLine(trimmed)
  except JsonParseError as e:
    return some(errorResponse(newJNull(), -32700, "parse error: " & e.msg))
  st.dispatch(req)

## Sink for one serialized response line. Returns false when the peer is gone.
type LineWriter* = proc(payload: JsonNode): bool {.closure.}

## Serve frames until EOF or a broken output. `write` is injectable so tests
## can capture the transcript without touching stdout.
proc serve*(st: var ServerState, source: var ByteSource, write: LineWriter = writeLine) =
  while true:
    let frame = readFrame(source, MaxFrameBytes)
    case frame.kind
    of fkEof:
      break
    of fkTooLong:
      let err = errorResponse(
        newJNull(), -32600,
        "request exceeds " & $MaxFrameBytes & "-byte frame limit")
      if not write(err):
        break
    of fkLine:
      # Invalid UTF-8 frames terminate the session silently, like the
      # reference reader returning an io error from `String::from_utf8`.
      if not isValidUtf8(frame.line):
        break
      let resp = st.handleLine(frame.line)
      if resp.isSome:
        if not write(resp.get):
          break
