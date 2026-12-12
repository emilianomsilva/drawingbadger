## Connection handling and routing: `handle_connection` / `send_503` /
## `send_read_line_error` from `crates/drawingbadger-server/src/main.rs`.
##
## One request per connection (`Connection: close`). Reading is bounded
## by a 15-second deadline shared by the request line, headers and body;
## the response dispatch is panic-isolated like the reference's
## `catch_unwind`, answering 500 instead of taking the worker down.

import std/[json, options, sequtils, strutils, tables]

import ../core/errors
import ../lang/specs
import ./args
import ./handlers
import ./httpio

const ValidEndpointsSuffix =
  "; valid endpoints: GET /health, GET /spec, POST /v1/eval, POST /v1/process"

proc sendReadLineError(err: ReadLineError, isHeader: bool, fd: cint) =
  let text = readLineErrorText(err)
  if err == rleTimedOut:
    plainErrorResponse(408, "Request Timeout", text).writeTo(fd)
  elif err == rleTooLong and isHeader:
    plainErrorResponse(431, "Request Header Fields Too Large", text).writeTo(fd)
  else:
    plainErrorResponse(400, "Bad Request", text).writeTo(fd)

## `send_503`: saturation response with a 250 ms write budget.
proc send503*(fd: cint, reason: string) =
  var resp = errorResponse(503, "Service Unavailable", reason)
  resp.headers.add ("Retry-After", "1")
  resp.writeTo(fd, 250)

proc queryOf(target: string): string =
  let q = target.find('?')
  if q >= 0: target[q + 1..^1] else: ""

## Route one parsed request. Exported for tests; the socket-level guards
## (limits, deadlines) live in `handleConnection`.
proc routeRequest*(httpMethod: string, target: string, body: seq[byte],
    workers: int): HttpResponse =
  let qPos = target.find('?')
  let path = if qPos >= 0: target[0..<qPos] else: target
  if httpMethod == "GET" and path == "/health":
    return jsonResponse(200, "OK", %*{
      "status": "ok",
      "version": ServerVersion,
      "workers": workers,
    })
  if httpMethod == "GET" and path == "/spec":
    let query = queryOf(target)
    var topicVal = ""
    var hasTopic = false
    for kv in query.split('&'):
      if kv.startsWith("topic="):
        topicVal = kv[len("topic=")..^1]
        hasTopic = topicVal.len > 0
        break
    if hasTopic:
      try:
        return textResponse(200, "OK", specTopic(topicVal))
      except DrawingbadgerError as e:
        return errorResponse(400, "Bad Request", e.msg)
    elif query.split('&').anyIt(it == "gbnf=1"):
      return textResponse(200, "OK", SPEC_PIPE_GBNF)
    elif query.split('&').anyIt(it == "dialect=compact"):
      return textResponse(200, "OK", SPEC_COMPACT)
    else:
      return textResponse(200, "OK", SPEC_PIPE)
  if httpMethod == "POST" and path == "/v1/eval":
    return handleEval(body)
  if httpMethod == "POST" and path == "/v1/process":
    return handleProcess(body)
  errorResponse(404, "Not Found",
    "unknown route " & httpMethod & " " & target & ValidEndpointsSuffix)

proc handleConnectionInner(fd: cint, workers: int) =
  let deadline = deadlineFromNow()
  var reader = initConnReader(fd)

  let (reqLine, reqErr) =
    readLineLimited(reader, MaxHeaderLineBytes, RequestReadDeadlineSeconds * 1000)
  if reqErr.isSome:
    sendReadLineError(reqErr.get, false, fd)
    return
  if reqLine.len == 0:
    return
  let parts = splitWhitespaceRust(reqLine)
  if parts.len < 2:
    plainErrorResponse(400, "Bad Request", "malformed HTTP request").writeTo(fd)
    return
  let httpMethod = parts[0]
  let target = parts[1]
  let qPos = target.find('?')
  let path = if qPos >= 0: target[0..<qPos] else: target

  var headers = initTable[string, string]()
  var headerLines = 0
  while true:
    let rem = remainingMs(deadline)
    if rem <= 0:
      sendReadLineError(rleTimedOut, true, fd)
      return
    let (line, herr) = readLineLimited(reader, MaxHeaderLineBytes, rem)
    if herr.isSome:
      sendReadLineError(herr.get, true, fd)
      return
    if line.len == 0:
      break
    let trimmed = line.strip()
    if trimmed.len == 0:
      break
    inc headerLines
    if headerLines > 128:
      plainErrorResponse(431, "Request Header Fields Too Large",
        "too many headers").writeTo(fd)
      return
    let colon = trimmed.find(':')
    if colon >= 0:
      headers[trimmed[0..<colon].strip().toLowerAscii()] =
        trimmed[colon + 1..^1].strip()
    if headers.len > 64:
      plainErrorResponse(431, "Request Header Fields Too Large",
        "too many headers").writeTo(fd)
      return

  let transferEncoding = headers.getOrDefault("transfer-encoding", "")
  if transferEncoding.toLowerAscii().contains("chunked"):
    plainErrorResponse(501, "Not Implemented",
      "chunked transfer-encoding not supported; send Content-Length").writeTo(fd)
    return

  var contentLen = 0
  if headers.hasKey("content-length"):
    let parsed = parseUsize(headers["content-length"])
    if parsed.isNone:
      plainErrorResponse(400, "Bad Request",
        "invalid Content-Length header").writeTo(fd)
      return
    let v = parsed.get
    contentLen = if v > uint64(high(int)): high(int) else: int(v)
  if contentLen > MaxBodyBytes:
    plainErrorResponse(413, "Payload Too Large",
      "payload exceeds " & $MaxBodyBytes & " bytes").writeTo(fd)
    return

  if contentLen > 0 and
      headers.getOrDefault("expect", "").toLowerAscii() == "100-continue":
    if not sendAllText(fd, "HTTP/1.1 100 Continue\r\n\r\n",
        RequestReadDeadlineSeconds * 1000):
      return

  var body = newSeq[byte](contentLen)
  var readTotal = 0
  while readTotal < contentLen:
    let rem = remainingMs(deadline)
    if rem <= 0:
      plainErrorResponse(408, "Request Timeout",
        "request body read timeout").writeTo(fd)
      return
    let (chunk, kind) = reader.readSome(contentLen - readTotal, rem)
    case kind
    of brkData:
      for i, ch in chunk:
        body[readTotal + i] = byte(ord(ch))
      readTotal += chunk.len
    of brkEof, brkIo:
      plainErrorResponse(400, "Bad Request",
        "incomplete request body").writeTo(fd)
      return
    of brkTimeout:
      plainErrorResponse(408, "Request Timeout",
        "request body read timeout").writeTo(fd)
      return

  var resp: HttpResponse
  try:
    resp = routeRequest(httpMethod, target, body, workers)
  except CatchableError as e:
    stderr.writeLine("ERR: worker panic recovered on " & httpMethod & " " &
      path & ": " & (if e.msg.len > 0: e.msg else: "unknown panic"))
    resp = errorResponse(500, "Internal Server Error",
      "internal worker panic recovered")
  except Defect as e:
    if ($e.name) in ["StackOverflowError", "OutOfMemError"]:
      raise
    stderr.writeLine("ERR: worker panic recovered on " & httpMethod & " " &
      path & ": " & (if e.msg.len > 0: e.msg else: "unknown panic"))
    resp = errorResponse(500, "Internal Server Error",
      "internal worker panic recovered")
  resp.writeTo(fd)

## Handle one accepted connection by file descriptor. The descriptor is
## owned by the caller-facing wrapper and closed exactly once here.
proc handleConnection*(fd: cint, workers: int) =
  try:
    handleConnectionInner(fd, workers)
  except CatchableError:
    discard
  except Defect as e:
    if ($e.name) in ["StackOverflowError", "OutOfMemError"]:
      raise
    discard
  finally:
    closeFd(fd)
