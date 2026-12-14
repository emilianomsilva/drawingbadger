## HTTP/1.1 wire layer: limited line reader, response writer, and the
## connection deadline bookkeeping from `crates/drawingbadger-server/src/main.rs`.
##
## The reference wraps the socket in a `BufReader` and reads lines with a
## byte cap, strict UTF-8 validation, and per-fill socket timeouts.
## `ConnReader` here is the same shape over the raw accepted socket
## descriptor: pending bytes survive across the header/body boundary
## (the `BufReader` in the reference does the same), and every fill waits
## on `poll` with the timeout the caller computed (`15s` for the request
## line, the remaining deadline for later reads). Client IO uses raw
## POSIX `recv`/`send` on the descriptor so worker threads never share
## a `std/net` `Socket` object.

import std/[json, monotimes, options, oserrors, strutils, times, unicode]

import ../mcp/[framing, jsoncodec]

when defined(posix):
  from std/posix import poll, TPollfd, Tnfds, POLLIN, POLLOUT, EINTR, EAGAIN,
    SocketHandle, recv, send, close, MSG_NOSIGNAL

const
  MaxBodyBytes* = 16 * 1024 * 1024
    ## `MAX_BODY_BYTES`: 16 MiB request cap.
  MaxHeaderLineBytes* = 16 * 1024
    ## `MAX_HEADER_LINE_BYTES`: 16 KiB per request/header line.
  RequestReadDeadlineSeconds* = 15
    ## `REQUEST_READ_DEADLINE` (and the write timeout).

type
  ## `ReadLineError` in the reference.
  ReadLineError* = enum
    rleTooLong
    rleInvalidUtf8
    rleTimedOut
    rleIo

  ## One HTTP response (`HttpResponse` in the reference): status line,
  ## content type, extra headers in order, and raw body bytes.
  HttpResponse* = object
    status*: int
    reason*: string
    contentType*: string
    headers*: seq[(string, string)]
    body*: seq[byte]

  FillOutcome = enum
    foData
    foEof
    foTimeout
    foIo

  ## Buffered reader over one client socket. `buf[pos..^1]` is input
  ## already received but not yet consumed.
  ConnReader* = object
    fd*: cint
    buf: string
    pos: int
    eofSeen: bool
    chunkSize: int

proc readLineErrorText*(err: ReadLineError): string =
  case err
  of rleTooLong: "header line exceeds limit"
  of rleInvalidUtf8: "invalid utf-8 in header"
  of rleTimedOut: "request read timeout"
  of rleIo: "read error"

proc bytesOf*(s: string): seq[byte] =
  result = newSeq[byte](s.len)
  for i, ch in s:
    result[i] = byte(ord(ch))

proc stringOf*(bytes: openArray[byte]): string =
  result = newString(bytes.len)
  for i, b in bytes:
    result[i] = char(b)

## Poll `fd` for `events` up to `timeoutMs`. Returns the `revents` mask
## on readiness, 0 on timeout, -1 on error. Interrupted polls retry with
## the same timeout, like the reference's `Interrupted` handling.
proc pollFd(fd: cint, events: cint, timeoutMs: int): int =
  when defined(posix):
    while true:
      var pfd: TPollfd
      pfd.fd = fd
      pfd.events = cshort(events)
      let rc = poll(addr(pfd), Tnfds(1), cint(timeoutMs))
      if rc > 0:
        return int(pfd.revents)
      if rc == 0:
        return 0
      if cint(osLastError()) != EINTR:
        return -1
  else:
    0

proc initConnReader*(fd: cint, chunkSize: int = 65536): ConnReader =
  ConnReader(fd: fd, buf: "", pos: 0, eofSeen: false,
    chunkSize: max(1, chunkSize))

proc available(r: ConnReader): int =
  r.buf.len - r.pos

proc compact(r: var ConnReader) =
  ## Drop the consumed prefix in place (no fresh string allocation):
  ## shift the unconsumed remainder to the front with one `copyMem`,
  ## or just truncate when everything was consumed.
  if r.pos > 0:
    if r.pos >= r.buf.len:
      r.buf.setLen(0)
    else:
      copyMem(addr r.buf[0], addr r.buf[r.pos], r.buf.len - r.pos)
      let restLen = r.buf.len - r.pos
      r.buf.setLen(restLen)
    r.pos = 0

## Pull one chunk from the socket into the buffer. `timeoutMs` is the
## per-fill wait (the socket timeout the reference set before the line or
## body chunk), not a fresh deadline.
proc fillOnce(r: var ConnReader, timeoutMs: int): FillOutcome =
  if r.eofSeen:
    return foEof
  r.compact()
  while true:
    let ready = pollFd(r.fd, POLLIN, timeoutMs)
    if ready == 0:
      return foTimeout
    if ready < 0:
      return foIo
    # Receive straight into the tail of the reader buffer: no temporary
    # chunk string and no `add` copy of the freshly received bytes.
    let oldLen = r.buf.len
    r.buf.setLen(oldLen + r.chunkSize)
    let n = int(recv(SocketHandle(r.fd), addr r.buf[oldLen], r.chunkSize, 0))
    if n > 0:
      r.buf.setLen(oldLen + n)
      return foData
    r.buf.setLen(oldLen)
    if n == 0:
      r.eofSeen = true
      return foEof
    let err = cint(osLastError())
    if err == EINTR:
      continue
    if err == EAGAIN or err == cint(11):
      return foTimeout
    return foIo

## Read one line (through `\n` when present) with the reference's byte
## cap and strict UTF-8 validation. An immediate EOF yields `("", none)`;
## EOF mid-line yields the partial line. `timeoutMs` bounds each fill.
proc readLineLimited*(r: var ConnReader, maxBytes: int,
    timeoutMs: int): tuple[line: string, err: Option[ReadLineError]] =
  var raw = ""
  while true:
    if r.available == 0:
      if not r.eofSeen:
        case r.fillOnce(timeoutMs)
        of foData:
          discard
        of foEof:
          break
        of foTimeout:
          return ("", some(rleTimedOut))
        of foIo:
          return ("", some(rleIo))
      else:
        break
    # Search and slice in place: the old code first copied the whole
    # unconsumed buffer (`r.buf[r.pos..^1]`) on every iteration, then
    # copied the line out of that copy.
    let nlPos = r.buf.find('\n', r.pos)
    let take = if nlPos >= 0: nlPos - r.pos + 1 else: r.available
    if raw.len + take > maxBytes:
      return ("", some(rleTooLong))
    if take > 0:
      raw.add r.buf[r.pos..<r.pos + take]
    r.pos += take
    if nlPos >= 0:
      break
    if r.eofSeen:
      break
  if not framing.isValidUtf8(raw):
    return ("", some(rleInvalidUtf8))
  (raw, none(ReadLineError))

## Rust `char::is_whitespace`: the Unicode White_Space property.
## That is U+0009-U+000D, U+0020, U+0085, U+00A0, U+1680, U+2000-U+200A,
## U+2028, U+2029, U+202F, U+205F and U+3000 -- notably not U+200B
## (zero-width space) or U+FEFF.
proc isRustWhitespace*(r: Rune): bool =
  let c = int32(r)
  c == 0x0009 or c == 0x000A or c == 0x000B or c == 0x000C or
    c == 0x000D or c == 0x0020 or c == 0x0085 or c == 0x00A0 or
    c == 0x1680 or (c >= 0x2000 and c <= 0x200A) or c == 0x2028 or
    c == 0x2029 or c == 0x202F or c == 0x205F or c == 0x3000

## Rust `str::split_whitespace`: maximal runs of non-whitespace,
## with leading/trailing whitespace and empty runs dropped. Used for
## the request line, where the reference tokenizes exactly this way
## (so exotic separators like U+3000 split method/target just like
## a plain space).
proc splitWhitespaceRust*(s: string): seq[string] =
  var i = 0
  while i < s.len:
    # Skip one whitespace run.
    while i < s.len:
      let r = runeAt(s, i)
      if not isRustWhitespace(r):
        break
      i += runeLenAt(s, i)
    if i >= s.len:
      break
    let start = i
    while i < s.len:
      let r = runeAt(s, i)
      if isRustWhitespace(r):
        break
      i += runeLenAt(s, i)
    result.add s[start..<i]

type
  BodyReadKind* = enum
    brkData
    brkEof
    brkTimeout
    brkIo

## Read up to `maxBytes` of buffered-or-arriving input. `timeoutMs` is
## the remaining-deadline budget for the fill when the buffer is empty.
proc readSome*(r: var ConnReader, maxBytes: int,
    timeoutMs: int): tuple[data: string, kind: BodyReadKind] =
  if r.available == 0 and not r.eofSeen:
    case r.fillOnce(timeoutMs)
    of foData:
      discard
    of foEof:
      return ("", brkEof)
    of foTimeout:
      return ("", brkTimeout)
    of foIo:
      return ("", brkIo)
  if r.available == 0:
    return ("", brkEof)
  let take = min(r.available, maxBytes)
  result = (r.buf[r.pos..<r.pos + take], brkData)
  r.pos += take
  # No eager compaction: the remainder stays buffered at `pos` and the
  # next `fillOnce` compacts in place (or truncates once drained).

## Read up to `maxBytes` directly into `dest[destPos..<destPos+n]`,
## with the same semantics as `readSome` but no intermediate string:
## buffered bytes are `copyMem`-copied into the caller's preallocated
## body buffer. `destPos + n <= dest.len` must hold for the bytes taken.
proc readSomeInto*(r: var ConnReader, dest: var seq[byte], destPos: int,
    maxBytes: int, timeoutMs: int): tuple[n: int, kind: BodyReadKind] =
  if r.available == 0 and not r.eofSeen:
    case r.fillOnce(timeoutMs)
    of foData:
      discard
    of foEof:
      return (0, brkEof)
    of foTimeout:
      return (0, brkTimeout)
    of foIo:
      return (0, brkIo)
  if r.available == 0:
    return (0, brkEof)
  let take = min(r.available, maxBytes)
  if take > 0:
    copyMem(addr dest[destPos], addr r.buf[r.pos], take)
    r.pos += take
  (take, brkData)

## Milliseconds left until `deadline`; 0 when already past it (the
## reference's `apply_remaining_deadline` returning false).
proc remainingMs*(deadline: MonoTime): int =
  let ms = (deadline - getMonoTime()).inMilliseconds
  if ms <= 0: 0 else: int(ms)

proc deadlineFromNow*(): MonoTime =
  getMonoTime() + initDuration(seconds = RequestReadDeadlineSeconds)

proc sendAllBytes(fd: cint, data: openArray[byte], timeoutMs: int): bool =
  if data.len == 0:
    return true
  var sent = 0
  while sent < data.len:
    let ready = pollFd(fd, POLLOUT, timeoutMs)
    if ready <= 0:
      return false
    let n = int(send(SocketHandle(fd), addr(data[sent]), data.len - sent,
      MSG_NOSIGNAL))
    if n > 0:
      sent += n
    elif n < 0:
      let err = cint(osLastError())
      if err == EINTR or err == EAGAIN:
        continue
      return false
    else:
      return false
  true

proc sendAllText*(fd: cint, data: string, timeoutMs: int): bool =
  sendAllBytes(fd, bytesOf(data), timeoutMs)

## Close a client descriptor, swallowing errors (worker teardown).
proc closeFd*(fd: cint) =
  when defined(posix):
    discard close(fd)

## Write the response exactly like `HttpResponse::write_to`: status head,
## `Content-Length`, `Connection: close`, extra headers, blank line, body.
## Write failures are swallowed, like the reference's `let _ =`.
proc writeTo*(resp: HttpResponse, fd: cint,
    timeoutMs: int = RequestReadDeadlineSeconds * 1000) =
  var head = "HTTP/1.1 " & $resp.status & " " & resp.reason &
    "\r\nContent-Type: " & resp.contentType &
    "\r\nContent-Length: " & $resp.body.len &
    "\r\nConnection: close\r\n"
  for (k, v) in resp.headers:
    head.add k & ": " & v & "\r\n"
  head.add "\r\n"
  try:
    discard sendAllText(fd, head, timeoutMs)
    discard sendAllBytes(fd, resp.body, timeoutMs)
  except CatchableError:
    discard

## `HttpResponse::json`: sorted-key serde_json serialization.
proc jsonResponse*(status: int, reason: string, val: JsonNode): HttpResponse =
  HttpResponse(
    status: status,
    reason: reason,
    contentType: "application/json; charset=utf-8",
    headers: @[],
    body: bytesOf(jsoncodec.toJsonString(val)))

## `HttpResponse::text`.
proc textResponse*(status: int, reason: string, body: string): HttpResponse =
  HttpResponse(
    status: status,
    reason: reason,
    contentType: "text/plain; charset=utf-8",
    headers: @[],
    body: bytesOf(body))

## The `{"ok": false, "error": ...}` failure envelope used by the routes.
proc errorResponse*(status: int, reason: string, msg: string): HttpResponse =
  jsonResponse(status, reason, %*{"ok": false, "error": msg})

## The bare `{"error": ...}` envelope used by the transport-level guards.
proc plainErrorResponse*(status: int, reason: string, msg: string): HttpResponse =
  jsonResponse(status, reason, %*{"error": msg})

## `content_type_for` in the reference.
proc contentTypeFor*(fmt: string): string =
  case fmt
  of "glb": "model/gltf-binary"
  of "obj": "text/plain; charset=utf-8"
  of "stl": "model/stl"
  of "3mf": "model/3mf"
  of "step", "stp": "application/step"
  of "png": "image/png"
  of "svg": "image/svg+xml"
  else: "application/octet-stream"
