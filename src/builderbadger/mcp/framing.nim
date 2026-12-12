## Newline-delimited JSON-RPC framing and small wire encodings.
##
## Port of `read_frame` / `frame_from_bytes` / `base64_encode` from
## `drawingbadger-mcp/src/main.rs`. Frames are capped (16 MiB in the reference
## server); an oversized frame is drained to its newline so the next request
## starts clean and the session survives.

import std/[json, posix, syncio]
import ./jsoncodec

const MaxFrameBytes* = 16 * 1024 * 1024
  ## Matches the server request cap.

const InputChunk = 64 * 1024
const CompactThreshold = 1024 * 1024

type
  ## Buffered byte source over stdin or an in-memory string (tests).
  ByteSource* = object
    data: string
    pos: int
    file: File
    fromFile: bool
    eof: bool

  FrameKind* = enum
    fkLine
    fkTooLong
    fkEof

  Frame* = object
    kind*: FrameKind
    line*: string

proc initStringSource*(s: string): ByteSource =
  ByteSource(data: s, pos: 0, fromFile: false, eof: true)

proc initFileSource*(f: File): ByteSource =
  ByteSource(data: "", pos: 0, file: f, fromFile: true, eof: false)

proc available(src: ByteSource): int =
  src.data.len - src.pos

proc ensure(src: var ByteSource, minLen: int): bool =
  while src.available < minLen and not src.eof:
    if src.fromFile:
      # Raw read(2), not fread: on a pipe, fread(n) blocks until n bytes
      # arrive or EOF, but an interactive MCP client sends one line and
      # waits for the reply (Rust `read_line` returns at the newline).
      var chunk = newString(InputChunk)
      let n = posix.read(src.file.getFileHandle(), addr chunk[0], chunk.len)
      if n <= 0:
        src.eof = true
      else:
        chunk.setLen(n)
        src.data.add chunk
    else:
      src.eof = true
  src.available >= minLen

proc compact(src: var ByteSource) =
  if src.pos >= CompactThreshold:
    src.data = src.data[src.pos..^1]
    src.pos = 0

## Strict UTF-8 validation like Rust `String::from_utf8`: rejects overlong
## forms, UTF-16 surrogates (CESU-8), code points above U+10FFFF, and
## truncated sequences (which Nim's `validateUtf8` partially accepts).
proc isValidUtf8*(s: string): bool =
  var i = 0
  while i < s.len:
    let b0 = ord(s[i])
    if b0 < 0x80:
      inc i
      continue
    var need = 0
    var lo2 = 0x80
    var hi2 = 0xBF
    if b0 in 0xC2..0xDF:
      need = 1
    elif b0 == 0xE0:
      need = 2
      lo2 = 0xA0
    elif b0 in 0xE1..0xEC or b0 == 0xEE or b0 == 0xEF:
      need = 2
    elif b0 == 0xED:
      need = 2
      hi2 = 0x9F
    elif b0 == 0xF0:
      need = 3
      lo2 = 0x90
    elif b0 in 0xF1..0xF3:
      need = 3
    elif b0 == 0xF4:
      need = 3
      hi2 = 0x8F
    else:
      return false
    if i + need >= s.len:
      return false
    let b1 = ord(s[i + 1])
    if b1 < lo2 or b1 > hi2:
      return false
    for k in 2..need:
      let bk = ord(s[i + k])
      if bk < 0x80 or bk > 0xBF:
        return false
    i += need + 1
  true

proc frameFromBytes(raw: string, tooLong: bool): Frame =
  if tooLong:
    return Frame(kind: fkTooLong)
  if raw.len == 0:
    return Frame(kind: fkEof)
  Frame(kind: fkLine, line: raw)

## Read one newline-delimited frame, fenced by `maxBytes`.
proc readFrame*(src: var ByteSource, maxBytes: int): Frame =
  var raw = ""
  var tooLong = false
  while true:
    if not src.ensure(1):
      break
    let avail = src.data[src.pos..^1]
    let nl = avail.find('\n')
    let take = if nl >= 0: nl + 1 else: avail.len
    if not tooLong:
      if raw.len + take > maxBytes:
        tooLong = true
        raw = "" # drop the oversized prefix instead of buffering it
      else:
        raw.add avail[0..<take]
    inc src.pos, take
    src.compact()
    if nl >= 0:
      break
  frameFromBytes(raw, tooLong)

# ---------------------------------------------------------------------------
# Base64 (RFC 4648, standard alphabet with padding)
# ---------------------------------------------------------------------------

const Base64Table = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"

## Encode bytes exactly like the reference `base64_encode` (used for inline
## PNG content blocks).
proc base64Encode*(input: openArray[byte]): string =
  result = ""
  var i = 0
  while i < input.len:
    let remaining = input.len - i
    let b0 = uint32(input[i])
    let b1 = if remaining > 1: uint32(input[i + 1]) else: 0'u32
    let b2 = if remaining > 2: uint32(input[i + 2]) else: 0'u32
    let triple = (b0 shl 16) or (b1 shl 8) or b2
    result.add Base64Table[int((triple shr 18) and 0x3f)]
    result.add Base64Table[int((triple shr 12) and 0x3f)]
    result.add(if remaining > 1: Base64Table[int((triple shr 6) and 0x3f)] else: '=')
    result.add(if remaining > 2: Base64Table[int(triple and 0x3f)] else: '=')
    i += 3

## Write one JSON payload as a line and flush. Returns false on a broken pipe.
proc writeLine*(payload: JsonNode): bool =
  try:
    stdout.write toJsonString(payload)
    stdout.write "\n"
    stdout.flushFile()
    true
  except IOError:
    false
