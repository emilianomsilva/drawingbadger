## Minimal pure-Nim RFC 4648 base64 codec.
##
## Port of `base64_decode` in `crates/drawingbadger-server/src/main.rs` (plus the
## test-only encoder from its `#[cfg(test)]` module). The decoder is
## deliberately lenient like the reference: ASCII whitespace is skipped,
## decoding stops at the first `=`, URL-safe `-`/`_` are accepted, missing
## padding is fine, and leftover bits at the end are dropped rather than
## validated. Any other byte is an error naming its hex value.

import std/strutils

proc base64Value(b: byte): int =
  case b
  of byte('A')..byte('Z'): int(b - byte('A'))
  of byte('a')..byte('z'): int(b - byte('a') + 26)
  of byte('0')..byte('9'): int(b - byte('0') + 52)
  of byte('+'), byte('-'): 62
  of byte('/'), byte('_'): 63
  else: -1

proc isAsciiWhitespace(b: byte): bool =
  # Rust `u8::is_ascii_whitespace`: space, TAB, LF, FF, CR (no VT).
  b == byte(' ') or b == byte('\t') or b == byte('\n') or
    b == byte('\x0c') or b == byte('\r')

## Decode base64 the way the reference server does. Raises `ValueError`
## with the reference's message for an invalid byte.
proc base64Decode*(input: string): seq[byte] =
  result = newSeqOfCap[byte](input.len * 3 div 4)
  var buf: uint32 = 0
  var bits: uint8 = 0
  for ch in input:
    let b = byte(ord(ch))
    if isAsciiWhitespace(b):
      continue
    if b == byte('='):
      break
    let val = base64Value(b)
    if val < 0:
      raise newException(ValueError,
        "invalid base64 byte 0x" & toHex(int(b), 2).toLowerAscii())
    buf = (buf shl 6) or uint32(val)
    bits = uint8(bits + 6)
    if bits >= 8:
      bits = uint8(bits - 8)
      result.add(byte((buf shr bits) and 0xFF))

const Base64Alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"

## Standard padded base64 encoding (the reference tests' helper).
proc base64Encode*(bytes: openArray[byte]): string =
  var i = 0
  while i < bytes.len:
    let chunkLen = min(3, bytes.len - i)
    var n: uint32 = 0
    for j in 0..<chunkLen:
      n = n or (uint32(bytes[i + j]) shl uint32(16 - 8 * j))
    for k in 0..<4:
      if k <= chunkLen:
        result.add Base64Alphabet[int((n shr uint32(18 - 6 * k)) and 63)]
      else:
        result.add '='
    i += 3
