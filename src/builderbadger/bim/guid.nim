## IFC4 export for drawingbadger BIM models.

import std/[strutils, unicode]

{.push warning[Deprecated]:off.}
import std/sha1
{.pop.}

const GuidCharset = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$"

proc getBits(data: seq[byte], offset, count: int): int =
  ## Read `count` bits MSB-first starting at bit `offset` (bit 0 = MSB of
  ## byte 0).
  result = 0
  for k in 0..<count:
    let bitPos = offset + k
    let byteIdx = bitPos div 8
    let bitInByte = 7 - (bitPos mod 8)
    let bit = (int(data[byteIdx]) shr bitInByte) and 1
    result = (result shl 1) or bit

proc setBits(data: var seq[byte], offset, count, value: int) =
  ## Write `count` bits MSB-first starting at bit `offset`.
  for k in 0..<count:
    let bitPos = offset + k
    let srcBit = (value shr (count - 1 - k)) and 1
    let byteIdx = bitPos div 8
    let bitInByte = 7 - (bitPos mod 8)
    let mask = 1 shl bitInByte
    if srcBit == 1:
      data[byteIdx] = byte(int(data[byteIdx]) or mask)
    else:
      data[byteIdx] = byte(int(data[byteIdx]) and not mask)

proc encodeGuidBytes(data: seq[byte]): string =
  ## IFC GUID compression: a 2-bit head char followed by twenty-one 6-bit
  ## groups, 22 chars total.
  doAssert data.len == 16
  result = newStringOfCap(22)
  result.add GuidCharset[getBits(data, 0, 2)]
  for i in 1..21:
    result.add GuidCharset[getBits(data, 2 + (i - 1) * 6, 6)]

proc ifcGuid*(seed: string): string =
  ## Deterministic IFC GUID: SHA1(seed) first 16 bytes as a 128-bit value,
  ## compressed per the IFC spec.
  let digest = cast[Sha1Digest](secureHash(seed))
  var bytes = newSeq[byte](16)
  for i in 0..<16:
    bytes[i] = digest[i]
  encodeGuidBytes(bytes)

proc decodeIfcGuid*(g: string): seq[byte] =
  ## Inverse of the IFC GUID compression: 22 chars back to the 16 bytes.
  ## Raises `ValueError` on wrong length, a character outside the IFC GUID
  ## charset, or a head char encoding more than 2 bits.
  if g.len != 22:
    raise newException(
      ValueError, "IFC GUID must be 22 characters, got " & $g.len & ": '" & g & "'")
  result = newSeq[byte](16)
  for i, ch in g:
    let idx = GuidCharset.find(ch)
    if idx < 0:
      raise newException(
        ValueError, "invalid character '" & ch & "' in IFC GUID '" & g & "'")
    if i == 0:
      if idx > 3:
        raise newException(
          ValueError,
          "invalid first character '" & ch & "' in IFC GUID '" & g &
            "' (head encodes only 2 bits)")
      setBits(result, 0, 2, idx)
    else:
      setBits(result, 2 + (i - 1) * 6, 6, idx)

proc hexUpper(v: int): string =
  const digits = "0123456789ABCDEF"
  var reversed = ""
  var n = v
  if n == 0:
    reversed = "0"
  while n > 0:
    reversed.add digits[n mod 16]
    n = n div 16
  result = ""
  for i in countdown(reversed.len - 1, 0):
    result.add reversed[i]
  while result.len < 4:
    result = "0" & result

proc ifcEscape*(s: string): string =
  ## STEP Part21 string content escaping (caller adds the surrounding
  ## quotes): `'` -> `\X\27`, `\` -> `\X\5C`, any rune >127 or <32 ->
  ## `\X2\XXXX` per UTF-16 code unit (surrogate pairs above U+FFFF),
  ## plain printable ASCII passes through.
  result = newStringOfCap(s.len)
  for r in runes(s):
    let cp = int32(r)
    if cp == ord('\''):
      result.add "\\X\\27"
    elif cp == ord('\\'):
      result.add "\\X\\5C"
    elif cp < 32 or cp > 127:
      if cp > 0xFFFF:
        let rest = int(cp) - 0x10000
        result.add "\\X2\\" & hexUpper(0xD800 + (rest shr 10))
        result.add "\\X2\\" & hexUpper(0xDC00 + (rest and 0x3FF))
      else:
        result.add "\\X2\\" & hexUpper(int(cp))
    else:
      result.add char(cp)
