## Rust-compatible float formatting.
##
## Rust's `Display` (`{}`), `Debug` (`{:?}`), and fixed-precision (`{:.N}`)
## renderings differ from Nim's `$float`; these helpers mirror them so error
## messages and CLI text match the reference byte-for-byte.

import std/[math, options, strutils]

## Rust `{}` (Display) for `f64`: integral values lose the fractional part.
proc displayF64*(v: float): string =
  if v.isNaN:
    return "NaN"
  if v == Inf:
    return "inf"
  if v == NegInf:
    return "-inf"
  if v == 0.0:
    return if 1.0 / v < 0.0: "-0" else: "0"
  if v == v.round and abs(v) < 1e16:
    return $int64(v.round)
  let s = $v
  if 'e' in s or 'E' in s:
    # Rust Display never uses exponent notation: expand it.
    return formatFloat(v, ffDecimal, max(17, s.len))
  s

## Rust `{:?}` (Debug) for `f64`: integral values keep `.0`, exponents are
## written like `1e-9` (no zero padding, no `+`).
proc debugF64*(v: float): string =
  if v.isNaN:
    return "NaN"
  if v == Inf:
    return "inf"
  if v == NegInf:
    return "-inf"
  if v == 0.0:
    return if 1.0 / v < 0.0: "-0.0" else: "0.0"
  if v == v.round and abs(v) < 1e16:
    return $int64(v.round) & ".0"
  var s = $v
  let e = s.find('e')
  if e >= 0:
    let mant = s[0 ..< e]
    var expPart = s[e + 1 .. ^1]
    var sign = ""
    if expPart.len > 0 and expPart[0] in {'+', '-'}:
      sign = $expPart[0]
      expPart = expPart[1 .. ^1]
    expPart = expPart.strip(leading = true, chars = {'0'})
    if expPart.len == 0:
      expPart = "0"
    s = mant & "e" & sign & expPart
  s

## Rust `str::parse::<f64>()` (whole string, no surrounding whitespace):
## `[+-]? (inf | infinity | nan)` case-insensitively, or a decimal float with
## at least one digit. Underscores and trailing junk are rejected (unlike
## Nim's `parseFloat`, which accepts `1_000.5`). Overflow saturates to
## `±Inf`, matching both Rust and `parseFloat`.
func parseRustF64*(s: string): Option[float] =
  if s.len == 0:
    return none(float)
  var body = s
  var neg = false
  if body[0] in {'+', '-'}:
    neg = body[0] == '-'
    body = body[1 .. ^1]
    if body.len == 0:
      return none(float)
  let lower = body.toLowerAscii()
  if lower == "inf" or lower == "infinity":
    return some(if neg: NegInf else: Inf)
  if lower == "nan":
    return some(NaN)
  var i = 0
  var digits = 0
  while i < body.len and body[i] in {'0' .. '9'}:
    inc i
    inc digits
  if i < body.len and body[i] == '.':
    inc i
    while i < body.len and body[i] in {'0' .. '9'}:
      inc i
      inc digits
  if digits == 0:
    return none(float)
  if i < body.len and body[i] in {'e', 'E'}:
    inc i
    if i < body.len and body[i] in {'+', '-'}:
      inc i
    var expDigits = 0
    while i < body.len and body[i] in {'0' .. '9'}:
      inc i
      inc expDigits
    if expDigits == 0:
      return none(float)
  if i != body.len:
    return none(float)
  try:
    some(parseFloat(s))
  except ValueError:
    none(float)

## Rust `str::parse::<usize>()` over the full `u64` range: optional leading
## `+`, then ASCII digits only (no whitespace, no underscores); overflow
## above `u64::MAX` is rejected. Callers that need a Nim `int` must
## range-check the result before converting.
func parseRustUsize*(s: string): Option[uint64] =
  if s.len == 0:
    return none(uint64)
  var i = 0
  if s[0] == '+':
    i = 1
    if s.len == 1:
      return none(uint64)
  var v: uint64 = 0
  while i < s.len:
    let c = s[i]
    if c notin {'0' .. '9'}:
      return none(uint64)
    let d = uint64(ord(c) - ord('0'))
    if v > (high(uint64) - d) div 10:
      return none(uint64)
    v = v * 10 + d
    inc i
  some(v)

## Rust `{:+.N}`: always-signed fixed precision.
proc signedF64*(v: float, prec: int): string =
  let sign = if v < 0.0 or (v == 0.0 and 1.0 / v < 0.0): "-" else: "+"
  sign & formatFloat(abs(v), ffDecimal, prec)
