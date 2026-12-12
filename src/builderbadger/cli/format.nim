## Output formatting helpers.
##
## `normalizeRustExp` rewrites C-style exponents (`9.72e-07`, `1.00e+00`) to
## Rust's `{:.2e}` style (`9.72e-7`, `1.00e0`): no `+`, no zero padding.
## The core `DisplayVolume` currently emits the C form; normalizing at the CLI
## boundary is idempotent once the core formatter is fixed.

import std/[json, strutils]

import ../core/vecmath

## Rewrite exponent notation in a rendered string to Rust style.
proc normalizeRustExp*(s: string): string =
  var i = 0
  while i < s.len:
    let ch = s[i]
    if (ch == 'e' or ch == 'E') and i > 0 and (s[i - 1].isDigit or s[i - 1] == '.'):
      var j = i + 1
      var sign = ""
      if j < s.len and (s[j] == '+' or s[j] == '-'):
        if s[j] == '-':
          sign = "-"
        inc j
      var digits = ""
      while j < s.len and s[j].isDigit:
        digits.add s[j]
        inc j
      if digits.len > 0:
        var k = 0
        while k + 1 < digits.len and digits[k] == '0':
          inc k
        result.add "e" & sign & digits[k .. ^1]
        i = j
        continue
    result.add ch
    inc i

## Rewrite the language layer's import-sandbox wording to the reference CLI
## text: `... escapes allowed directory '<root>'`. Idempotent when the
## language layer already uses the reference wording.
proc normalizeImportGuardMessage*(msg: string): string =
  const marker = " is outside the allowed --root folder(s): "
  let m = msg.find(marker)
  if m < 0:
    return msg
  const pathMarker = "filesystem import path '"
  let k = msg.find(pathMarker)
  if k < 0:
    return msg
  let pStart = k + pathMarker.len
  let pEnd = msg.find('\'', pStart)
  if pEnd < 0:
    return msg
  var rest = msg[m + marker.len .. ^1]
  var tail = ""
  let usagePos = rest.find(" (usage:")
  if usagePos >= 0:
    tail = rest[usagePos .. ^1]
    rest = rest[0 ..< usagePos]
  let root = rest.split(',')[0].strip
  msg[0 ..< k] & pathMarker & msg[pStart ..< pEnd] &
    "' escapes allowed directory '" & root & "'" & tail

## Rewrite Nim `$float` tokens inside `(got <token>)` error fragments to
## Rust `Display` form (`2.0` -> `2`, `1e+20` -> plain digits). A few core
## validation messages still interpolate raw floats; tokens without `.`/`e`
## (already Rust form) and quoted/non-numeric tokens are left alone.
proc normalizeGotFloats*(msg: string): string =
  const marker = "(got "
  var i = 0
  while i < msg.len:
    if msg.continuesWith(marker, i):
      let tokStart = i + marker.len
      var j = tokStart
      while j < msg.len and msg[j] notin {')', ',', ' ', '\t', '\n', ']', ';'}:
        inc j
      let tok = msg[tokStart ..< j]
      var replacement = tok
      case tok
      of "Inf", "+Inf":
        replacement = "inf"
      of "-Inf":
        replacement = "-inf"
      else:
        if tok.len > 0 and (tok.contains('.') or tok.contains('e') or
            tok.contains('E')):
          try:
            replacement = rustFloat(parseFloat(tok))
          except ValueError:
            discard
      result.add marker & replacement
      i = j
    else:
      result.add msg[i]
      inc i

## Normalize the human-readable string fields of an observation JSON object.
proc normalizeObservationJson*(node: JsonNode) =
  if node.kind != JObject:
    return
  for key in ["text", "diff"]:
    if node.hasKey(key) and node[key].kind == JString:
      node[key] = %normalizeRustExp(node[key].getStr)
  if node.hasKey("warnings") and node["warnings"].kind == JArray:
    let warnings = node["warnings"]
    for i in 0 ..< warnings.len:
      if warnings[i].kind == JString:
        warnings.elems[i] = %normalizeRustExp(warnings[i].getStr)
