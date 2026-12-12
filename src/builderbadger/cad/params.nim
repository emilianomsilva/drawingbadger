## Bidirectional parametric schema extraction, bounded override evaluation, and
## variant drift detection for `.drawingbadger` scripts.
##
## Port of `drawingbadger-cad/src/params.rs`. Optional inline range annotations use
## standard Drawingbadger-Pipe `#` comments:
##
## ```text
## width = 60.0        # [20..120, step=1] mm: Outer flange width
## bore_d = 12.0       # [4..30, step=0.5] mm: Center bore diameter
## holes = 4           # [2..12, step=1] Mounting bolt count
## ```
##
## `evalWithParams` needs the Drawingbadger-Pipe evaluator (drawingbadger-lang); it is
## injected as a `ScriptEvaluator` callback so this module stays independent of
## the still-in-progress language port.

import std/[algorithm, math, options, strutils, tables]
import ../core/[scene, vecmath]
import ./[errors, rustfmt, script]

const UnitNames = ["mm", "cm", "m", "in", "deg", "rad", "%", "count", "kg", "N"]

type
  ## Structured metadata for one top-level scalar parameter in a `.drawingbadger` script.
  ParamSpec* = object
    name*: string
    label*: string
    default*: float
    value*: float
    min*: Option[float]
    max*: Option[float]
    step*: Option[float]
    unit*: Option[string]
    description*: Option[string]
    line*: int
    drifted*: bool

  ## Extracted parameter schema for a `.drawingbadger` script.
  ParamSchema* = object
    params*: seq[ParamSpec]

  ## Result of evaluating a `.drawingbadger` script with parameter overrides.
  ParamEvalResult* = object
    schema*: ParamSchema
    rewrittenScript*: string
    scene*: Scene

  ## Compare two named parameter sets and return only differing parameters.
  ParamDelta* = object
    name*: string
    baseline*: float
    current*: float
    delta*: float

  CommentAnnotation = object
    min: Option[float]
    max: Option[float]
    step: Option[float]
    unit: Option[string]
    description: Option[string]

# ---------------------------------------------------------------------------
# Rust-compatible string helpers
# ---------------------------------------------------------------------------

## Split like Rust `str::lines()`: on `\n`, strip one trailing `\r`, and drop
## the final empty piece when the input ends with a newline.
func rustLines(s: string): seq[string] =
  if s.len == 0:
    return @[]
  var start = 0
  for i, c in s:
    if c == '\n':
      var piece = s[start ..< i]
      if piece.len > 0 and piece[^1] == '\r':
        piece.setLen(piece.len - 1)
      result.add(piece)
      start = i + 1
  if start < s.len:
    var piece = s[start .. ^1]
    if piece.len > 0 and piece[^1] == '\r':
      piece.setLen(piece.len - 1)
    result.add(piece)

## First occurrence split, like Rust `str::split_once`.
func splitOnce(s, sep: string): Option[(string, string)] =
  let idx = s.find(sep)
  if idx < 0:
    return none((string, string))
  some((s[0 ..< idx], s[idx + sep.len .. ^1]))

## Trim trailing characters in `chars` (Rust `trim_end_matches`).
func trimEndMatches(s: string, chars: set[char]): string =
  var last = s.len
  while last > 0 and s[last - 1] in chars:
    dec last
  s[0 ..< last]

func isAsciiDigit(c: char): bool = c in {'0' .. '9'}

func isAsciiAlpha(c: char): bool = c in {'a' .. 'z', 'A' .. 'Z'}

func isAsciiAlnum(c: char): bool = isAsciiDigit(c) or isAsciiAlpha(c)

## Rust `str::parse::<f64>()` (whole string; Rust also accepts
## `inf`/`infinity`/`nan`, which callers then reject as non-finite).
func parseF64Strict(s: string): Option[float] =
  parseRustF64(s)

# ---------------------------------------------------------------------------
# Schema extraction
# ---------------------------------------------------------------------------

func isPublicParamIdent(s: string): bool =
  if s.len == 0:
    return false
  if not isAsciiAlpha(s[0]):
    return false
  for i in 1 ..< s.len:
    if not (isAsciiAlnum(s[i]) or s[i] == '_'):
      return false
  true

func humanizeIdent(ident: string): string =
  var first = true
  for part in ident.split('_'):
    if part.len == 0:
      continue
    if not first:
      result.add(' ')
    first = false
    result.add(part[0].toUpperAscii())
    if part.len > 1:
      result.add(part[1 .. ^1])

func splitLineComment(line: string): (string, Option[string]) =
  let hashIdx = line.find('#')
  if hashIdx >= 0:
    return (line[0 ..< hashIdx], some(line[hashIdx + 1 .. ^1].strip()))
  let slashIdx = line.find("//")
  if slashIdx >= 0:
    return (line[0 ..< slashIdx], some(line[slashIdx + 2 .. ^1].strip()))
  (line, none(string))

func parseCommentAnnotation(comment: string): CommentAnnotation =
  let trimmed = comment.strip()
  var rest = trimmed
  if trimmed.len > 0 and trimmed[0] == '[':
    let afterOpen = trimmed[1 .. ^1]
    let closeIdx = afterOpen.find(']')
    if closeIdx >= 0:
      let bracket = afterOpen[0 ..< closeIdx]
      let tail = afterOpen[closeIdx + 1 .. ^1]
      for part in bracket.split(','):
        let p = part.strip()
        let rangeSplit = splitOnce(p, "..")
        if rangeSplit.isSome:
          let (lo, hi) = rangeSplit.get
          result.min = parseF64Strict(lo.strip())
          result.max = parseF64Strict(hi.strip())
        elif p.startsWith("step="):
          result.step = parseF64Strict(p[5 .. ^1].strip())
      rest = tail.strip()
    else:
      rest = trimmed
  if rest.len > 0:
    let unitSplit = splitOnce(rest, ":")
    if unitSplit.isSome:
      let (u, desc) = unitSplit.get
      let uClean = u.strip()
      if uClean in UnitNames:
        result.unit = some(uClean)
        let d = desc.strip()
        if d.len > 0:
          result.description = some(d)
        return result
    result.description = some(rest)

func inferDefaultRange(v: float): (float, float, float) =
  let isInt = abs(v - round(v)) < 1e-9
  if v > 0.0:
    let lo =
      if isInt: max(floor(v * 0.25), 1.0)
      else: round((v * 0.25) * 10.0) / 10.0
    let hi =
      if isInt: max(ceil(v * 3.0), v + 2.0)
      else: round((v * 3.0) * 10.0) / 10.0
    let step =
      if isInt: 1.0
      elif v >= 10.0: 0.5
      else: 0.1
    (lo, hi, step)
  elif v < 0.0:
    let span = max(abs(v), 1.0)
    (-span * 3.0, span * 3.0, if isInt: 1.0 else: 0.5)
  else:
    (-10.0, 10.0, 0.5)

## Extract top-level literal numeric parameters from a `.drawingbadger` script.
##
## Only recognizes top-level assignments of the form `<ident> = <number>` (not
## expressions referencing other variables, not `_`-prefixed internal helpers,
## and not `def` bodies).
func extractParams*(script: string): ParamSchema =
  var params: seq[ParamSpec] = @[]
  let lines = rustLines(script)
  for idx, rawLine in lines:
    let lineNo = idx + 1
    # Skip indented lines (inside blocks/continuations) or empty/comment lines.
    if rawLine.len > 0 and (rawLine[0] == ' ' or rawLine[0] == '\t'):
      continue
    let trimmed = rawLine.strip()
    if trimmed.len == 0 or trimmed.startsWith("//") or trimmed.startsWith("#") or
        trimmed.startsWith("def ") or trimmed.startsWith("units("):
      continue

    let (codePart, commentPart) = splitLineComment(trimmed)
    let assign = splitOnce(codePart, "=")
    if assign.isNone:
      continue
    let (lhs, rhs) = assign.get
    # Reject `==`, `!=`, `<=`, `>=`.
    if rhs.startsWith("=") or (lhs.len > 0 and lhs[^1] in {'!', '<', '>'}):
      continue
    let name = lhs.strip()
    if not isPublicParamIdent(name):
      continue
    let rhsClean = trimEndMatches(rhs.strip(), {';'}).strip()
    let parsed = parseF64Strict(rhsClean)
    if parsed.isNone:
      continue
    let defaultVal = parsed.get
    if not defaultVal.isFinite:
      continue

    let ann =
      if commentPart.isSome: parseCommentAnnotation(commentPart.get)
      else: CommentAnnotation()
    var minOpt, maxOpt, stepOpt: Option[float]
    if ann.min.isSome and ann.max.isSome:
      (minOpt, maxOpt, stepOpt) = (ann.min, ann.max, ann.step)
    else:
      # Conservative automatic slider range for unannotated literals.
      let (autoLo, autoHi, autoStep) = inferDefaultRange(defaultVal)
      minOpt = if ann.min.isSome: ann.min else: some(autoLo)
      maxOpt = if ann.max.isSome: ann.max else: some(autoHi)
      stepOpt = if ann.step.isSome: ann.step else: some(autoStep)

    var label = humanizeIdent(name)
    if ann.description.isSome:
      let d = ann.description.get
      if d.len > 0 and d.len <= 40:
        label = d

    params.add(ParamSpec(
      name: name,
      label: label,
      default: defaultVal,
      value: defaultVal,
      min: minOpt,
      max: maxOpt,
      step: stepOpt,
      unit: ann.unit,
      description: ann.description,
      line: lineNo,
      drifted: false,
    ))
  ParamSchema(params: params)

# ---------------------------------------------------------------------------
# Overrides
# ---------------------------------------------------------------------------

func formatScalar(v: float): string =
  if abs(v - round(v)) < 1e-9 and abs(v) < 1e12:
    $int64(round(v))
  else:
    var s = formatFloat(v, ffDecimal, 6)
    s = trimEndMatches(s, {'0'})
    s = trimEndMatches(s, {'.'})
    s

## Apply parameter overrides to a `.drawingbadger` script, validating declared bounds
## (if present) and returning the rewritten script plus an updated schema with
## `drifted` flags. Unknown names or out-of-bounds values raise
## `InvalidOptionError` so callers can preserve the last known good geometry.
proc applyParamOverrides*(
    script: string,
    overrides: Table[string, float],
    enforceBounds: bool,
): (ParamSchema, string) =
  var schema = extractParams(script)
  var byLine = initTable[int, (string, float)]()

  var keys: seq[string] = @[]
  for k in overrides.keys:
    keys.add(k)
  keys.sort() # Rust BTreeMap iterates in sorted key order.

  for name in keys:
    let val = overrides[name]
    if not val.isFinite:
      raise newException(
        InvalidOptionError,
        "parameter '" & name & "' must be finite, got " & displayF64(val),
      )
    var pos = -1
    for i, p in schema.params:
      if p.name == name:
        pos = i
        break
    if pos < 0:
      var known: seq[string] = @[]
      for p in schema.params:
        known.add(p.name)
      raise newException(
        InvalidOptionError,
        "unknown parameter '" & name & "' (available: " &
          (if known.len == 0: "none" else: known.join(", ")) & ")",
      )
    if enforceBounds:
      if schema.params[pos].min.isSome:
        let lo = schema.params[pos].min.get
        if val < lo - 1e-9:
          raise newException(
            InvalidOptionError,
            "parameter '" & name & "' value " & displayF64(val) &
              " is below min " & displayF64(lo),
          )
      if schema.params[pos].max.isSome:
        let hi = schema.params[pos].max.get
        if val > hi + 1e-9:
          raise newException(
            InvalidOptionError,
            "parameter '" & name & "' value " & displayF64(val) &
              " exceeds max " & displayF64(hi),
          )
    schema.params[pos].value = val
    schema.params[pos].drifted = abs(val - schema.params[pos].default) > 1e-9
    byLine[schema.params[pos].line] = (schema.params[pos].name, val)

  var outLines: seq[string] = @[]
  let lines = rustLines(script)
  for idx, rawLine in lines:
    let lineNo = idx + 1
    if byLine.hasKey(lineNo):
      let (name, val) = byLine[lineNo]
      let (_, comment) = splitLineComment(rawLine)
      let formattedVal = formatScalar(val)
      if comment.isSome:
        outLines.add(name & " = " & formattedVal & "  # " & comment.get)
      else:
        outLines.add(name & " = " & formattedVal)
    else:
      outLines.add(rawLine)

  var rewritten = outLines.join("\n")
  if script.len > 0 and script[^1] == '\n':
    rewritten.add('\n')
  (schema, rewritten)

## Rewrite a `.drawingbadger` script with parameter overrides and evaluate it into a
## validated scene. `load()`/`import()` inside the script may only read under
## `roots` (empty = unrestricted).
proc evalWithParamsWithRoots*(
    script: string,
    overrides: Table[string, float],
    enforceBounds: bool,
    strictManifold: bool,
    roots: seq[string],
): ParamEvalResult =
  let (schema, rewrittenScript) =
    applyParamOverrides(script, overrides, enforceBounds)
  let scene = evalDrawingbadgerScene(rewrittenScript, strictManifold, roots)
  if scene.partNames().len == 0:
    raise newException(InvalidGeometryError, "Drawingbadger-Pipe script produced no parts")
  ParamEvalResult(
    schema: schema, rewrittenScript: rewrittenScript, scene: scene
  )

## Like `evalWithParamsWithRoots` without filesystem restrictions.
proc evalWithParams*(
    script: string,
    overrides: Table[string, float],
    enforceBounds: bool,
    strictManifold: bool,
): ParamEvalResult =
  evalWithParamsWithRoots(script, overrides, enforceBounds, strictManifold, @[])

## Compare two named parameter sets (e.g. a saved preset vs current values) and
## return only the parameters that differ.
func diffParams*(
    baseline: ParamSchema, overrides: Table[string, float]
): seq[ParamDelta] =
  for p in baseline.params:
    if overrides.hasKey(p.name):
      let cur = overrides[p.name]
      if abs(cur - p.default) > 1e-9:
        result.add(ParamDelta(
          name: p.name,
          baseline: p.default,
          current: cur,
          delta: cur - p.default,
        ))
