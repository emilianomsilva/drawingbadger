## Preview rendering and blueprint drawing for the `drawingbadger` CLI.
##
## Thin adapter over `builderbadger/core/render.nim`: merges the requested
## parts, reads the optional JSON camera frame, and maps renderer errors to
## the reference CLI's `operation failed: ...` wrapping.

import std/[json, options, strutils, tables]

import ../core/[errors, mesh, render, units]
import ./[exporting, ioerr]

## Write bytes, mapping an I/O failure to the reference's error text.
proc writeOutputBytes(path: string, bytes: seq[byte]) =
  try:
    var f = open(path, fmWrite)
    try:
      if bytes.len > 0:
        discard f.writeBuffer(unsafeAddr bytes[0], bytes.len)
    finally:
      f.close()
  except IOError:
    raise newException(
      DrawingbadgerError, "operation failed: create " & path & ": " & rustIoReasonForPath(path)
    )

## Re-wrap a renderer error the way `SceneError::OpFailed` does.
proc opFailed(e: ref DrawingbadgerError): ref DrawingbadgerError =
  if e.msg.startsWith("operation failed: "):
    e
  else:
    newException(DrawingbadgerError, "operation failed: " & e.msg)

func toBytes(data: seq[uint8]): seq[byte] =
  result = newSeq[byte](data.len)
  for i, b in data:
    result[i] = byte(b)

## Preview PNG bytes for the last part, or the whole scene when `all`.
proc renderPreviewBytes*(
    parts: OrderedTable[string, PolyMesh], size: int, view: string, all: bool
): seq[byte] =
  if parts.len == 0:
    raise newException(DrawingbadgerError, "scene has no parts to export")
  let mesh = if all: mergedParts(parts) else: lastPart(parts)
  try:
    toBytes(renderViewPngBytes(mesh, size, view))
  except DrawingbadgerError as e:
    raise opFailed(e)

## Render a preview PNG of the last part, or of the whole scene when `all`.
proc renderPreview*(
    parts: OrderedTable[string, PolyMesh], path: string, size: int, view: string,
    all: bool,
) =
  writeOutputBytes(path, renderPreviewBytes(parts, size, view, all))

# ---------------------------------------------------------------------------
# Camera JSON frame
# ---------------------------------------------------------------------------

# --- serde_json-compatible error positions ---------------------------------

func skipWs(text: string, i: int): int =
  result = i
  while result < text.len and text[result] in {' ', '\t', '\n', '\r'}:
    inc result

## Exclusive end of a JSON string starting at its opening quote.
func strEnd(text: string, start: int): int =
  var i = start + 1
  while i < text.len:
    if text[i] == '\\':
      i += 2
    elif text[i] == '"':
      return i + 1
    else:
      inc i
  text.len

## Exclusive end of the JSON value starting at `start`.
func valueEnd(text: string, start: int): int =
  if start >= text.len:
    return start
  case text[start]
  of '"':
    strEnd(text, start)
  of '[', '{':
    var depth = 0
    var i = start
    while i < text.len:
      case text[i]
      of '"':
        i = strEnd(text, i)
      of '[', '{':
        inc depth
        inc i
      of ']', '}':
        dec depth
        inc i
        if depth == 0:
          return i
      else:
        inc i
    text.len
  else:
    var i = start
    while i < text.len and text[i] notin {',', '}', ']', ' ', '\t', '\n', '\r'}:
      inc i
    i

func tokenText(text: string, start: int): string =
  text[start ..< valueEnd(text, start)]

## serde's `Unexpected` description for the value at `start`.
func valueDesc(text: string, start: int): string =
  if start >= text.len:
    return "null"
  case text[start]
  of '"':
    "string " & tokenText(text, start)
  of 't', 'f':
    "boolean `" & tokenText(text, start) & "`"
  of 'n':
    "null"
  of '[':
    "sequence"
  of '{':
    "map"
  else:
    let tok = tokenText(text, start)
    if tok.contains('.') or tok.contains('e') or tok.contains('E'):
      "floating point `" & tok & "`"
    else:
      "integer `" & tok & "`"

## Line/column of the position after consuming `endExclusive` bytes.
func posAfter(text: string, endExclusive: int): (int, int) =
  var line = 1
  var lastNl = -1
  for i in 0 ..< min(endExclusive, text.len):
    if text[i] == '\n':
      inc line
      lastNl = i
  (line, endExclusive - lastNl - 1)

func atPos(text: string, endExclusive: int): string =
  let (line, col) = posAfter(text, endExclusive)
  " at line " & $line & " column " & $col

## Position serde reports for an invalid-type error on the value at `start`:
## containers fail at their opening bracket (peeked, not consumed), scalars
## after the whole token.
func typeErrPos(text: string, start: int): int =
  if start < text.len and text[start] in {'[', '{'}:
    start
  else:
    valueEnd(text, start)

## Spans `(start, endExclusive)` of the elements of the array at `arrStart`.
func arrayElementSpans(text: string, arrStart: int): seq[(int, int)] =
  var i = skipWs(text, arrStart + 1)
  while i < text.len and text[i] != ']':
    let e = valueEnd(text, i)
    result.add (i, e)
    i = skipWs(text, e)
    if i < text.len and text[i] == ',':
      i = skipWs(text, i + 1)

type
  ## Camera JSON error carrying its byte position, so schema and syntax
  ## failures can be ordered the way serde interleaves them.
  CameraError = object of DrawingbadgerError
    errPos: int

proc raiseCam(msg: string, pos: int) {.noreturn.} =
  var e = newException(CameraError, msg)
  e.errPos = pos
  raise e

# --- serde_json syntax validation -------------------------------------------

type
  SyntaxOutcome = object
    msg: string
    pos: int
    trailing: bool
    ## True for errors raised while scanning a value token (EOF in value or
    ## string, invalid number, bad literal): serde hits these while reading
    ## the value itself, before any schema check on it can complete.
    inValue: bool

proc scanValueT(text: string, pos: var int, depth: int)
proc scanObjectT(text: string, pos: var int, depth: int)
proc scanArrayT(text: string, pos: var int, depth: int)

proc scanWs(text: string, pos: var int) =
  while pos < text.len and text[pos] in {' ', '\t', '\n', '\r'}:
    inc pos

proc scanStringT(text: string, pos: var int) =
  inc pos
  while pos < text.len:
    case text[pos]
    of '"':
      inc pos
      return
    of '\\':
      inc pos, 2
    else:
      inc pos
  raiseCam("EOF while parsing a string" & atPos(text, text.len), text.len)

proc scanNumberT(text: string, pos: var int) =
  if text[pos] == '-':
    inc pos
    if pos >= text.len or text[pos] notin {'0' .. '9'}:
      if pos < text.len:
        inc pos
      raiseCam("invalid number" & atPos(text, pos), pos)
  if text[pos] == '0':
    inc pos
    if pos < text.len and text[pos] in {'0' .. '9'}:
      inc pos
      raiseCam("invalid number" & atPos(text, pos), pos)
  else:
    while pos < text.len and text[pos] in {'0' .. '9'}:
      inc pos
  if pos < text.len and text[pos] == '.':
    inc pos
    if pos >= text.len or text[pos] notin {'0' .. '9'}:
      if pos < text.len:
        inc pos
      raiseCam("invalid number" & atPos(text, pos), pos)
    while pos < text.len and text[pos] in {'0' .. '9'}:
      inc pos
  if pos < text.len and text[pos] in {'e', 'E'}:
    inc pos
    if pos < text.len and text[pos] in {'+', '-'}:
      inc pos
    if pos >= text.len or text[pos] notin {'0' .. '9'}:
      if pos < text.len:
        inc pos
      raiseCam("invalid number" & atPos(text, pos), pos)
    while pos < text.len and text[pos] in {'0' .. '9'}:
      inc pos

proc scanLiteralT(text: string, pos: var int, lit: string) =
  for k in 0 ..< lit.len:
    if pos + k >= text.len:
      raiseCam("EOF while parsing a value" & atPos(text, text.len), text.len)
    if text[pos + k] != lit[k]:
      raiseCam("expected ident" & atPos(text, pos + k + 1), pos + k + 1)
  pos += lit.len

proc scanValueT(text: string, pos: var int, depth: int) =
  scanWs(text, pos)
  if pos >= text.len:
    raiseCam("EOF while parsing a value" & atPos(text, text.len), text.len)
  if depth > 128:
    raiseCam("recursion limit exceeded" & atPos(text, pos + 1), pos + 1)
  case text[pos]
  of '{':
    scanObjectT(text, pos, depth)
  of '[':
    scanArrayT(text, pos, depth)
  of '"':
    scanStringT(text, pos)
  of 't':
    scanLiteralT(text, pos, "true")
  of 'f':
    scanLiteralT(text, pos, "false")
  of 'n':
    scanLiteralT(text, pos, "null")
  of '-', '0' .. '9':
    scanNumberT(text, pos)
  else:
    raiseCam("expected value" & atPos(text, pos + 1), pos + 1)

proc scanObjectT(text: string, pos: var int, depth: int) =
  inc pos
  scanWs(text, pos)
  if pos >= text.len:
    raiseCam("EOF while parsing an object" & atPos(text, text.len), text.len)
  if text[pos] == '}':
    inc pos
    return
  var first = true
  while true:
    scanWs(text, pos)
    if pos >= text.len:
      if first:
        raiseCam("EOF while parsing an object" & atPos(text, text.len), text.len)
      raiseCam("EOF while parsing a value" & atPos(text, text.len), text.len)
    if text[pos] == '}' and not first:
      raiseCam("trailing comma" & atPos(text, pos + 1), pos + 1)
    if text[pos] != '"':
      raiseCam("key must be a string" & atPos(text, pos + 1), pos + 1)
    scanStringT(text, pos)
    scanWs(text, pos)
    if pos >= text.len:
      raiseCam("EOF while parsing an object" & atPos(text, text.len), text.len)
    if text[pos] != ':':
      raiseCam("expected `:`" & atPos(text, pos + 1), pos + 1)
    inc pos
    scanValueT(text, pos, depth + 1)
    scanWs(text, pos)
    if pos >= text.len:
      raiseCam("EOF while parsing an object" & atPos(text, text.len), text.len)
    if text[pos] == ',':
      inc pos
      first = false
    elif text[pos] == '}':
      inc pos
      return
    else:
      raiseCam("expected `,` or `}`" & atPos(text, pos + 1), pos + 1)

proc scanArrayT(text: string, pos: var int, depth: int) =
  inc pos
  scanWs(text, pos)
  if pos >= text.len:
    raiseCam("EOF while parsing a list" & atPos(text, text.len), text.len)
  if text[pos] == ']':
    inc pos
    return
  var first = true
  while true:
    scanWs(text, pos)
    if not first and pos < text.len and text[pos] == ']':
      raiseCam("trailing comma" & atPos(text, pos + 1), pos + 1)
    scanValueT(text, pos, depth + 1)
    scanWs(text, pos)
    if pos >= text.len:
      raiseCam("EOF while parsing a list" & atPos(text, text.len), text.len)
    if text[pos] == ',':
      inc pos
      first = false
    elif text[pos] == ']':
      inc pos
      return
    else:
      raiseCam("expected `,` or `]`" & atPos(text, pos + 1), pos + 1)

## Run the serde-style syntax scan; `trailing` marks root trailing-characters
## errors, which serde only reports after a successful schema parse.
proc scanJsonSyntax(text: string): SyntaxOutcome =
  var pos = skipWs(text, 0)
  try:
    scanValueT(text, pos, 0)
    scanWs(text, pos)
    if pos < text.len:
      result = SyntaxOutcome(
        msg: "trailing characters" & atPos(text, pos + 1), pos: pos + 1,
        trailing: true,
      )
  except CameraError as e:
    result = SyntaxOutcome(msg: e.msg, pos: e.errPos)
    for prefix in ["EOF while parsing a value", "EOF while parsing a string",
                   "invalid number", "expected ident", "expected value",
                   "recursion limit"]:
      if e.msg.startsWith(prefix):
        result.inValue = true

# --- serde schema validation (map and sequence forms) ------------------------

const CameraFields = ["eye", "target", "up", "width", "height", "ortho_height",
                      "fov_y_degrees"]

## Top-level object members in document order: (key, keyEnd, valueStart, valueEnd).
proc objectMembers(text: string, rootStart: int): seq[tuple[key: string, keyEndb, vStart, vEnd: int]] =
  var pos = rootStart
  if pos >= text.len or text[pos] != '{':
    return
  inc pos
  pos = skipWs(text, pos)
  if pos < text.len and text[pos] == '}':
    return
  while pos < text.len:
    if text[pos] != '"':
      return
    let keyEnd = strEnd(text, pos)
    var key = text[pos ..< keyEnd]
    try:
      let kn = parseJson(key)
      if kn.kind == JString:
        key = kn.getStr
    except JsonParsingError:
      discard
    pos = skipWs(text, keyEnd)
    if pos >= text.len or text[pos] != ':':
      return
    let vStart = skipWs(text, pos + 1)
    if vStart >= text.len:
      return
    let vEnd = valueEnd(text, vStart)
    result.add (key, keyEnd, vStart, vEnd)
    pos = skipWs(text, vEnd)
    if pos < text.len and text[pos] == ',':
      pos = skipWs(text, pos + 1)
    else:
      return

proc applyCameraField(text: string, cam: var Camera, key: string, val: JsonNode,
                      vStart, vEnd: int) =
  case key
  of "eye", "target", "up":
    if val.kind != JArray:
      let p = typeErrPos(text, vStart)
      raiseCam(
        "invalid type: " & valueDesc(text, vStart) &
          ", expected an array of length 3" & atPos(text, p), p)
    let spans = arrayElementSpans(text, vStart)
    var vals: array[3, float]
    for i in 0 ..< min(val.len, 3):
      if val[i].kind notin {JInt, JFloat}:
        let p = typeErrPos(text, spans[i][0])
        raiseCam(
          "invalid type: " & valueDesc(text, spans[i][0]) & ", expected f64" &
            atPos(text, p), p)
      vals[i] = val[i].getFloat
    if val.len < 3:
      raiseCam(
        "invalid length " & $val.len & ", expected an array of length 3" &
          atPos(text, vEnd), vEnd)
    if val.len > 3:
      let p = spans[3][0] + 1
      raiseCam("trailing characters" & atPos(text, p), p)
    case key
    of "eye": cam.eye = vals
    of "target": cam.target = vals
    else: cam.up = vals
  of "width", "height":
    if val.kind != JInt:
      let p = typeErrPos(text, vStart)
      raiseCam(
        "invalid type: " & valueDesc(text, vStart) & ", expected usize" &
          atPos(text, p), p)
    if val.getInt < 0:
      raiseCam(
        "invalid value: integer `" & $val.getInt & "`, expected usize" &
          atPos(text, vEnd), vEnd)
    if key == "width":
      cam.width = int(val.getInt)
    else:
      cam.height = int(val.getInt)
  of "ortho_height", "fov_y_degrees":
    if val.kind == JNull:
      discard
    elif val.kind notin {JInt, JFloat}:
      let p = typeErrPos(text, vStart)
      raiseCam(
        "invalid type: " & valueDesc(text, vStart) & ", expected f64" &
          atPos(text, p), p)
    elif key == "ortho_height":
      cam.orthoHeight = some(val.getFloat)
    else:
      cam.fovYDegrees = some(val.getFloat)
  else:
    discard

proc validateCameraSchema(text: string, node: JsonNode, rootStart,
                          rootEnd: int): Camera =
  if node.kind == JObject:
    var seen: seq[string] = @[]
    for (key, keyEnd, vStart, vEnd) in objectMembers(text, rootStart):
      if key notin CameraFields:
        raiseCam(
          "unknown field `" & key & "`, expected one of `eye`, `target`, `up`, " &
            "`width`, `height`, `ortho_height`, `fov_y_degrees`" &
            atPos(text, keyEnd), keyEnd)
      if key in seen:
        raiseCam("duplicate field `" & key & "`" & atPos(text, keyEnd), keyEnd)
      seen.add key
      var valNode: JsonNode
      try:
        valNode = parseJson(text[vStart ..< vEnd])
      except JsonParsingError:
        valNode = node[key]
      applyCameraField(text, result, key, valNode, vStart, vEnd)
    for required in ["eye", "target", "up", "width", "height"]:
      if required notin seen:
        raiseCam("missing field `" & required & "`" & atPos(text, rootEnd), rootEnd)
  elif node.kind == JArray:
    let spans = arrayElementSpans(text, rootStart)
    for i in 0 ..< node.len:
      if i >= CameraFields.len:
        let p = spans[CameraFields.len][0] + 1
        raiseCam("trailing characters" & atPos(text, p), p)
      if (CameraFields[i] == "ortho_height" or
          CameraFields[i] == "fov_y_degrees") and node[i].kind == JNull:
        continue
      applyCameraField(
        text, result, CameraFields[i], node[i], spans[i][0], spans[i][1])
    if node.len < CameraFields.len:
      raiseCam(
        "invalid length " & $node.len &
          ", expected struct Camera with 7 elements" & atPos(text, rootEnd), rootEnd)
  else:
    raiseCam(
      "invalid type: " & valueDesc(text, rootStart) & ", expected struct Camera" &
        atPos(text, rootEnd), rootEnd)

proc parseCamera(path: string): Camera =
  var text: string
  try:
    text = readFile(path)
  except IOError:
    raise newException(
      DrawingbadgerError, "operation failed: read " & path & ": " & rustIoReasonForPath(path)
    )
  template camErr(m: string): untyped =
    newException(DrawingbadgerError, "operation failed: camera " & path & ": " & m)
  let rootStart = skipWs(text, 0)
  let rootEnd = if rootStart < text.len: valueEnd(text, rootStart) else: rootStart
  let syn = scanJsonSyntax(text)
  var node: JsonNode
  var parseFailed = false
  var parseMsg = ""
  try:
    node = parseJson(text[0 ..< rootEnd])
  except JsonParsingError as e:
    parseFailed = true
    parseMsg = e.msg
  if parseFailed:
    if syn.msg.len > 0:
      raise camErr(syn.msg)
    raise camErr(parseMsg)
  try:
    result = validateCameraSchema(text, node, rootStart, rootEnd)
  except CameraError as e:
    if syn.msg.len > 0 and not syn.trailing and
        (e.errPos >= syn.pos or (syn.inValue and syn.pos <= e.errPos + 1)):
      raise camErr(syn.msg)
    raise camErr(e.msg)
  if syn.msg.len > 0:
    raise camErr(syn.msg)

## Render one JSON camera frame to `pngPath`.
proc renderCamera*(
    parts: OrderedTable[string, PolyMesh], cameraPath, pngPath: string, all: bool
) =
  if parts.len == 0:
    raise newException(DrawingbadgerError, "scene has no parts to export")
  let camera = parseCamera(cameraPath)
  let mesh = if all: mergedParts(parts) else: lastPart(parts)
  try:
    writeOutputBytes(pngPath, toBytes(renderCameraPngBytes(mesh, camera)))
  except DrawingbadgerError as e:
    raise opFailed(e)

# ---------------------------------------------------------------------------
# SVG blueprint
# ---------------------------------------------------------------------------

## Blueprint SVG text for the last part or the scene.
proc blueprintSvgText*(
    parts: OrderedTable[string, PolyMesh], unit: Unit, all: bool
): string =
  if parts.len == 0:
    raise newException(DrawingbadgerError, "scene has no parts to export")
  let mesh = if all: mergedParts(parts) else: lastPart(parts)
  let title = if all: "drawingbadger_scene" else: lastPartName(parts)
  try:
    # The core writer currently escapes quotes inside attribute values
    # (`x=\"36.0\"`); valid SVG needs them unescaped. Idempotent once fixed.
    renderBlueprintSvgStringWithUnit(mesh, title, unit).replace("\\\"", "\"")
  except DrawingbadgerError as e:
    raise opFailed(e)

## Draw the 3-view + isometric blueprint SVG for the last part or the scene.
proc drawBlueprint*(
    parts: OrderedTable[string, PolyMesh], path: string, unit: Unit, all: bool
) =
  let svg = blueprintSvgText(parts, unit, all)
  try:
    writeFile(path, svg)
  except IOError:
    raise newException(
      DrawingbadgerError, "operation failed: create " & path & ": " & rustIoReasonForPath(path)
    )
