## Input loading and scene export for the CAD companion crate.
##
## Port of `drawingbadger-cad/src/lib.rs` on top of the kernel `Scene`:
## `.drawingbadger`/`.step`/`.stp`/`.glb`/`.obj`/`.stl` inputs and scene export back
## to `.glb`/`.step`/`.3mf`/`.stl`/`.obj`/`.svg`/`.png`.

import std/[os, strutils]
import ../core/[errors, fs_roots, importers, mesh, scene]
import ./[errors, script, step_import]

type
  LoadedKind* = enum
    lkMesh
    lkScene

  ## Loaded CAD input: one mesh or a named-part scene.
  LoadedCadInput* = object
    case kind*: LoadedKind
    of lkMesh:
      mesh*: PolyMesh
    of lkScene:
      scene*: Scene

func meshInput*(m: PolyMesh): LoadedCadInput =
  LoadedCadInput(kind: lkMesh, mesh: m)

func sceneInput*(s: Scene): LoadedCadInput =
  LoadedCadInput(kind: lkScene, scene: s)

## Strip leading `.` characters (Rust `str::trim_start_matches('.')`).
func trimStartDots*(s: string): string =
  var i = 0
  while i < s.len and s[i] == '.':
    inc i
  s[i .. ^1]

## Byte view of a Nim string (UTF-8 or arbitrary bytes).
func stringToBytes*(s: string): seq[byte] =
  result = newSeq[byte](s.len)
  for i, ch in s:
    result[i] = byte(ch)

## Rust `Path::extension()` (lower-cased by callers): `None` becomes `""`,
## a leading-dot file name like `.obj` has no extension, and a trailing dot
## yields an empty extension.
func rustExtension*(path: string): string =
  let fname = path.lastPathPart()
  var lastDot = -1
  for i, c in fname:
    if c == '.':
      lastDot = i
  if lastDot <= 0:
    ""
  else:
    fname[lastDot + 1 .. ^1]

## String view of a byte buffer.
func bytesToString*(bytes: openArray[byte]): string =
  result = newString(bytes.len)
  for i, b in bytes:
    result[i] = char(b)

# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------

## Load geometry from raw bytes given a file extension (or inline Drawingbadger-Pipe
## script when `ext` is `"drawingbadger"`). `load()`/`import()` inside a script may
## only read under `roots`.
proc loadCadBytesWithRoots*(
    bytes: string, ext: string, roots: seq[string]
): LoadedCadInput =
  let other = trimStartDots(ext).toLowerAscii()
  case other
  of "step", "stp":
    let utf8Err = rustUtf8Error(bytes)
    if utf8Err.len > 0:
      raise newException(StepParseError, "non-UTF8 STEP file: " & utf8Err)
    let imported = importStepBytes(bytes)
    sceneInput(imported.scene)
  of "glb", "obj", "stl":
    # Rust maps the core importer's `String` error to `CadError::InvalidGeometry`.
    try:
      meshInput(importMeshBytes(stringToBytes(bytes), ext))
    except DrawingbadgerError as e:
      raise newException(InvalidGeometryError, e.msg)
  of "drawingbadger", "sculta", "":
    let utf8Err = rustUtf8Error(bytes)
    if utf8Err.len > 0:
      raise newException(LangError, "non-UTF8 Drawingbadger script: " & utf8Err)
    let s = evalDrawingbadgerScene(bytes, false, roots)
    if s.partNames().len == 0:
      raise newException(InvalidGeometryError, "Drawingbadger-Pipe script produced no parts")
    sceneInput(s)
  else:
    raise newException(
      InvalidOptionError,
      "unsupported input extension '." & other &
        "' (supported: .drawingbadger, .step, .stp, .glb, .obj, .stl)",
    )

## Load geometry from raw bytes given a file extension (unrestricted).
proc loadCadBytes*(bytes: string, ext: string): LoadedCadInput =
  loadCadBytesWithRoots(bytes, ext, @[])

## Load a `.drawingbadger`, `.step`/`.stp`, `.glb`, `.obj`, or `.stl` file from disk,
## restricting reads to `roots`.
proc loadCadPathWithRoots*(path: string, roots: seq[string]): LoadedCadInput =
  # Rust maps a root refusal to `CadError::Io(PermissionDenied, msg)`.
  try:
    checkInsideRoots(roots, path, "input path")
  except DrawingbadgerError as e:
    raise newException(CadIoError, e.msg)
  let ext = rustExtension(path).toLowerAscii()
  var bytes: string
  try:
    bytes = readFile(path)
  except IOError:
    let code = osLastError()
    raise newException(
      CadIoError, osErrorMsg(code) & " (os error " & $int(code) & ")")
  except OSError as e:
    raise newException(
      CadIoError,
      osErrorMsg(OSErrorCode(e.errorCode)) & " (os error " & $int(e.errorCode) & ")")
  loadCadBytesWithRoots(bytes, ext, roots)

## Load a file from disk (unrestricted).
proc loadCadPath*(path: string): LoadedCadInput =
  loadCadPathWithRoots(path, @[])

## Load either a file path on disk or an inline Drawingbadger-Pipe script string,
## restricting file reads to `roots`.
proc loadCadPathOrInlineWithRoots*(
    input: string, roots: seq[string]
): LoadedCadInput =
  let trimmed = input.strip()
  if trimmed.len == 0:
    raise newException(InvalidGeometryError, "empty input")
  if not trimmed.contains('\n'):
    if fileExists(trimmed):
      return loadCadPathWithRoots(trimmed, roots)
  if trimmed.startsWith("ISO-10303-21;"):
    let imported = importStepBytes(trimmed)
    return sceneInput(imported.scene)
  let s = evalDrawingbadgerScene(trimmed, false, roots)
  if s.partNames().len == 0:
    raise newException(InvalidGeometryError, "Drawingbadger-Pipe script produced no parts")
  sceneInput(s)

## Load either a file path on disk or an inline script (unrestricted).
proc loadCadPathOrInline*(input: string): LoadedCadInput =
  loadCadPathOrInlineWithRoots(input, @[])

# ---------------------------------------------------------------------------
# Export
# ---------------------------------------------------------------------------

## Rust `io::Error` display text for a Nim `IOError` from a core exporter.
proc ioErrText(e: ref IOError): string =
  let code = osLastError()
  if int(code) != 0:
    osErrorMsg(code) & " (os error " & $int(code) & ")"
  else:
    e.msg

## Export a scene to `.glb`, `.step`/`.stp`, `.3mf`, `.stl`, `.obj`, `.svg`, or
## `.png`. Returns the number of bytes written.
##
## An unsupported extension raises `CadExportError` (`CadError::Export`);
## failures inside a supported exporter surface as `CadSceneError`
## (`CadError::Scene`), matching Rust's `?` conversions in
## `export_scene_to_path`.
proc exportSceneToPath*(
    s: Scene, outPath, view: string, size: int
): int =
  let ext = rustExtension(outPath).toLowerAscii()
  case ext
  of "png":
    try:
      s.renderPreviewSceneView(outPath, size, view)
    except DrawingbadgerError as e:
      raise newException(CadSceneError, e.msg)
    except IOError as e:
      raise newException(
        CadSceneError,
        "operation failed: create " & outPath & ": " & ioErrText(e))
    try:
      int(getFileSize(outPath))
    except IOError as e:
      raise newException(CadIoError, ioErrText(e))
  of "svg":
    try:
      s.exportBlueprintSvgScene(outPath)
    except DrawingbadgerError as e:
      raise newException(CadSceneError, e.msg)
    except IOError as e:
      raise newException(
        CadSceneError,
        "operation failed: create " & outPath & ": " & ioErrText(e))
    try:
      int(getFileSize(outPath))
    except IOError as e:
      raise newException(CadIoError, ioErrText(e))
  of "glb", "step", "stp", "3mf", "stl", "obj":
    try:
      s.exportScenePath(outPath)
    except DrawingbadgerError as e:
      raise newException(CadSceneError, e.msg)
    except IOError as e:
      raise newException(
        CadSceneError, "operation failed: " & ioErrText(e))
  else:
    raise newException(
      CadExportError,
      "unsupported export extension '." & ext &
        "' (supported: .glb, .step, .stp, .3mf, .stl, .obj, .svg, .png)",
    )
