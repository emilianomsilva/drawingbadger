## C-ABI (pointer/length) binding layer for the wasm bridge.
##
## Port of the `#[no_mangle] pub extern "C"` surface in
## `drawingbadger-wasm/src/lib.rs`. Every Rust export maps 1:1 to a Nim proc whose
## `exportc` name is the Rust symbol and whose signature mirrors the Rust
## C ABI (`u32` ids/flags, `usize` lengths as `csize_t`, `*const u8` as
## `ptr uint8`). The Nim-side names carry a `C` suffix to avoid clashing
## with the string/bytes-level procs in `session.nim`:
##
## | Rust symbol                       | Nim proc                      |
## |-----------------------------------|-------------------------------|
## | `drawingbadger_alloc`                    | `drawingbadgerAlloc`                 |
## | `drawingbadger_dealloc`                  | `drawingbadgerDealloc`               |
## | `drawingbadger_result_ptr`               | `drawingbadgerResultPtr`             |
## | `drawingbadger_result_len`               | `drawingbadgerResultLenC`            |
## | `drawingbadger_result_is_err`            | `drawingbadgerResultIsErrC`          |
## | `drawingbadger_spec`                     | `drawingbadgerSpecC`                 |
## | `drawingbadger_spec_topic`               | `drawingbadgerSpecTopicC`            |
## | `drawingbadger_session_new`              | `drawingbadgerSessionNewC`           |
## | `drawingbadger_session_set_unit`         | `drawingbadgerSessionSetUnitC`       |
## | `drawingbadger_session_free`             | `drawingbadgerSessionFreeC`          |
## | `drawingbadger_session_insert_asset`     | `drawingbadgerSessionInsertAssetC`   |
## | `drawingbadger_session_eval`             | `drawingbadgerSessionEvalC`          |
## | `drawingbadger_session_eval_with_unit`   | `drawingbadgerSessionEvalWithUnitC`  |
## | `drawingbadger_session_inspect`          | `drawingbadgerSessionInspectC`       |
## | `drawingbadger_session_inspect_part`     | `drawingbadgerSessionInspectPartC`   |
## | `drawingbadger_session_sync_status`      | `drawingbadgerSessionSyncStatusC`    |
## | `drawingbadger_session_lint`             | `drawingbadgerSessionLintC`          |
## | `drawingbadger_session_tx`               | `drawingbadgerSessionTxC`            |
## | `drawingbadger_session_export`           | `drawingbadgerSessionExportC`        |
## | `drawingbadger_session_export_scene`     | `drawingbadgerSessionExportSceneC`   |
## | `drawingbadger_session_export_scene_format` | `drawingbadgerSessionExportSceneFormatC` |
## | `drawingbadger_session_export_png_view`  | `drawingbadgerSessionExportPngViewC` |
## | `drawingbadger_session_export_scene_png` | `drawingbadgerSessionExportScenePngC` |
## | `drawingbadger_session_export_view_png`  | `drawingbadgerSessionExportViewPngC` |
## | `drawingbadger_session_export_scene_png_view` | `drawingbadgerSessionExportScenePngViewC` |
## | `drawingbadger_session_mark_rendered`    | `drawingbadgerSessionMarkRenderedC`  |
## | `drawingbadger_session_export_scene_svg` | `drawingbadgerSessionExportSceneSvgC` |
## | `drawingbadger_session_invariants`       | `drawingbadgerSessionInvariantsC`    |
## | `drawingbadger_session_features`         | `drawingbadgerSessionFeaturesC`      |
##
## Memory/ownership mirrors Rust: `drawingbadger_alloc(len)` returns a buffer of
## at least `len.max(1)` bytes owned by the caller, released with
## `drawingbadger_dealloc(ptr, len)` using the same length. The result buffer is
## owned by the bridge and replaced by every call that sets a result;
## `drawingbadger_result_ptr` borrows it until the next such call, so hosts must
## copy the bytes out first. Two documented deviations: an empty result
## returns a null `drawingbadger_result_ptr` (Rust returns the empty Vec's
## dangling pointer; with length 0 the pointer value is never read), and
## an allocation request larger than `isize::MAX` returns null instead of
## aborting the process the way `Vec::with_capacity` would.
##
## Invalid UTF-8 reports Rust's exact `Utf8Error` Display text prefixed
## with `invalid utf-8: `, including the maximal-subpart invalid-unit
## length and the `incomplete utf-8 byte sequence` form for truncated
## input. The validator mirrors `cad/errors.nim`'s `rustUtf8Error`
## logic, inlined here so the wasm layer does not depend on `cad/`.

import std/options

import ./session

type
  WasmBindError = object of CatchableError
    ## Pointer/length contract violation, reported through the result
    ## buffer like every other bridge error (Rust returns `Err(String)`).

# ---------------------------------------------------------------------------
# Caller-memory readers (Rust `read_utf8` / `read_bytes`)
# ---------------------------------------------------------------------------

proc copyFromPtr(src: ptr uint8, len: csize_t): seq[byte] =
  result = newSeq[byte](int(len))
  if len > 0:
    copyMem(addr result[0], src, int(len))

## Rust `core::str::Utf8Error` Display text for `bytes` (empty when valid):
## `invalid utf-8 sequence of {len} bytes from index {valid_up_to}`, or
## `incomplete utf-8 byte sequence from index {valid_up_to}` when the input
## ends mid-sequence. `len` is the maximal subpart of the ill-formed
## sequence. Mirrors `cad/errors.nim`'s `rustUtf8Error` (inlined to keep
## this layer free of a `cad/` dependency).
func rustUtf8ErrorText(bytes: string): string =
  let n = bytes.len
  var i = 0
  while i < n:
    let b0 = ord(bytes[i])
    if b0 < 0x80:
      inc i
      continue
    if b0 in 0xC2 .. 0xDF:
      if i + 1 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 1]) notin 0x80 .. 0xBF:
        return "invalid utf-8 sequence of 1 bytes from index " & $i
      i += 2
      continue
    if b0 in 0xE0 .. 0xEF:
      let lo = if b0 == 0xE0: 0xA0 else: 0x80
      let hi = if b0 == 0xED: 0x9F else: 0xBF
      if i + 1 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 1]) notin lo .. hi:
        return "invalid utf-8 sequence of 1 bytes from index " & $i
      if i + 2 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 2]) notin 0x80 .. 0xBF:
        return "invalid utf-8 sequence of 2 bytes from index " & $i
      i += 3
      continue
    if b0 in 0xF0 .. 0xF4:
      let lo = if b0 == 0xF0: 0x90 else: 0x80
      let hi = if b0 == 0xF4: 0x8F else: 0xBF
      if i + 1 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 1]) notin lo .. hi:
        return "invalid utf-8 sequence of 1 bytes from index " & $i
      if i + 2 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 2]) notin 0x80 .. 0xBF:
        return "invalid utf-8 sequence of 2 bytes from index " & $i
      if i + 3 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 3]) notin 0x80 .. 0xBF:
        return "invalid utf-8 sequence of 3 bytes from index " & $i
      i += 4
      continue
    return "invalid utf-8 sequence of 1 bytes from index " & $i
  ""

## Reads a caller-provided UTF-8 byte slice. Zero length never touches the
## pointer; a null pointer with non-zero length and over-long slices are
## errors with Rust's exact messages.
proc readUtf8(src: ptr uint8, len: csize_t): string =
  if len == 0:
    return ""
  if src == nil:
    raise newException(WasmBindError, "null pointer with non-zero length")
  if len > csize_t(high(int)):
    raise newException(
      WasmBindError, "slice length " & $len & " exceeds isize::MAX")
  let text = bytesToStr(copyFromPtr(src, len))
  let utf8Err = rustUtf8ErrorText(text)
  if utf8Err.len > 0:
    raise newException(WasmBindError, "invalid utf-8: " & utf8Err)
  text

## Copies a caller-provided byte slice. Unlike `readUtf8`, a null pointer
## with non-zero length yields empty bytes (Rust `read_bytes` asymmetry,
## preserved).
proc readBytes(src: ptr uint8, len: csize_t): seq[byte] =
  if len == 0 or src == nil:
    return @[]
  if len > csize_t(high(int)):
    raise newException(
      WasmBindError, "slice length " & $len & " exceeds isize::MAX")
  copyFromPtr(src, len)

template guarded(body: untyped): untyped =
  try:
    result = body
  except CatchableError as e:
    result = setErr(e.msg)

# ---------------------------------------------------------------------------
# Allocator & result accessors (Rust `drawingbadger_alloc/dealloc/result_*`)
# ---------------------------------------------------------------------------

## Allocates a buffer of at least `max(len, 1)` bytes. Caller-owned; pair
## with `drawingbadgerDealloc` using the same length.
proc drawingbadgerAlloc*(len: csize_t): ptr uint8 {.exportc: "drawingbadger_alloc", cdecl, dynlib.} =
  if len > csize_t(high(int)):
    return nil
  cast[ptr uint8](alloc(max(int(len), 1)))

## Frees a buffer previously returned by `drawingbadgerAlloc` with the same length.
## Nim's `dealloc` does not take the block size (malloc knows it), so `len`
## is accepted for ABI symmetry with Rust's `Vec::from_raw_parts` contract
## and otherwise ignored.
proc drawingbadgerDealloc*(ptrArg: ptr uint8, len: csize_t) {.
    exportc: "drawingbadger_dealloc", cdecl, dynlib.} =
  discard len
  if ptrArg != nil:
    dealloc(ptrArg)

## Borrowed pointer to the current result bytes (null when empty; valid
## until the next result-setting call).
proc drawingbadgerResultPtr*(): ptr uint8 {.exportc: "drawingbadger_result_ptr", cdecl, dynlib.} =
  if wasmState.resultBuf.len == 0:
    nil
  else:
    cast[ptr uint8](unsafeAddr wasmState.resultBuf[0])

proc drawingbadgerResultLenC*(): uint32 {.exportc: "drawingbadger_result_len", cdecl, dynlib.} =
  drawingbadgerResultLen()

proc drawingbadgerResultIsErrC*(): uint32 {.exportc: "drawingbadger_result_is_err", cdecl, dynlib.} =
  drawingbadgerResultIsErr()

# ---------------------------------------------------------------------------
# Spec & sessions (Rust `drawingbadger_spec`, `drawingbadger_spec_topic`, `drawingbadger_session_*`)
# ---------------------------------------------------------------------------

proc drawingbadgerSpecC*(dialect: uint32, gbnf: uint32): uint32 {.
    exportc: "drawingbadger_spec", cdecl, dynlib.} =
  drawingbadgerSpec(dialect, gbnf)

proc drawingbadgerSpecTopicC*(topicPtr: ptr uint8, topicLen: csize_t): uint32 {.
    exportc: "drawingbadger_spec_topic", cdecl, dynlib.} =
  guarded:
    drawingbadgerSpecTopic(readUtf8(topicPtr, topicLen))

proc drawingbadgerSessionNewC*(): uint32 {.exportc: "drawingbadger_session_new", cdecl, dynlib.} =
  drawingbadgerSessionNew()

proc drawingbadgerSessionSetUnitC*(
    id: uint32, unitPtr: ptr uint8, unitLen: csize_t): uint32 {.
    exportc: "drawingbadger_session_set_unit", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionSetUnit(id, readUtf8(unitPtr, unitLen))

proc drawingbadgerSessionFreeC*(id: uint32) {.
    exportc: "drawingbadger_session_free", cdecl, dynlib.} =
  drawingbadgerSessionFree(id)

proc drawingbadgerSessionInsertAssetC*(
    id: uint32, namePtr: ptr uint8, nameLen: csize_t,
    dataPtr: ptr uint8, dataLen: csize_t): uint32 {.
    exportc: "drawingbadger_session_insert_asset", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionInsertAsset(
      id, readUtf8(namePtr, nameLen), readBytes(dataPtr, dataLen))

proc drawingbadgerSessionEvalC*(
    id: uint32, codePtr: ptr uint8, codeLen: csize_t,
    dialect: uint32, strict: uint32): uint32 {.
    exportc: "drawingbadger_session_eval", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionEval(id, readUtf8(codePtr, codeLen), dialect, strict)

proc drawingbadgerSessionEvalWithUnitC*(
    id: uint32, codePtr: ptr uint8, codeLen: csize_t,
    dialect: uint32, strict: uint32,
    unitPtr: ptr uint8, unitLen: csize_t): uint32 {.
    exportc: "drawingbadger_session_eval_with_unit", cdecl, dynlib.} =
  guarded:
    let unit =
      if unitPtr == nil:
        none(string)
      else:
        some(readUtf8(unitPtr, unitLen))
    drawingbadgerSessionEvalWithUnit(
      id, readUtf8(codePtr, codeLen), dialect, strict, unit)

proc drawingbadgerSessionSolveC*(id: uint32, pinnedPtr: ptr uint8,
    pinnedLen: csize_t, clearance: float64, seat: uint32): uint32 {.
    exportc: "drawingbadger_session_solve", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionSolve(
      id, readUtf8(pinnedPtr, pinnedLen), clearance, seat)

proc drawingbadgerSessionFuseC*(id: uint32): uint32 {.
    exportc: "drawingbadger_session_fuse", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionFuse(id)

proc drawingbadgerSessionInspectC*(id: uint32): uint32 {.
    exportc: "drawingbadger_session_inspect", cdecl, dynlib.} =
  drawingbadgerSessionInspect(id)

proc drawingbadgerSessionInspectPartC*(
    id: uint32, partPtr: ptr uint8, partLen: csize_t): uint32 {.
    exportc: "drawingbadger_session_inspect_part", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionInspectPart(id, readUtf8(partPtr, partLen))

proc drawingbadgerSessionSyncStatusC*(id: uint32): uint32 {.
    exportc: "drawingbadger_session_sync_status", cdecl, dynlib.} =
  drawingbadgerSessionSyncStatus(id)

proc drawingbadgerSessionLintC*(id: uint32, includeRawBox: uint32): uint32 {.
    exportc: "drawingbadger_session_lint", cdecl, dynlib.} =
  drawingbadgerSessionLint(id, includeRawBox)

proc drawingbadgerSessionTxC*(
    id: uint32, actionPtr: ptr uint8, actionLen: csize_t,
    tagPtr: ptr uint8, tagLen: csize_t): uint32 {.
    exportc: "drawingbadger_session_tx", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionTx(
      id, readUtf8(actionPtr, actionLen), readUtf8(tagPtr, tagLen))

proc drawingbadgerSessionExportC*(
    id: uint32, extPtr: ptr uint8, extLen: csize_t,
    partPtr: ptr uint8, partLen: csize_t, size: uint32): uint32 {.
    exportc: "drawingbadger_session_export", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionExport(
      id, readUtf8(extPtr, extLen), readUtf8(partPtr, partLen), size)

proc drawingbadgerSessionExportSceneC*(id: uint32): uint32 {.
    exportc: "drawingbadger_session_export_scene", cdecl, dynlib.} =
  drawingbadgerSessionExportScene(id)

proc drawingbadgerSessionExportSceneFormatC*(
    id: uint32, extPtr: ptr uint8, extLen: csize_t): uint32 {.
    exportc: "drawingbadger_session_export_scene_format", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionExportSceneFormat(id, readUtf8(extPtr, extLen))

proc drawingbadgerSessionExportPngViewC*(
    id: uint32, partPtr: ptr uint8, partLen: csize_t,
    viewPtr: ptr uint8, viewLen: csize_t, size: uint32): uint32 {.
    exportc: "drawingbadger_session_export_png_view", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionExportPngView(
      id, readUtf8(partPtr, partLen), readUtf8(viewPtr, viewLen), size)

proc drawingbadgerSessionExportScenePngC*(id: uint32, size: uint32): uint32 {.
    exportc: "drawingbadger_session_export_scene_png", cdecl, dynlib.} =
  drawingbadgerSessionExportScenePng(id, size)

proc drawingbadgerSessionExportViewPngC*(
    id: uint32, partPtr: ptr uint8, partLen: csize_t, size: uint32,
    viewPtr: ptr uint8, viewLen: csize_t, isScene: uint32): uint32 {.
    exportc: "drawingbadger_session_export_view_png", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionExportViewPng(
      id, readUtf8(partPtr, partLen), size,
      readUtf8(viewPtr, viewLen), isScene)

proc drawingbadgerSessionExportScenePngViewC*(
    id: uint32, viewPtr: ptr uint8, viewLen: csize_t, size: uint32): uint32 {.
    exportc: "drawingbadger_session_export_scene_png_view", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionExportScenePngView(id, readUtf8(viewPtr, viewLen), size)

proc drawingbadgerSessionMarkRenderedC*(id: uint32): uint32 {.
    exportc: "drawingbadger_session_mark_rendered", cdecl, dynlib.} =
  drawingbadgerSessionMarkRendered(id)

proc drawingbadgerSessionExportSceneSvgC*(id: uint32): uint32 {.
    exportc: "drawingbadger_session_export_scene_svg", cdecl, dynlib.} =
  drawingbadgerSessionExportSceneSvg(id)

proc drawingbadgerSessionInvariantsC*(
    id: uint32, partPtr: ptr uint8, partLen: csize_t): uint32 {.
    exportc: "drawingbadger_session_invariants", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionInvariants(id, readUtf8(partPtr, partLen))

proc drawingbadgerSessionFeaturesC*(
    id: uint32, partPtr: ptr uint8, partLen: csize_t): uint32 {.
    exportc: "drawingbadger_session_features", cdecl, dynlib.} =
  guarded:
    drawingbadgerSessionFeatures(id, readUtf8(partPtr, partLen))

