## JavaScript binding layer for the Nim JS backend (`--backend:js`).
##
## Nim's JS backend has no linear memory and no host pointers, so the
## C-ABI `(ptr, len)` signatures of `wasm_bindings.nim` cannot be expressed
## there. This layer instead mirrors every session procedure of
## `session.nim` with JS-native `string`/`int32` parameters, reusing the
## same result-buffer protocol: each call returns the result length
## (`drawingbadger_result_len`), `drawingbadger_result_is_err` reports errors, and the
## host reads the payload through the JS-only `drawingbadger_result_string`
## accessor (the C-ABI equivalent is `drawingbadger_result_ptr` + length).
##
## Exported JS names match the Rust C symbols exactly (`drawingbadger_spec`,
## `drawingbadger_session_new`, ...) with two documented exceptions:
##
## - `drawingbadger_alloc`, `drawingbadger_dealloc` and `drawingbadger_result_ptr` have no JS
##   counterpart (no pointers exist in the JS backend).
## - `drawingbadger_session_eval_with_unit` takes an extra `hasUnit` flag
##   because JS `null` vs `""` cannot be distinguished through a Nim
##   `string` parameter; `hasUnit == 0` is the null unit pointer.
##
## Build (the full engine compiles under `--backend:js`):
##
##     nim c --backend:js --path:src \
##       --outdir:build/agent-wasm-js src/builderbadger/wasm/js_bindings.nim
##
## then `require()` the emitted `.js` from Node or load it as a browser
## `<script>`; the exports object is also assigned to `globalThis.DrawingbadgerWasm`.
## `node tools/wasm_js_host_test.js build/agent-wasm-js/js_bindings.js`
## drives the spec/session/eval/solve/inspect flow.
##
## Known JS-backend divergence: boolean assembly (cut/union/fuse) does not
## produce the native single-solid result under `--backend:js` (the u64
## edge keys and table iteration order the kernel relies on are not
## faithfully represented by the JS backend). Eval, inspect, solve and
## export paths run; use the C-ABI wasm build for boolean-heavy work.
## Host strings are converted to Nim's char-code arrays at this boundary
## (see `toNimStr`); asset bytes travel as `\u00XX` code points as below.
## Asset bytes passed to `drawingbadger_session_insert_asset` travel as a Nim
## string, i.e. a JS (UTF-16) string: bytes above 127 must be smuggled as
## `\u00XX` code points (latin-1 style) to survive the round trip. This is
## a JS-backend limitation, not present in the C-ABI layer.

import std/options

import ./session

proc u32Of(x: int32): uint32 {.inline.} =
  uint32(x)

proc i32Of(x: uint32): int32 {.inline.} =
  int32(x)

## Host JS strings index to 1-char strings, while Nim's JS strings are
## arrays of char codes; convert at this boundary (and back for results).
when defined(js):
  {.emit: """globalThis.__dbToNimStr = function(s) {
    if (typeof s !== 'string') return s;
    var out = new Array(s.length);
    for (var i = 0; i < s.length; i++) out[i] = s.charCodeAt(i);
    return out;
  };
  globalThis.__dbToHostStr = function(s) {
    if (typeof s === 'string') return s;
    var out = '';
    for (var i = 0; i < s.length; i++) {
      var c = s[i];
      out += String.fromCharCode(typeof c === 'string' ? c.charCodeAt(0) : c);
    }
    return out;
  };""".}
  proc toNimStr(s: string): string {.importc: "__dbToNimStr".}
  proc toHostStr(s: string): string {.importc: "__dbToHostStr".}
else:
  proc toNimStr(s: string): string = s
  proc toHostStr(s: string): string = s

# ---------------------------------------------------------------------------
# Result accessors (JS names match the C ABI; `drawingbadger_result_string` is
# JS-only because JS cannot dereference `drawingbadger_result_ptr`)
# ---------------------------------------------------------------------------

proc drawingbadgerSpecJs*(dialect: int32, gbnf: int32): int32 {.
    exportc: "drawingbadger_spec".} =
  i32Of(drawingbadgerSpec(u32Of(dialect), u32Of(gbnf)))

proc drawingbadgerSpecTopicJs*(topic: string): int32 {.
    exportc: "drawingbadger_spec_topic".} =
  i32Of(drawingbadgerSpecTopic(toNimStr(topic)))

proc drawingbadgerResultLenJs*(): int32 {.exportc: "drawingbadger_result_len".} =
  i32Of(drawingbadgerResultLen())

proc drawingbadgerResultIsErrJs*(): int32 {.exportc: "drawingbadger_result_is_err".} =
  i32Of(drawingbadgerResultIsErr())

## JS-only: the current result buffer as a string (binary-safe in the
## latin-1 sense described in the module header).
proc drawingbadgerResultStringJs*(): string {.exportc: "drawingbadger_result_string".} =
  toHostStr(resultString())

# ---------------------------------------------------------------------------
# Sessions
# ---------------------------------------------------------------------------

proc drawingbadgerSessionNewJs*(): int32 {.exportc: "drawingbadger_session_new".} =
  i32Of(drawingbadgerSessionNew())

proc drawingbadgerSessionSetUnitJs*(id: int32, unitStr: string): int32 {.
    exportc: "drawingbadger_session_set_unit".} =
  i32Of(drawingbadgerSessionSetUnit(u32Of(id), toNimStr(unitStr)))

proc drawingbadgerSessionFreeJs*(id: int32) {.exportc: "drawingbadger_session_free".} =
  drawingbadgerSessionFree(u32Of(id))

proc drawingbadgerSessionInsertAssetJs*(
    id: int32, name: string, data: string): int32 {.
    exportc: "drawingbadger_session_insert_asset".} =
  i32Of(drawingbadgerSessionInsertAsset(u32Of(id), toNimStr(name), strToBytes(toNimStr(data))))

proc drawingbadgerSessionEvalJs*(
    id: int32, code: string, dialect: int32, strict: int32): int32 {.
    exportc: "drawingbadger_session_eval".} =
  i32Of(drawingbadgerSessionEval(u32Of(id), toNimStr(code), u32Of(dialect), u32Of(strict)))

proc drawingbadgerSessionEvalWithUnitJs*(
    id: int32, code: string, dialect: int32, strict: int32,
    hasUnit: int32, unitStr: string): int32 {.
    exportc: "drawingbadger_session_eval_with_unit".} =
  let unit =
    if hasUnit == 0: none(string) else: some(toNimStr(unitStr))
  i32Of(drawingbadgerSessionEvalWithUnit(
    u32Of(id), toNimStr(code), u32Of(dialect), u32Of(strict), unit))

proc drawingbadgerSessionSolveJs*(id: int32, pinnedJson: string,
    clearance: float, seat: int32): int32 {.
    exportc: "drawingbadger_session_solve".} =
  i32Of(drawingbadgerSessionSolve(
    u32Of(id), toNimStr(pinnedJson), float64(clearance), u32Of(seat)))

proc drawingbadgerSessionFuseJs*(id: int32): int32 {.
    exportc: "drawingbadger_session_fuse".} =
  i32Of(drawingbadgerSessionFuse(u32Of(id)))

proc drawingbadgerSessionInspectJs*(id: int32): int32 {.
    exportc: "drawingbadger_session_inspect".} =
  i32Of(drawingbadgerSessionInspect(u32Of(id)))

proc drawingbadgerSessionInspectPartJs*(id: int32, part: string): int32 {.
    exportc: "drawingbadger_session_inspect_part".} =
  i32Of(drawingbadgerSessionInspectPart(u32Of(id), toNimStr(part)))

proc drawingbadgerSessionSyncStatusJs*(id: int32): int32 {.
    exportc: "drawingbadger_session_sync_status".} =
  i32Of(drawingbadgerSessionSyncStatus(u32Of(id)))

proc drawingbadgerSessionLintJs*(id: int32, includeRawBox: int32): int32 {.
    exportc: "drawingbadger_session_lint".} =
  i32Of(drawingbadgerSessionLint(u32Of(id), u32Of(includeRawBox)))

proc drawingbadgerSessionTxJs*(
    id: int32, action: string, tag: string): int32 {.
    exportc: "drawingbadger_session_tx".} =
  i32Of(drawingbadgerSessionTx(u32Of(id), toNimStr(action), toNimStr(tag)))

proc drawingbadgerSessionExportJs*(
    id: int32, ext: string, part: string, size: int32): int32 {.
    exportc: "drawingbadger_session_export".} =
  i32Of(drawingbadgerSessionExport(u32Of(id), toNimStr(ext), toNimStr(part), u32Of(size)))

proc drawingbadgerSessionExportSceneJs*(id: int32): int32 {.
    exportc: "drawingbadger_session_export_scene".} =
  i32Of(drawingbadgerSessionExportScene(u32Of(id)))

proc drawingbadgerSessionExportSceneFormatJs*(id: int32, ext: string): int32 {.
    exportc: "drawingbadger_session_export_scene_format".} =
  i32Of(drawingbadgerSessionExportSceneFormat(u32Of(id), toNimStr(ext)))

proc drawingbadgerSessionExportPngViewJs*(
    id: int32, part: string, view: string, size: int32): int32 {.
    exportc: "drawingbadger_session_export_png_view".} =
  i32Of(drawingbadgerSessionExportPngView(u32Of(id), toNimStr(part), toNimStr(view), u32Of(size)))

proc drawingbadgerSessionExportScenePngJs*(id: int32, size: int32): int32 {.
    exportc: "drawingbadger_session_export_scene_png".} =
  i32Of(drawingbadgerSessionExportScenePng(u32Of(id), u32Of(size)))

proc drawingbadgerSessionExportViewPngJs*(
    id: int32, part: string, size: int32, view: string,
    isScene: int32): int32 {.
    exportc: "drawingbadger_session_export_view_png".} =
  i32Of(drawingbadgerSessionExportViewPng(
    u32Of(id), toNimStr(part), u32Of(size), toNimStr(view), u32Of(isScene)))

proc drawingbadgerSessionExportScenePngViewJs*(
    id: int32, view: string, size: int32): int32 {.
    exportc: "drawingbadger_session_export_scene_png_view".} =
  i32Of(drawingbadgerSessionExportScenePngView(u32Of(id), toNimStr(view), u32Of(size)))

proc drawingbadgerSessionMarkRenderedJs*(id: int32): int32 {.
    exportc: "drawingbadger_session_mark_rendered".} =
  i32Of(drawingbadgerSessionMarkRendered(u32Of(id)))

proc drawingbadgerSessionExportSceneSvgJs*(id: int32): int32 {.
    exportc: "drawingbadger_session_export_scene_svg".} =
  i32Of(drawingbadgerSessionExportSceneSvg(u32Of(id)))

proc drawingbadgerSessionInvariantsJs*(id: int32, part: string): int32 {.
    exportc: "drawingbadger_session_invariants".} =
  i32Of(drawingbadgerSessionInvariants(u32Of(id), toNimStr(part)))

proc drawingbadgerSessionFeaturesJs*(id: int32, part: string): int32 {.
    exportc: "drawingbadger_session_features".} =
  i32Of(drawingbadgerSessionFeatures(u32Of(id), toNimStr(part)))

# ---------------------------------------------------------------------------
# JS module surface (CommonJS + global), JS target only
# ---------------------------------------------------------------------------

when defined(js):
  proc exposeDrawingbadgerWasm() =
    {.emit: """
globalThis.DrawingbadgerWasm = {
  drawingbadger_spec: drawingbadger_spec,
  drawingbadger_spec_topic: drawingbadger_spec_topic,
  drawingbadger_result_len: drawingbadger_result_len,
  drawingbadger_result_is_err: drawingbadger_result_is_err,
  drawingbadger_result_string: drawingbadger_result_string,
  drawingbadger_session_new: drawingbadger_session_new,
  drawingbadger_session_set_unit: drawingbadger_session_set_unit,
  drawingbadger_session_free: drawingbadger_session_free,
  drawingbadger_session_insert_asset: drawingbadger_session_insert_asset,
  drawingbadger_session_eval: drawingbadger_session_eval,
  drawingbadger_session_eval_with_unit: drawingbadger_session_eval_with_unit,
  drawingbadger_session_solve: drawingbadger_session_solve,
  drawingbadger_session_fuse: drawingbadger_session_fuse,
  drawingbadger_session_inspect: drawingbadger_session_inspect,
  drawingbadger_session_inspect_part: drawingbadger_session_inspect_part,
  drawingbadger_session_sync_status: drawingbadger_session_sync_status,
  drawingbadger_session_lint: drawingbadger_session_lint,
  drawingbadger_session_tx: drawingbadger_session_tx,
  drawingbadger_session_export: drawingbadger_session_export,
  drawingbadger_session_export_scene: drawingbadger_session_export_scene,
  drawingbadger_session_export_scene_format: drawingbadger_session_export_scene_format,
  drawingbadger_session_export_png_view: drawingbadger_session_export_png_view,
  drawingbadger_session_export_scene_png: drawingbadger_session_export_scene_png,
  drawingbadger_session_export_view_png: drawingbadger_session_export_view_png,
  drawingbadger_session_export_scene_png_view: drawingbadger_session_export_scene_png_view,
  drawingbadger_session_mark_rendered: drawingbadger_session_mark_rendered,
  drawingbadger_session_export_scene_svg: drawingbadger_session_export_scene_svg,
  drawingbadger_session_invariants: drawingbadger_session_invariants,
  drawingbadger_session_features: drawingbadger_session_features
};
if (typeof module !== 'undefined' && module.exports) { module.exports = globalThis.DrawingbadgerWasm; }
""".}
    discard

  exposeDrawingbadgerWasm()
