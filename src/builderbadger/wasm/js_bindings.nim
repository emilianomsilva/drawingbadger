## JavaScript binding layer for the Nim JS backend (`--backend:js`).
##
## Nim's JS backend has no linear memory and no host pointers, so the
## C-ABI `(ptr, len)` signatures of `wasm_bindings.nim` cannot be expressed
## there. This layer instead mirrors every session procedure of
## `session.nim` with JS-native `string`/`int32` parameters, reusing the
## same result-buffer protocol: each call returns the result length
## (`sculta_result_len`), `sculta_result_is_err` reports errors, and the
## host reads the payload through the JS-only `sculta_result_string`
## accessor (the C-ABI equivalent is `sculta_result_ptr` + length).
##
## Exported JS names match the Rust C symbols exactly (`sculta_spec`,
## `sculta_session_new`, ...) with two documented exceptions:
##
## - `sculta_alloc`, `sculta_dealloc` and `sculta_result_ptr` have no JS
##   counterpart (no pointers exist in the JS backend).
## - `sculta_session_eval_with_unit` takes an extra `hasUnit` flag
##   because JS `null` vs `""` cannot be distinguished through a Nim
##   `string` parameter; `hasUnit == 0` is the null unit pointer.
##
## Build (verified shape for trivial programs; see the crate report for
## the full-engine blockers):
##
##     nim c --backend:js --path:src \
##       --outdir:build/agent-wasm-js src/builderbadger/wasm/js_bindings.nim
##
## then `require()` the emitted `.js` from Node or load it as a browser
## `<script>`; the exports object is also assigned to `globalThis.ScultaWasm`.
## Asset bytes passed to `sculta_session_insert_asset` travel as a Nim
## string, i.e. a JS (UTF-16) string: bytes above 127 must be smuggled as
## `\u00XX` code points (latin-1 style) to survive the round trip. This is
## a JS-backend limitation, not present in the C-ABI layer.

import std/options

import ./session

proc u32Of(x: int32): uint32 {.inline.} =
  uint32(x)

proc i32Of(x: uint32): int32 {.inline.} =
  int32(x)

# ---------------------------------------------------------------------------
# Result accessors (JS names match the C ABI; `sculta_result_string` is
# JS-only because JS cannot dereference `sculta_result_ptr`)
# ---------------------------------------------------------------------------

proc scultaSpecJs*(dialect: int32, gbnf: int32): int32 {.
    exportc: "sculta_spec".} =
  i32Of(scultaSpec(u32Of(dialect), u32Of(gbnf)))

proc scultaSpecTopicJs*(topic: string): int32 {.
    exportc: "sculta_spec_topic".} =
  i32Of(scultaSpecTopic(topic))

proc scultaResultLenJs*(): int32 {.exportc: "sculta_result_len".} =
  i32Of(scultaResultLen())

proc scultaResultIsErrJs*(): int32 {.exportc: "sculta_result_is_err".} =
  i32Of(scultaResultIsErr())

## JS-only: the current result buffer as a string (binary-safe in the
## latin-1 sense described in the module header).
proc scultaResultStringJs*(): string {.exportc: "sculta_result_string".} =
  resultString()

# ---------------------------------------------------------------------------
# Sessions
# ---------------------------------------------------------------------------

proc scultaSessionNewJs*(): int32 {.exportc: "sculta_session_new".} =
  i32Of(scultaSessionNew())

proc scultaSessionSetUnitJs*(id: int32, unitStr: string): int32 {.
    exportc: "sculta_session_set_unit".} =
  i32Of(scultaSessionSetUnit(u32Of(id), unitStr))

proc scultaSessionFreeJs*(id: int32) {.exportc: "sculta_session_free".} =
  scultaSessionFree(u32Of(id))

proc scultaSessionInsertAssetJs*(
    id: int32, name: string, data: string): int32 {.
    exportc: "sculta_session_insert_asset".} =
  i32Of(scultaSessionInsertAsset(u32Of(id), name, strToBytes(data)))

proc scultaSessionEvalJs*(
    id: int32, code: string, dialect: int32, strict: int32): int32 {.
    exportc: "sculta_session_eval".} =
  i32Of(scultaSessionEval(u32Of(id), code, u32Of(dialect), u32Of(strict)))

proc scultaSessionEvalWithUnitJs*(
    id: int32, code: string, dialect: int32, strict: int32,
    hasUnit: int32, unitStr: string): int32 {.
    exportc: "sculta_session_eval_with_unit".} =
  let unit =
    if hasUnit == 0: none(string) else: some(unitStr)
  i32Of(scultaSessionEvalWithUnit(
    u32Of(id), code, u32Of(dialect), u32Of(strict), unit))

proc scultaSessionInspectJs*(id: int32): int32 {.
    exportc: "sculta_session_inspect".} =
  i32Of(scultaSessionInspect(u32Of(id)))

proc scultaSessionInspectPartJs*(id: int32, part: string): int32 {.
    exportc: "sculta_session_inspect_part".} =
  i32Of(scultaSessionInspectPart(u32Of(id), part))

proc scultaSessionSyncStatusJs*(id: int32): int32 {.
    exportc: "sculta_session_sync_status".} =
  i32Of(scultaSessionSyncStatus(u32Of(id)))

proc scultaSessionLintJs*(id: int32, includeRawBox: int32): int32 {.
    exportc: "sculta_session_lint".} =
  i32Of(scultaSessionLint(u32Of(id), u32Of(includeRawBox)))

proc scultaSessionTxJs*(
    id: int32, action: string, tag: string): int32 {.
    exportc: "sculta_session_tx".} =
  i32Of(scultaSessionTx(u32Of(id), action, tag))

proc scultaSessionExportJs*(
    id: int32, ext: string, part: string, size: int32): int32 {.
    exportc: "sculta_session_export".} =
  i32Of(scultaSessionExport(u32Of(id), ext, part, u32Of(size)))

proc scultaSessionExportSceneJs*(id: int32): int32 {.
    exportc: "sculta_session_export_scene".} =
  i32Of(scultaSessionExportScene(u32Of(id)))

proc scultaSessionExportSceneFormatJs*(id: int32, ext: string): int32 {.
    exportc: "sculta_session_export_scene_format".} =
  i32Of(scultaSessionExportSceneFormat(u32Of(id), ext))

proc scultaSessionExportPngViewJs*(
    id: int32, part: string, view: string, size: int32): int32 {.
    exportc: "sculta_session_export_png_view".} =
  i32Of(scultaSessionExportPngView(u32Of(id), part, view, u32Of(size)))

proc scultaSessionExportScenePngJs*(id: int32, size: int32): int32 {.
    exportc: "sculta_session_export_scene_png".} =
  i32Of(scultaSessionExportScenePng(u32Of(id), u32Of(size)))

proc scultaSessionExportViewPngJs*(
    id: int32, part: string, size: int32, view: string,
    isScene: int32): int32 {.
    exportc: "sculta_session_export_view_png".} =
  i32Of(scultaSessionExportViewPng(
    u32Of(id), part, u32Of(size), view, u32Of(isScene)))

proc scultaSessionExportScenePngViewJs*(
    id: int32, view: string, size: int32): int32 {.
    exportc: "sculta_session_export_scene_png_view".} =
  i32Of(scultaSessionExportScenePngView(u32Of(id), view, u32Of(size)))

proc scultaSessionMarkRenderedJs*(id: int32): int32 {.
    exportc: "sculta_session_mark_rendered".} =
  i32Of(scultaSessionMarkRendered(u32Of(id)))

proc scultaSessionExportSceneSvgJs*(id: int32): int32 {.
    exportc: "sculta_session_export_scene_svg".} =
  i32Of(scultaSessionExportSceneSvg(u32Of(id)))

proc scultaSessionInvariantsJs*(id: int32, part: string): int32 {.
    exportc: "sculta_session_invariants".} =
  i32Of(scultaSessionInvariants(u32Of(id), part))

proc scultaSessionFeaturesJs*(id: int32, part: string): int32 {.
    exportc: "sculta_session_features".} =
  i32Of(scultaSessionFeatures(u32Of(id), part))

# ---------------------------------------------------------------------------
# JS module surface (CommonJS + global), JS target only
# ---------------------------------------------------------------------------

when defined(js):
  proc exposeScultaWasm() =
    {.emit: """
globalThis.ScultaWasm = {
  sculta_spec: sculta_spec,
  sculta_spec_topic: sculta_spec_topic,
  sculta_result_len: sculta_result_len,
  sculta_result_is_err: sculta_result_is_err,
  sculta_result_string: sculta_result_string,
  sculta_session_new: sculta_session_new,
  sculta_session_set_unit: sculta_session_set_unit,
  sculta_session_free: sculta_session_free,
  sculta_session_insert_asset: sculta_session_insert_asset,
  sculta_session_eval: sculta_session_eval,
  sculta_session_eval_with_unit: sculta_session_eval_with_unit,
  sculta_session_inspect: sculta_session_inspect,
  sculta_session_inspect_part: sculta_session_inspect_part,
  sculta_session_sync_status: sculta_session_sync_status,
  sculta_session_lint: sculta_session_lint,
  sculta_session_tx: sculta_session_tx,
  sculta_session_export: sculta_session_export,
  sculta_session_export_scene: sculta_session_export_scene,
  sculta_session_export_scene_format: sculta_session_export_scene_format,
  sculta_session_export_png_view: sculta_session_export_png_view,
  sculta_session_export_scene_png: sculta_session_export_scene_png,
  sculta_session_export_view_png: sculta_session_export_view_png,
  sculta_session_export_scene_png_view: sculta_session_export_scene_png_view,
  sculta_session_mark_rendered: sculta_session_mark_rendered,
  sculta_session_export_scene_svg: sculta_session_export_scene_svg,
  sculta_session_invariants: sculta_session_invariants,
  sculta_session_features: sculta_session_features
};
if (typeof module !== 'undefined' && module.exports) { module.exports = globalThis.ScultaWasm; }
""".}
    discard

  exposeScultaWasm()
