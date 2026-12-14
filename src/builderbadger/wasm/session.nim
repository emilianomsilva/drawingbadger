## Zero-dependency WebAssembly C-ABI bridge state & session logic for `drawingbadger`
## (runs in Node.js, Deno, Bun, and browsers).
##
## Port of `drawingbadger-wasm/src/lib.rs`. The Rust crate is a thin C-ABI shell over
## one global `WasmState` (thread-local): every exported function either
## returns a session id directly (`drawingbadger_session_new`) or recomputes a
## result buffer and returns its length; the host then reads the buffer via
## `drawingbadger_result_ptr`/`drawingbadger_result_len` and checks `drawingbadger_result_is_err`.
## This module ports that control flow 1:1 at the Nim string/bytes level
## (callers pass `string`/`seq[byte]` instead of `(ptr, len)` pairs). The
## pointer/length C-ABI surface with the exact Rust symbol names lives in
## `wasm_bindings.nim`; the JavaScript-backend surface in `js_bindings.nim`.
##
## Two deliberate deviations from the Rust shell, both forced by the port's
## split scene types (see `mcp/session.nim` for the same bridge):
##
## - Evaluation runs on `lang/scene.nim`'s `LangScene` (the Rust crate's
##   single `drawingbadger_core::Scene` is split into lang + core scenes in Nim).
##   Exports, lint, invariants and features mirror the language scene into
##   a throwaway kernel `core/scene.nim` `Scene` on demand, exactly like
##   the MCP session's `toCoreScene`.
## - A raised Nim exception sets the error buffer instead of trapping the
##   wasm module the way a Rust panic would; the session survives.
##
## Memory/ownership (mirrors the Rust contract): `wasmState.resultBuf` is
## owned by this module and replaced by the next call; hosts must copy the
## bytes out (via `drawingbadger_result_ptr`/`drawingbadger_result_len`) before calling
## any other `drawingbadger_*` function. Session ids are never reused until the
## `u32` counter wraps (then `insert` overwrites, as in Rust).

import std/[algorithm, json, options, strutils, tables, times]

when not defined(js):
  import std/math

import ../core/[assembly, errors, features, instancing, invariants, mesh,
  render, spatial, units, vecmath]
import ../core/scene as coreScene
import ../lang/[pipe, scene, specs]
import ../mcp/jsoncodec

type
  ## One hosted scene plus its render/export freshness marks. The marks live
  ## here (not on the mirrored kernel scene, which is rebuilt per call)
  ## because `LangScene` carries no render/export revision slots; this is
  ## the same split the MCP `Session` uses.
  WasmSession* = ref object
    scene*: LangScene
    lastRendered*: Option[uint64]
    lastExported*: Option[uint64]

  ## Global bridge state, mirroring Rust's thread-local `WasmState`.
  ## `sessions` is a `BTreeMap<u32, Scene>` in Rust; a `Table` is used here
  ## because no caller-visible iteration order depends on the key order
  ## (part-name orderings come from the scene itself).
  WasmState* = object
    nextId*: uint32
    sessions*: Table[uint32, WasmSession]
    resultBuf*: seq[byte]
    resultIsErr*: uint32

## The single global state (Rust: `thread_local! { static STATE }`). The
## wasm target is single-threaded; natively this is a plain global, so
## concurrent native threads would share it — do not share across threads.
var wasmState* = WasmState(
  nextId: 1'u32,
  sessions: initTable[uint32, WasmSession](),
  resultBuf: @[],
  resultIsErr: 0'u32,
)

# ---------------------------------------------------------------------------
# Result buffer helpers (Rust `WasmState::set_ok_bytes/set_ok_str/set_err`)
# ---------------------------------------------------------------------------

## Bytes of a string without encoding interpretation (binary-safe).
when defined(js):
  # Host JS strings index to 1-char strings and Nim's JS `ord(char)` is a
  # no-op on them (BigInt(char) then throws); read codes via charCodeAt.
  {.emit: """globalThis.__dbCharCode = function(s, i) {
    if (typeof s === 'string') return s.charCodeAt(i);
    var c = s[i];
    return typeof c === 'string' ? c.charCodeAt(0) : c;
  };""".}
  proc jsCharCode(s: string, i: int): int {.importc: "__dbCharCode".}
  proc strToBytes*(s: string): seq[byte] =
    result = newSeq[byte](s.len)
    for i in 0 ..< s.len:
      result[i] = byte(jsCharCode(s, i) and 0xFF)
else:
  proc strToBytes*(s: string): seq[byte] =
    result = newSeq[byte](s.len)
    for i, c in s:
      result[i] = byte(ord(c))

## String of raw bytes without encoding interpretation (binary-safe).
proc bytesToStr*(b: seq[byte]): string =
  result = newString(b.len)
  for i, x in b:
    result[i] = char(x)

proc setOkBytes(bytes: seq[byte]): uint32 =
  wasmState.resultBuf = bytes
  wasmState.resultIsErr = 0'u32
  uint32(bytes.len)

proc setOkStr(s: string): uint32 =
  setOkBytes(strToBytes(s))

## Set the error buffer and return its length (Rust `set_err`).
proc setErr*(msg: string): uint32 =
  wasmState.resultBuf = strToBytes(msg)
  wasmState.resultIsErr = 1'u32
  uint32(wasmState.resultBuf.len)

## Length in bytes of the current result (truncated to `u32`, as in Rust).
proc drawingbadgerResultLen*(): uint32 =
  uint32(wasmState.resultBuf.len)

## `1` when the current result is an error message, else `0`.
proc drawingbadgerResultIsErr*(): uint32 =
  wasmState.resultIsErr

## Copy of the current result buffer (host convenience; the C-ABI reads the
## same bytes via `drawingbadger_result_ptr`/`drawingbadger_result_len`).
proc resultBytes*(): seq[byte] =
  wasmState.resultBuf

## Current result buffer as a string (binary-safe; see `strToBytes`).
proc resultString*(): string =
  bytesToStr(wasmState.resultBuf)

proc getSession(id: uint32): Option[WasmSession] =
  if wasmState.sessions.hasKey(id):
    some(wasmState.sessions[id])
  else:
    none(WasmSession)

proc invalidSession(id: uint32): uint32 =
  setErr("invalid session id " & $id)

# ---------------------------------------------------------------------------
# Session freshness (mirrors core `Scene::sync_status` over session marks)
# ---------------------------------------------------------------------------

proc isStaleSinceRender(w: WasmSession): bool =
  w.lastRendered.isSome and w.lastRendered.get < w.scene.revision

proc isStaleSinceExport(w: WasmSession): bool =
  w.lastExported.isSome and w.lastExported.get < w.scene.revision

proc markRendered(w: WasmSession) =
  w.lastRendered = some(w.scene.revision)

proc markExported(w: WasmSession) =
  w.lastExported = some(w.scene.revision)

## Compact verification/export freshness summary (None unless stale when
## `onlyIfStale` is set). Same format as `coreScene.syncStatus`, but over
## the session's marks and the language scene's revision.
proc syncText(w: WasmSession, onlyIfStale: bool): Option[string] =
  let staleR = w.isStaleSinceRender
  let staleE = w.isStaleSinceExport
  if onlyIfStale and not staleR and not staleE:
    return none(string)
  let fmtSlot = proc(label: string, rev: Option[uint64]): string =
    if rev.isNone:
      label & "=none"
    elif rev.get == w.scene.revision:
      label & "=r" & $rev.get & "(ok)"
    else:
      label & "=r" & $rev.get & "(stale)"
  some("sync: rev=r" & $w.scene.revision & " " & fmtSlot("render", w.lastRendered) &
    " " & fmtSlot("export", w.lastExported))

## Observation text with the trailing sync line when stale (the kernel
## `Scene::observe` embeds it; `LangScene::observe` does not know the marks).
proc observeText(w: WasmSession): string =
  result = w.scene.observe(
    0.0, none(OrderedTable[string, MeshInvariants])).text
  let sync = w.syncText(true)
  if sync.isSome:
    result.add "\n" & sync.get

proc consumedHelperNames(w: WasmSession): seq[string] =
  for name in w.scene.consumed:
    if w.scene.parts.hasKey(name):
      result.add name
  result.sort()

# ---------------------------------------------------------------------------
# Kernel mirror (same bridge as `mcp/session.nim`'s `toCoreScene`)
# ---------------------------------------------------------------------------

## Mirror the language scene into the kernel `Scene` so exports, lint,
## invariants and features use the reference implementation. Instance
## entries carry their prototype mesh, so only the first entry's mesh and
## each entry's transform are needed.
proc toCoreScene(w: WasmSession): coreScene.Scene =
  result = coreScene.newScene()
  result.unit = w.scene.unit
  result.exportSettings.pivot = w.scene.exportSettings.pivot
  result.exportSettings.smoothDeg = w.scene.exportSettings.smoothDeg
  var names = w.scene.partNames()
  let last = w.scene.lastPartName()
  if last.isSome:
    var ordered: seq[string] = @[]
    for n in names:
      if n != last.get:
        ordered.add n
    ordered.add last.get
    names = ordered
  for name in names:
    discard coreScene.setPart(result, name, w.scene.parts[name].mesh)
  for name, group in w.scene.partGroups:
    coreScene.setPartGroup(result, name, group)
  for name, value in w.scene.scalars:
    coreScene.setScalar(result, name, value)
  for name in w.scene.consumed:
    coreScene.markConsumedOperand(result, name)
  for setName, entries in w.scene.instances:
    if entries.len == 0:
      continue
    var proto: PolyMesh
    if entries[0].mesh.verts.len > 0 or entries[0].mesh.faces.len > 0:
      proto = entries[0].mesh
    elif w.scene.parts.hasKey(setName):
      proto = w.scene.parts[setName].mesh
    else:
      continue
    var transforms: seq[Trs] = @[]
    for entry in entries:
      transforms.add entry.trs
    var group = none(string)
    if entries[0].group.isSome:
      group = entries[0].group
    discard coreScene.addInstances(result, setName, proto, transforms, group)
  for note in w.scene.queryNotes:
    coreScene.pushNote(result, note)
  for warn in w.scene.evalWarnings:
    coreScene.pushWarning(result, warn)

# ---------------------------------------------------------------------------
# JSON payloads (serde shapes; serialized via the MCP serde-compatible codec)
# ---------------------------------------------------------------------------

proc featuresJson(feats: MeshFeatures): JsonNode =
  var planes = newJArray()
  for p in feats.planes:
    planes.add %*{
      "orientation": p.orientation,
      "normal": @[p.normal[0], p.normal[1], p.normal[2]],
      "offset": p.offset,
      "area": p.area,
      "centroid": @[p.centroid[0], p.centroid[1], p.centroid[2]],
      "bbox_min": @[p.bboxMin[0], p.bboxMin[1], p.bboxMin[2]],
      "bbox_max": @[p.bboxMax[0], p.bboxMax[1], p.bboxMax[2]],
      "span": @[p.span[0], p.span[1], p.span[2]],
      "face_count": p.faceCount,
    }
  var cylinders = newJArray()
  for c in feats.cylinders:
    cylinders.add %*{
      "kind": c.kind,
      "axis_label": c.axisLabel,
      "axis": @[c.axis[0], c.axis[1], c.axis[2]],
      "center": @[c.center[0], c.center[1], c.center[2]],
      "radius": c.radius,
      "diameter": c.diameter,
      "height": c.height,
      "arc_deg": c.arcDeg,
      "face_count": c.faceCount,
    }
  var wall = newJNull()
  if feats.wallThickness.isSome:
    let wt = feats.wallThickness.get
    wall = %*{
      "min": wt.min,
      "p01": wt.p01,
      "median": wt.median,
      "samples": wt.samples,
    }
  %*{
    "bbox_min": @[feats.bboxMin[0], feats.bboxMin[1], feats.bboxMin[2]],
    "bbox_max": @[feats.bboxMax[0], feats.bboxMax[1], feats.bboxMax[2]],
    "size": @[feats.size[0], feats.size[1], feats.size[2]],
    "center": @[feats.center[0], feats.center[1], feats.center[2]],
    "surface_area": feats.surfaceArea,
    "symmetry": @[feats.symmetry[0], feats.symmetry[1], feats.symmetry[2]],
    "wall_thickness": wall,
    "planes": planes,
    "cylinders": cylinders,
  }

proc partOptOf(part: string): Option[string] =
  if part.len == 0: none(string) else: some(part)

proc normalizedView(view: string): string =
  let t = view.strip()
  if t.len == 0: "quad" else: t

proc pngSize(size: uint32): int =
  if size == 0'u32: 512 else: int(size)

# ---------------------------------------------------------------------------
# Spec (Rust `drawingbadger_spec` / `drawingbadger_spec_topic`)
# ---------------------------------------------------------------------------

## Return the language spec (dialect: 0=pipe, 1=compact) or the GBNF
## grammar (`gbnf != 0` wins over the dialect, as in Rust).
proc drawingbadgerSpec*(dialect: uint32, gbnf: uint32): uint32 =
  let text =
    if gbnf != 0'u32:
      SPEC_PIPE_GBNF
    elif dialect == 1'u32:
      SPEC_COMPACT
    else:
      SPEC_PIPE
  setOkStr(text)

## Return the progressive on-demand domain spec for `topic`
## (`deform|curves|uv|remesh|scene|bim|assembly`, plus the port's `normals` alias).
proc drawingbadgerSpecTopic*(topic: string): uint32 =
  try:
    setOkStr(specTopic(topic))
  except CatchableError as e:
    setErr(e.msg)

# ---------------------------------------------------------------------------
# Sessions (Rust `drawingbadger_session_new/set_unit/free/insert_asset`)
# ---------------------------------------------------------------------------

## Create a sandboxed session (filesystem import disabled) and return its
## id. Ids increase with `u32` wrapping, clamped away from `0`, and the
## result buffer is left untouched (as in Rust).
proc drawingbadgerSessionNew*(): uint32 =
  let id = wasmState.nextId
  let next = uint32((uint64(id) + 1) and 0xFFFF_FFFF'u64)
  wasmState.nextId = max(next, 1'u32)
  let scene = newLangScene()
  scene.allowFsImport = false
  wasmState.sessions[id] = WasmSession(
    scene: scene, lastRendered: none(uint64), lastExported: none(uint64))
  id

## Set the model unit for a session (`m`, `cm`, `mm`, `um`, `in`, `ft`);
## the result is the unit symbol. The unit is parsed before the session
## lookup, matching the Rust error order.
proc drawingbadgerSessionSetUnit*(id: uint32, unitStr: string): uint32 =
  var unit: Unit
  try:
    unit = parseUnit(unitStr)
  except CatchableError as e:
    return setErr(e.msg)
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  if sess.scene.unit != unit:
    sess.scene.pushUndo()
    sess.scene.unit = unit
    inc sess.scene.revision
  setOkStr(symbol(unit))

## Drop a session; unknown ids are silently ignored and the result buffer
## is left untouched (as in Rust).
proc drawingbadgerSessionFree*(id: uint32) =
  wasmState.sessions.del(id)

## Attach an in-memory binary asset (`.glb`, `.obj`, `.stl`) so
## `load("name")` works inside the sandbox.
proc drawingbadgerSessionInsertAsset*(id: uint32, name: string, data: seq[byte]): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  w.get.scene.insertAsset(name, data)
  setOkStr("OK")

# ---------------------------------------------------------------------------
# Evaluation (Rust `drawingbadger_session_eval` / `drawingbadger_session_eval_with_unit`)
# ---------------------------------------------------------------------------

proc dialectOf(dialect: uint32): Dialect =
  if dialect == 1'u32: dkCompact else: dkPipe

## Evaluate with an optional transactional unit override. `none(string)`
## is the null pointer in the C ABI (no override); `some("")` parses the
## empty unit and fails, exactly like a non-null zero-length slice.
proc drawingbadgerSessionEvalWithUnit*(
    id: uint32, code: string, dialect: uint32, strict: uint32,
    unit: Option[string]): uint32 =
  var unitOpt: Option[Unit]
  if unit.isSome:
    try:
      unitOpt = some(parseUnit(unit.get))
    except CatchableError as e:
      return setErr(e.msg)
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  sess.scene.strictManifold = strict != 0'u32
  let prev = sess.scene.invariantsMap()
  let t0 = epochTime()
  try:
    evalScriptWithUnit(sess.scene, dialectOf(dialect), code, unitOpt)
  except CatchableError as e:
    return setErr(e.msg)
  let elapsedMs = (epochTime() - t0) * 1000.0
  var payload: string
  try:
    payload = toJsonString(sess.scene.observe(elapsedMs, some(prev)).toJson)
  except CatchableError as e:
    payload = toJsonString(%*{"ok": false, "text": "ERR: " & e.msg})
  setOkStr(payload)

## Evaluate a script in a session (dialect: 0 = pipe, 1 = compact);
## the result is the JSON observation on success, the error text otherwise.
proc drawingbadgerSessionEval*(
    id: uint32, code: string, dialect: uint32, strict: uint32): uint32 =
  drawingbadgerSessionEvalWithUnit(id, code, dialect, strict, none(string))

## Resolve collisions in the session (translation-only). `pinnedJson` is
## a JSON array of part/instance names (empty/null means none). The
## result is the solver report; the scene keeps the applied moves.
proc drawingbadgerSessionSolve*(id: uint32, pinnedJson: string,
    clearance: float64, seat: uint32): uint32 =
  var pinned: seq[string] = @[]
  let trimmed = pinnedJson.strip()
  if trimmed.len > 0:
    try:
      let node = parseJson(trimmed)
      if node.kind != JArray:
        return setErr("invalid pinned list: expected a JSON array of strings")
      for item in node.elems:
        if item.kind != JString:
          return setErr("invalid pinned list: expected a JSON array of strings")
        pinned.add item.getStr()
    except CatchableError as e:
      return setErr("invalid pinned list: " & e.msg)
  if not clearance.isFinite or clearance < 0.0:
    return setErr("solve clearance must be a non-negative number")
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  var opts = defaultSolveOptions()
  opts.pinned = pinned
  opts.clearance = clearance
  opts.seatGaps = seat != 0'u32
  try:
    setOkStr(summary(w.get.scene.solveSceneCollisions(opts)))
  except CatchableError as e:
    setErr(e.msg)

## Fuse touching/interpenetrating parts and instances in the session.
## The result is the fuse report; the scene keeps the merged parts.
proc drawingbadgerSessionFuse*(id: uint32): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  try:
    setOkStr(summary(w.get.scene.fuseSceneParts(@[], defaultFuseOptions())))
  except CatchableError as e:
    setErr(e.msg)

# ---------------------------------------------------------------------------
# Inspection (Rust `drawingbadger_session_inspect/inspect_part/sync_status/lint`)
# ---------------------------------------------------------------------------

## Inspect current scene state without mutating it; the result is the JSON
## observation (elapsed `0.0`, no previous-state diff), with the sync line
## appended to the text when the observation does not already carry one.
proc drawingbadgerSessionInspect*(id: uint32): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  var obs = sess.scene.observe(0.0, none(OrderedTable[string, MeshInvariants]))
  if not obs.text.contains("\nsync: "):
    let sync = sess.syncText(false)
    if sync.isSome:
      obs.text.add "\n" & sync.get
  var payload: string
  try:
    payload = toJsonString(obs.toJson)
  except CatchableError as e:
    payload = toJsonString(%*{"ok": false, "text": "ERR: " & e.msg})
  setOkStr(payload)

## Inspect a single named part's invariants, tags, and sync status without
## dumping the full scene (plain text, not JSON).
proc drawingbadgerSessionInspectPart*(id: uint32, part: string): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  try:
    let inv = sess.scene.getInvariants(part)
    var lines: seq[string] = @[summaryLine(inv, part)]
    if sess.scene.unit != DefaultUnit:
      lines.add "unit=" & symbol(sess.scene.unit)
    let sync = sess.syncText(false)
    if sync.isSome:
      lines.add sync.get
    setOkStr(lines.join("\n"))
  except CatchableError as e:
    setErr(e.msg)

## Return JSON sync status (`rev`, `stale_render`, `stale_export`, `parts`,
## `last_part`, `text`, `consumed_helpers`) for a session.
proc drawingbadgerSessionSyncStatus*(id: uint32): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  let last = sess.scene.lastPartName()
  var payload = newJObject()
  payload["rev"] = %int64(sess.scene.revision)
  payload["stale_render"] = %sess.isStaleSinceRender
  payload["stale_export"] = %sess.isStaleSinceExport
  payload["parts"] = %sess.scene.partNames().len
  payload["last_part"] = if last.isSome: %last.get else: newJNull()
  payload["text"] = %sess.syncText(false).get("")
  var helpers = newJArray()
  for name in sess.consumedHelperNames:
    helpers.add %name
  payload["consumed_helpers"] = helpers
  setOkStr(toJsonString(payload))

## Run the deterministic Layer A craftsmanship lint + pairwise contact
## graph; the result is a JSON report with `text` and `critique` fields.
proc drawingbadgerSessionLint*(id: uint32, includeRawBox: uint32): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  var opts = defaultLintOptions()
  opts.includeRawBox = includeRawBox != 0'u32
  let rep = sess.toCoreScene().lint(opts)
  var findings = newJArray()
  for f in rep.findings:
    findings.add %*{
      "severity": (if f.severity == lsWarn: "warn" else: "info"),
      "code": f.code,
      "part": f.part,
      "message": f.message,
    }
  var contacts = newJArray()
  for c in rep.contacts:
    let kind =
      case c.kind
      of ckIntersecting: "Intersecting"
      of ckFlushContact: "FlushContact"
      of ckNearGap: "NearGap"
      of ckDisjoint: "Disjoint"
    contacts.add %*{
      "a": c.a,
      "b": c.b,
      "kind": kind,
      "min_distance": c.minDistance,
    }
  let crit = rep.critiqueText
  var payload = newJObject()
  payload["clean"] = %rep.clean
  payload["findings"] = findings
  payload["contacts"] = contacts
  payload["text"] = %rep.fullText
  payload["critique"] = if crit.isSome: %crit.get else: newJNull()
  setOkStr(toJsonString(payload))

# ---------------------------------------------------------------------------
# Transactions (Rust `drawingbadger_session_tx`)
# ---------------------------------------------------------------------------

## Transactional control: action = `checkpoint|rollback|undo|reset`.
## The tag is trimmed; an empty tag selects the default checkpoint name
## for `checkpoint` and the latest checkpoint for `rollback`.
proc drawingbadgerSessionTx*(id: uint32, action: string, tag: string): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  let trimmed = tag.strip()
  let tagOpt = if trimmed.len == 0: none(string) else: some(trimmed)
  try:
    case action
    of "checkpoint":
      let t = tagOpt.get("default")
      sess.scene.checkpoint(t)
      setOkStr("OK checkpoint '" & t & "' saved (parts=" &
        $sess.scene.partNames().len & ")")
    of "rollback":
      var rolledTag: string
      if tagOpt.isSome:
        sess.scene.rollback(tagOpt.get)
        rolledTag = tagOpt.get
      else:
        let latest = sess.scene.latestCheckpointTag()
        if latest.isNone:
          raise newException(
            DrawingbadgerError,
            "no checkpoints saved (save one with tx checkpoint, or use undo)")
        sess.scene.rollback(latest.get)
        rolledTag = latest.get
      setOkStr("OK rolled back to '" & rolledTag & "'\n" & sess.observeText)
    of "undo":
      sess.scene.undo()
      setOkStr("OK undo\n" & sess.observeText)
    of "reset":
      sess.scene = newLangScene()
      sess.scene.allowFsImport = false
      sess.lastRendered = none(uint64)
      sess.lastExported = none(uint64)
      setOkStr("OK scene reset")
    else:
      setErr("unknown tx action '" & action &
        "' (valid: checkpoint, rollback, undo, reset)")
  except CatchableError as e:
    setErr(e.msg)

# ---------------------------------------------------------------------------
# Export & render (Rust `drawingbadger_session_export*`)
# ---------------------------------------------------------------------------

## Export mesh bytes for format (`glb`, `obj`, `stl`, `3mf`, `step`, `stp`,
## `svg`, `png`). An empty `part` exports the default merged/latest part.
## The extension keeps the Rust normalization: leading `.` characters are
## stripped and the rest lowercased (no whitespace trim).
proc drawingbadgerSessionExport*(
    id: uint32, ext: string, part: string, size: uint32): uint32 =
  let extNorm =
    ext.strip(leading = true, trailing = false, chars = {'.'}).toLowerAscii()
  let partOpt = partOptOf(part)
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  let core = sess.toCoreScene()
  try:
    if extNorm == "glb":
      let bytes = core.exportPartGlbBytes(partOpt)
      sess.markExported()
      return setOkBytes(bytes)
    let mesh = core.mergedMesh(partOpt)
    let isPng = extNorm == "png"
    var bytes: seq[byte]
    if isPng:
      bytes = renderQuadPngBytes(mesh, pngSize(size))
    elif extNorm == "svg":
      let title = partOpt.get("DRAWINGBADGER PART")
      bytes = strToBytes(
        renderBlueprintSvgStringWithUnit(mesh, title, sess.scene.unit))
    else:
      bytes = core.exportMeshBytes(mesh, extNorm)
    if isPng:
      sess.markRendered()
    else:
      sess.markExported()
    setOkBytes(bytes)
  except CatchableError as e:
    setErr(e.msg)

## Export all named scene parts as a multi-node binary glTF 2.0 (`.glb`)
## scene graph.
proc drawingbadgerSessionExportScene*(id: uint32): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  try:
    let bytes = sess.toCoreScene().exportSceneGlbBytes(true)
    sess.markExported()
    setOkBytes(bytes)
  except CatchableError as e:
    setErr(e.msg)

## Export all named scene parts in the requested format (`glb`, `obj`,
## `stl`, `3mf`, `step`, `stp`, `png`, `svg`). Unlike the single-part
## export, the extension is whitespace-trimmed first (as in Rust).
proc drawingbadgerSessionExportSceneFormat*(id: uint32, ext: string): uint32 =
  let extNorm =
    ext.strip().strip(leading = true, trailing = false, chars = {'.'}).toLowerAscii()
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  try:
    let bytes = sess.toCoreScene().exportSceneBytes(extNorm)
    if extNorm == "png":
      sess.markRendered()
    else:
      sess.markExported()
    setOkBytes(bytes)
  except CatchableError as e:
    setErr(e.msg)

## Render a named view (`quad|front|back|right|left|top|iso`) of a part
## directly to PNG bytes. Does not mark the scene rendered (Rust quirk,
## preserved).
proc drawingbadgerSessionExportPngView*(
    id: uint32, part: string, view: string, size: uint32): uint32 =
  let partOpt = partOptOf(part)
  let v = normalizedView(view)
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let core = w.get.toCoreScene()
  try:
    let mesh = core.mergedMesh(partOpt)
    setOkBytes(renderViewPngBytes(mesh, pngSize(size), v))
  except CatchableError as e:
    setErr(e.msg)

## Render a 2x2 studio quad preview PNG of all named scene parts combined.
proc drawingbadgerSessionExportScenePng*(id: uint32, size: uint32): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  try:
    let bytes = sess.toCoreScene().renderPreviewSceneBytes(pngSize(size))
    sess.markRendered()
    setOkBytes(bytes)
  except CatchableError as e:
    setErr(e.msg)

## Render a named view PNG for either a single part or the full scene
## (`isScene != 0`), marking the scene rendered either way.
proc drawingbadgerSessionExportViewPng*(
    id: uint32, part: string, size: uint32, view: string,
    isScene: uint32): uint32 =
  let partOpt = partOptOf(part)
  let v = normalizedView(view)
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  let core = sess.toCoreScene()
  try:
    let bytes =
      if isScene != 0'u32:
        core.renderPreviewSceneViewBytes(pngSize(size), v)
      else:
        core.renderPreviewViewBytes(partOpt, pngSize(size), v)
    sess.markRendered()
    setOkBytes(bytes)
  except CatchableError as e:
    setErr(e.msg)

## Render a named view (`quad|front|back|right|left|top|iso`) PNG of all
## named scene parts combined. Does not mark the scene rendered (Rust
## quirk, preserved).
proc drawingbadgerSessionExportScenePngView*(
    id: uint32, view: string, size: uint32): uint32 =
  let v = normalizedView(view)
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  try:
    setOkBytes(w.get.toCoreScene().renderPreviewSceneViewBytes(pngSize(size), v))
  except CatchableError as e:
    setErr(e.msg)

## Record that the current scene revision has been visually rendered.
proc drawingbadgerSessionMarkRendered*(id: uint32): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  w.get.markRendered()
  setOkStr("OK")

## Render the 1200x900 dimensioned engineering SVG blueprint of all named
## scene parts combined.
proc drawingbadgerSessionExportSceneSvg*(id: uint32): uint32 =
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  try:
    let svg = sess.toCoreScene().exportBlueprintSvgSceneString()
    sess.markExported()
    setOkStr(svg)
  except CatchableError as e:
    setErr(e.msg)

# ---------------------------------------------------------------------------
# Invariants & features (Rust `drawingbadger_session_invariants/features`)
# ---------------------------------------------------------------------------

## Return JSON invariants for the current (or named) part, recomputed from
## the merged mesh (not the cached per-part invariants).
proc drawingbadgerSessionInvariants*(id: uint32, part: string): uint32 =
  let partOpt = partOptOf(part)
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  try:
    let mesh = sess.toCoreScene().mergedMesh(partOpt)
    let inv = compute(mesh)
    var payload: string
    try:
      payload = toJsonString(invariantsJson(inv))
    except CatchableError as e:
      payload = toJsonString(%*{"error": e.msg})
    setOkStr(payload)
  except CatchableError as e:
    setErr(e.msg)

## Compile (lazily cached) geometric features for the current or named
## part; the result is a JSON payload with `part`, `unit`, `text` and the
## serialized `features` fact sheet.
proc drawingbadgerSessionFeatures*(id: uint32, part: string): uint32 =
  let partOpt = partOptOf(part)
  let w = getSession(id)
  if w.isNone:
    return invalidSession(id)
  let sess = w.get
  try:
    let (name, feats) = sess.toCoreScene().features(partOpt)
    let payload = %*{
      "part": name,
      "unit": symbol(sess.scene.unit),
      "text": feats.summary(name, sess.scene.unit),
      "features": featuresJson(feats),
    }
    setOkStr(toJsonString(payload))
  except CatchableError as e:
    setErr(e.msg)

