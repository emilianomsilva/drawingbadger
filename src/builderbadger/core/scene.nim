## Transactional multi-part modeling scene with O(1) copy-on-write snapshots,
## automatic topological invariant checks, and a compact observation channel.
##
## Port of `drawingbadger-core/src/scene.rs`. Rust `Result<_, SceneError>` maps to the
## `SceneError` exception from `errors.nim`; error messages match the Rust
## `thiserror` variants exactly.

import std/[algorithm, json, options, os, sets, strutils, tables]

when not defined(js):
  import std/math
import ./[boolean, errors, export_opts, exporters, features, fs_roots, importers,
  instancing, invariants, mesh, ops, primitives, render, selector, spatial, units,
  vecmath]

# ---------------------------------------------------------------------------
# Types
# ---------------------------------------------------------------------------

type
  CachedPart = ref object
    mesh: ref PolyMesh
    inv: MeshInvariants
    certs: (bool, bool)
    overlap: Option[OverlapCheck]
    selfIx: Option[OverlapCheck]
    featuresCache: Option[MeshFeatures]

  ## Lightweight scene-graph instance sharing an immutable prototype mesh.
  SceneInstance* = object
    name*: string
    mesh*: ref PolyMesh
    trs*: Trs
    group*: Option[string]

  ContactMesh = ref object
    name: string
    source: ref PolyMesh
    transform: Option[Trs]
    bounds: Aabb
    transformed: Option[PolyMesh]

  SceneSnapshot = object
    parts: Table[string, CachedPart]
    partGroups: Table[string, string]
    instances: Table[string, seq[SceneInstance]]
    scalars: Table[string, float]
    consumedOperands: HashSet[string]
    lastModified: Option[string]
    opCounter: uint32
    unit: Unit
    exportSettings: ExportSettings
    savedSeq: uint64

  SceneHistory = object
    snapshots: Table[string, SceneSnapshot]
    undoStack: seq[SceneSnapshot]

  ## Full transactional savepoint for script evaluation.
  SceneTransaction* = object
    preSnapshot: SceneSnapshot
    preRevision: uint64
    history: SceneHistory

  Observation* = object
    ok*: bool
    elapsedMs*: float
    parts*: Table[string, MeshInvariants]
    diff*: string
    warnings*: seq[string]
    text*: string

  Scene* = object
    parts: Table[string, CachedPart]
    partGroups: Table[string, string]
    instances: Table[string, seq[SceneInstance]]
    scalars: Table[string, float]
    consumedOperands: HashSet[string]
    lastModified: Option[string]
    history: SceneHistory
    opCounter: uint32
    revision: uint64
    lastRenderedRev: uint64
    lastExportedRev: uint64
    ## Length unit of model coordinates (default metre).
    unit*: Unit
    ## glTF export defaults (pivot, auto-smooth).
    exportSettings*: ExportSettings
    strictManifold*: bool
    allowFsImport*: bool
    fsImportRoot*: Option[string]
    fsImportRootList: Option[seq[string]]
    maxFacesPerPart*: int
    maxStatements*: int
    assets*: Table[string, seq[byte]]
    queryNotes*: seq[string]
    evalWarnings*: seq[string]

# ---------------------------------------------------------------------------
# Errors & small helpers
# ---------------------------------------------------------------------------

func fail(msg: string) {.noreturn.} =
  raise newException(SceneError, msg)

## Rust `SceneError::OpFailed` (`operation failed: {0}`).
func failOp(msg: string) {.noreturn.} =
  fail("operation failed: " & msg)

func failInvariant(part, reason: string) {.noreturn.} =
  raise newException(
    SceneError, "invariant violation on '" & part & "': " & reason & " (auto-rolled back)")

func observedVolumeDelta(previous, current: float): float =
  let delta = current - previous
  let tolerance = fmax(abs(previous), abs(current)) * 1e-9
  if abs(delta) > tolerance: delta else: 0.0

func sortedKeys[V](t: Table[string, V]): seq[string] =
  for k in t.keys:
    result.add k
  result.sort()

func newRefPolyMesh(m: PolyMesh): ref PolyMesh =
  new(result)
  result[] = m

# ---------------------------------------------------------------------------
# CachedPart
# ---------------------------------------------------------------------------

proc newCachedPart(
    mesh: ref PolyMesh,
    inv: MeshInvariants,
    certs: (bool, bool),
    overlap, selfIx: Option[OverlapCheck],
): CachedPart =
  CachedPart(
    mesh: mesh, inv: inv, certs: certs, overlap: overlap, selfIx: selfIx,
    featuresCache: none(MeshFeatures))

proc features(self: CachedPart): MeshFeatures =
  if self.featuresCache.isNone:
    self.featuresCache = some(extractFeatures(self.mesh[]))
  self.featuresCache.get

proc overlapCheck(self: CachedPart): OverlapCheck =
  if self.overlap.isNone:
    if self.inv.components > 1:
      self.overlap = some(checkOverlappingComponents(self.mesh[]))
    else:
      self.overlap = some(ocClear)
  self.overlap.get

proc selfIxCheck(self: CachedPart): OverlapCheck =
  if self.selfIx.isNone:
    self.selfIx = some(checkSelfIntersections(self.mesh[], SelfIntersectionBudget))
  self.selfIx.get

# ---------------------------------------------------------------------------
# Construction and state accessors
# ---------------------------------------------------------------------------

proc newScene*(): Scene =
  Scene(
    parts: initTable[string, CachedPart](),
    partGroups: initTable[string, string](),
    instances: initTable[string, seq[SceneInstance]](),
    scalars: initTable[string, float](),
    consumedOperands: initHashSet[string](),
    lastModified: none(string),
    history: SceneHistory(snapshots: initTable[string, SceneSnapshot](), undoStack: @[]),
    opCounter: 0,
    revision: 0,
    lastRenderedRev: high(uint64),
    lastExportedRev: high(uint64),
    unit: DefaultUnit,
    exportSettings: defaultExportSettings(),
    strictManifold: false,
    allowFsImport: true,
    fsImportRoot: none(string),
    fsImportRootList: none(seq[string]),
    maxFacesPerPart: 200_000,
    maxStatements: 4_096,
    assets: initTable[string, seq[byte]](),
    queryNotes: @[],
    evalWarnings: @[],
  )

## Monotonic revision counter.
func revision*(self: Scene): uint64 =
  self.revision

## Change the model unit as a standalone, undoable edit.
proc pushUndo*(self: var Scene)

proc setUnit*(self: var Scene, unit: Unit) =
  if self.unit != unit:
    self.pushUndo()
    self.unit = unit
    inc self.revision

## Record that the current revision has been visually rendered.
proc markRendered*(self: var Scene) =
  self.lastRenderedRev = self.revision

## Record that the current revision has been exported.
proc markExported*(self: var Scene) =
  self.lastExportedRev = self.revision

func lastRenderedRevision*(self: Scene): Option[uint64] =
  if self.lastRenderedRev != high(uint64): some(self.lastRenderedRev) else: none(uint64)

func lastExportedRevision*(self: Scene): Option[uint64] =
  if self.lastExportedRev != high(uint64): some(self.lastExportedRev) else: none(uint64)

func isStaleSinceRender*(self: Scene): bool =
  if self.lastRenderedRevision.isSome: self.lastRenderedRevision.get < self.revision
  else: false

func isStaleSinceExport*(self: Scene): bool =
  if self.lastExportedRevision.isSome: self.lastExportedRevision.get < self.revision
  else: false

## Configure multiple allowed root directories for filesystem imports.
proc setFsImportRoots*(self: var Scene, roots: seq[string]) =
  self.fsImportRootList = if roots.len == 0: none(seq[string]) else: some(roots)

## Additional allowed root directories for filesystem imports.
func fsImportRoots*(self: Scene): seq[string] =
  if self.fsImportRootList.isSome: self.fsImportRootList.get else: @[]

## Compact verification/export freshness summary. When `onlyIfStale`, returns
## `none` unless the scene mutated after a prior render or export.
func syncStatus*(self: Scene, onlyIfStale: bool): Option[string] =
  let staleR = self.isStaleSinceRender
  let staleE = self.isStaleSinceExport
  if onlyIfStale and not staleR and not staleE:
    return none(string)
  let fmtSlot = proc(label: string, rev: Option[uint64]): string =
    if rev.isNone: label & "=none"
    elif rev.get == self.revision: label & "=r" & $rev.get & "(ok)"
    else: label & "=r" & $rev.get & "(stale)"
  some("sync: rev=r" & $self.revision & " " & fmtSlot("render", self.lastRenderedRevision) &
    " " & fmtSlot("export", self.lastExportedRevision))

## Persist a scalar variable on the scene.
proc setScalar*(self: var Scene, name: string, val: float) =
  self.scalars[name] = val

## Look up a persisted scalar variable.
func getScalar*(self: Scene, name: string): Option[float] =
  if self.scalars.hasKey(name): some(self.scalars[name]) else: none(float)

## Borrow all persisted scalar variables.
func scalars*(self: Scene): Table[string, float] =
  self.scalars

## Remove all persisted scalar variables.
proc clearScalars*(self: var Scene) =
  self.scalars.clear()

## Attach an in-memory binary asset for zero-disk `load("name")`.
proc insertAsset*(self: var Scene, name: string, bytes: seq[byte]) =
  if not self.assets.hasKey(name) and self.assets.len >= 32:
    let keys = sortedKeys(self.assets)
    if keys.len > 0:
      self.assets.del(keys[0])
  self.assets[name] = bytes

proc pushNote*(self: var Scene, note: string) =
  self.queryNotes.add(note)

proc takeNotes*(self: var Scene): seq[string] =
  result = self.queryNotes
  self.queryNotes = @[]

proc pushWarning*(self: var Scene, warn: string) =
  self.evalWarnings.add(warn)

proc takeWarnings*(self: var Scene): seq[string] =
  result = self.evalWarnings
  self.evalWarnings = @[]

# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------

proc resolveImportPath(self: Scene, pathOrKey: string): string =
  if not self.allowFsImport:
    fail("filesystem import disabled in sandboxed mode; upload '" & pathOrKey &
      "' in request assets")
  let extraRoots = self.fsImportRoots
  if self.fsImportRoot.isNone and extraRoots.len == 0:
    return pathOrKey
  var canonFile: string
  try:
    # Rust `resolve_import_path` uses `std::fs::canonicalize` here (the
    # path must exist), not the dangling-tolerant `canonical_path` that
    # `check_inside_roots` uses for not-yet-created outputs.
    canonFile = canonicalizePath(pathOrKey)
  except DrawingbadgerError as e:
    fail("cannot resolve import path '" & pathOrKey & "': " & e.msg)
  if self.fsImportRoot.isSome:
    let root = self.fsImportRoot.get
    var canonRoot: string
    try:
      canonRoot = canonicalizePath(root)
    except DrawingbadgerError as e:
      fail("invalid filesystem import root '" & root & "': " & e.msg)
    if canonFile == canonRoot or canonFile.startsWith(canonRoot & "/") or canonRoot == "/":
      return canonFile
    if extraRoots.len == 0:
      fail("filesystem import path '" & pathOrKey & "' escapes allowed directory '" &
        root & "'")
  for root in extraRoots:
    try:
      let canonRoot = canonicalizePath(root)
      if canonFile == canonRoot or canonFile.startsWith(canonRoot & "/") or canonRoot == "/":
        return canonFile
    except DrawingbadgerError:
      discard
  var list: seq[string] = @[]
  if self.fsImportRoot.isSome:
    list.add(self.fsImportRoot.get)
  list.add(extraRoots)
  fail("filesystem import path '" & pathOrKey &
    "' is outside the allowed --root folder(s): " & list.join(", "))

func extOf(path: string): string =
  let e = splitFile(path).ext
  if e.len > 0: e[1..^1] else: ""

## Load a mesh from attached in-memory assets or from disk, with an optional
## explicit `yup` override for `.glb` imports.
proc loadAssetMeshWithOpts*(self: Scene, pathOrKey: string, yup: Option[bool]): PolyMesh =
  let ext = extOf(pathOrKey)
  var m: PolyMesh
  if self.assets.hasKey(pathOrKey):
    let extUsed = if ext.len > 0: ext else: "glb"
    m = importMeshBytesWithOpts(self.assets[pathOrKey], extUsed, yup)
  else:
    let path = self.resolveImportPath(pathOrKey)
    m = importMeshWithOpts(path, yup)
  # glTF positions are always metres, so convert them back to the scene unit.
  let isGlb =
    if ext.len > 0: cmpIgnoreCase(ext, "glb") == 0
    else: self.assets.hasKey(pathOrKey)
  let k = self.unit.metersPerUnit
  if isGlb and k != 1.0:
    let s = 1.0 / k
    m.scale(vec3(s, s, s))
  m

## Load a mesh from attached in-memory assets or from disk.
proc loadAssetMesh*(self: Scene, pathOrKey: string): PolyMesh =
  self.loadAssetMeshWithOpts(pathOrKey, none(bool))

## Read a GLB as named, static CAD parts. Positions use the current scene unit.
proc loadGlbParts*(self: Scene, pathOrKey: string, yup: Option[bool]): seq[(string, PolyMesh)] =
  var parts: seq[(string, PolyMesh)]
  if self.assets.hasKey(pathOrKey):
    parts = readGlbParts(self.assets[pathOrKey], yup)
  else:
    let path = self.resolveImportPath(pathOrKey)
    parts = readGlbPartsFile(path, yup)
  let scale = 1.0 / self.unit.metersPerUnit
  if scale != 1.0:
    for p in mitems(parts):
      p[1].scale(vec3(scale, scale, scale))
  parts

# ---------------------------------------------------------------------------
# Queries over parts
# ---------------------------------------------------------------------------

## Sorted names of all parts.
func partNames*(self: Scene): seq[string] =
  sortedKeys(self.parts)

func partListStr(self: Scene): string =
  if self.parts.len == 0: "none"
  else: self.partNames.join(", ")

## Get a named part mesh.
func getPart*(self: Scene, name: string): ref PolyMesh =
  if not self.parts.hasKey(name):
    fail("unknown part '" & name & "' (existing parts: " & self.partListStr & ")")
  self.parts[name].mesh

## Cached invariants for a named part.
func getInvariants*(self: Scene, name: string): MeshInvariants =
  if not self.parts.hasKey(name):
    fail("unknown part '" & name & "' (existing parts: " & self.partListStr & ")")
  self.parts[name].inv

## Snapshot of cached invariants for all parts.
func invariantsMap*(self: Scene): Table[string, MeshInvariants] =
  for name, entry in self.parts:
    result[name] = entry.inv

func lastPartName*(self: Scene): Option[string]

proc clearance*(self: Scene, a, b: string): ClearanceReport =
  let ma = self.getPart(a)
  let mb = self.getPart(b)
  clearance(ma[], mb[])

proc sectionZ*(self: Scene, part: string, z: float): SectionReport =
  let m = self.getPart(part)
  sectionZ(m[], z)

## Lazily compiled, cached features for a named part (or the latest part).
proc features*(self: Scene, part: Option[string]): (string, MeshFeatures) =
  var target = ""
  if part.isSome and part.get.len > 0:
    target = part.get
  else:
    let last = self.lastPartName
    if last.isNone:
      fail("scene has no parts to export")
    target = last.get
  if not self.parts.hasKey(target):
    fail("unknown part '" & target & "' (existing parts: " & self.partListStr & ")")
  (target, self.parts[target].features)

func lastPartName*(self: Scene): Option[string] =
  if self.lastModified.isSome and self.parts.hasKey(self.lastModified.get):
    some(self.lastModified.get)
  else:
    none(string)

# ---------------------------------------------------------------------------
# Render / export wrappers
# ---------------------------------------------------------------------------

## Combine ALL named parts and transformed instances into one mesh,
## preserving materials and colors.
proc mergedSceneMesh*(self: Scene): PolyMesh =
  if self.parts.len == 0 and self.instances.len == 0:
    fail("scene has no parts to export")
  var outp = none(PolyMesh)
  for name in sortedKeys(self.parts):
    let p = self.parts[name]
    if outp.isNone:
      outp = some(p.mesh[])
    else:
      outp.get.appendMesh(p.mesh[])
  for name in sortedKeys(self.instances):
    for inst in self.instances[name]:
      let transformed = inst.trs.transformMesh(inst.mesh[])
      if outp.isNone:
        outp = some(transformed)
      else:
        outp.get.appendMesh(transformed)
  if outp.isNone:
    fail("scene has no parts to export")
  outp.get

## Return the requested part, or the last modified part.
proc mergedMesh*(self: Scene, partOpt: Option[string]): PolyMesh =
  if partOpt.isSome:
    return self.getPart(partOpt.get)[]
  let last = self.lastPartName
  if last.isSome:
    return self.parts[last.get].mesh[]
  self.mergedSceneMesh()
proc renderPreview*(self: Scene, path: string, partOpt: Option[string], size: int) =
  let m = self.mergedMesh(partOpt)
  try:
    renderQuadPng(m, path, size)
  except DrawingbadgerError as e:
    failOp(e.msg)

proc renderPreviewView*(
    self: Scene, path: string, partOpt: Option[string], size: int, view: string) =
  let m = self.mergedMesh(partOpt)
  try:
    renderViewPng(m, path, size, view)
  except DrawingbadgerError as e:
    failOp(e.msg)

## Render a 2x2 studio quad preview of ALL named parts combined.
proc renderPreviewScene*(self: Scene, path: string, size: int) =
  let m = self.mergedSceneMesh()
  try:
    renderQuadPng(m, path, size)
  except DrawingbadgerError as e:
    failOp(e.msg)

## Render a named view of ALL named parts combined.
proc renderPreviewSceneView*(self: Scene, path: string, size: int, view: string) =
  let m = self.mergedSceneMesh()
  try:
    renderViewPng(m, path, size, view)
  except DrawingbadgerError as e:
    failOp(e.msg)

## Render a named view of a single part (or last modified part) to PNG bytes.
proc renderPreviewViewBytes*(
    self: Scene, partOpt: Option[string], size: int, view: string): seq[byte] =
  let m = self.mergedMesh(partOpt)
  try:
    result = renderViewPngBytes(m, size, view)
  except DrawingbadgerError as e:
    failOp(e.msg)

## Render a 2x2 studio quad preview of ALL named parts to PNG bytes.
proc renderPreviewSceneBytes*(self: Scene, size: int): seq[byte] =
  let m = self.mergedSceneMesh()
  try:
    result = renderQuadPngBytes(m, size)
  except DrawingbadgerError as e:
    failOp(e.msg)

## Render a named view of ALL named parts to PNG bytes.
proc renderPreviewSceneViewBytes*(self: Scene, size: int, view: string): seq[byte] =
  let m = self.mergedSceneMesh()
  try:
    result = renderViewPngBytes(m, size, view)
  except DrawingbadgerError as e:
    failOp(e.msg)

proc exportBlueprintSvg*(self: Scene, path: string, partOpt: Option[string]) =
  let m = self.mergedMesh(partOpt)
  var title = "drawingbadger_part"
  if partOpt.isSome:
    title = partOpt.get
  elif self.lastPartName.isSome:
    title = self.lastPartName.get
  try:
    writeBlueprintSvgWithUnit(m, title, path, self.unit)
  except DrawingbadgerError as e:
    failOp(e.msg)

## Export a 1200x900 engineering SVG blueprint of ALL named parts combined.
proc exportBlueprintSvgScene*(self: Scene, path: string) =
  let m = self.mergedSceneMesh()
  try:
    writeBlueprintSvgWithUnit(m, "drawingbadger_scene", path, self.unit)
  except DrawingbadgerError as e:
    failOp(e.msg)

## Render a 1200x900 engineering SVG blueprint of ALL named parts as a string.
proc exportBlueprintSvgSceneString*(self: Scene): string =
  let m = self.mergedSceneMesh()
  try:
    result = renderBlueprintSvgStringWithUnit(m, "drawingbadger_scene", self.unit)
  except DrawingbadgerError as e:
    failOp(e.msg)

func glbOptions*(self: Scene, yup: bool): GlbOptions

## Export `mesh` to in-memory bytes by extension, using this scene's unit.
proc exportMeshBytes*(self: Scene, mesh: PolyMesh, ext: string): seq[byte] =
  exportMeshBytesOpts(mesh, ext, self.glbOptions(true))

## glTF writer options for this scene.
func glbOptions*(self: Scene, yup: bool): GlbOptions =
  newGlbOptions(yup, self.unit).withSettings(self.exportSettings)

## Per-node glTF `extras`: the part's validity and size and its export pivot.
func nodeExtras(self: Scene, mesh: PolyMesh, inv: MeshInvariants): JsonNode =
  let pivot =
    if mesh.pivot.isSome: mesh.pivot.get
    else: self.exportSettings.pivot
  %*{
    "drawingbadger": {
      "watertight": inv.watertight,
      "non_manifold_edges": inv.nonManifoldEdges,
      "components": inv.components,
      "tris": inv.tris,
      "size": [inv.size[0], inv.size[1], inv.size[2]],
      "pivot": pivot.label,
    },
  }

## Export the selected or last modified part as GLB, preserving its name.
proc exportPartGlbBytes*(self: Scene, part: Option[string]): seq[byte] =
  var name = part
  if name.isNone:
    name = self.lastPartName
  if name.isSome:
    let m = self.getPart(name.get)
    try:
      return writeGlbBytesOptsNamed(m[], self.glbOptions(true), name.get)
    except DrawingbadgerError as e:
      failOp(e.msg)
  let m = self.mergedSceneMesh()
  try:
    result = self.exportMeshBytes(m, "glb")
  except DrawingbadgerError as e:
    failOp(e.msg)

proc exportSceneGlbBytesWithOptions*(self: Scene, optsIn: GlbSceneOptions): seq[byte]

## Export ALL named parts and instances as a hierarchical glTF 2.0 `.glb`.
proc exportSceneGlbBytes*(self: Scene, yup: bool): seq[byte] =
  var opts = defaultGlbSceneOptions()
  opts.yup = yup
  self.exportSceneGlbBytesWithOptions(opts)

# ---------------------------------------------------------------------------
# Snapshots, transactions, undo
# ---------------------------------------------------------------------------

func captureSnapshot(self: Scene): SceneSnapshot =
  SceneSnapshot(
    parts: self.parts,
    partGroups: self.partGroups,
    instances: self.instances,
    scalars: self.scalars,
    consumedOperands: self.consumedOperands,
    lastModified: self.lastModified,
    opCounter: self.opCounter,
    unit: self.unit,
    exportSettings: self.exportSettings,
    savedSeq: 0,
  )

proc restoreSnapshot(self: var Scene, snap: SceneSnapshot) =
  self.parts = snap.parts
  self.partGroups = snap.partGroups
  self.instances = snap.instances
  self.scalars = snap.scalars
  self.consumedOperands = snap.consumedOperands
  self.lastModified = snap.lastModified
  self.opCounter = snap.opCounter
  self.unit = snap.unit
  self.exportSettings = snap.exportSettings

## Execute `f` inside an isolated transaction: commits on success, rolls back
## completely on any exception.
proc withTransaction*[T](self: var Scene, f: proc(s: var Scene): T): T =
  let tx = self.beginTransaction()
  try:
    result = f(self)
    self.commitTransaction(tx)
  except CatchableError:
    self.abortTransaction(tx)
    raise

func beginTransaction*(self: Scene): SceneTransaction =
  SceneTransaction(
    preSnapshot: self.captureSnapshot(),
    preRevision: self.revision,
    history: self.history,
  )

proc commitTransaction*(self: var Scene, tx: SceneTransaction) =
  if self.revision > tx.preRevision or self.unit != tx.preSnapshot.unit or
      self.exportSettings != tx.preSnapshot.exportSettings:
    self.revision = tx.preRevision + 1
  # Push the pre-eval snapshot unless the script already shrank the undo stack.
  if self.history.undoStack.len >= tx.history.undoStack.len:
    self.history.undoStack.add(tx.preSnapshot)
    if self.history.undoStack.len > 64:
      self.history.undoStack.delete(0)

proc abortTransaction*(self: var Scene, tx: SceneTransaction) =
  self.restoreSnapshot(tx.preSnapshot)
  self.revision = tx.preRevision
  self.history = tx.history
  self.queryNotes.setLen(0)
  self.evalWarnings.setLen(0)

proc pushUndo*(self: var Scene) =
  let snap = self.captureSnapshot()
  self.history.undoStack.add(snap)
  if self.history.undoStack.len > 64:
    self.history.undoStack.delete(0)

proc checkpoint*(self: var Scene, name: string) =
  if not self.history.snapshots.hasKey(name) and self.history.snapshots.len >= 64:
    var oldest = ""
    var oldestKey = (high(uint64), "")
    for k, sn in self.history.snapshots:
      let key = (sn.savedSeq, k)
      if oldest.len == 0 or key < oldestKey:
        oldest = k
        oldestKey = key
    self.history.snapshots.del(oldest)
  var nextSeq: uint64 = 0
  for sn in self.history.snapshots.values:
    nextSeq = max(nextSeq, sn.savedSeq)
  inc nextSeq
  var snap = self.captureSnapshot()
  snap.savedSeq = nextSeq
  self.history.snapshots[name] = snap

## Tag of the most recently saved checkpoint, if any.
func latestCheckpointTag*(self: Scene): Option[string] =
  var best = ""
  var bestKey = (low(uint64), "")
  for k, sn in self.history.snapshots:
    let key = (sn.savedSeq, k)
    if best.len == 0 or key > bestKey:
      best = k
      bestKey = key
  if best.len > 0: some(best) else: none(string)

proc rollback*(self: var Scene, name: string)

## Roll back to the most recent checkpoint and return its tag.
proc rollbackLatest*(self: var Scene): string =
  let tag = self.latestCheckpointTag
  if tag.isNone:
    fail("no checkpoints saved (save one with tx checkpoint, or use undo)")
  self.rollback(tag.get)
  tag.get

proc rollback*(self: var Scene, name: string) =
  if not self.history.snapshots.hasKey(name):
    var avail = ""
    if self.history.snapshots.len > 0:
      let names = sortedKeys(self.history.snapshots)
      avail = " (existing checkpoints: " & names.join(", ") & ")"
    fail("unknown checkpoint '" & name & "'" & avail)
  let snap = self.history.snapshots[name]
  self.pushUndo()
  self.restoreSnapshot(snap)
  inc self.revision
  self.queryNotes.setLen(0)
  self.evalWarnings.setLen(0)

proc undo*(self: var Scene) =
  if self.history.undoStack.len == 0:
    fail("nothing to undo")
  let snap = self.history.undoStack.pop()
  self.restoreSnapshot(snap)
  inc self.revision
  self.queryNotes.setLen(0)
  self.evalWarnings.setLen(0)

proc nextOp*(self: var Scene): uint32 =
  inc self.opCounter
  self.opCounter

# ---------------------------------------------------------------------------
# Strict validation
# ---------------------------------------------------------------------------

proc validateStrictSolid(
    name, kindLabel: string,
    m: PolyMesh,
    inv: MeshInvariants,
    siCertified: bool,
): (Option[OverlapCheck], Option[OverlapCheck]) =
  if m.faces.len == 0:
    let reason =
      if kindLabel == "result":
        "empty result: no geometry is left (for cut/intersect the tool contains the part, the operands do not overlap, or what remains is thinner than the boolean tolerance)"
      else:
        "empty " & kindLabel
    failInvariant(name, reason)
  if not inv.watertight or not inv.consistentWinding or inv.nonManifoldEdges > 0 or
      inv.nonManifoldVerts > 0 or inv.nanVerts > 0:
    var diag = ""
    let d = diagnoseBadEdges(m)
    if d.isSome:
      diag = "; " & d.get
    failInvariant(
      name,
      "non-manifold " & kindLabel & " (WT=" & $inv.watertight & ", CW=" &
        $inv.consistentWinding & ", NM=" & $inv.nonManifoldEdges & ", NMV=" &
        $inv.nonManifoldVerts & ", B=" & $inv.boundaryEdges & ", NaN=" & $inv.nanVerts &
        ")" & diag)
  if hasNegligibleVolume(inv):
    failInvariant(
      name,
      "zero or negligible volume " & kindLabel & " (vol=" &
        formatFloat(inv.signedVolume, ffScientific, 3) & ", vol/area^1.5=" &
        formatFloat(compactness(inv), ffScientific, 1) & ", minimum " &
        formatFloat(MinCompactness, ffScientific, 0) & ")")
  let overlap =
    if inv.components > 1: checkOverlappingComponents(m)
    else: ocClear
  if overlap == ocOverlap:
    failInvariant(
      name,
      "overlapping/self-intersecting multi-shell " & kindLabel & " (" &
        $inv.components &
        " components overlap; use union=true or separate instances)")
  if overlap == ocUnverified:
    failInvariant(
      name,
      "shell overlap check exceeded its work budget (" & $inv.components &
        " shells too densely interleaved to verify; union or split the part, or run without --strict)")
  if siCertified:
    return (some(overlap), some(ocClear))
  let si = checkSelfIntersectionsWithWitness(m, SelfIntersectionBudget)
  case si[0]
  of ocClear:
    (some(overlap), some(ocClear))
  of ocOverlap:
    var loc = ""
    if si[1].isSome and si[1].get.isFinite:
      let p = si[1].get
      loc = " near (" & formatFloat(p.x, ffDecimal, 3) & ", " &
        formatFloat(p.y, ffDecimal, 3) & ", " & formatFloat(p.z, ffDecimal, 3) &
        "); reduce bevel/shell/solidify thickness or widen overlap/clearance"
    failInvariant(
      name,
      "self-intersecting surface on " & kindLabel &
        " (faces of one shell pass through each other)" & loc)
  of ocUnverified:
    failInvariant(
      name,
      "self-intersection check exceeded its work budget (mesh too dense to verify; simplify or run without --strict)")

## O(1) lookup of `(self-intersection certified, manifold certified)` when
## `arc` is the exact mesh currently stored under `name`.
func partCertificatesForArc*(self: Scene, name: string, arc: ref PolyMesh): Option[(bool, bool)] =
  if not self.parts.hasKey(name):
    return none((bool, bool))
  let cp = self.parts[name]
  if cp.mesh == arc: some(cp.certs) else: none((bool, bool))

# ---------------------------------------------------------------------------
# Part insertion
# ---------------------------------------------------------------------------

proc setPartCertified*(
    self: var Scene, nameIn: string, mIn: PolyMesh,
    knownCerts: Option[(bool, bool)]): MeshInvariants

proc setPart*(self: var Scene, name: string, m: PolyMesh): MeshInvariants =
  self.setPartCertified(name, m, none((bool, bool)))

## Insert or replace `name` with known `(siOk, manifoldOk)` certificates.
proc setPartCertified*(
    self: var Scene, nameIn: string, mIn: PolyMesh,
    knownCerts: Option[(bool, bool)]): MeshInvariants =
  var m = mIn
  let name = nameIn
  if self.maxFacesPerPart > 0 and m.faces.len > self.maxFacesPerPart:
    failOp("part '" & name & "' has " & $m.faces.len &
      " faces, exceeding safety budget (" & $self.maxFacesPerPart & ")")
  var certsStamped = knownCerts.isNone
  var siOk, manifoldOk: bool
  if knownCerts.isSome:
    (siOk, manifoldOk) = knownCerts.get
  else:
    (siOk, manifoldOk) = m.certificates()
  var inv = computeKnown(m, manifoldOk)
  if inv.boundaryEdges == 0 and inv.signedVolume < 0.0:
    m.flipWinding()
    certsStamped = false
    if knownCerts.isSome:
      discard
    else:
      (siOk, manifoldOk) = m.certificates()
    inv = computeKnown(m, manifoldOk)
  var finalCerts: (bool, bool)
  var cachedOverlap: Option[OverlapCheck]
  var cachedSelfIx: Option[OverlapCheck]
  if self.strictManifold:
    let checks = validateStrictSolid(name, "result", m, inv, siOk)
    # Later booleans then only re-check the faces they create.
    let newlyMf = not manifoldOk and inv.watertight and inv.boundaryEdges == 0 and
      inv.nonManifoldEdges == 0 and m.facesHaveDistinctVerts(0)
    let finalSi = siOk or checks[1] == some(ocClear)
    let finalMf = manifoldOk or newlyMf
    let stampSi = finalSi and (not certsStamped or not siOk)
    let stampMf = finalMf and (not certsStamped or newlyMf)
    m.addCertificates(stampSi, stampMf)
    finalCerts = (finalSi, finalMf)
    cachedOverlap = checks[0]
    cachedSelfIx = checks[1]
  else:
    if not certsStamped:
      m.addCertificates(siOk, manifoldOk)
    cachedOverlap = if inv.components <= 1: some(ocClear) else: none(OverlapCheck)
    cachedSelfIx = none(OverlapCheck)
    finalCerts = (siOk, manifoldOk)
  self.lastModified = some(name)
  self.scalars.del(name)
  self.consumedOperands.excl(name)
  let entry = newCachedPart(newRefPolyMesh(m), inv, finalCerts, cachedOverlap, cachedSelfIx)
  self.parts[name] = entry
  inc self.revision
  inv

## Record that `name` was consumed as an operand of another part.
proc markConsumedOperand*(self: var Scene, name: string) =
  if self.parts.hasKey(name):
    self.consumedOperands.incl(name)

## Promote a previously consumed helper back to an active part.
proc unmarkConsumedOperand*(self: var Scene, name: string) =
  self.consumedOperands.excl(name)

## True if `name` has been consumed as an operand of a downstream part.
func isConsumedOperand*(self: Scene, name: string): bool =
  self.consumedOperands.contains(name)

## Sorted names of parts consumed as intermediate helpers.
func consumedHelperNames*(self: Scene): seq[string] =
  var names: seq[string] = @[]
  for n in self.consumedOperands:
    names.add(n)
  names.sort()
  for n in names:
    if self.parts.hasKey(n):
      result.add(n)

proc removePart*(self: var Scene, name: string) =
  let removedPart = self.parts.hasKey(name)
  if removedPart:
    self.parts.del(name)
  let removedInst = self.instances.hasKey(name)
  if removedInst:
    self.instances.del(name)
  self.partGroups.del(name)
  self.consumedOperands.excl(name)
  if removedPart or removedInst:
    if self.lastModified.isSome and self.lastModified.get == name:
      let names = sortedKeys(self.parts)
      self.lastModified = if names.len > 0: some(names[^1]) else: none(string)
    inc self.revision
  else:
    fail("unknown part '" & name & "' (existing parts: " & self.partListStr & ")")

## Assign a hierarchical slash-separated group path to a part or instance set.
proc setPartGroup*(self: var Scene, name, group: string) =
  var segs: seq[string] = @[]
  for rawSeg in group.split('/'):
    let seg = rawSeg.strip()
    if seg.len > 0:
      segs.add(seg)
  let clean = segs.join("/")
  var found = false
  if self.parts.hasKey(name):
    self.consumedOperands.excl(name)
    if clean.len == 0:
      self.partGroups.del(name)
    else:
      self.partGroups[name] = clean
    found = true
  if self.instances.hasKey(name):
    let grpOpt = if clean.len == 0: none(string) else: some(clean)
    for inst in mitems(self.instances[name]):
      inst.group = grpOpt
    found = true
  if not found:
    fail("unknown part '" & name & "' (existing parts: " & self.partListStr & ")")
  inc self.revision

## Hierarchical group path assigned to a named part, if any.
func partGroup*(self: Scene, name: string): Option[string] =
  if self.partGroups.hasKey(name): some(self.partGroups[name]) else: none(string)

# ---------------------------------------------------------------------------
# Scene export
# ---------------------------------------------------------------------------

proc exportSceneGlbBytesWithOptions*(self: Scene, optsIn: GlbSceneOptions): seq[byte] =
  # Each part is written relative to its pivot and its node moved there, so
  # world placement is unchanged. Instances keep their prototype's origin.
  var prepared: seq[(ref PolyMesh, Vec3)] = @[]
  let names = sortedKeys(self.parts)
  for name in names:
    prepared.add(preparePart(self.parts[name].mesh, self.exportSettings))
  var nodes: seq[SceneExportNode] = @[]
  for i, name in names:
    let (meshRef, pivot) = prepared[i]
    nodes.add(SceneExportNode(
      name: name, group: self.partGroup(name), mesh: meshRef,
      trs: fromTranslation(pivot)))
  for instName in sortedKeys(self.instances):
    for inst in self.instances[instName]:
      nodes.add(SceneExportNode(
        name: inst.name, group: inst.group, mesh: inst.mesh, trs: inst.trs))
  # Deduplication re-derives node transforms from a shared prototype, which
  # would move the node origin off the requested pivot, so a scene that uses
  # pivots keeps one mesh per part.
  var opts = optsIn
  if self.exportSettings.pivot.kind != pkOrigin:
    opts.deduplicate = false
  else:
    for name in names:
      if self.parts[name].mesh[].pivot.isSome:
        opts.deduplicate = false
        break
  var glb: seq[byte]
  try:
    glb = writeSceneGlbBytesWithOptions(nodes, self.unit, opts)
  except DrawingbadgerError as e:
    failOp(e.msg)
  var extras: seq[(string, JsonNode)] = @[]
  for name in names:
    extras.add((name, self.nodeExtras(self.parts[name].mesh[], self.parts[name].inv)))
  try:
    result = addGlbProvenance(glb, self.unit, extras)
  except DrawingbadgerError as e:
    failOp(e.msg)

## Named parts followed by lightweight instances, including world placement.
proc placedNodes*(self: Scene): seq[SceneExportNode] =
  for name in sortedKeys(self.parts):
    result.add(SceneExportNode(
      name: name, group: self.partGroup(name), mesh: self.parts[name].mesh,
      trs: TrsIdentity))
  for instName in sortedKeys(self.instances):
    for inst in self.instances[instName]:
      result.add(SceneExportNode(
        name: inst.name, group: inst.group, mesh: inst.mesh, trs: inst.trs))

## Build a new scene of named meshes by mapping every placed vertex in world
## space. Instances become independent parts.
proc mapWorldVertices*(self: Scene, map: proc(p: Vec3): Vec3): Scene =
  result = newScene()
  # Coordinate changes preserve face counts; open meshes stay available.
  result.strictManifold = false
  result.maxFacesPerPart = 0
  result.allowFsImport = self.allowFsImport
  result.fsImportRoot = self.fsImportRoot
  result.fsImportRootList = self.fsImportRootList
  result.maxStatements = self.maxStatements
  result.assets = self.assets
  result.queryNotes = self.queryNotes
  result.evalWarnings = self.evalWarnings
  result.unit = self.unit

  for node in self.placedNodes():
    var m = node.worldMesh()
    for point in mitems(m.verts):
      point = map(point)
    # An instance's generated name can coincide with an existing named part.
    var name = node.name
    var suffix = 2
    while result.parts.hasKey(name):
      name = node.name & "_" & $suffix
      inc suffix
    if node.group.isSome:
      result.partGroups[name] = node.group.get
    discard result.setPart(name, m)
  if self.lastPartName.isSome:
    result.lastModified = self.lastModified
  result.strictManifold = self.strictManifold
  result.maxFacesPerPart = self.maxFacesPerPart

## Collect every named part and transformed instance for multi-object export.
proc collectSceneMeshes*(self: Scene): seq[(string, PolyMesh)] =
  if self.parts.len == 0 and self.instances.len == 0:
    fail("scene has no parts to export")
  for node in self.placedNodes():
    result.add((node.name, node.worldMesh()))

## Export ALL named parts and instances to in-memory bytes by extension
## (`glb`, `obj`, `stl`, `3mf`, `step`, `stp`, `png`, `svg`).
proc exportSceneBytes*(self: Scene, ext: string): seq[byte] =
  let e = ext.strip(leading = true, trailing = false, chars = {'.'}).toLowerAscii()
  case e
  of "glb":
    result = self.exportSceneGlbBytes(true)
  of "obj":
    let meshes = self.collectSceneMeshes()
    try:
      result = writeSceneObjBytes(meshes)
    except DrawingbadgerError as e:
      failOp(e.msg)
  of "3mf":
    let meshes = self.collectSceneMeshes()
    try:
      result = writeScene3mfBytesWithUnit(meshes, self.unit)
    except DrawingbadgerError as e:
      failOp(e.msg)
  of "stl":
    let m = self.mergedSceneMesh()
    try:
      result = writeStlBinaryBytes(m)
    except DrawingbadgerError as e:
      failOp(e.msg)
  of "step", "stp":
    let meshes = self.collectSceneMeshes()
    try:
      result = writeSceneStepBytesWithUnit(meshes, self.unit)
    except DrawingbadgerError as e:
      failOp(e.msg)
  of "png":
    result = self.renderPreviewSceneBytes(512)
  of "svg":
    result = @[]
    for ch in self.exportBlueprintSvgSceneString():
      result.add byte(ch)
  else:
    failOp("unsupported scene export extension '." & e &
      "' (supported: .glb, .obj, .stl, .3mf, .step, .stp, .png, .svg)")

proc writeByteFile(path: string, bytes: seq[byte]) =
  var s = newString(bytes.len)
  for i, b in bytes:
    s[i] = char(b)
  writeFile(path, s)

## Export all named parts as a multi-part scene file. Returns the byte count.
proc exportScenePath*(self: Scene, path: string): int =
  let ext = splitFile(path).ext
  let e = if ext.len > 0: ext[1..^1].toLowerAscii else: ""
  case e
  of "blend":
    let bytes = self.exportSceneGlbBytes(true)
    try:
      writeBlendFromGlbBytes(bytes, path)
    except SceneError:
      raise
    except DrawingbadgerError as e:
      failOp(e.msg)
    when defined(js):
      0
    else:
      try:
        int(getFileSize(path))
      except OSError:
        0
  of "glb", "obj", "3mf", "stl", "step", "stp", "png", "svg":
    let bytes = self.exportSceneBytes(e)
    try:
      writeByteFile(path, bytes)
    except OSError:
      failOp(rustIoErrorText(int(osLastError())))
    bytes.len
  else:
    failOp("unsupported scene export extension '." & e &
      "' (supported: .glb, .blend, .obj, .3mf, .stl, .step, .png, .svg)")

# ---------------------------------------------------------------------------
# Instances
# ---------------------------------------------------------------------------

## Total number of lightweight instances registered across all sets.
func totalInstanceCount*(self: Scene): int =
  for list in self.instances.values:
    result += list.len

## Register a lightweight instanced set sharing ONE prototype mesh across
## `transforms`. Under strict manifold mode the prototype is validated once.
proc addInstances*(
    self: var Scene,
    name: string,
    protoIn: PolyMesh,
    transforms: seq[Trs],
    group: Option[string],
): int =
  if transforms.len == 0:
    failOp("inst '" & name & "' requires at least 1 transform")
  var proto = protoIn
  if self.maxFacesPerPart > 0 and proto.faces.len > self.maxFacesPerPart:
    failOp("instance prototype '" & name & "' has " & $proto.faces.len &
      " faces, exceeding safety budget (" & $self.maxFacesPerPart & ")")
  var inv = compute(proto)
  if inv.boundaryEdges == 0 and inv.signedVolume < 0.0:
    proto.flipWinding()
    inv = compute(proto)
  if self.strictManifold:
    discard validateStrictSolid(name, "instance prototype", proto, inv, false)
  var cleanGroup = none(string)
  if group.isSome:
    var segs: seq[string] = @[]
    for rawSeg in group.get.split('/'):
      let seg = rawSeg.strip()
      if seg.len > 0:
        segs.add(seg)
    let s = segs.join("/")
    if s.len > 0:
      cleanGroup = some(s)
  let arcProto = newRefPolyMesh(proto)
  let count = transforms.len
  var entries: seq[SceneInstance] = @[]
  for i, trs in transforms:
    entries.add(SceneInstance(
      name: if count == 1: name else: name & "_" & $i,
      mesh: arcProto,
      trs: trs,
      group: cleanGroup,
    ))
  self.instances[name] = entries
  inc self.revision
  count

# ---------------------------------------------------------------------------
# Primitive constructors
# ---------------------------------------------------------------------------

proc addBox*(
    self: var Scene, name: string, sx, sy, sz: float, at: Vec3): MeshInvariants =
  if not sx.isFinite or not sy.isFinite or not sz.isFinite or
      sx <= 1e-9 or sy <= 1e-9 or sz <= 1e-9:
    failOp("box requires positive dimensions (sx=" & rustFloat(sx) & ", sy=" & rustFloat(sy) & ", sz=" & rustFloat(sz) & ")")
  let op = self.nextOp()
  var m = makeBox(sx, sy, sz, op)
  m.translate(at)
  self.setPart(name, m)

proc addCyl*(
    self: var Scene, name: string, r, h: float, segs: int, at: Vec3,
    axis: char): MeshInvariants =
  if not r.isFinite or not h.isFinite or r <= 1e-9 or h <= 1e-9:
    failOp("cyl requires positive radius and height (r=" & rustFloat(r) & ", h=" & rustFloat(h) & ")")
  let op = self.nextOp()
  var m = makeCylinder(r, h, segs, op)
  case axis.toLowerAscii
  of 'x': m.rotateDeg(0.0, 90.0, 0.0)
  of 'y': m.rotateDeg(90.0, 0.0, 0.0)
  else: discard
  m.translate(at)
  self.setPart(name, m)

proc addCone*(
    self: var Scene, name: string, rBot, rTop, h: float, segs: int, at: Vec3,
    axis: char): MeshInvariants =
  if not h.isFinite or h <= 1e-9 or not rBot.isFinite or not rTop.isFinite or
      rBot < 0.0 or rTop < 0.0 or fmax(rBot, rTop) <= 1e-9:
    failOp("cone requires positive height and at least one positive radius (r0=" &
      rustFloat(rBot) & ", r1=" & rustFloat(rTop) & ", h=" & rustFloat(h) & ")")
  let op = self.nextOp()
  var m = makeCone(rBot, rTop, h, segs, op)
  case axis.toLowerAscii
  of 'x': m.rotateDeg(0.0, 90.0, 0.0)
  of 'y': m.rotateDeg(90.0, 0.0, 0.0)
  else: discard
  m.translate(at)
  self.setPart(name, m)

proc addSphere*(
    self: var Scene, name: string, r: float, u, v: int, at: Vec3): MeshInvariants =
  if not r.isFinite or r <= 1e-9:
    failOp("sphere requires positive radius (r=" & rustFloat(r) & ")")
  let op = self.nextOp()
  var m = makeSphere(r, u, v, op)
  m.translate(at)
  self.setPart(name, m)

proc addTorus*(
    self: var Scene, name: string, major, minor: float, majS, minS: int,
    at: Vec3): MeshInvariants =
  if not major.isFinite or not minor.isFinite or major <= 1e-9 or minor <= 1e-9:
    failOp("torus requires positive major and minor radii (R=" & rustFloat(major) & ", r=" &
      rustFloat(minor) & ")")
  let op = self.nextOp()
  var m = makeTorus(major, minor, majS, minS, op)
  m.translate(at)
  self.setPart(name, m)

proc addRevolve*(
    self: var Scene, name: string, profile: seq[(float, float)], segs: int,
    at: Vec3): MeshInvariants =
  let op = self.nextOp()
  var m: PolyMesh
  try:
    m = makeRevolve(profile, segs, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  m.translate(at)
  self.setPart(name, m)

proc addArcTube*(
    self: var Scene, name: string, center: Vec3, rx, rz, startDeg, endDeg,
    tubeR: float, arcSegs, ringSegs: int): MeshInvariants =
  let op = self.nextOp()
  var m: PolyMesh
  try:
    m = makeArcTube(center, rx, rz, startDeg, endDeg, tubeR, arcSegs, ringSegs, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  self.setPart(name, m)

proc addTube*(
    self: var Scene, name: string, pts: seq[Vec3], r: float, ringSegs: int,
    closed: bool): MeshInvariants =
  let op = self.nextOp()
  var m: PolyMesh
  try:
    m = makeTube(pts, r, ringSegs, closed, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  self.setPart(name, m)

proc addExtrude2d*(
    self: var Scene, name: string, pts: seq[(float, float)], z0, z1: float): MeshInvariants =
  let op = self.nextOp()
  var m: PolyMesh
  try:
    m = makeExtrude2d(pts, z0, z1, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  self.setPart(name, m)

# ---------------------------------------------------------------------------
# Modeling commands
# ---------------------------------------------------------------------------

## Boolean between two named parts, certified when the boolean can prove the
## result's certificates.
proc booleanParts*(
    self: var Scene, target, other: string, opKind: BoolOp,
    keepOther: bool): MeshInvariants =
  let a = self.getPart(target)
  let aCerts = self.partCertificatesForArc(target, a)
  let b = self.getPart(other)
  let op = self.nextOp()
  var res: PolyMesh
  var certs: (bool, bool)
  try:
    (res, certs) = booleanOpCertified(a[], aCerts, b[], opKind, some(other), op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  let inv = self.setPartCertified(target, res, some(certs))
  if not keepOther and target != other:
    self.parts.del(other)
  inv

proc extrude*(
    self: var Scene, target: string, sel: FaceSelector, dist: float,
    dir: Option[Vec3]): MeshInvariants =
  let m = self.getPart(target)
  let op = self.nextOp()
  var res: PolyMesh
  try:
    res = extrudeFaces(m[], sel, dist, dir, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  self.setPart(target, res)

proc inset*(
    self: var Scene, target: string, sel: FaceSelector, amount, depth: float): MeshInvariants =
  let m = self.getPart(target)
  let op = self.nextOp()
  var res: PolyMesh
  try:
    res = insetFaces(m[], sel, amount, depth, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  self.setPart(target, res)

proc bevel*(
    self: var Scene, target: string, sel: EdgeSelector, width: float,
    segments: int): MeshInvariants =
  let m = self.getPart(target)
  let op = self.nextOp()
  var res: PolyMesh
  var warn = none(string)
  try:
    (res, warn) = bevelEdgesWithWarning(m[], sel, width, segments, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  if warn.isSome:
    self.pushWarning(warn.get)
  self.setPart(target, res)

proc subsurf*(self: var Scene, target: string, levels: int): MeshInvariants =
  let m = self.getPart(target)
  let op = self.nextOp()
  if levels > 4:
    self.pushWarning("subsurf: levels=" & $levels & " clamped to 4 (supported range 0..=4)")
  let res = subsurfCatmullClark(m[], levels, op)
  self.setPart(target, res)

proc shell*(self: var Scene, target: string, thickness: float, openTop: bool): MeshInvariants =
  let m = self.getPart(target)
  let op = self.nextOp()
  var res: PolyMesh
  try:
    res = shellSolid(m[], thickness, openTop, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  self.setPart(target, res)

proc transform*(
    self: var Scene, target: string, translate: Vec3, rotateDeg: Vec3,
    scale: Vec3): MeshInvariants =
  if not scale.x.isFinite or not scale.y.isFinite or not scale.z.isFinite or
      abs(scale.x) <= 1e-9 or abs(scale.y) <= 1e-9 or abs(scale.z) <= 1e-9:
    failOp("scale requires non-zero finite axes (sx=" & rustFloat(scale.x) & ", sy=" & rustFloat(scale.y) &
      ", sz=" & rustFloat(scale.z) & ")")
  var m = self.getPart(target)[]
  if abs(scale.x - 1.0) > 1e-12 or abs(scale.y - 1.0) > 1e-12 or abs(scale.z - 1.0) > 1e-12:
    m.scale(scale)
  if rotateDeg.lenSq > 1e-12:
    m.rotateDeg(rotateDeg.x, rotateDeg.y, rotateDeg.z)
  if translate.lenSq > 1e-12:
    m.translate(translate)
  self.setPart(target, m)

## Relational placement: place `target` resting on `z = zVal` (min z aligned).
proc alignBottomZ*(self: var Scene, target: string, zVal: float): MeshInvariants =
  var m = self.getPart(target)[]
  let bb = m.aabb()
  if bb.isValid:
    m.translate(vec3(0.0, 0.0, zVal - bb.min.z))
  self.setPart(target, m)

## Relational placement: place `target` directly on top of `base`.
proc placeOn*(self: var Scene, target, base: string): MeshInvariants =
  let baseBb = self.getPart(base)[].aabb()
  self.alignBottomZ(target, baseBb.max.z)

proc mirror*(
    self: var Scene, target: string, axis: char, unionWithOrig: bool): MeshInvariants =
  let m = self.getPart(target)
  let op = self.nextOp()
  var res: PolyMesh
  try:
    res = mirrorMesh(m[], axis, unionWithOrig, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  self.setPart(target, res)

proc arrayLinear*(
    self: var Scene, target: string, count: int, step: Vec3,
    unionAll: bool): MeshInvariants =
  let m = self.getPart(target)
  let op = self.nextOp()
  var res: PolyMesh
  try:
    res = arrayLinearBounded(m[], count, step, unionAll, self.maxFacesPerPart, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  self.setPart(target, res)

proc arrayRadial*(
    self: var Scene, target: string, count: int, unionAll: bool): MeshInvariants =
  let m = self.getPart(target)
  let op = self.nextOp()
  var res: PolyMesh
  try:
    res = arrayRadialExBounded(m[], count, 0.0, 'z', unionAll, self.maxFacesPerPart, op)
  except DrawingbadgerError as e:
    failOp(e.msg)
  self.setPart(target, res)

# ---------------------------------------------------------------------------
# Single-part export
# ---------------------------------------------------------------------------

## Export the selected (or last modified) part by path, or the merged scene.
proc exportPart*(self: Scene, path: string, partOpt: Option[string]): MeshInvariants =
  var p = partOpt
  if p.isNone:
    p = self.lastPartName
  if p.isSome:
    if not self.parts.hasKey(p.get):
      fail("unknown part '" & p.get & "' (existing parts: " & self.partListStr & ")")
    let entry = self.parts[p.get]
    try:
      exportMeshWithOptionsNamed(entry.mesh[], path, self.glbOptions(true), p.get)
    except DrawingbadgerError as e:
      failOp(e.msg)
    return entry.inv
  let m = self.mergedSceneMesh()
  try:
    exportMeshWithOptions(m, path, self.glbOptions(true))
  except DrawingbadgerError as e:
    failOp(e.msg)
  compute(m)

# ---------------------------------------------------------------------------
# Observation
# ---------------------------------------------------------------------------

func signedInt(x: int64): string =
  if x >= 0: "+" & $x else: $x

## Build a compact spatial & topological observation of the scene.
proc observe*(
    self: Scene, elapsedMs: float, prev: Option[Table[string, MeshInvariants]],
): Observation =
  var invs: Table[string, MeshInvariants]
  var warnings = self.evalWarnings
  var lines: seq[string] = @[""]

  var allManifold = true
  let collapseUnchanged = prev.isSome and self.parts.len > 2
  var unchangedNames: seq[string] = @[]
  for name in sortedKeys(self.parts):
    let entry = self.parts[name]
    let inv = entry.inv
    var partHasIssue = false
    if entry.mesh[].faces.len == 0:
      allManifold = false
      partHasIssue = true
      warnings.add("part '" & name &
        "' is empty: no geometry is left (for cut/intersect the tool contains the part, the operands do not overlap, or what remains is thinner than the boolean tolerance)")
    elif not inv.watertight or not inv.consistentWinding or inv.nonManifoldEdges > 0 or
        inv.nanVerts > 0 or hasNegligibleVolume(inv):
      allManifold = false
      partHasIssue = true
      warnings.add("part '" & name & "' invalid solid (WT=" & $inv.watertight &
        " CW=" & $inv.consistentWinding & " NM=" & $inv.nonManifoldEdges & " B=" &
        $inv.boundaryEdges & " vol=" & formatFloat(inv.volume, ffScientific, 3) & ")")
    let overlap = entry.overlapCheck
    if overlap == ocOverlap:
      allManifold = false
      partHasIssue = true
      warnings.add("part '" & name &
        "' has overlapping/self-intersecting shells (" & $inv.components &
        " components; use union=true)")
    if overlap == ocUnverified:
      partHasIssue = true
      warnings.add("part '" & name &
        "': shell overlap check unverified (work budget exceeded; " & $inv.components &
        " shells too densely interleaved to verify)")
    if overlap != ocOverlap:
      case entry.selfIxCheck
      of ocClear:
        discard
      of ocOverlap:
        allManifold = false
        partHasIssue = true
        warnings.add("part '" & name &
          "' has a self-intersecting surface (faces pass through each other)")
      of ocUnverified:
        partHasIssue = true
        warnings.add("part '" & name &
          "': self-intersection check unverified (work budget exceeded)")
    if inv.degenerateFaces > 0:
      partHasIssue = true
      warnings.add("part '" & name & "' has " & $inv.degenerateFaces & " micro-sliver faces")
    var partChanged = true
    if prev.isSome and prev.get.hasKey(name):
      let old = prev.get[name]
      partChanged = observedVolumeDelta(old.volume, inv.volume) != 0.0 or
        inv.faces != old.faces or inv.verts != old.verts or
        inv.components != old.components
      if not partChanged:
        for k in 0..2:
          if abs(inv.bboxMin[k] - old.bboxMin[k]) > 1e-5 or
              abs(inv.bboxMax[k] - old.bboxMax[k]) > 1e-5:
            partChanged = true
            break
    if collapseUnchanged and not partChanged and not partHasIssue:
      unchangedNames.add(name)
    else:
      lines.add(summaryLine(inv, name))
    invs[name] = inv
  if unchangedNames.len > 0:
    const MaxListed = 12
    var preview: string
    if unchangedNames.len <= MaxListed:
      preview = unchangedNames.join(", ")
    else:
      preview = unchangedNames[0..<MaxListed].join(", ") & ", +" &
        $(unchangedNames.len - MaxListed) & " more"
    lines.add("unchanged(" & $unchangedNames.len & "): " & preview & " (all WT=ok)")

  if self.instances.len > 0:
    let totalInst = self.totalInstanceCount
    var summary: seq[string] = @[]
    for k in sortedKeys(self.instances):
      let v = self.instances[k]
      if v.len > 0 and v[0].group.isSome:
        summary.add(k & " x" & $v.len & " [" & v[0].group.get & "]")
      else:
        summary.add(k & " x" & $v.len)
    lines.add("instances: " & $totalInst & " (" & $self.instances.len & " proto" &
      (if self.instances.len == 1: "" else: "s") & ": " & summary.join(", ") & ")")

  let status = if allManifold: "OK" else: "ERR"
  let instSuffix =
    if self.instances.len == 0: ""
    else: " insts=" & $self.totalInstanceCount
  if self.unit == DefaultUnit:
    lines[0] = status & " [" & formatFloat(elapsedMs, ffDecimal, 2) & "ms] parts=" &
      $self.parts.len & instSuffix
  else:
    lines[0] = status & " [" & formatFloat(elapsedMs, ffDecimal, 2) & "ms] parts=" &
      $self.parts.len & instSuffix & " unit=" & $self.unit

  var diffParts: seq[string] = @[]
  if prev.isSome:
    let prevMap = prev.get
    for name in sortedKeys(invs):
      let cur = invs[name]
      if prevMap.hasKey(name):
        let old = prevMap[name]
        let dv = observedVolumeDelta(old.volume, cur.volume)
        let df = int64(cur.faces) - int64(old.faces)
        if dv != 0.0 or df != 0:
          diffParts.add(name & ": vol " & displayVolume(dv, plus = true) & " -> " &
            displayVolume(cur.volume) & " | F " & signedInt(df))
        else:
          var bboxChanged = false
          for k in 0..2:
            if abs(cur.bboxMin[k] - old.bboxMin[k]) > 1e-5 or
                abs(cur.bboxMax[k] - old.bboxMax[k]) > 1e-5:
              bboxChanged = true
              break
          if bboxChanged:
            diffParts.add(name & ": bbox=[" &
              formatFloat(cur.bboxMin[0], ffDecimal, 2) & "," &
              formatFloat(cur.bboxMin[1], ffDecimal, 2) & "," &
              formatFloat(cur.bboxMin[2], ffDecimal, 2) & "]..[" &
              formatFloat(cur.bboxMax[0], ffDecimal, 2) & "," &
              formatFloat(cur.bboxMax[1], ffDecimal, 2) & "," &
              formatFloat(cur.bboxMax[2], ffDecimal, 2) & "]")
      else:
        diffParts.add("+" & name & " (vol=" & displayVolume(cur.volume) & ")")
    for oldName in sortedKeys(prevMap):
      if not invs.hasKey(oldName):
        diffParts.add("-" & oldName)
  let diff = diffParts.join("; ")
  if diff.len > 0:
    lines.add("diff: " & diff)
  if warnings.len > 0:
    lines.add("WARN: " & warnings.join(" | "))
  for note in self.queryNotes:
    lines.add("query: " & note)
  let sync = self.syncStatus(true)
  if sync.isSome:
    lines.add(sync.get)

  Observation(
    ok: allManifold,
    elapsedMs: elapsedMs,
    parts: invs,
    diff: diff,
    warnings: warnings,
    text: lines.join("\n"),
  )

## Compact invariant & tag report for a single named part.
proc observePart*(self: Scene, name: string): string =
  if not self.parts.hasKey(name):
    fail("unknown part '" & name & "' (existing parts: " & self.partListStr & ")")
  let entry = self.parts[name]
  var lines: seq[string] = @[summaryLine(entry.inv, name)]
  if self.unit != DefaultUnit:
    lines.add("unit=" & $self.unit)
  let sync = self.syncStatus(false)
  if sync.isSome:
    lines.add(sync.get)
  lines.join("\n")

# ---------------------------------------------------------------------------
# Lint
# ---------------------------------------------------------------------------

proc contactMesh(self: ContactMesh): PolyMesh =
  if self.transform.isSome:
    if self.transformed.isNone:
      self.transformed = some(self.transform.get.transformMesh(self.source[]))
    self.transformed.get
  else:
    self.source[]

## Deterministic Layer A geometric craftsmanship lint & pairwise assembly
## contact graph.
proc lint*(self: Scene, opts: LintOptions): LintReport =
  var findings: seq[LintFinding] = @[]
  var activeParts: seq[string] = @[]
  for name in sortedKeys(self.parts):
    if opts.includeConsumedHelpers or not self.consumedOperands.contains(name):
      activeParts.add(name)
  let totalParts = activeParts.len
  let totalObjs = totalParts + self.instances.len
  for name in activeParts:
    let entry = self.parts[name]
    lintPartInvariants(name, entry.inv, totalObjs, opts, findings)
    if isValidSolid(entry.inv):
      if entry.overlapCheck == ocOverlap:
        findings.add(LintFinding(
          severity: lsWarn, code: "OVERLAPPING_SHELLS", part: name,
          message: "overlapping multi-shell mesh (" & $entry.inv.components &
            " components overlap; boolean-union or split)"))
      elif entry.selfIxCheck == ocOverlap:
        findings.add(LintFinding(
          severity: lsWarn, code: "SELF_INTERSECTION", part: name,
          message: "self-intersecting surface (faces of one shell pass through each other)"))
  for instName in sortedKeys(self.instances):
    let list = self.instances[instName]
    if list.len > 0:
      let first = list[0]
      let inv = compute(first.mesh[])
      lintPartInvariants(instName, inv, totalObjs, opts, findings)
      if isValidSolid(inv):
        let overlap =
          if inv.components > 1: checkOverlappingComponents(first.mesh[])
          else: ocClear
        if overlap == ocOverlap:
          findings.add(LintFinding(
            severity: lsWarn, code: "OVERLAPPING_SHELLS", part: instName,
            message: "instance prototype has overlapping shells (" & $inv.components &
              " components)"))
        elif checkSelfIntersections(first.mesh[], SelfIntersectionBudget) == ocOverlap:
          findings.add(LintFinding(
            severity: lsWarn, code: "SELF_INTERSECTION", part: instName,
            message: "self-intersecting instance prototype"))

  var entries: seq[ContactMesh] = @[]
  for name in activeParts:
    let part = self.parts[name]
    entries.add(ContactMesh(
      name: name,
      source: part.mesh,
      transform: none(Trs),
      bounds: Aabb(
        min: fromArray(part.inv.bboxMin), max: fromArray(part.inv.bboxMax)),
      transformed: none(PolyMesh),
    ))
  for instName in sortedKeys(self.instances):
    let list = self.instances[instName]
    if list.len == 0:
      continue
    let local = list[0].mesh[].aabb()
    for inst in list:
      entries.add(ContactMesh(
        name: inst.name,
        source: inst.mesh,
        transform: if not inst.trs.isIdentity: some(inst.trs) else: none(Trs),
        bounds: inst.trs.transformAabb(local),
        transformed: none(PolyMesh),
      ))
  entries.sort(proc(a, b: ContactMesh): int =
    result = totalCmp(a.bounds.min.x, b.bounds.min.x)
    if result == 0:
      result = cmp(a.name, b.name)
  )
  var sceneBounds = emptyAabb()
  for entry in entries:
    sceneBounds.includePoint(entry.bounds.min)
    sceneBounds.includePoint(entry.bounds.max)
  # DISJOINT reporting must look at every pair the budget allows.
  var margin: float
  if opts.reportDisjoint:
    margin = Inf
  else:
    if opts.contactTolerance.isSome:
      margin = fmax(opts.contactTolerance.get, 1e-12)
    else:
      margin = opts.grazingRatio * fmax(sceneBounds.size.len, 1e-9)
  var candidatePairs: seq[(int, int)] = @[]
  var incomplete = false
  var remaining = 4096
  block pairs:
    for i in 0..<entries.len:
      let a = entries[i]
      for offset in 0..<entries.len - (i + 1):
        let b = entries[i + 1 + offset]
        if b.bounds.min.x > a.bounds.max.x + margin:
          break
        if not opts.reportDisjoint and not a.bounds.overlaps(b.bounds, margin):
          continue
        if remaining == 0:
          incomplete = true
          break pairs
        dec remaining
        let j = i + 1 + offset
        if a.name <= b.name:
          candidatePairs.add((i, j))
        else:
          candidatePairs.add((j, i))
  candidatePairs.sort(proc(x, y: (int, int)): int =
    result = cmp(entries[x[0]].name, entries[y[0]].name)
    if result == 0:
      result = cmp(entries[x[1]].name, entries[y[1]].name)
  )

  var contacts: seq[PartContact] = @[]
  for (ia, ib) in candidatePairs:
    let a = entries[ia]
    let b = entries[ib]
    let (kind, dist) = classifyContact(
      a.contactMesh, b.contactMesh, opts.grazingRatio, opts.contactTolerance)
    if kind != ckDisjoint or opts.reportDisjoint:
      contacts.add(PartContact(a: a.name, b: b.name, kind: kind, minDistance: dist))
    case kind
    of ckIntersecting:
      findings.add(LintFinding(
        severity: lsWarn, code: "PART_INTERSECTION", part: a.name & "<->" & b.name,
        message: "parts volumetrically interpenetrate (add clearance or boolean-union)"))
    of ckNearGap:
      findings.add(LintFinding(
        severity: lsWarn, code: "GRAZING_GAP", part: a.name & "<->" & b.name,
        message: "unintended micro-gap (min_dist=" & formatFloat(dist, ffDecimal, 5) &
          "); seat flush with on()/align() or widen clearance"))
    of ckFlushContact, ckDisjoint:
      discard
  if incomplete:
    findings.add(LintFinding(
      severity: lsWarn, code: "CONTACT_CHECK_INCOMPLETE", part: "scene",
      message: "contact check reached its pair budget; some pairs were not checked"))

  LintReport(clean: findings.len == 0, findings: findings, contacts: contacts)
