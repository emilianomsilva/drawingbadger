## Language-level scene state for the Drawingbadger-Pipe and Drawingbadger-DSL evaluators.
##
## The Rust reference keeps this state in `drawingbadger-core`'s `Scene`. The Nim
## kernel's scene module is not ported yet, so this module provides the subset
## the language layer needs: named parts with cached invariants, persisted
## scalars, groups, instance sets, checkpoint/rollback/undo history,
## transaction boundaries, export defaults, query notes, eval warnings and the
## compact `Observation` text/JSON. Everything here is self-contained under
## `lang/`; when `core/scene.nim` lands this can be swapped behind the same
## public API.

import std/[algorithm, json, math, options, strutils, tables]
import ../core/[
  assembly, boolean, errors, fs_roots, importers, instancing, invariants, mesh,
  units, vecmath]

# `SceneInstance.trs` is a core `Trs`; consumers that name the type get it here.
export instancing

type
  ## One lightweight scene instance sharing its prototype mesh.
  ##
  ## `mesh` is the prototype geometry (with its materials and analytic
  ## surfaces), `trs` places it in world space, and `group` is the instance
  ## set's hierarchy path. Exporters and linters use all three.
  SceneInstance* = object
    name*: string
    mesh*: PolyMesh
    trs*: Trs
    group*: Option[string]

  ## glTF export defaults set by bare `pivot(...)`, `smooth(...)`, `flat()`.
  ExportSettings* = object
    pivot*: Pivot
    smoothDeg*: Option[float]

  ## A named part with its cached invariants.
  PartEntry* = object
    mesh*: PolyMesh
    inv*: MeshInvariants
    overlapCache*: Option[OverlapCheck]
    selfIxCache*: Option[OverlapCheck]

  ## Compact result of an evaluation, mirroring `drawingbadger_core::Observation`.
  LangObservation* = object
    ok*: bool
    elapsedMs*: float
    parts*: OrderedTable[string, MeshInvariants]
    diff*: string
    warnings*: seq[string]
    text*: string

  ## Snapshot part entry. `meshRef` is shared with the scene's copy-on-write
  ## shadow (see `LangScene.partMeshRefs`); refs are never mutated in place,
  ## a mesh change replaces the ref, so snapshots stay independent. Matches
  ## core `Scene`'s `CachedPart` pattern (`core/scene.nim`), adapted here
  ## because the public `PartEntry.mesh`/`LangScene.parts` types are plain
  ## values used across the lang/mcp/server layers.
  SnapPart = object
    meshRef: ref PolyMesh
    inv: MeshInvariants
    overlapCache: Option[OverlapCheck]
    selfIxCache: Option[OverlapCheck]

  SnapInstance = object
    name: string
    meshRef: ref PolyMesh
    trs: Trs
    group: Option[string]

  SnapInstSet = object
    entries: seq[SnapInstance]

  SceneSnapshot = object
    parts: OrderedTable[string, SnapPart]
    partGroups: Table[string, string]
    partAttrs: Table[string, Table[string, string]]
    instances: Table[string, SnapInstSet]
    scalars: Table[string, float]
    consumed: seq[string]
    lastModified: Option[string]
    opCounter: uint32
    unit: Unit
    exportSettings: ExportSettings
    savedSeq: uint64

  SceneHistory = object
    snapshots: Table[string, SceneSnapshot]
    undoStack: seq[SceneSnapshot]

  SceneTransaction = object
    preSnapshot: SceneSnapshot
    preRevision: uint64
    history: SceneHistory

  ## Mutable scene state shared by both dialect evaluators.
  LangScene* = ref object
    parts*: OrderedTable[string, PartEntry]
    partGroups*: Table[string, string]
    ## Per-part generic string attributes (BIM tags set via `bim(...)`); the
    ## language layer treats keys/values as opaque strings.
    partAttrs*: Table[string, Table[string, string]]
    instances*: Table[string, seq[SceneInstance]]
    scalars*: Table[string, float]
    consumed*: seq[string]
    lastModified*: Option[string]
    opCounter*: uint32
    unit*: Unit
    exportSettings*: ExportSettings
    strictManifold*: bool
    allowFsImport*: bool
    ## Primary import root (`Scene::fs_import_root`), if any.
    fsImportRoot*: Option[string]
    ##=[Additional import roots (`Scene::fs_import_roots`); MCP servers fill
    ## this via `setFsImportRoots`.]##
    fsImportRoots*: seq[string]
    lastRenderedRev: uint64
    lastExportedRev: uint64
    assets*: Table[string, seq[byte]]
    maxFacesPerPart*: int
    maxStatements*: int
    queryNotes*: seq[string]
    evalWarnings*: seq[string]
    revision*: uint64
    ## Context of the statement currently being evaluated, kept up to date by
    ## the dialect front ends so strict diagnostics can name the failing op.
    currentStmtLine*: int
    currentOpText*: Option[string]
    history: SceneHistory
    ## Copy-on-write mesh shadows for cheap snapshots: ref to a copy of the
    ## part/instance mesh as of the last `capture`. A missing entry means
    ## "dirty" (mesh changed since; rebuilt from the live table at the next
    ## capture). Every in-place mesh mutation in this module deletes the
    ## shadow entry; `capture` also reconciles shadow keys against the live
    ## tables so external key add/remove (e.g. compact `parts.del`) cannot
    ## resurrect stale meshes. Replacing a whole entry via direct public
    ## field assignment bypasses this and must go through `setPart` instead.
    partMeshRefs: Table[string, ref PolyMesh]
    instMeshRefs: Table[(string, string), ref PolyMesh]

# ---------------------------------------------------------------------------
# Formatting helpers (Rust's `{:e}` style)
# ---------------------------------------------------------------------------

## Rust's `{value:.prec$e}`: mantissa with `prec` decimals, then `e` and the
## exponent with no `+` and no zero padding (`1.000e-30`, `0.000e0`, `1e-9`).
func rustExp(value: float, prec: int): string =
  if value != value:
    return "NaN"
  if value == Inf:
    return "inf"
  if value == NegInf:
    return "-inf"
  if value == 0.0:
    var mant = formatFloat(0.0, ffDecimal, prec)
    if mant.endsWith("."):
      mant = mant[0..^2]
    return mant & "e0"
  let neg = value < 0.0
  let v = abs(value)
  var exp = int(floor(log10(v)))
  var mant = v / pow(10.0, float(exp))
  # Guard the log10 boundary (e.g. 9.999... rounding to 10).
  if mant >= 10.0:
    mant /= 10.0
    inc exp
  elif mant < 1.0:
    mant *= 10.0
    dec exp
  var mantStr = formatFloat(mant, ffDecimal, prec)
  if mantStr.endsWith("."):
    mantStr = mantStr[0..^2]
  result = (if neg: "-" else: "") & mantStr & "e" & $exp

# ---------------------------------------------------------------------------
# Construction
# ---------------------------------------------------------------------------

proc newLangScene*(): LangScene =
  LangScene(
    parts: initOrderedTable[string, PartEntry](),
    partGroups: initTable[string, string](),
    partAttrs: initTable[string, Table[string, string]](),
    instances: initTable[string, seq[SceneInstance]](),
    scalars: initTable[string, float](),
    consumed: @[],
    lastModified: none(string),
    opCounter: 0,
    unit: DefaultUnit,
    exportSettings: ExportSettings(pivot: Pivot(kind: pkOrigin), smoothDeg: none(float)),
    strictManifold: false,
    allowFsImport: true,
    fsImportRoot: none(string),
    fsImportRoots: @[],
    lastRenderedRev: high(uint64),
    lastExportedRev: high(uint64),
    assets: initTable[string, seq[byte]](),
    maxFacesPerPart: 200_000,
    maxStatements: 4_096,
    queryNotes: @[],
    evalWarnings: @[],
    revision: 0,
    currentStmtLine: 0,
    currentOpText: none(string),
    history: SceneHistory(snapshots: initTable[string, SceneSnapshot](), undoStack: @[]),
    partMeshRefs: initTable[string, ref PolyMesh](),
    instMeshRefs: initTable[(string, string), ref PolyMesh](),
  )

proc nextOp*(s: LangScene): uint32 =
  inc s.opCounter
  s.opCounter

## Record that the current scene revision has been rendered.
proc markRendered*(s: LangScene) =
  s.lastRenderedRev = s.revision

## Record that the current scene revision has been exported.
proc markExported*(s: LangScene) =
  s.lastExportedRev = s.revision

func lastRenderedRevision*(s: LangScene): Option[uint64] =
  if s.lastRenderedRev != high(uint64): some(s.lastRenderedRev) else: none(uint64)

func lastExportedRevision*(s: LangScene): Option[uint64] =
  if s.lastExportedRev != high(uint64): some(s.lastExportedRev) else: none(uint64)

func isStaleSinceRender*(s: LangScene): bool =
  s.lastRenderedRevision.isSome and s.lastRenderedRevision.get < s.revision

func isStaleSinceExport*(s: LangScene): bool =
  s.lastExportedRevision.isSome and s.lastExportedRevision.get < s.revision

## Compact render/export freshness summary. When `onlyIfStale`, returns
## `none` unless the scene mutated after a prior render or export.
func syncStatus*(s: LangScene, onlyIfStale: bool): Option[string] =
  let staleR = s.isStaleSinceRender
  let staleE = s.isStaleSinceExport
  if onlyIfStale and not staleR and not staleE:
    return none(string)
  let fmtSlot = proc(label: string, rev: Option[uint64]): string =
    if rev.isNone: label & "=none"
    elif rev.get == s.revision: label & "=r" & $rev.get & "(ok)"
    else: label & "=r" & $rev.get & "(stale)"
  some("sync: rev=r" & $s.revision & " " & fmtSlot("render", s.lastRenderedRevision) &
    " " & fmtSlot("export", s.lastExportedRevision))

## Drop a part's copy-on-write mesh shadow; the next `capture` rebuilds it
## from the live table (one deep copy per changed mesh, not per snapshot).
proc shadowDelPart(s: LangScene, name: string) =
  s.partMeshRefs.del(name)

proc shadowDelInst(s: LangScene, setName, instName: string) =
  s.instMeshRefs.del((setName, instName))

proc shadowDelInstSet(s: LangScene, setName: string) =
  var stale: seq[(string, string)] = @[]
  for k in s.instMeshRefs.keys:
    if k[0] == setName:
      stale.add k
  for k in stale:
    s.instMeshRefs.del(k)

# ---------------------------------------------------------------------------
# Consumed operands
# ---------------------------------------------------------------------------

proc markConsumedOperand*(s: LangScene, name: string) =
  if s.parts.hasKey(name) and name notin s.consumed:
    s.consumed.add name

proc unmarkConsumed*(s: LangScene, name: string) =
  let idx = s.consumed.find(name)
  if idx >= 0:
    s.consumed.delete(idx)

proc isConsumedOperand*(s: LangScene, name: string): bool =
  name in s.consumed

# ---------------------------------------------------------------------------
# Parts
# ---------------------------------------------------------------------------

proc partNames*(s: LangScene): seq[string] =
  for k in s.parts.keys:
    result.add k
  result.sort()

proc partListStr(s: LangScene): string =
  if s.parts.len == 0:
    "none"
  else:
    s.partNames().join(", ")

proc unknownPart(s: LangScene, name: string): ref SceneError =
  newException(SceneError, "unknown part '" & name & "' (existing parts: " & s.partListStr() & ")")

proc getPart*(s: LangScene, name: string): PolyMesh =
  if not s.parts.hasKey(name):
    raise s.unknownPart(name)
  s.parts[name].mesh

proc getInvariants*(s: LangScene, name: string): MeshInvariants =
  if not s.parts.hasKey(name):
    raise s.unknownPart(name)
  s.parts[name].inv

proc hasPart*(s: LangScene, name: string): bool =
  s.parts.hasKey(name)

proc invariantsMap*(s: LangScene): OrderedTable[string, MeshInvariants] =
  result = initOrderedTable[string, MeshInvariants]()
  for name in s.partNames():
    result[name] = s.parts[name].inv

proc validateStrictSolid(
    name, kindLabel: string, m: PolyMesh, inv: MeshInvariants,
    siCertified = false) =
  if m.faces.len == 0:
    let reason =
      if kindLabel == "result":
        "empty result: no geometry is left (for cut/intersect the tool contains the part, the operands do not overlap, or what remains is thinner than the boolean tolerance)"
      else:
        "empty " & kindLabel
    raise newException(
      SceneError,
      "invariant violation on '" & name & "': " & reason & " (auto-rolled back)")
  if not inv.watertight or not inv.consistentWinding or inv.nonManifoldEdges > 0 or
      inv.nonManifoldVerts > 0 or inv.nanVerts > 0:
    var diag = ""
    let d = diagnoseBadEdges(m)
    if d.isSome:
      diag = "; " & d.get
    raise newException(
      SceneError,
      "invariant violation on '" & name & "': non-manifold " & kindLabel &
        " (WT=" & $inv.watertight & ", CW=" & $inv.consistentWinding &
        ", NM=" & $inv.nonManifoldEdges & ", NMV=" & $inv.nonManifoldVerts &
        ", B=" & $inv.boundaryEdges & ", NaN=" & $inv.nanVerts & ")" & diag &
        " (auto-rolled back)")
  if inv.hasNegligibleVolume():
    raise newException(
      SceneError,
      "invariant violation on '" & name & "': zero or negligible volume " & kindLabel &
        " (vol=" & rustExp(inv.signedVolume, 3) &
        ", vol/area^1.5=" & rustExp(inv.compactness(), 1) &
        ", minimum " & rustExp(1e-9, 0) & ") (auto-rolled back)")
  let overlap =
    if inv.components > 1: checkOverlappingComponents(m)
    else: ocClear
  if overlap == ocOverlap:
    raise newException(
      SceneError,
      "invariant violation on '" & name &
        "': overlapping/self-intersecting multi-shell " & kindLabel & " (" &
        $inv.components &
        " components overlap; use union=true or separate instances) (auto-rolled back)")
  if overlap == ocUnverified:
    raise newException(
      SceneError,
      "invariant violation on '" & name &
        "': shell overlap check exceeded its work budget (" & $inv.components &
        " shells too densely interleaved to verify; union or split the part, or run without --strict) (auto-rolled back)")
  if siCertified:
    return
  let (selfIx, witness) = checkSelfIntersectionsWithWitness(m, SelfIntersectionBudget)
  case selfIx
  of ocClear:
    discard
  of ocOverlap:
    var loc = ""
    if witness.isSome and witness.get.isFinite:
      let w = witness.get
      loc = " near (" & formatFloat(w.x, ffDecimal, 3) & ", " &
        formatFloat(w.y, ffDecimal, 3) & ", " &
        formatFloat(w.z, ffDecimal, 3) &
        "); reduce bevel/shell/solidify thickness or widen overlap/clearance"
    raise newException(
      SceneError,
      "invariant violation on '" & name & "': self-intersecting surface on " &
        kindLabel & " (faces of one shell pass through each other)" & loc &
        " (auto-rolled back)")
  of ocUnverified:
    raise newException(
      SceneError,
      "invariant violation on '" & name &
        "': self-intersection check exceeded its work budget (mesh too dense to verify; simplify or run without --strict) (auto-rolled back)")

## Insert or replace a named part, flipping inverted winding and, in strict
## mode, refusing empty/non-manifold/negligible output.
proc setPart*(s: LangScene, name: string, meshIn: PolyMesh): MeshInvariants =
  var m = meshIn
  if s.maxFacesPerPart > 0 and m.faces.len > s.maxFacesPerPart:
    raise newException(
      SceneError,
      "operation failed: part '" & name & "' has " & $m.faces.len &
        " faces, exceeding safety budget (" & $s.maxFacesPerPart & ")")
  var inv = compute(m)
  if inv.boundaryEdges == 0 and inv.signedVolume < 0.0:
    m.flipWinding()
    inv = compute(m)
  if s.strictManifold:
    validateStrictSolid(name, "result", m, inv, m.selfIntersectionCertified())
  s.lastModified = some(name)
  s.scalars.del(name)
  s.unmarkConsumed(name)
  # OrderedTable keeps an existing key's position; drop first so insertion
  # order tracks modification order (the CLI exports the last entry).
  if s.parts.hasKey(name):
    s.parts.del(name)
  s.parts[name] = PartEntry(mesh: m, inv: inv)
  s.shadowDelPart(name)
  inc s.revision
  inv

proc partGroup*(s: LangScene, name: string): Option[string] =
  if s.partGroups.hasKey(name): some(s.partGroups[name]) else: none(string)

proc setPartGroup*(s: LangScene, name, group: string) =
  var segs: seq[string] = @[]
  for seg in group.split('/'):
    let t = seg.strip()
    if t.len > 0:
      segs.add t
  let clean = segs.join("/")
  var found = false
  if s.parts.hasKey(name):
    s.unmarkConsumed(name)
    if clean.len == 0:
      s.partGroups.del(name)
    else:
      s.partGroups[name] = clean
    found = true
  if s.instances.hasKey(name):
    for inst in mitems(s.instances[name]):
      inst.group = if clean.len == 0: none(string) else: some(clean)
    found = true
  if not found:
    raise s.unknownPart(name)
  inc s.revision

proc copyPartAttrsEntry(
    entry: Table[string, string]): Table[string, string] =
  result = initTable[string, string]()
  for k, v in entry:
    result[k] = v

proc copyPartAttrs(
    src: Table[string, Table[string, string]]): Table[string, Table[string, string]] =
  result = initTable[string, Table[string, string]]()
  for k, v in src:
    result[k] = copyPartAttrsEntry(v)

## Merge generic per-part attributes into the part's entry; later values
## overwrite existing keys. Keys/values are stored verbatim (the pipe layer
## lowercases BIM keys before calling this).
proc setPartAttrs*(s: LangScene, part: string, attrs: Table[string, string]) =
  if attrs.len == 0:
    return
  var entry = initTable[string, string]()
  if s.partAttrs.hasKey(part):
    entry = copyPartAttrsEntry(s.partAttrs[part])
  for k, v in attrs:
    entry[k] = v
  s.partAttrs[part] = entry
  inc s.revision

## The part's attribute entry, or an empty table when it has none.
proc getPartAttrs*(s: LangScene, part: string): Table[string, string] =
  if s.partAttrs.hasKey(part):
    copyPartAttrsEntry(s.partAttrs[part])
  else:
    initTable[string, string]()

proc lastPartName*(s: LangScene): Option[string] =
  if s.lastModified.isSome and s.parts.hasKey(s.lastModified.get):
    s.lastModified
  else:
    none(string)

proc removePart*(s: LangScene, name: string) =
  let removedPart = s.parts.hasKey(name)
  if removedPart:
    s.parts.del(name)
  let removedInst = s.instances.hasKey(name)
  if removedInst:
    s.instances.del(name)
    s.shadowDelInstSet(name)
  s.shadowDelPart(name)
  s.partGroups.del(name)
  s.partAttrs.del(name)
  s.unmarkConsumed(name)
  if removedPart or removedInst:
    if s.lastModified.isSome and s.lastModified.get == name:
      # BTreeMap ordering: the greatest remaining part name.
      let names = s.partNames()
      s.lastModified = if names.len > 0: some(names[^1]) else: none(string)
    inc s.revision
  else:
    raise s.unknownPart(name)

# ---------------------------------------------------------------------------
# Instances
# ---------------------------------------------------------------------------

## Register an instance set sharing one prototype; returns the instance count.
proc addInstances*(
    s: LangScene, name: string, protoIn: PolyMesh, transforms: seq[Trs],
    group: Option[string]): int =
  if transforms.len == 0:
    raise newException(SceneError, "operation failed: inst '" & name & "' requires at least 1 transform")
  var proto = protoIn
  if s.maxFacesPerPart > 0 and proto.faces.len > s.maxFacesPerPart:
    raise newException(
      SceneError,
      "operation failed: instance prototype '" & name & "' has " & $proto.faces.len &
        " faces, exceeding safety budget (" & $s.maxFacesPerPart & ")")
  var inv = compute(proto)
  if inv.boundaryEdges == 0 and inv.signedVolume < 0.0:
    proto.flipWinding()
    inv = compute(proto)
  if s.strictManifold:
    validateStrictSolid(name, "instance prototype", proto, inv)
  var cleanGroup = none(string)
  if group.isSome:
    var segs: seq[string] = @[]
    for seg in group.get.split('/'):
      let t = seg.strip()
      if t.len > 0:
        segs.add t
    if segs.len > 0:
      cleanGroup = some(segs.join("/"))
  var entries: seq[SceneInstance] = @[]
  for i, trs in transforms:
    entries.add SceneInstance(
      name: if transforms.len == 1: name else: name & "_" & $i,
      mesh: proto,
      trs: trs,
      group: cleanGroup)
  s.instances[name] = entries
  s.shadowDelInstSet(name)
  inc s.revision
  transforms.len

## Instance geometry in world space: the prototype transformed by its `trs`.
## Exporters and linters that need actual triangles use this instead of the
## raw prototype.
func worldMesh*(inst: SceneInstance): PolyMesh =
  inst.trs.transformMesh(inst.mesh)

proc totalInstanceCount*(s: LangScene): int =
  for list in s.instances.values:
    result += list.len

# ---------------------------------------------------------------------------
# Assembly solving and fuse over the live scene
# ---------------------------------------------------------------------------

## Fuse compatibility key for a part: its group plus all BIM attributes
## except the display `name`. Parts only fuse with equal keys, so a wall
## never merges into a column or across storeys/materials/groups.
proc compatKey*(s: LangScene, name: string): string =
  let attrs = if s.partAttrs.hasKey(name): s.partAttrs[name]
    else: initTable[string, string]()
  fuseCompatKey(attrs, s.partGroup(name).get(""))

proc instanceEntryExists(s: LangScene, name: string): bool =
  for list in s.instances.values:
    for inst in list:
      if inst.name == name:
        return true

## Run the collision solver over all parts and placed instances
## (or only the selected ones when `onlyParts` is non-empty; it accepts
## part names, instance names and whole instance-set names, and so does
## `opts.pinned`, which pins every instance of a named set), applying the
## resulting translations in place: part meshes are translated,
## instances move by adjusting their TRS translation. Returns the
## solver report (per-entry deltas, residual pairs).
proc solveSceneCollisions*(s: LangScene, opts: SolveOptions,
    onlyParts: seq[string] = @[]): SolveReport =
  var sopts = opts
  # `pinned` may name a part, one instance, or a whole instance set (which
  # expands to every instance of that set).
  var pinned: seq[string] = @[]
  for name in opts.pinned:
    if s.hasPart(name) or s.instanceEntryExists(name):
      if name notin pinned:
        pinned.add name
    elif s.instances.hasKey(name):
      for inst in s.instances[name]:
        if inst.name notin pinned:
          pinned.add inst.name
    else:
      raise s.unknownPart(name)
  sopts.pinned = pinned
  var entries: seq[AssemblyEntry] = @[]
  var partOfEntry: seq[string] = @[]
  var instRef: seq[(string, int)] = @[]
  for name in s.partNames():
    if onlyParts.len > 0 and name notin onlyParts:
      continue
    entries.add assemblyEntry(name, s.parts[name].mesh)
    partOfEntry.add name
    instRef.add ("", -1)
  var setNames: seq[string] = @[]
  for setName in s.instances.keys:
    setNames.add setName
  setNames.sort()
  for setName in setNames:
    for i, inst in s.instances[setName]:
      if onlyParts.len > 0 and inst.name notin onlyParts and
          setName notin onlyParts:
        continue
      entries.add assemblyEntry(inst.name, worldMesh(inst))
      partOfEntry.add ""
      instRef.add (setName, i)
  result = solveCollisions(entries, sopts)
  var touched = false
  for i, d in result.deltas:
    if d.lenSq == 0.0:
      continue
    touched = true
    if partOfEntry[i].len > 0:
      let partName = partOfEntry[i]
      for name, entry in mpairs(s.parts):
        if name == partName:
          entry.mesh.translate(d)
          entry.inv = compute(entry.mesh)
          entry.overlapCache = none(OverlapCheck)
          entry.selfIxCache = none(OverlapCheck)
          s.shadowDelPart(partName)
    else:
      let (setName, idx) = instRef[i]
      var tr = s.instances[setName][idx].trs
      tr.translation[0] += d.x
      tr.translation[1] += d.y
      tr.translation[2] += d.z
      s.instances[setName][idx].trs = tr
  if touched:
    inc s.revision

type SceneFuseEntry = object
  display: string
  isInstance: bool
  setName: string
  instIndex: int

proc removeInstanceEntry(s: LangScene, setName, entryName: string) =
  if not s.instances.hasKey(setName):
    return
  var idx = -1
  for i, inst in s.instances[setName]:
    if inst.name == entryName:
      idx = i
      break
  if idx < 0:
    return
  s.instances[setName].delete(idx)
  s.shadowDelInst(setName, entryName)
  if s.instances[setName].len == 0:
    s.instances.del(setName)
  inc s.revision

## Fuse touching/interpenetrating parts and placed instances in place
## (see `assembly.fuseParts` for eligibility). `names` empty means all
## parts and all instances; otherwise it may list part names, instance
## set names or individual instance names. Instances fuse only with
## instances of their own set (their key includes the set), and any
## component that includes an instance becomes a normal part, because a
## fused solid no longer shares the prototype. Each fused component
## becomes one part named after its first sorted member, or `resultName`
## when given and exactly one component fused. Attributes and group are
## inherited from the first member; components that fail are left
## untouched and reported.
proc fuseSceneParts*(s: LangScene, names: seq[string], opts: FuseOptions,
    resultName: Option[string] = none(string)): FuseReport =
  var selected: seq[string] = @[]
  var instCands: seq[(string, int, string)] = @[]
  proc addInst(setName: string, idx: int, display: string) =
    for cand in instCands:
      if cand[0] == setName and cand[1] == idx:
        return
    instCands.add (setName, idx, display)
  if names.len == 0:
    selected = s.partNames()
    var setNames: seq[string] = @[]
    for setName in s.instances.keys:
      setNames.add setName
    setNames.sort()
    for setName in setNames:
      for i, inst in s.instances[setName]:
        addInst(setName, i, inst.name)
  else:
    for name in names:
      var found = false
      if s.hasPart(name):
        if name notin selected:
          selected.add name
        found = true
      if s.instances.hasKey(name):
        for i, inst in s.instances[name]:
          addInst(name, i, inst.name)
        found = true
      for setName in s.instances.keys:
        for i, inst in s.instances[setName]:
          if inst.name == name:
            addInst(setName, i, inst.name)
            found = true
      if not found:
        raise s.unknownPart(name)
  selected.sort()
  instCands.sort(proc(x, y: (string, int, string)): int = cmp(x[2], y[2]))

  var sub = initOrderedTable[string, PolyMesh]()
  var entryOf = initTable[string, SceneFuseEntry]()
  var preFailures: seq[FuseFailure] = @[]
  for name in selected:
    sub[name] = s.parts[name].mesh
    entryOf[name] = SceneFuseEntry(display: name)
  for (setName, idx, display) in instCands:
    if sub.hasKey(display):
      preFailures.add FuseFailure(members: @[display],
        message: "instance name collides with another fuse candidate")
      continue
    sub[display] = s.instances[setName][idx].worldMesh()
    entryOf[display] = SceneFuseEntry(
      display: display, isInstance: true, setName: setName, instIndex: idx)

  let keyOf = proc(name: string): string {.closure.} =
    let entry = entryOf[name]
    if entry.isInstance:
      let inst = s.instances[entry.setName][entry.instIndex]
      "instance:" & entry.setName & ";" &
        fuseCompatKey(s.getPartAttrs(name), inst.group.get(""))
    else:
      s.compatKey(name)
  let (fusedTable, rep) = fuseParts(sub, opts, keyOf)
  result = rep
  result.failures = preFailures & result.failures
  for ci in 0 ..< result.components.len:
    let comp = result.components[ci]
    let merged = fusedTable[comp.name]
    let first = entryOf[comp.members[0]]
    let attrs = s.getPartAttrs(first.display)
    let grp =
      if first.isInstance:
        s.instances[first.setName][first.instIndex].group
      else:
        s.partGroup(first.display)
    var mergedName = comp.name
    if resultName.isSome and result.components.len == 1:
      mergedName = resultName.get
      if mergedName != comp.name and mergedName in comp.members:
        mergedName = comp.name
      elif mergedName != comp.name and
          (s.hasPart(mergedName) or s.instanceEntryExists(mergedName)):
        raise newException(SceneError,
          "fuse result name '" & mergedName & "' already exists")
    discard s.setPart(mergedName, merged)
    if attrs.len > 0:
      s.setPartAttrs(mergedName, attrs)
    if grp.isSome:
      s.setPartGroup(mergedName, grp.get)
    for m in comp.members:
      let entry = entryOf[m]
      if entry.isInstance:
        s.removeInstanceEntry(entry.setName, entry.display)
      elif m != mergedName:
        s.removePart(m)
    result.components[ci].name = mergedName

# ---------------------------------------------------------------------------
# Scalars, notes, warnings
# ---------------------------------------------------------------------------

proc setScalar*(s: LangScene, name: string, value: float) =
  s.scalars[name] = value

proc getScalar*(s: LangScene, name: string): Option[float] =
  if s.scalars.hasKey(name): some(s.scalars[name]) else: none(float)

proc clearScalars*(s: LangScene) =
  s.scalars.clear()

proc pushNote*(s: LangScene, note: string) =
  s.queryNotes.add note

proc pushWarning*(s: LangScene, warn: string) =
  s.evalWarnings.add warn

proc takeNotes*(s: LangScene): seq[string] =
  result = s.queryNotes
  s.queryNotes = @[]

proc takeWarnings*(s: LangScene): seq[string] =
  result = s.evalWarnings
  s.evalWarnings = @[]

# ---------------------------------------------------------------------------
# Asset import
# ---------------------------------------------------------------------------

## Attach an in-memory binary asset (e.g. `.glb`, `.obj`, `.stl`) for zero-disk
## `load("name")`. At most 32 assets are kept; a new key evicts the oldest.
proc insertAsset*(s: LangScene, name: string, bytes: seq[byte]) =
  if not s.assets.hasKey(name) and s.assets.len >= 32:
    # The reference keeps assets in a BTreeMap and evicts its smallest key.
    var first = ""
    for k in s.assets.keys:
      if first.len == 0 or k < first:
        first = k
    s.assets.del(first)
  s.assets[name] = bytes

## Resolve an import path against the sandbox rules (`allow_fs_import` and
## `--root` folders), mirroring `Scene::resolve_import_path`: with roots
## configured the path must canonicalize (exist), the primary root must
## canonicalize, and escaping the sole primary root is named as such.
proc resolveImportPath*(s: LangScene, pathOrKey: string): string =
  if not s.allowFsImport:
    raise newException(
      ImportError,
      "filesystem import disabled in sandboxed mode; upload '" & pathOrKey &
        "' in request assets")
  let extraRoots = s.fsImportRoots
  if s.fsImportRoot.isNone and extraRoots.len == 0:
    return pathOrKey
  var canonFile: string
  try:
    canonFile = canonicalizePath(pathOrKey)
  except DrawingbadgerError as e:
    raise newException(
      ImportError,
      "cannot resolve import path '" & pathOrKey & "': " & e.msg)
  if s.fsImportRoot.isSome:
    let root = s.fsImportRoot.get
    var canonRoot: string
    try:
      canonRoot = canonicalizePath(root)
    except DrawingbadgerError as e:
      raise newException(
        ImportError, "invalid filesystem import root '" & root & "': " & e.msg)
    if canonFile == canonRoot or canonFile.startsWith(canonRoot & "/") or
        canonRoot == "/":
      return canonFile
    if extraRoots.len == 0:
      raise newException(
        ImportError,
        "filesystem import path '" & pathOrKey &
          "' escapes allowed directory '" & root & "'")
  for root in extraRoots:
    try:
      let canonRoot = canonicalizePath(root)
      if canonFile == canonRoot or canonFile.startsWith(canonRoot & "/") or
          canonRoot == "/":
        return canonFile
    except DrawingbadgerError:
      discard
  var list: seq[string] = @[]
  if s.fsImportRoot.isSome:
    list.add(s.fsImportRoot.get)
  list.add(extraRoots)
  raise newException(
    ImportError,
    "filesystem import path '" & pathOrKey &
      "' is outside the allowed --root folder(s): " & list.join(", "))

## Rust `Path::extension`: the part after the final `.` of the file name,
## `none` when there is no dot or the file name is a dotfile like `.hidden`.
proc rustPathExtension(p: string): Option[string] =
  let slash = p.rfind('/')
  let name = if slash >= 0: p[slash + 1..^1] else: p
  if name.len == 0 or name == "." or name == "..":
    return none(string)
  let dot = name.rfind('.')
  if dot <= 0:
    return none(string)
  some(name[dot + 1..^1])

## Load a mesh from an in-memory asset or (if allowed) from disk. glTF
## positions are metres, so they are converted back to the scene unit.
proc loadAssetMeshWithOpts*(
    s: LangScene, pathOrKey: string, yup: Option[bool]): PolyMesh =
  let ext = rustPathExtension(pathOrKey)
  var mesh: PolyMesh
  if s.assets.hasKey(pathOrKey):
    mesh = importMeshBytesWithOpts(
      s.assets[pathOrKey], ext.get("glb"), yup)
  else:
    mesh = importMeshWithOpts(s.resolveImportPath(pathOrKey), yup)
  let isGlb =
    if ext.isSome: ext.get.toLowerAscii() == "glb"
    else: s.assets.hasKey(pathOrKey)
  let k = metersPerUnit(s.unit)
  if isGlb and k != 1.0:
    let sc = 1.0 / k
    mesh.scale(vec3(sc, sc, sc))
  mesh

## Read a GLB as named parts, in the current scene unit.
proc loadGlbParts*(
    s: LangScene, pathOrKey: string, yup: Option[bool]): seq[(string, PolyMesh)] =
  var parts: seq[(string, PolyMesh)]
  if s.assets.hasKey(pathOrKey):
    parts = readGlbParts(s.assets[pathOrKey], yup)
  else:
    parts = readGlbPartsFile(s.resolveImportPath(pathOrKey), yup)
  let k = metersPerUnit(s.unit)
  if k != 1.0:
    let sc = 1.0 / k
    for i in 0..<parts.len:
      parts[i][1].scale(vec3(sc, sc, sc))
  parts

# ---------------------------------------------------------------------------
# History: checkpoints, rollback, undo, transactions
# ---------------------------------------------------------------------------

proc freshMeshRef(m: sink PolyMesh): ref PolyMesh =
  new(result)
  result[] = move(m)

func meshOf(r: ref PolyMesh): PolyMesh =
  if r.isNil: newPolyMesh() else: r[]

proc capture(s: LangScene): SceneSnapshot =
  # Reconcile shadows with live keys first: an external `parts.del`/add
  # (compact boolean ops) must not leave a stale shadow that a later
  # capture would resurrect, nor keep refs for parts that no longer exist.
  var staleParts: seq[string] = @[]
  for k in s.partMeshRefs.keys:
    if not s.parts.hasKey(k):
      staleParts.add k
  for k in staleParts:
    s.partMeshRefs.del(k)
  var liveInstKeys: seq[(string, string)] = @[]
  var snapInstances = initTable[string, SnapInstSet]()
  # Keys + mitems: plain `pairs`/`[]` iteration would deep-copy every
  # instance mesh per capture, defeating the shadow refs.
  for setName in s.instances.keys:
    var entries = newSeqOfCap[SnapInstance](s.instances[setName].len)
    for inst in mitems(s.instances[setName]):
      liveInstKeys.add (setName, inst.name)
      let key = (setName, inst.name)
      var meshRef: ref PolyMesh
      if s.instMeshRefs.hasKey(key):
        meshRef = s.instMeshRefs[key]
      else:
        meshRef = freshMeshRef(inst.mesh)
        s.instMeshRefs[key] = meshRef
      entries.add SnapInstance(
        name: inst.name, meshRef: meshRef, trs: inst.trs, group: inst.group)
    snapInstances[setName] = SnapInstSet(entries: entries)
  var staleInsts: seq[(string, string)] = @[]
  for k in s.instMeshRefs.keys:
    if k notin liveInstKeys:
      staleInsts.add k
  for k in staleInsts:
    s.instMeshRefs.del(k)
  var snapParts = initOrderedTable[string, SnapPart]()
  for name in s.parts.keys:
    var meshRef: ref PolyMesh
    if s.partMeshRefs.hasKey(name):
      meshRef = s.partMeshRefs[name]
    else:
      meshRef = freshMeshRef(s.parts[name].mesh)
      s.partMeshRefs[name] = meshRef
    snapParts[name] = SnapPart(
      meshRef: meshRef, inv: s.parts[name].inv,
      overlapCache: s.parts[name].overlapCache,
      selfIxCache: s.parts[name].selfIxCache)
  SceneSnapshot(
    parts: snapParts,
    partGroups: s.partGroups,
    partAttrs: copyPartAttrs(s.partAttrs),
    instances: snapInstances,
    scalars: s.scalars,
    consumed: s.consumed,
    lastModified: s.lastModified,
    opCounter: s.opCounter,
    unit: s.unit,
    exportSettings: s.exportSettings,
    savedSeq: 0)

proc restore(s: LangScene, snap: SceneSnapshot) =
  # Materialize deep copies out of the shared refs (snapshot refs are never
  # written through, so the snapshot stays valid for a second restore) and
  # re-seed the shadows from the snapshot's refs.
  var parts = initOrderedTable[string, PartEntry]()
  var partRefs = initTable[string, ref PolyMesh]()
  for name, sp in snap.parts:
    parts[name] = PartEntry(
      mesh: meshOf(sp.meshRef), inv: sp.inv,
      overlapCache: sp.overlapCache, selfIxCache: sp.selfIxCache)
    partRefs[name] = sp.meshRef
  var instances = initTable[string, seq[SceneInstance]]()
  var instRefs = initTable[(string, string), ref PolyMesh]()
  for setName, snapSet in snap.instances:
    var entries = newSeqOfCap[SceneInstance](snapSet.entries.len)
    for se in snapSet.entries:
      entries.add SceneInstance(
        name: se.name, mesh: meshOf(se.meshRef), trs: se.trs, group: se.group)
      instRefs[(setName, se.name)] = se.meshRef
    instances[setName] = entries
  s.parts = parts
  s.partGroups = snap.partGroups
  s.partAttrs = copyPartAttrs(snap.partAttrs)
  s.instances = instances
  s.scalars = snap.scalars
  s.consumed = snap.consumed
  s.lastModified = snap.lastModified
  s.opCounter = snap.opCounter
  s.unit = snap.unit
  s.exportSettings = snap.exportSettings
  s.partMeshRefs = partRefs
  s.instMeshRefs = instRefs

proc pushUndo*(s: LangScene) =
  s.history.undoStack.add s.capture()
  if s.history.undoStack.len > 64:
    s.history.undoStack.delete(0)

proc checkpoint*(s: LangScene, name: string) =
  if not s.history.snapshots.hasKey(name) and s.history.snapshots.len >= 64:
    var oldestKey = ""
    var oldestSeq = high(uint64)
    for k, snap in s.history.snapshots:
      if snap.savedSeq < oldestSeq or (snap.savedSeq == oldestSeq and k < oldestKey):
        oldestSeq = snap.savedSeq
        oldestKey = k
    s.history.snapshots.del(oldestKey)
  var nextSeq = 1'u64
  for snap in s.history.snapshots.values:
    if snap.savedSeq >= nextSeq:
      nextSeq = snap.savedSeq + 1
  var snap = s.capture()
  snap.savedSeq = nextSeq
  s.history.snapshots[name] = snap

proc latestCheckpointTag*(s: LangScene): Option[string] =
  var best = ""
  var bestSeq = 0'u64
  for k, snap in s.history.snapshots:
    if snap.savedSeq > bestSeq or (snap.savedSeq == bestSeq and k > best):
      bestSeq = snap.savedSeq
      best = k
  if best.len > 0: some(best) else: none(string)

proc rollback*(s: LangScene, name: string) =
  if not s.history.snapshots.hasKey(name):
    var avail = ""
    if s.history.snapshots.len > 0:
      var names: seq[string] = @[]
      for k in s.history.snapshots.keys:
        names.add k
      names.sort()
      avail = " (existing checkpoints: " & names.join(", ") & ")"
    raise newException(SceneError, "unknown checkpoint '" & name & "'" & avail)
  let snap = s.history.snapshots[name]
  s.pushUndo()
  s.restore(snap)
  inc s.revision
  s.queryNotes = @[]
  s.evalWarnings = @[]

proc undo*(s: LangScene) =
  if s.history.undoStack.len == 0:
    raise newException(SceneError, "nothing to undo")
  let snap = s.history.undoStack.pop()
  s.restore(snap)
  inc s.revision
  s.queryNotes = @[]
  s.evalWarnings = @[]

proc beginTransaction*(s: LangScene): SceneTransaction =
  SceneTransaction(
    preSnapshot: s.capture(),
    preRevision: s.revision,
    history: s.history)

proc commitTransaction*(s: LangScene, tx: SceneTransaction) =
  if s.revision > tx.preRevision or s.unit != tx.preSnapshot.unit or
      s.exportSettings != tx.preSnapshot.exportSettings:
    s.revision = tx.preRevision + 1
  # Preserve an explicit in-script undo (it shrank the undo stack).
  if s.history.undoStack.len >= tx.history.undoStack.len:
    s.history.undoStack.add tx.preSnapshot
    if s.history.undoStack.len > 64:
      s.history.undoStack.delete(0)

proc abortTransaction*(s: LangScene, tx: SceneTransaction) =
  s.restore(tx.preSnapshot)
  s.revision = tx.preRevision
  s.history = tx.history
  s.queryNotes = @[]
  s.evalWarnings = @[]

# ---------------------------------------------------------------------------
# Observation
# ---------------------------------------------------------------------------

proc invariantsJson*(inv: MeshInvariants): JsonNode =
  var tags = newJObject()
  for k, v in inv.tags:
    tags[k] = %v
  %*{
    "verts": inv.verts,
    "edges": inv.edges,
    "faces": inv.faces,
    "tris": inv.tris,
    "euler": inv.euler,
    "genus": inv.genus,
    "watertight": inv.watertight,
    "consistent_winding": inv.consistentWinding,
    "non_manifold_edges": inv.nonManifoldEdges,
    "non_manifold_verts": inv.nonManifoldVerts,
    "boundary_edges": inv.boundaryEdges,
    "degenerate_faces": inv.degenerateFaces,
    "nan_verts": inv.nanVerts,
    "components": inv.components,
    "signed_volume": inv.signedVolume,
    "volume": inv.volume,
    "surface_area": inv.surfaceArea,
    "bbox_min": @[inv.bboxMin[0], inv.bboxMin[1], inv.bboxMin[2]],
    "bbox_max": @[inv.bboxMax[0], inv.bboxMax[1], inv.bboxMax[2]],
    "size": @[inv.size[0], inv.size[1], inv.size[2]],
    "tags": tags,
  }

## Volume delta with a relative tolerance, as `observed_volume_delta`.
func observedVolumeDelta(previous, current: float): float =
  let delta = current - previous
  let tolerance = max(abs(previous), abs(current)) * 1e-9
  if abs(delta) > tolerance: delta else: 0.0

func bboxChanged(a, b: MeshInvariants): bool =
  for k in 0..2:
    if abs(a.bboxMin[k] - b.bboxMin[k]) > 1e-5 or
        abs(a.bboxMax[k] - b.bboxMax[k]) > 1e-5:
      return true
  false

## Compact (~80-150 token) spatial and topological observation of the scene.
proc observe*(
    s: LangScene, elapsedMs: float,
    prev: Option[OrderedTable[string, MeshInvariants]]): LangObservation =
  var invs = initOrderedTable[string, MeshInvariants]()
  var warnings = s.evalWarnings
  var lines: seq[string] = @[""]
  var allManifold = true
  let collapseUnchanged = prev.isSome and s.parts.len > 2
  var unchangedNames: seq[string] = @[]

  for name in s.partNames():
    var entry = s.parts[name]
    let inv = entry.inv
    var partHasIssue = false
    if entry.mesh.faces.len == 0:
      allManifold = false
      partHasIssue = true
      warnings.add "part '" & name & "' is empty: no geometry is left (for cut/intersect the tool contains the part, the operands do not overlap, or what remains is thinner than the boolean tolerance)"
    elif not inv.watertight or not inv.consistentWinding or inv.nonManifoldEdges > 0 or
        inv.nanVerts > 0 or inv.hasNegligibleVolume():
      allManifold = false
      partHasIssue = true
      warnings.add "part '" & name & "' invalid solid (WT=" & $inv.watertight &
        " CW=" & $inv.consistentWinding & " NM=" & $inv.nonManifoldEdges &
        " B=" & $inv.boundaryEdges & " vol=" & rustExp(inv.volume, 3) & ")"
    if entry.overlapCache.isNone:
      entry.overlapCache = some(
        if inv.components > 1: checkOverlappingComponents(entry.mesh)
        else: ocClear)
    let overlap = entry.overlapCache.get
    if overlap == ocOverlap:
      allManifold = false
      partHasIssue = true
      warnings.add "part '" & name &
        "' has overlapping/self-intersecting shells (" & $inv.components &
        " components; use union=true)"
    if overlap == ocUnverified:
      partHasIssue = true
      warnings.add "part '" & name &
        "': shell overlap check unverified (work budget exceeded; " &
        $inv.components & " shells too densely interleaved to verify)"
    if overlap != ocOverlap:
      if entry.selfIxCache.isNone:
        entry.selfIxCache = some(
          if entry.mesh.selfIntersectionCertified(): ocClear
          else: checkSelfIntersectionsWithWitness(
            entry.mesh, SelfIntersectionBudget)[0])
      case entry.selfIxCache.get
      of ocClear:
        discard
      of ocOverlap:
        allManifold = false
        partHasIssue = true
        warnings.add "part '" & name &
          "' has a self-intersecting surface (faces pass through each other)"
      of ocUnverified:
        partHasIssue = true
        warnings.add "part '" & name &
          "': self-intersection check unverified (work budget exceeded)"
    s.parts[name] = entry
    if inv.degenerateFaces > 0:
      partHasIssue = true
      warnings.add "part '" & name & "' has " & $inv.degenerateFaces & " micro-sliver faces"
    var partChanged = true
    if prev.isSome and prev.get.hasKey(name):
      let old = prev.get[name]
      partChanged = observedVolumeDelta(old.volume, inv.volume) != 0.0 or
        inv.faces != old.faces or inv.verts != old.verts or
        inv.components != old.components or bboxChanged(inv, old)
    if collapseUnchanged and not partChanged and not partHasIssue:
      unchangedNames.add name
    else:
      lines.add summaryLine(inv, name)
    invs[name] = inv

  if unchangedNames.len > 0:
    const maxListed = 12
    var preview: string
    if unchangedNames.len <= maxListed:
      preview = unchangedNames.join(", ")
    else:
      preview = unchangedNames[0..<maxListed].join(", ") & ", +" &
        $(unchangedNames.len - maxListed) & " more"
    lines.add "unchanged(" & $unchangedNames.len & "): " & preview & " (all WT=ok)"

  if s.instances.len > 0:
    let totalInst = s.totalInstanceCount()
    var summary: seq[string] = @[]
    var keys: seq[string] = @[]
    for k in s.instances.keys:
      keys.add k
    keys.sort()
    for k in keys:
      let list = s.instances[k]
      if list.len > 0 and list[0].group.isSome:
        summary.add k & " x" & $list.len & " [" & list[0].group.get & "]"
      else:
        summary.add k & " x" & $list.len
    lines.add "instances: " & $totalInst & " (" & $s.instances.len &
      " proto" & (if s.instances.len == 1: "" else: "s") & ": " &
      summary.join(", ") & ")"

  let status = if allManifold: "OK" else: "ERR"
  let instSuffix =
    if s.instances.len == 0: ""
    else: " insts=" & $s.totalInstanceCount()
  lines[0] =
    if s.unit == DefaultUnit:
      status & " [" & formatFloat(elapsedMs, ffDecimal, 2) & "ms] parts=" & $s.parts.len & instSuffix
    else:
      status & " [" & formatFloat(elapsedMs, ffDecimal, 2) & "ms] parts=" & $s.parts.len &
        instSuffix & " unit=" & symbol(s.unit)

  var diffParts: seq[string] = @[]
  if prev.isSome:
    let prevMap = prev.get
    for name in invs.keys:
      let cur = invs[name]
      if prevMap.hasKey(name):
        let old = prevMap[name]
        let dv = observedVolumeDelta(old.volume, cur.volume)
        let df = cur.faces - old.faces
        if dv != 0.0 or df != 0:
          diffParts.add name & ": vol " & displayVolume(dv, true) & " -> " &
            displayVolume(cur.volume) & " | F " & (if df >= 0: "+" else: "") & $df
        elif bboxChanged(cur, old):
          diffParts.add name & ": bbox=[" &
            formatFloat(cur.bboxMin[0], ffDecimal, 2) & "," &
            formatFloat(cur.bboxMin[1], ffDecimal, 2) & "," &
            formatFloat(cur.bboxMin[2], ffDecimal, 2) & "]..[" &
            formatFloat(cur.bboxMax[0], ffDecimal, 2) & "," &
            formatFloat(cur.bboxMax[1], ffDecimal, 2) & "," &
            formatFloat(cur.bboxMax[2], ffDecimal, 2) & "]"
      else:
        diffParts.add "+" & name & " (vol=" & displayVolume(cur.volume) & ")"
    for oldName in prevMap.keys:
      if not invs.hasKey(oldName):
        diffParts.add "-" & oldName
  let diff = diffParts.join("; ")
  if diff.len > 0:
    lines.add "diff: " & diff
  if warnings.len > 0:
    lines.add "WARN: " & warnings.join(" | ")
  for note in s.queryNotes:
    lines.add "query: " & note
  let sync = s.syncStatus(true)
  if sync.isSome:
    lines.add sync.get

  LangObservation(
    ok: allManifold,
    elapsedMs: elapsedMs,
    parts: invs,
    diff: diff,
    warnings: warnings,
    text: lines.join("\n"))

## JSON form of an observation, matching the reference `Observation` struct.
proc toJson*(obs: LangObservation): JsonNode =
  var parts = newJObject()
  for name, inv in obs.parts:
    parts[name] = invariantsJson(inv)
  var warns = newJArray()
  for w in obs.warnings:
    warns.add %w
  %*{
    "ok": obs.ok,
    "elapsed_ms": obs.elapsedMs,
    "parts": parts,
    "diff": obs.diff,
    "warnings": warns,
    "text": obs.text,
  }
