## Mesh export adapter for the `drawingbadger` CLI.
##
## Wraps the core exporters with the CLI's unit, pivot and smoothing
## handling, multi-part scene exports, and the reference error messages.
## glTF provenance (`asset.extras`, per-node `extras`) is patched here on
## top of core's `patchGlbJson` (`core/export_opts.nim`, sorted keys).

import std/[algorithm, json, math, options, os, strutils, tables]

import ../bim/[ifc_export, meta]
import ../core/[errors, export_opts, exporters, instancing, invariants, mesh,
  units, vecmath]
import ./[ioerr, scenestate]

## Version written into glTF provenance (tracks the reference crate).
const PortVersion = "0.1.0"

## Name of the last-modified part (ordered-table insertion order is the best
## signal the current language layer exposes).
func lastPartName*(parts: OrderedTable[string, PolyMesh]): string =
  for name in parts.keys:
    result = name

## The last part in the table.
func lastPart*(parts: OrderedTable[string, PolyMesh]): PolyMesh =
  for _, m in parts:
    result = m

## Part names in Rust `BTreeMap` order (sorted by name), matching the
## reference scene's `parts` iteration (`placed_nodes`/`merged_scene_mesh`).
func sortedPartNames(parts: OrderedTable[string, PolyMesh]): seq[string] =
  for name in parts.keys:
    result.add name
  result.sort()

## Concatenate every part into one mesh.
func mergedParts*(parts: OrderedTable[string, PolyMesh]): PolyMesh =
  result = newPolyMesh()
  for name in sortedPartNames(parts):
    result.appendMesh(parts[name])

## Parts as `(name, mesh)` pairs in sorted-name (`BTreeMap`) order.
func partPairs*(parts: OrderedTable[string, PolyMesh]): seq[(string, PolyMesh)] =
  for name in sortedPartNames(parts):
    result.add (name, parts[name])

## Parts plus world-space instance meshes, as `placed_nodes` yields them.
func scenePairs*(
    parts: OrderedTable[string, PolyMesh], instances: seq[InstanceEntry]
): seq[(string, PolyMesh)] =
  result = partPairs(parts)
  for inst in instances:
    result.add (inst.name, inst.trs.transformMesh(inst.mesh))

## Merge named meshes into one.
func mergedPairs(pairs: seq[(string, PolyMesh)]): PolyMesh =
  result = newPolyMesh()
  for (_, m) in pairs:
    result.appendMesh(m)

## Parts plus world-space instance meshes as a named table (for render/draw).
func sceneMeshTable*(
    parts: OrderedTable[string, PolyMesh], instances: seq[InstanceEntry]
): OrderedTable[string, PolyMesh] =
  result = parts
  for inst in instances:
    result[inst.name] = inst.trs.transformMesh(inst.mesh)

func bareExt(path: string): string =
  let ext = splitFile(path).ext
  if ext.len > 0: ext[1 .. ^1].toLowerAscii() else: ""

# ---------------------------------------------------------------------------
# GLB JSON provenance patching
# ---------------------------------------------------------------------------

## Rewrite the JSON chunk of a GLB via core `patchGlbJson` (sorted keys,
## serde `BTreeMap` order), keeping the CLI's `operation failed: ` prefix.
proc patchGlbJsonPrefixed(
    glb: seq[byte], edit: proc(root: var JsonNode)
): seq[byte] =
  try:
    patchGlbJson(glb, edit)
  except ExportError as e:
    raise newException(ExportError,
      (if e.msg.startsWith("operation failed: "): e.msg
       else: "operation failed: " & e.msg))

proc drawingbadgerExtras(inv: MeshInvariants, pivotLabel: string): JsonNode =
  %*{
    "drawingbadger": {
      "watertight": inv.watertight,
      "non_manifold_edges": inv.nonManifoldEdges,
      "components": inv.components,
      "tris": inv.tris,
      "size": @[inv.size[0], inv.size[1], inv.size[2]],
      "pivot": pivotLabel,
    }
  }

## Add engine provenance to a GLB (asset extras + optional per-node extras).
proc addGlbProvenance(
    glb: seq[byte], unit: Unit, nodeExtras: seq[(string, JsonNode)]
): seq[byte] =
  patchGlbJsonPrefixed(glb, proc(root: var JsonNode) =
    let asset = root["asset"]
    asset["generator"] = %("drawingbadger-core " & PortVersion)
    if not asset.hasKey("extras") or asset["extras"].kind != JObject:
      asset["extras"] = newJObject()
    asset["extras"]["drawingbadger_unit"] = %($unit)
    asset["extras"]["drawingbadger_version"] = %PortVersion
    if nodeExtras.len == 0:
      return
    if not root.hasKey("nodes") or root["nodes"].kind != JArray:
      return
    let nodes = root["nodes"]
    for (name, extras) in nodeExtras:
      var found = -1
      for i in 0 ..< nodes.len:
        if nodes[i].hasKey("name") and nodes[i]["name"].kind == JString and
            nodes[i]["name"].getStr == name and nodes[i].hasKey("mesh"):
          found = i
          break
      if found < 0:
        for i in 0 ..< nodes.len:
          if nodes[i].hasKey("name") and nodes[i]["name"].kind == JString and
              nodes[i]["name"].getStr == name:
            found = i
            break
      if found >= 0:
        nodes.elems[found]["extras"] = extras
  )

## Move the single mesh node to the export pivot (glTF is Y-up:
## `(x, y, z) -> (x, z, -y)`).
proc placeSingleGlb(glb: seq[byte], offset: Vec3): seq[byte] =
  patchGlbJsonPrefixed(glb, proc(root: var JsonNode) =
    if root.hasKey("nodes") and root["nodes"].kind == JArray:
      for i in 0 ..< root["nodes"].len:
        if root["nodes"].elems[i].hasKey("mesh"):
          if abs(offset.x) > 1e-12 or abs(offset.y) > 1e-12 or abs(offset.z) > 1e-12:
            root["nodes"].elems[i]["translation"] = %*[offset.x, offset.z, -offset.y]
  )

# ---------------------------------------------------------------------------
# Write helpers
# ---------------------------------------------------------------------------

## Write bytes, mapping an I/O failure to the reference's `Operation failed` text.
## Single-part GLB writes name the file (`create <path>: <reason>`); scene
## writes do not, matching the reference exporters.
proc writeOutputBytes(path: string, bytes: seq[byte], includeCreate = false) =
  try:
    var f = open(path, fmWrite)
    try:
      if bytes.len > 0:
        discard f.writeBuffer(unsafeAddr bytes[0], bytes.len)
    finally:
      f.close()
  except IOError:
    raise newException(
      ExportError,
      "operation failed: " &
        (if includeCreate: "create " & path & ": " else: "") &
        rustIoReasonForPath(path),
    )

## Create the `.blend` output's parent directory, mirroring the reference
## `create_dir_all` step (`create output dir <parent>: <reason>` on failure).
## The core bridge creates the directory too but leaks Nim's raw OSError text;
## pre-creating here keeps CLI error text in Rust form.
proc ensureBlendParent(path: string) =
  let absOut = if path.isAbsolute: path else: getCurrentDir() / path
  let parent = parentDir(absOut)
  if parent.len == 0:
    return
  try:
    createDir(parent)
  except CatchableError:
    raise newException(
      ExportError,
      "operation failed: create output dir " & parent & ": " &
        rustIoReasonForPath(parent),
    )

## Prepare one part for export: pivot-relative geometry plus the node offset.
proc preparePart(
    m: PolyMesh, defaultPivot: Pivot, smoothDeg: Option[float]
): (PolyMesh, Vec3) =
  let pivot = if m.pivot.isSome: m.pivot.get else: defaultPivot
  let offset = resolve(pivot, m)
  result[0] = m
  if abs(offset.x) > 1e-12 or abs(offset.y) > 1e-12 or abs(offset.z) > 1e-12:
    result[0].translate(vec3(-offset.x, -offset.y, -offset.z))
    result[1] = offset
  if result[0].smoothAngleDeg.isNone and smoothDeg.isSome:
    result[0].smoothAngleDeg = smoothDeg

func pivotLabel(m: PolyMesh, defaultPivot: Pivot): string =
  (if m.pivot.isSome: m.pivot.get else: defaultPivot).label

# ---------------------------------------------------------------------------
# Single-part export (default CLI behaviour)
# ---------------------------------------------------------------------------

## Export only the last part.
proc exportLast*(
    parts: OrderedTable[string, PolyMesh],
    path: string,
    unit: Unit,
    pivot: Pivot,
    smoothDeg: Option[float],
) =
  if parts.len == 0:
    raise newException(ExportError, "scene has no parts to export")
  let name = lastPartName(parts)
  let (mesh, offset) = preparePart(lastPart(parts), pivot, smoothDeg)
  let bare = bareExt(path)
  case bare
  of "glb":
    let placed = placeSingleGlb(writeNamedGlbBytes(mesh, true, unit, name), offset)
    writeOutputBytes(path, addGlbProvenance(placed, unit, @[]), includeCreate = true)
  of "obj":
    try:
      writeObj(mesh, path)
    except IOError:
      raise newException(
        ExportError, "operation failed: create " & path & ": " & rustIoReasonForPath(path)
      )
  of "stl":
    try:
      writeStlBinary(mesh, path)
    except IOError:
      raise newException(
        ExportError, "operation failed: create " & path & ": " & rustIoReasonForPath(path)
      )
  of "3mf":
    try:
      write3mfWithUnit(mesh, path, unit)
    except IOError:
      raise newException(
        ExportError, "operation failed: create " & path & ": " & rustIoReasonForPath(path)
      )
  of "step", "stp":
    try:
      writeStepWithUnit(mesh, path, unit)
    except IOError:
      raise newException(
        ExportError, "operation failed: create " & path & ": " & rustIoReasonForPath(path)
      )
  of "blend":
    ensureBlendParent(path)
    try:
      writeBlendWithUnit(mesh, path, unit)
    except DrawingbadgerError as e:
      raise newException(
        ExportError,
        (if e.msg.startsWith("operation failed: "): e.msg
         else: "operation failed: " & e.msg),
      )
    except IOError:
      raise newException(
        ExportError, "operation failed: create " & path & ": " & rustIoReasonForPath(path)
      )
  else:
    raise newException(
      ExportError,
      "operation failed: unsupported export extension '." & bare &
        "' (supported: .glb, .obj, .stl, .3mf, .step, .blend, .ifc)",
    )

# ---------------------------------------------------------------------------
# Scene export (--scene)
# ---------------------------------------------------------------------------

## Build the hierarchical scene GLB (parts with pivots, instances, groups).
proc sceneGlbBytes(
    parts: OrderedTable[string, PolyMesh],
    instances: seq[InstanceEntry],
    pivot: Pivot,
    smoothDeg: Option[float],
    groups: Table[string, string],
    unit: Unit,
): seq[byte] =
  var nodes: seq[SceneExportNode] = @[]
  var nodeExtras: seq[(string, JsonNode)] = @[]
  var anyPivot = false
  for name in sortedPartNames(parts):
    let m = parts[name]
    let (prepared, offset) = preparePart(m, pivot, smoothDeg)
    var meshRef: ref PolyMesh
    new(meshRef)
    meshRef[] = prepared
    nodes.add SceneExportNode(
      name: name,
      group: (if groups.hasKey(name): some(groups[name]) else: none(string)),
      mesh: meshRef,
      trs: fromTranslation(offset),
    )
    if offset != Vec3Zero or m.pivot.isSome:
      anyPivot = true
    nodeExtras.add (name, drawingbadgerExtras(compute(m), pivotLabel(m, pivot)))
  # Instances share one prototype mesh and keep their own placement.
  var protoRefs = initTable[string, ref PolyMesh]()
  for inst in instances:
    if not protoRefs.hasKey(inst.protoName):
      var meshRef: ref PolyMesh
      new(meshRef)
      meshRef[] = inst.mesh
      protoRefs[inst.protoName] = meshRef
    nodes.add SceneExportNode(
      name: inst.name, group: inst.group, mesh: protoRefs[inst.protoName],
      trs: inst.trs,
    )
  var glbOpts = defaultGlbSceneOptions()
  glbOpts.yup = true
  # Deduplication re-derives node transforms and would move a requested pivot.
  if anyPivot:
    glbOpts.deduplicate = false
  let glb = writeSceneGlbBytesWithOptions(nodes, unit, glbOpts)
  addGlbProvenance(glb, unit, nodeExtras)

## Export every part and instance (--scene).
proc exportScene*(
    parts: OrderedTable[string, PolyMesh],
    instances: seq[InstanceEntry],
    path: string,
    unit: Unit,
    pivot: Pivot,
    smoothDeg: Option[float],
    groups: Table[string, string],
) =
  let bare = bareExt(path)
  if bare notin ["glb", "obj", "stl", "3mf", "step", "stp", "blend", "png", "svg"]:
    raise newException(
      ExportError,
      "operation failed: unsupported scene export extension '." & bare &
        "' (supported: .glb, .blend, .obj, .3mf, .stl, .step, .png, .svg, .ifc)",
    )
  if parts.len == 0 and instances.len == 0:
    if bare == "glb":
      raise newException(ExportError, "operation failed: cannot export empty scene to GLB")
    raise newException(ExportError, "scene has no parts to export")
  let pairs = scenePairs(parts, instances)
  case bare
  of "obj":
    writeOutputBytes(path, writeSceneObjBytes(pairs))
  of "stl":
    writeOutputBytes(path, writeStlBinaryBytes(mergedPairs(pairs)))
  of "3mf":
    writeOutputBytes(path, writeScene3mfBytesWithUnit(pairs, unit))
  of "step", "stp":
    writeOutputBytes(path, writeSceneStepBytesWithUnit(pairs, unit))
  of "glb":
    writeOutputBytes(path, sceneGlbBytes(parts, instances, pivot, smoothDeg, groups, unit))
  of "blend":
    let glb = sceneGlbBytes(parts, instances, pivot, smoothDeg, groups, unit)
    ensureBlendParent(path)
    try:
      writeBlendFromGlbBytes(glb, path)
    except DrawingbadgerError as e:
      raise newException(
        ExportError,
        (if e.msg.startsWith("operation failed: "): e.msg
         else: "operation failed: " & e.msg),
      )
  else:
    # png/svg are handled by the CLI driver.
    raise newException(
      ExportError, "operation failed: " & bare & " scene export is not ported yet"
    )

# ---------------------------------------------------------------------------
# IFC export (BIM) — delegates to the standalone bim/ package; the core
# B-rep exporters above are untouched.
# ---------------------------------------------------------------------------

proc bytesOfString(s: string): seq[byte] =
  result = newSeqOfCap[byte](s.len)
  for ch in s:
    result.add byte(ch)

proc bimPartOf(
    name: string,
    mesh: PolyMesh,
    group: Option[string],
    partAttrs: Table[string, Table[string, string]],
): BimPart =
  BimPart(
    name: name,
    mesh: mesh,
    group: group,
    attrs: partAttrs.getOrDefault(name),
  )

## BIM parts for a whole-scene IFC export: named parts in BTreeMap order
## plus placed instances (prototype attrs), skipping `_` helpers.
proc bimPartsForScene*(
    parts: OrderedTable[string, PolyMesh],
    instances: seq[InstanceEntry],
    partAttrs: Table[string, Table[string, string]],
    groups: Table[string, string],
): seq[BimPart] =
  for name in sortedPartNames(parts):
    if name.startsWith("_"):
      continue
    let grp =
      if groups.hasKey(name): some(groups[name]) else: none(string)
    result.add bimPartOf(name, parts[name], grp, partAttrs)
  for inst in instances:
    if inst.name.startsWith("_"):
      continue
    result.add BimPart(
      name: inst.name,
      mesh: inst.trs.transformMesh(inst.mesh),
      group: inst.group,
      attrs: partAttrs.getOrDefault(inst.protoName),
    )

## Write a whole-scene IFC4 file via the bim/ exporter.
proc writeIfcScene*(
    parts: OrderedTable[string, PolyMesh],
    instances: seq[InstanceEntry],
    path: string,
    unit: Unit,
    partAttrs: Table[string, Table[string, string]],
    groups: Table[string, string],
) =
  let bp = bimPartsForScene(parts, instances, partAttrs, groups)
  writeOutputBytes(path, bytesOfString(exportIfc(bp, unit)), includeCreate = true)

## Write a single-part IFC4 file (the last part) via the bim/ exporter.
proc writeIfcLast*(
    parts: OrderedTable[string, PolyMesh],
    path: string,
    unit: Unit,
    partAttrs: Table[string, Table[string, string]],
    groups: Table[string, string],
) =
  if parts.len == 0:
    raise newException(ExportError, "scene has no parts to export")
  let name = lastPartName(parts)
  let grp =
    if groups.hasKey(name): some(groups[name]) else: none(string)
  let bp = @[bimPartOf(name, parts[name], grp, partAttrs)]
  writeOutputBytes(path, bytesOfString(exportIfc(bp, unit)), includeCreate = true)
