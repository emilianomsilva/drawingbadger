## Export settings layered over the glTF writers: per-part and scene-default
## pivots, a scene-default smoothing angle, and provenance `extras`.
##
## Port of `drawingbadger-core/src/export_opts.rs`.

import std/[json, options, os, strutils]
import ./[errors, exporters, instancing, mesh, units, vecmath]

const EngineVersion = "0.1.0"

type
  ## Scene-wide glTF export defaults.
  ExportSettings* = object
    ## Pivot for parts that did not set their own.
    pivot*: Pivot
    ## Auto-smooth angle in degrees for parts still on the built-in default;
    ## `some(0.0)` makes them flat, `none` keeps the built-in default.
    smoothDeg*: Option[float]

  ## Options for the glTF 2.0 writers.
  GlbOptions* = object
    ## Emit spec-compliant Y-up coordinates `(x,y,z) -> (x,z,-y)`.
    yup*: bool
    ## Model unit; glTF positions are written in metres.
    unit*: Unit
    settings*: ExportSettings

  ## One node of a multi-node glTF export.
  GlbNode* = object
    name*: string
    mesh*: ref PolyMesh
    ## Extra node translation in model units, added on top of the part's pivot.
    translation*: array[3, float]
    ## Optional JSON written to the node's `extras`.
    extras*: Option[JsonNode]

func defaultExportSettings*(): ExportSettings =
  ExportSettings(pivot: parsePivot("origin"), smoothDeg: none(float))

func newGlbOptions*(yup: bool, unit: Unit): GlbOptions =
  GlbOptions(yup: yup, unit: unit, settings: defaultExportSettings())

func withSettings*(self: GlbOptions, settings: ExportSettings): GlbOptions =
  result = self
  result.settings = settings

## Smoothing used at export. A part still on the built-in default takes the
## scene default when one is set; a part with another angle (or flat) keeps
## its own.
func effectiveSmoothing*(m: PolyMesh, settings: ExportSettings): (Option[float], bool) =
  let onDefault = m.smoothAngleDeg == some(DefaultSmoothAngleDeg) and m.weightedNormals
  if settings.smoothDeg.isSome and onDefault:
    let a = settings.smoothDeg.get
    ((if a > 0.0: some(a) else: none(float)), true)
  else:
    let a = if m.smoothAngleDeg.isSome and m.smoothAngleDeg.get > 0.0:
      some(m.smoothAngleDeg.get)
    else:
      none(float)
    (a, m.weightedNormals)

## Pivot used at export (the part's own, else the scene default), in model units.
func effectivePivot*(m: PolyMesh, settings: ExportSettings): Vec3 =
  let p = if m.pivot.isSome: m.pivot.get else: settings.pivot
  p.resolve(m)

## The mesh to write for a part and where its node goes: geometry moved so the
## pivot sits at the origin, with the effective smoothing set. `none` when the
## part can be written as it is.
proc prepareMesh*(m: PolyMesh, settings: ExportSettings): Option[(PolyMesh, Vec3)] =
  let pivot = effectivePivot(m, settings)
  let (angle, weighted) = effectiveSmoothing(m, settings)
  let moved = abs(pivot.x) > 1e-12 or abs(pivot.y) > 1e-12 or abs(pivot.z) > 1e-12
  let ownAngle = if m.smoothAngleDeg.isSome and m.smoothAngleDeg.get > 0.0:
    some(m.smoothAngleDeg.get)
  else:
    none(float)
  let own = (ownAngle, m.weightedNormals)
  if not moved and own == (angle, weighted):
    return none((PolyMesh, Vec3))
  var mm = m
  if moved:
    mm.translate(-pivot)
  mm.smoothAngleDeg = angle
  mm.weightedNormals = weighted
  some((mm, if moved: pivot else: Vec3Zero))

## Wrap a mesh value in a fresh ref.
func newRefPolyMesh(m: PolyMesh): ref PolyMesh =
  new(result)
  result[] = m

## `prepareMesh` for a shared part: the same ref comes back when nothing changes.
proc preparePart*(m: ref PolyMesh, settings: ExportSettings): (ref PolyMesh, Vec3) =
  let prepared = prepareMesh(m[], settings)
  if prepared.isSome:
    (newRefPolyMesh(prepared.get[0]), prepared.get[1])
  else:
    (m, Vec3Zero)

proc writeFileBytes(path: string, bytes: seq[byte]) =
  var str = newString(bytes.len)
  for i, b in bytes:
    str[i] = char(b)
  writeFile(path, str)

func bytesToString(bytes: seq[byte]): string =
  result = newString(bytes.len)
  for i, b in bytes:
    result[i] = char(b)

## Rewrite the JSON chunk of a `.glb`, leaving the binary chunk as it is.
proc patchGlbJson*(glb: seq[byte], edit: proc(root: var JsonNode)): seq[byte] =
  if glb.len < 20 or glb[0] != byte('g') or glb[1] != byte('l') or
      glb[2] != byte('T') or glb[3] != byte('F') or
      glb[16] != byte('J') or glb[17] != byte('S') or
      glb[18] != byte('O') or glb[19] != byte('N'):
    raise newException(ExportError, "not a binary glTF file")
  let jsonLen = int(uint32(glb[12]) or (uint32(glb[13]) shl 8) or
    (uint32(glb[14]) shl 16) or (uint32(glb[15]) shl 24))
  if 20 + jsonLen > glb.len:
    raise newException(ExportError, "truncated glTF JSON chunk")
  let jsonEnd = 20 + jsonLen
  var root: JsonNode
  try:
    root = parseJson(bytesToString(glb[20..<jsonEnd]))
  except JsonParsingError as e:
    raise newException(ExportError, "glTF JSON: " & e.msg)
  edit(root)
  var jsonBytes: seq[byte] = @[]
  let jsonStr = $sortJsonKeys(root)
  for ch in jsonStr:
    jsonBytes.add byte(ch)
  while jsonBytes.len mod 4 != 0:
    jsonBytes.add byte(' ')
  let rest = glb[jsonEnd..^1]
  let total = 20 + jsonBytes.len + rest.len
  result = newSeqOfCap[byte](total)
  for i in 0..<8:
    result.add glb[i]
  result.add byte(total and 0xFF)
  result.add byte((total shr 8) and 0xFF)
  result.add byte((total shr 16) and 0xFF)
  result.add byte((total shr 24) and 0xFF)
  result.add byte(jsonBytes.len and 0xFF)
  result.add byte((jsonBytes.len shr 8) and 0xFF)
  result.add byte((jsonBytes.len shr 16) and 0xFF)
  result.add byte((jsonBytes.len shr 24) and 0xFF)
  result.add byte('J')
  result.add byte('S')
  result.add byte('O')
  result.add byte('N')
  result.add jsonBytes
  result.add rest

func ensureObject(root: var JsonNode, key: string): JsonNode =
  if root.kind != JObject:
    root = newJObject()
  if not root.hasKey(key) or root[key].kind != JObject:
    root[key] = newJObject()
  root[key]

## Add provenance to a `.glb`: the model unit and engine version on
## `asset.extras`, and the given `extras` on the mesh node of each named part.
proc addGlbProvenance*(
    glb: seq[byte], unit: Unit, nodeExtras: seq[(string, JsonNode)]): seq[byte] =
  patchGlbJson(glb, proc(root: var JsonNode) =
    var asset = ensureObject(root, "asset")
    asset["generator"] = %("drawingbadger-core " & EngineVersion)
    var extras = ensureObject(asset, "extras")
    extras["drawingbadger_unit"] = %unit.symbol
    extras["drawingbadger_version"] = %EngineVersion
    if nodeExtras.len == 0:
      return
    if root.kind != JObject or not root.hasKey("nodes"):
      return
    var nodes = root["nodes"]
    if nodes.kind != JArray:
      return
    for entry in nodeExtras:
      let (name, ex) = entry
      let named = proc(n: JsonNode): bool =
        n.kind == JObject and n.hasKey("name") and n["name"].kind == JString and
          n["name"].getStr == name
      var idx = -1
      for i in 0..<nodes.len:
        if named(nodes[i]) and nodes[i].kind == JObject and nodes[i].hasKey("mesh"):
          idx = i
          break
      if idx == -1:
        for i in 0..<nodes.len:
          if named(nodes[i]):
            idx = i
            break
      if idx != -1:
        nodes[idx]["extras"] = ex
  )

## Write glTF 2.0 binary bytes for `nodes`, each geometry written relative to
## its pivot and the node translated to `pivot + translation`.
proc writeGlbNodes*(nodes: seq[GlbNode], opts: GlbOptions): seq[byte] =
  var prepared: seq[(ref PolyMesh, Vec3)] = @[]
  for n in nodes:
    let pm = prepareMesh(n.mesh[], opts.settings)
    if pm.isSome:
      prepared.add((newRefPolyMesh(pm.get[0]), pm.get[1]))
    else:
      prepared.add((newRefPolyMesh(n.mesh[]), Vec3Zero))
  var wrapped: seq[SceneExportNode] = @[]
  for i, n in nodes:
    let (meshRef, pivot) = prepared[i]
    wrapped.add(SceneExportNode(
      name: n.name,
      group: none(string),
      mesh: meshRef,
      trs: fromTranslation(vec3(
        n.translation[0] + pivot.x,
        n.translation[1] + pivot.y,
        n.translation[2] + pivot.z,
      )),
    ))
  let sceneOpts = GlbSceneOptions(
    yup: opts.yup, deduplicate: false, gpuInstancing: false, preserveNodeNames: true)
  let glb = writeSceneGlbBytesWithOptions(wrapped, opts.unit, sceneOpts)
  var extras: seq[(string, JsonNode)] = @[]
  for n in nodes:
    if n.extras.isSome:
      extras.add((n.name, n.extras.get))
  addGlbProvenance(glb, opts.unit, extras)

proc writeGlbBytesOptsNamed*(m: PolyMesh, opts: GlbOptions, name: string): seq[byte]

## Serialize one mesh to `.glb` bytes as a single node, honouring settings.
proc writeGlbBytesOpts*(m: PolyMesh, opts: GlbOptions): seq[byte] =
  writeGlbBytesOptsNamed(m, opts, "drawingbadger_mesh")

## `writeGlbBytesOpts` with the node (and mesh) named `name`.
proc writeGlbBytesOptsNamed*(m: PolyMesh, opts: GlbOptions, name: string): seq[byte] =
  let prepared = prepareMesh(m, opts.settings)
  var glb: seq[byte]
  if prepared.isNone:
    glb = writeNamedGlbBytes(m, opts.yup, opts.unit, name)
  elif prepared.get[1] == Vec3Zero:
    glb = writeNamedGlbBytes(prepared.get[0], opts.yup, opts.unit, name)
  else:
    let node = GlbNode(
      name: name, mesh: newRefPolyMesh(m), translation: [0.0, 0.0, 0.0],
      extras: none(JsonNode))
    try:
      glb = writeGlbNodes(@[node], opts)
    except ExportError as e:
      if e.msg.startsWith("scene had no"):
        raise newException(ExportError, "cannot export empty mesh to GLB")
      raise
  addGlbProvenance(glb, opts.unit, @[])

## Export by extension string into memory bytes; `.glb` honours `opts.settings`.
proc exportMeshBytesOpts*(m: PolyMesh, ext: string, opts: GlbOptions): seq[byte] =
  let e = ext.strip(leading = true, trailing = false, chars = {'.'}).toLowerAscii()
  if e == "glb":
    writeGlbBytesOpts(m, opts)
  else:
    exportMeshBytesWithUnit(m, ext, opts.unit)

proc exportMeshWithOptionsNamed*(
    m: PolyMesh, path: string, opts: GlbOptions, name: string)

## Export by extension to `path`; `.glb` honours `opts.settings`.
proc exportMeshWithOptions*(m: PolyMesh, path: string, opts: GlbOptions) =
  exportMeshWithOptionsNamed(m, path, opts, "drawingbadger_mesh")

## `exportMeshWithOptions` with the `.glb` node named `name`.
proc exportMeshWithOptionsNamed*(
    m: PolyMesh, path: string, opts: GlbOptions, name: string) =
  let dotted = splitFile(path).ext.toLowerAscii()
  let ext = if dotted.startsWith("."): dotted[1..^1] else: dotted
  case ext
  of "glb":
    writeFileBytes(path, writeGlbBytesOptsNamed(m, opts, name))
  of "blend":
    writeBlendFromGlbBytes(writeGlbBytesOpts(m, opts), path)
  else:
    exportMeshWithUnit(m, path, opts.unit)
