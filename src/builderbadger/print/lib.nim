## drawingbadger-print: 3D printing DFM audit, unit bridging, orientation,
## diagnostic heatmap, slicer-ready `.3mf` / `.step` export, CLI, and opt-in
## MCP.
##
## Port of `drawingbadger-print/src/lib.rs`. A loaded script is kept as the ordered
## placed-parts view (`PrintPart` list) the Rust `Scene::placed_nodes()`
## iterator yields; mesh inputs keep their optional format unit.

import std/[algorithm, json, math, options, os, strutils, tables]
from std/unicode import validateUtf8

import ../core/[errors, exporters, fs_roots, importers, mesh, units, vecmath]
import ../core/instancing as instmod
import ../lang/[pipe, scene, specs]
import ../mcp/jsoncodec
import ./[dfm, errors, export_3mf, heatmap, orient, profiles, units]

export errors, dfm, export_3mf, heatmap, orient, profiles, units

const DefaultPrinterId* = "bambu_p1s"

type
  LoadedKind* = enum
    lkMesh, lkScene

  LoadedInput* = object
    sourceLabel*: string
    isDrawingbadgerSource*: bool
    meshUnit*: Option[Unit]
    kind*: LoadedKind
    mesh*: PolyMesh
    parts*: seq[PrintPart]
    sceneUnit*: Unit

func exportFormatOutputUnit*(ext: string): string =
  ## Canonical length unit written inside exported file coordinates.
  let e = ext.strip().strip(leading = true, trailing = false,
    chars = {'.'}).toLowerAscii()
  if e == "glb" or e == "gltf": "m" else: "mm"

# ---------------------------------------------------------------------------
# IO error text (Rust std::io::Error display, same mapping cad/loader uses)
# ---------------------------------------------------------------------------

func rustIoReasonText(code: int): string =
  case code
  of 2: "No such file or directory (os error 2)"
  of 13: "Permission denied (os error 13)"
  of 17: "File exists (os error 17)"
  of 20: "Not a directory (os error 20)"
  of 21: "Is a directory (os error 21)"
  of 24: "Too many open files (os error 24)"
  of 28: "No space left on device (os error 28)"
  of 30: "Read-only file system (os error 30)"
  of 32: "Broken pipe (os error 32)"
  of 36: "File name too long (os error 36)"
  of 40: "Too many levels of symbolic links (os error 40)"
  else: "os error " & $code

proc readFileBytes(path: string): seq[byte] =
  try:
    let raw = readFile(path)
    result = newSeq[byte](raw.len)
    for i, ch in raw:
      result[i] = byte(ord(ch))
  except IOError:
    let code = int(osLastError())
    if dirExists(path):
      ioError("Is a directory (os error 21)")
    ioError(rustIoReasonText(code))

proc readFileText(path: string): string =
  try:
    readFile(path)
  except IOError:
    let code = int(osLastError())
    if dirExists(path):
      ioError("Is a directory (os error 21)")
    ioError(rustIoReasonText(code))

proc writeFileBytes(path: string, bytes: seq[byte]) =
  try:
    var s = newString(bytes.len)
    for i, b in bytes:
      s[i] = char(b)
    writeFile(path, s)
  except IOError:
    let code = int(osLastError())
    if dirExists(path):
      ioError("Is a directory (os error 21)")
    ioError(rustIoReasonText(code))

proc writeFileBytesRaw*(path: string, bytes: seq[byte]) =
  writeFileBytes(path, bytes)

# ---------------------------------------------------------------------------
# LoadedInput methods
# ---------------------------------------------------------------------------

proc newLoadedMesh*(
    label: string, meshUnit: Option[Unit], mesh: PolyMesh
): LoadedInput =
  LoadedInput(
    sourceLabel: label, isDrawingbadgerSource: false, meshUnit: meshUnit,
    kind: lkMesh, mesh: mesh, parts: @[], sceneUnit: DefaultUnit)

proc newLoadedScene*(
    label: string, parts: seq[PrintPart], sceneUnit: Unit
): LoadedInput =
  LoadedInput(
    sourceLabel: label, isDrawingbadgerSource: true, meshUnit: none(Unit),
    kind: lkScene, mesh: newPolyMesh(), parts: parts,
    sceneUnit: sceneUnit)

proc loadedAabb*(loaded: LoadedInput): Aabb =
  if loaded.kind == lkScene:
    sceneAabb(loaded.parts)
  else:
    loaded.mesh.aabb

proc partCount*(loaded: LoadedInput): int =
  if loaded.kind == lkScene: loaded.parts.len else: 1

proc resolveUnitsAndScale*(
    loaded: LoadedInput, mode: UnitMode, scaleMultiplier: Option[float]
): UnitScale =
  if scaleMultiplier.isSome:
    let mult = scaleMultiplier.get
    if not mult.isFinite or mult <= 0.0:
      invalidUnit("scale must be finite and > 0, got " & rustFloat(mult))
  let sourceUnit: Option[Unit] =
    if loaded.kind == lkScene: some(loaded.sceneUnit)
    else: loaded.meshUnit
  let bb = loaded.loadedAabb
  var unit = resolveInputUnit(mode, none(float), sourceUnit, bb)
  if scaleMultiplier.isSome:
    let mult = scaleMultiplier.get
    let combined = unit.scaleToMm * mult
    if not combined.isFinite or combined <= 0.0:
      invalidUnit("combined unit scale must be finite and > 0, got " &
        rustFloat(combined))
    let isEmptySentinel = bb.min == splat(Inf) and
      bb.max == splat(NegInf)
    if not isEmptySentinel and
        (not (bb.min * combined).isFinite or
          not (bb.max * combined).isFinite):
      invalidMesh(
        "mesh coordinates overflow finite f64 range when scaled to mm")
    unit.scaleToMm = combined
    if abs(mult - 1.0) > 1e-12:
      unit.warnings.add("applied --scale=" & rustFloat(mult) &
        " multiplier (effective scale_to_mm=" & rustFloat(combined) & ")")
  unit

proc scaledToMm*(loaded: LoadedInput, scaleToMm: float): LoadedInput =
  if loaded.kind == lkScene:
    let parts = scaleSceneToMm(loaded.parts, scaleToMm)
    var outp = loaded
    outp.parts = parts
    outp.sceneUnit = Unit.Millimeter
    outp.meshUnit = some(Unit.Millimeter)
    outp
  else:
    var outp = loaded
    outp.mesh = scaleMeshToMm(loaded.mesh, scaleToMm)
    outp.meshUnit = some(Unit.Millimeter)
    outp.kind = lkMesh
    outp

proc tryScaledToMm*(
    loaded: LoadedInput, scaleToMm: float
): LoadedInput =
  if not scaleToMm.isFinite or scaleToMm <= 0.0:
    invalidUnit("scale must be finite and > 0, got " &
      rustFloat(scaleToMm))
  let scaled = loaded.scaledToMm(scaleToMm)
  var allFinite = true
  if scaled.kind == lkScene:
    for part in scaled.parts:
      for v in part.mesh.verts:
        if not v.isFinite:
          allFinite = false
          break
  else:
    for v in scaled.mesh.verts:
      if not v.isFinite:
        allFinite = false
        break
  if not allFinite:
    invalidMesh(
      "mesh coordinates overflow finite f64 range when scaled to mm")
  scaled

proc toMergedMesh*(loaded: LoadedInput): PolyMesh =
  if loaded.kind == lkScene:
    mergeSceneForHeatmap(loaded.parts)
  else:
    loaded.mesh

proc auditLoaded*(
    loaded: LoadedInput, printer: PrinterProfile,
    material: MaterialProfile, opts: DfmOptions,
): DfmReport =
  if loaded.kind == lkScene:
    auditScene(loaded.parts, printer, material, opts)
  else:
    auditMesh(loaded.mesh, printer, material, opts)

proc renderHeatmapPngLoaded*(
    loaded: LoadedInput, report: DfmReport, size: int
): seq[byte] =
  if loaded.kind == lkScene:
    renderSceneHeatmapPng(loaded.parts, report, size)
  else:
    renderReportHeatmapPng(loaded.mesh, report, size)

proc export3mfLoaded*(
    loaded: LoadedInput, printer: PrinterProfile,
    material: MaterialProfile, opts: Export3mfOptions,
): seq[byte] =
  if loaded.kind == lkScene:
    export3mfSceneBytes(loaded.parts, printer, material, opts)
  else:
    export3mfBytes(loaded.mesh, printer, material, opts)

func applyMat3(r: array[3, array[3, float]], v: Vec3): Vec3 =
  vec3(r[0][0] * v.x + r[0][1] * v.y + r[0][2] * v.z,
    r[1][0] * v.x + r[1][1] * v.y + r[1][2] * v.z,
    r[2][0] * v.x + r[2][1] * v.y + r[2][2] * v.z)

proc computeOrientShift(
    merged: PolyMesh, rot: array[3, array[3, float]],
    printer: PrinterProfile, opts: DfmOptions,
): Vec3 =
  let origBb = merged.aabb
  var rotBb = emptyAabb()
  for v in merged.verts:
    rotBb.includePoint(applyMat3(rot, v))
  let dz = -rotBb.min.z
  let rotCenter = rotBb.center
  let (dx, dy) =
    if opts.plateCenterXy:
      (printer.usableOriginOffsetMm[0] +
        0.5 * printer.buildVolumeMm[0] - rotCenter.x,
       printer.usableOriginOffsetMm[1] +
        0.5 * printer.buildVolumeMm[1] - rotCenter.y)
    else:
      let oc = origBb.center
      var mdx = oc.x - rotCenter.x
      var mdy = oc.y - rotCenter.y
      if origBb.min.x >= 0.0 and rotBb.min.x + mdx < 0.0:
        mdx = -rotBb.min.x
      if origBb.min.y >= 0.0 and rotBb.min.y + mdy < 0.0:
        mdy = -rotBb.min.y
      (mdx, mdy)
  vec3(dx, dy, dz)

proc autoOrientMm*(
    loaded: LoadedInput, printer: PrinterProfile,
    material: MaterialProfile, opts: DfmOptions,
): (LoadedInput, OrientResult) =
  if loaded.kind == lkMesh:
    let res = autoOrient(loaded.mesh, printer, material, opts)
    let oriented = LoadedInput(
      sourceLabel: loaded.sourceLabel,
      isDrawingbadgerSource: loaded.isDrawingbadgerSource,
      meshUnit: some(Unit.Millimeter), kind: lkMesh, mesh: res.mesh,
      parts: @[], sceneUnit: DefaultUnit)
    (oriented, res)
  else:
    let merged = mergeSceneForHeatmap(loaded.parts)
    var res = autoOrient(merged, printer, material, opts)
    let shift = computeOrientShift(merged, res.best.rotationMatrix,
      printer, opts)
    let rot = res.best.rotationMatrix
    var orientedParts: seq[PrintPart] = @[]
    for part in loaded.parts:
      var m = part.mesh
      for v in mitems(m.verts):
        v = applyMat3(rot, v) + shift
      orientedParts.add(PrintPart(
        name: part.name, mesh: m, group: part.group))
    if orientedParts.len >= 2:
      res.report = auditScene(orientedParts, printer, material, opts)
    let oriented = LoadedInput(
      sourceLabel: loaded.sourceLabel,
      isDrawingbadgerSource: loaded.isDrawingbadgerSource,
      meshUnit: some(Unit.Millimeter), kind: lkScene,
      mesh: newPolyMesh(), parts: orientedParts,
      sceneUnit: Unit.Millimeter)
    (oriented, res)

proc exportToFormatBytes*(
    loaded: LoadedInput, ext: string, printer: PrinterProfile,
    material: MaterialProfile, opts3mf: Export3mfOptions,
): seq[byte] =
  let extLow = ext.strip(leading = true, trailing = false,
    chars = {'.'}).toLowerAscii()
  case extLow
  of "3mf":
    loaded.export3mfLoaded(printer, material, opts3mf)
  of "step", "stp":
    exportStepMmBytes(loaded.toMergedMesh())
  of "stl", "obj":
    try:
      exportMeshBytes(loaded.toMergedMesh(), extLow)
    except CatchableError as e:
      exportError(e.msg)
  of "glb":
    try:
      if loaded.kind == lkScene and loaded.parts.len >= 2:
        var nodes: seq[instmod.SceneExportNode] = @[]
        for part in loaded.parts:
          let meshRef = new(ref PolyMesh)
          meshRef[] = part.mesh
          nodes.add(instmod.SceneExportNode(
            name: part.name, group: part.group, mesh: meshRef,
            trs: instmod.TrsIdentity))
        writeSceneGlbBytesWithOptions(nodes, Unit.Millimeter,
          instmod.defaultGlbSceneOptions())
      else:
        writeGlbBytesWithUnit(loaded.toMergedMesh(), true,
          Unit.Millimeter)
    except CatchableError as e:
      exportError(e.msg)
  of "":
    exportError("unsupported output format '<none>' " &
      "(supported: .3mf, .step, .stl, .obj, .glb)")
  else:
    exportError("unsupported output format '." & extLow &
      "' (supported: .3mf, .step, .stl, .obj, .glb)")

# ---------------------------------------------------------------------------
# Script / mesh loading
# ---------------------------------------------------------------------------

proc langSceneParts(scene: LangScene): seq[PrintPart] =
  result = @[]
  for name in scene.partNames():
    result.add(PrintPart(
      name: name, mesh: scene.parts[name].mesh,
      group: scene.partGroup(name)))
  var instNames: seq[string] = @[]
  for k in scene.instances.keys:
    instNames.add(k)
  instNames.sort()
  for setName in instNames:
    for inst in scene.instances[setName]:
      result.add(PrintPart(
        name: inst.name, mesh: inst.worldMesh(), group: inst.group))

proc loadDrawingbadgerScriptWithRoots*(
    src: string, label: string, roots: seq[string]
): LoadedInput =
  let scene = newLangScene()
  scene.strictManifold = false
  scene.fsImportRoots = roots
  try:
    evalScript(scene, dkPipe, src)
  except DrawingbadgerError as e:
    langError(e.msg)
  except CatchableError as e:
    langError(e.msg)
  let parts = langSceneParts(scene)
  if parts.len == 0:
    invalidMesh("drawingbadger script produced no parts")
  LoadedInput(
    sourceLabel: label, isDrawingbadgerSource: true, meshUnit: none(Unit),
    kind: lkScene, mesh: newPolyMesh(), parts: parts,
    sceneUnit: scene.unit)

proc loadDrawingbadgerScript*(src: string, label: string): LoadedInput =
  loadDrawingbadgerScriptWithRoots(src, label, @[])

func jsonU64Value(node: JsonNode): Option[uint64] =
  if node.kind == JInt:
    if node.getInt() >= 0:
      some(uint64(node.getInt()))
    else:
      none(uint64)
  elif node.kind == JString:
    asBigU64(node)
  else:
    none(uint64)

proc glbOptU64(
    obj: JsonNode, key: string, defaultVal: uint64
): uint64 =
  if obj.kind != JObject or not obj.hasKey(key) or
      obj[key].kind == JNull:
    return defaultVal
  let v = jsonU64Value(obj[key])
  if v.isNone:
    invalidMesh("GLB '" & key & "' must be a non-negative integer")
  v.get

func readU32Le(bytes: seq[byte], off: int): uint32 =
  uint32(bytes[off]) or (uint32(bytes[off + 1]) shl 8) or
    (uint32(bytes[off + 2]) shl 16) or (uint32(bytes[off + 3]) shl 24)

func checkedAddU(a: uint64, b: uint64): Option[uint64] =
  if a > high(uint64) - b: none(uint64) else: some(a + b)

func checkedMulU(a: uint64, b: uint64): Option[uint64] =
  if a != 0 and b > high(uint64) div a: none(uint64) else: some(a * b)

proc bytesToStringInternal(bytes: seq[byte]): string =
  result = newString(bytes.len)
  for i, b in bytes:
    result[i] = char(b)

proc validateGlbBytes(bytes: seq[byte]) =
  const maxImportBytes = 32 * 1024 * 1024
  if bytes.len < 20:
    invalidMesh("GLB too short")
  if bytes.len > maxImportBytes:
    invalidMesh("GLB exceeds max size (" & $maxImportBytes & " bytes)")
  let magic = readU32Le(bytes, 0)
  if magic != 0x46546C67'u32:
    invalidMesh("GLB invalid magic header (expected 'glTF')")
  let version = readU32Le(bytes, 4)
  if version != 2:
    invalidMesh("unsupported GLB version " & $version & " (expected 2)")
  let totalLen = int(readU32Le(bytes, 8))
  if totalLen < 12 or totalLen > bytes.len:
    invalidMesh("GLB declared length " & $totalLen &
      " out of bounds (actual " & $bytes.len & " bytes)")
  var off = 12
  var jsonSlice: Option[seq[byte]] = none(seq[byte])
  var binSlice: Option[seq[byte]] = none(seq[byte])
  while off + 8 <= bytes.len:
    let clen = int(readU32Le(bytes, off))
    let ctype = readU32Le(bytes, off + 4)
    let hdrEnd = off + 8
    if hdrEnd + clen > bytes.len:
      invalidMesh("GLB chunk length out of bounds")
    let chunk = bytes[hdrEnd..<hdrEnd + clen]
    if ctype == 0x4E4F534A'u32:
      jsonSlice = some(chunk)
    elif ctype == 0x004E4942'u32:
      binSlice = some(chunk)
    off = hdrEnd + clen
  if jsonSlice.isNone:
    invalidMesh("GLB missing JSON chunk")
  if binSlice.isNone:
    invalidMesh("GLB missing BIN chunk")
  let jsonText = bytesToStringInternal(jsonSlice.get)
  var gltf: JsonNode
  try:
    gltf = parseJsonLine(jsonText)
  except CatchableError as e:
    invalidMesh("GLB JSON parse: " & e.msg)
  let bin = binSlice.get
  if gltf.kind != JObject or not gltf.hasKey("accessors") or
      gltf["accessors"].kind != JArray:
    invalidMesh("GLB missing accessors")
  if not gltf.hasKey("bufferViews") or
      gltf["bufferViews"].kind != JArray:
    invalidMesh("GLB missing bufferViews")
  if not gltf.hasKey("meshes") or gltf["meshes"].kind != JArray:
    invalidMesh("GLB missing meshes")
  let accessors = gltf["accessors"]
  let bufferViews = gltf["bufferViews"]
  let meshesArr = gltf["meshes"]
  if gltf.hasKey("nodes") and gltf["nodes"].kind == JArray:
    let nodes = gltf["nodes"]
    var stack: seq[(int, int)] = @[]
    var activeSceneIdx = 0
    if gltf.hasKey("scene"):
      let sv = jsonU64Value(gltf["scene"])
      if sv.isSome and sv.get <= uint64(high(int)):
        activeSceneIdx = int(sv.get)
    if gltf.hasKey("scenes") and gltf["scenes"].kind == JArray:
      let scenes = gltf["scenes"]
      var sceneNode: JsonNode = newJNull()
      if activeSceneIdx >= 0 and activeSceneIdx < scenes.len:
        sceneNode = scenes[activeSceneIdx]
      elif scenes.len > 0:
        sceneNode = scenes[0]
      if sceneNode.kind == JObject and sceneNode.hasKey("nodes") and
          sceneNode["nodes"].kind == JArray:
        let rootNodes = sceneNode["nodes"]
        for ri in countdown(rootNodes.len - 1, 0):
          let rv = jsonU64Value(rootNodes[ri])
          if rv.isSome and rv.get < uint64(nodes.len):
            stack.add((int(rv.get), 0))
    if stack.len == 0:
      var hasParent = newSeq[bool](nodes.len)
      for n in nodes:
        if n.kind == JObject and n.hasKey("children") and
            n["children"].kind == JArray:
          for c in n["children"]:
            let cv = jsonU64Value(c)
            if cv.isSome and cv.get < uint64(hasParent.len):
              hasParent[int(cv.get)] = true
      for i, hp in hasParent:
        if not hp:
          stack.add((i, 0))
    var visits = 0
    while stack.len > 0:
      let (ni, depth) = stack.pop()
      if depth > 64 or ni >= nodes.len:
        continue
      inc visits
      if visits > 100_000:
        invalidMesh("GLB node hierarchy exceeds visit budget")
      let node = nodes[ni]
      if node.kind == JObject and node.hasKey("children") and
          node["children"].kind == JArray:
        for c in node["children"]:
          let cv = jsonU64Value(c)
          if cv.isSome and cv.get <= uint64(high(int)):
            stack.add((int(cv.get), depth + 1))
  for mobj in meshesArr:
    if mobj.kind != JObject or not mobj.hasKey("primitives") or
        mobj["primitives"].kind != JArray:
      continue
    for prim in mobj["primitives"]:
      if prim.kind != JObject:
        continue
      let mode = glbOptU64(prim, "mode", 4)
      if mode != 4:
        continue
      var hasPosition = false
      if prim.hasKey("attributes") and
          prim["attributes"].kind == JObject and
          prim["attributes"].hasKey("POSITION"):
        hasPosition = true
        let posAccVal = prim["attributes"]["POSITION"]
        let posAccOpt = jsonU64Value(posAccVal)
        if posAccOpt.isNone or posAccOpt.get > uint64(high(int)):
          invalidMesh("GLB POSITION accessor invalid")
        let posAccI = int(posAccOpt.get)
        if posAccI >= accessors.len:
          invalidMesh("GLB POSITION accessor OOB")
        let posAcc = accessors[posAccI]
        if posAcc.kind != JObject or not posAcc.hasKey("bufferView"):
          invalidMesh("GLB POSITION missing bufferView")
        let posBvOpt = jsonU64Value(posAcc["bufferView"])
        if posBvOpt.isNone or posBvOpt.get > uint64(high(int)):
          invalidMesh("GLB POSITION missing bufferView")
        let posBvI = int(posBvOpt.get)
        if posBvI >= bufferViews.len:
          invalidMesh("GLB POSITION bufferView OOB")
        let posBv = bufferViews[posBvI]
        let posCount = glbOptU64(posAcc, "count", 0)
        if posCount == 0:
          invalidMesh("GLB POSITION buffer slice out of bounds")
        let bvOff = glbOptU64(posBv, "byteOffset", 0)
        let accOff = glbOptU64(posAcc, "byteOffset", 0)
        let posOffOpt = checkedAddU(bvOff, accOff)
        if posOffOpt.isNone:
          invalidMesh("GLB POSITION offset overflow")
        let posOff = posOffOpt.get
        let posStride = glbOptU64(posBv, "byteStride", 12)
        if posStride < 12:
          invalidMesh("GLB POSITION buffer slice out of bounds")
        let spanOpt = checkedMulU(posCount - 1, posStride)
        let spanPlusOpt =
          if spanOpt.isSome: checkedAddU(spanOpt.get, 12) else: none(uint64)
        let posEndOpt =
          if spanPlusOpt.isSome: checkedAddU(posOff, spanPlusOpt.get)
          else: none(uint64)
        if posEndOpt.isNone:
          invalidMesh("GLB POSITION buffer bounds overflow")
        if posEndOpt.get > uint64(bin.len):
          invalidMesh("GLB POSITION buffer slice out of bounds")
      if not hasPosition:
        continue
      if prim.hasKey("indices") and prim["indices"].kind != JNull:
        let idxAccVal = prim["indices"]
        let idxAccOpt = jsonU64Value(idxAccVal)
        if idxAccOpt.isNone or idxAccOpt.get > uint64(high(int)):
          invalidMesh("GLB indices accessor invalid")
        let idxAccI = int(idxAccOpt.get)
        if idxAccI >= accessors.len:
          invalidMesh("GLB indices accessor OOB")
        let idxAcc = accessors[idxAccI]
        if idxAcc.kind != JObject or not idxAcc.hasKey("bufferView"):
          invalidMesh("GLB indices missing bufferView")
        let idxBvOpt = jsonU64Value(idxAcc["bufferView"])
        if idxBvOpt.isNone or idxBvOpt.get > uint64(high(int)):
          invalidMesh("GLB indices missing bufferView")
        let idxBvI = int(idxBvOpt.get)
        if idxBvI >= bufferViews.len:
          invalidMesh("GLB indices bufferView OOB")
        let idxBv = bufferViews[idxBvI]
        let count = glbOptU64(idxAcc, "count", 0)
        var ctype: uint64 = 5123
        if idxAcc.hasKey("componentType"):
          let cv = jsonU64Value(idxAcc["componentType"])
          if cv.isSome:
            ctype = cv.get
        let elemSz: uint64 =
          case ctype
          of 5121: 1
          of 5123: 2
          of 5125: 4
          else:
            invalidMesh("GLB unsupported index componentType " & $ctype)
        let bvOff = glbOptU64(idxBv, "byteOffset", 0)
        let accOff = glbOptU64(idxAcc, "byteOffset", 0)
        let ioffOpt = checkedAddU(bvOff, accOff)
        if ioffOpt.isNone:
          invalidMesh("GLB indices offset overflow")
        let ioff = ioffOpt.get
        let spanOpt = checkedMulU(count, elemSz)
        let idxEndOpt =
          if spanOpt.isSome: checkedAddU(ioff, spanOpt.get)
          else: none(uint64)
        if idxEndOpt.isNone:
          invalidMesh("GLB indices buffer bounds overflow")
        if idxEndOpt.get > uint64(bin.len):
          invalidMesh("GLB indices buffer out of bounds")

proc validateObjBytes(bytes: seq[byte]) =
  let text = bytesToStringInternal(bytes)
  let badIdx = validateUtf8(text)
  if badIdx != -1:
    let b0 = ord(text[badIdx])
    var expected = 1
    if b0 >= 0xC2 and b0 <= 0xDF: expected = 2
    elif b0 >= 0xE0 and b0 <= 0xEF: expected = 3
    elif b0 >= 0xF0 and b0 <= 0xF4: expected = 4
    let remaining = text.len - badIdx
    var incomplete = expected > 1 and remaining < expected
    if incomplete:
      for k in 1..<remaining:
        if ord(text[badIdx + k]) notin 0x80..0xBF:
          incomplete = false
          break
    if incomplete:
      invalidMesh("OBJ invalid UTF-8: incomplete utf-8 byte sequence from index " & $badIdx)
    invalidMesh("OBJ invalid UTF-8: invalid utf-8 sequence of 1 bytes from index " & $badIdx)
  for line in text.splitLines():
    let l = line.strip()
    if l.len == 0 or l.startsWith("#"):
      continue
    let parts = l.splitWhitespace()
    if parts.len > 0 and parts[0] == "f":
      for tok in parts[1..^1]:
        let slashIdx = tok.find('/')
        let idxStr =
          if slashIdx >= 0: tok[0..<slashIdx] else: tok
        if idxStr.len == 0:
          continue
        var rawIdx: int64
        var parseOk = true
        var digitOnly = idxStr.len > 0
        var startIdx = 0
        if idxStr[0] == '-' or idxStr[0] == '+':
          startIdx = 1
          if idxStr.len == 1:
            digitOnly = false
        if digitOnly:
          for c in idxStr[startIdx..^1]:
            if c notin {'0'..'9'}:
              digitOnly = false
              break
        if digitOnly:
          try:
            rawIdx = parseInt(idxStr)
          except ValueError:
            parseOk = false
        else:
          parseOk = false
        if not parseOk:
          let errText =
            if digitOnly:
              "number too large to fit in target type"
            else:
              "invalid digit found in string"
          invalidMesh("OBJ face index '" & tok & "': " & errText)
        if rawIdx == low(int64):
          invalidMesh("OBJ negative vertex index " & $rawIdx &
            " out of range")

proc loadMeshBytes*(
    bytes: seq[byte], ext: string, label: string
): LoadedInput =
  let extLow = ext.strip(leading = true, trailing = false,
    chars = {'.'}).toLowerAscii()
  if extLow == "glb":
    validateGlbBytes(bytes)
  elif extLow == "obj":
    validateObjBytes(bytes)
  var mesh: PolyMesh
  try:
    mesh = importMeshBytesWithOpts(bytes, ext, none(bool))
  except CatchableError as e:
    invalidMesh(e.msg)
  LoadedInput(
    sourceLabel: label, isDrawingbadgerSource: false,
    meshUnit: if extLow == "glb": some(Unit.Meter) else: none(Unit),
    kind: lkMesh, mesh: mesh, parts: @[], sceneUnit: DefaultUnit)

func looksLikeBinaryStl*(buf: seq[byte]): bool =
  if buf.len < 84:
    return false
  let triCount = int(readU32Le(buf, 80))
  triCount > 0 and 84 + triCount * 50 == buf.len

proc looksLikeAsciiStl*(text: string): bool =
  let trimmed = text.strip(leading = true, trailing = false)
  var lines = trimmed.splitLines()
  if lines.len == 0:
    return false
  let firstLine = lines[0]
  let firstWordParts = firstLine.splitWhitespace()
  if firstWordParts.len == 0:
    return false
  if firstWordParts[0].toLowerAscii() != "solid":
    return false
  if firstLine.contains('=') or firstLine.contains('|'):
    return false
  for line in lines[1..^1]:
    let l = line.strip(leading = true, trailing = false)
    let parts = l.splitWhitespace()
    if parts.len > 0 and parts[0].toLowerAscii() == "facet" and
        not l.contains('='):
      return true
  false

proc looksLikeObj*(text: string): bool =
  var hasV = false
  var hasF = false
  for line in text.splitLines():
    let hashIdx = line.find('#')
    let noComment =
      if hashIdx >= 0: line[0..<hashIdx] else: line
    let l = noComment.strip()
    if l.len == 0:
      continue
    let parts = l.splitWhitespace()
    if parts.len == 0:
      continue
    let tag = parts[0]
    let rest =
      if l.len > tag.len: l[tag.len..^1].strip(leading = true)
      else: ""
    if rest.len == 0:
      return false
    case tag
    of "v", "vn", "vt", "vp", "f", "l", "p":
      if rest.contains('=') or rest.contains('|') or
          rest.contains('('):
        return false
      if tag == "v":
        hasV = true
      elif tag == "f":
        hasF = true
    of "o", "g", "s", "mtllib", "usemtl":
      if rest.startsWith("=") or rest.contains('|'):
        return false
    else:
      return false
  hasV or hasF

func pathExtensionRust(p: string): Option[string] =
  let slashIdx = p.rfind('/')
  let name =
    if slashIdx >= 0: p[slashIdx + 1..^1] else: p
  if name.len == 0 or name == "." or name == "..":
    return none(string)
  let dotIdx = name.rfind('.')
  if dotIdx <= 0:
    return none(string)
  some(name[dotIdx + 1..^1])

proc looksLikeFilePath*(input: string): bool =
  let trimmed = input.strip()
  if trimmed.len == 0 or trimmed.contains('\n') or
      trimmed.contains('\r') or trimmed.contains('#') or
      trimmed.contains('|'):
    return false
  let extOpt = pathExtensionRust(trimmed)
  if extOpt.isSome:
    let e = extOpt.get.toLowerAscii()
    if e in ["drawingbadger", "dbadger", "sculta", "stl", "obj", "glb", "3mf", "step", "stp"]:
      return true
  if trimmed.startsWith("/") or trimmed.startsWith("./") or
      trimmed.startsWith("../") or trimmed.startsWith("~/"):
    return true
  trimmed.contains('/') and not trimmed.contains('(') and
    not trimmed.contains('=')

proc checkRoot(roots: seq[string], p: string, what: string) =
  try:
    checkInsideRoots(roots, p, what)
  except DrawingbadgerError as e:
    ioError(e.msg)

proc fileStemRust(p: string): string =
  let name = p.lastPathPart()
  let dotIdx = name.rfind('.')
  if dotIdx > 0:
    let stem = name[0..<dotIdx]
    if stem.len > 0:
      return stem
  if name.len > 0: name else: "drawingbadger_part"

proc loadInputPathWithRoots*(
    pathOrStdin: string, roots: seq[string]
): LoadedInput =
  if pathOrStdin == "-":
    var buf: seq[byte]
    try:
      let raw = stdin.readAll()
      buf = newSeq[byte](raw.len)
      for i, ch in raw:
        buf[i] = byte(ord(ch))
    except IOError:
      ioError(rustIoReasonText(int(osLastError())))
    if buf.len == 0:
      invalidMesh("stdin input is empty")
    if buf.len >= 4 and buf[0] == byte('g') and buf[1] == byte('l') and
        buf[2] == byte('T') and buf[3] == byte('F'):
      return loadMeshBytes(buf, "glb", "stdin")
    var hasNul = false
    for b in buf:
      if b == 0:
        hasNul = true
        break
    if hasNul or looksLikeBinaryStl(buf):
      return loadMeshBytes(buf, "stl", "stdin")
    let text = bytesToStringInternal(buf)
    if looksLikeAsciiStl(text):
      return loadMeshBytes(buf, "stl", "stdin")
    if looksLikeObj(text):
      return loadMeshBytes(buf, "obj", "stdin")
    return loadDrawingbadgerScriptWithRoots(text, "stdin", roots)
  checkRoot(roots, pathOrStdin, "input path")
  let extOpt = pathExtensionRust(pathOrStdin)
  let ext =
    if extOpt.isSome: extOpt.get.toLowerAscii() else: ""
  let stemRaw = fileStemRust(pathOrStdin)
  let stem = if stemRaw.len > 0: stemRaw else: "drawingbadger_part"
  case ext
  of "drawingbadger", "dbadger", "sculta":
    let src = readFileText(pathOrStdin)
    loadDrawingbadgerScriptWithRoots(src, stem, roots)
  of "stl", "obj", "glb":
    let bytes = readFileBytes(pathOrStdin)
    loadMeshBytes(bytes, ext, stem)
  else:
    if not fileExists(pathOrStdin):
      # Mirror Rust: `std::fs::metadata(path)?` surfaces the IO error.
      ioError(rustIoReasonText(2))
    exportError("unsupported input format '" & pathOrStdin &
      "' (supported: .dbadger, .stl, .obj, .glb)")

proc loadInputPath*(pathOrStdin: string): LoadedInput =
  loadInputPathWithRoots(pathOrStdin, @[])

proc loadInputOrInlineWithRoots*(
    input: string, roots: seq[string]
): LoadedInput =
  if input == "-":
    invalidMesh("stdin '-' is not supported in MCP mode")
  if input.strip().len == 0:
    invalidMesh("empty input")
  if fileExists(input) or looksLikeFilePath(input):
    return loadInputPathWithRoots(input, roots)
  if input.contains('\n') or input.contains('=') or
      input.contains('|') or input.contains('('):
    return loadDrawingbadgerScriptWithRoots(input, "inline", roots)
  loadInputPathWithRoots(input, roots)

proc loadInputOrInline*(input: string): LoadedInput =
  loadInputOrInlineWithRoots(input, @[])

