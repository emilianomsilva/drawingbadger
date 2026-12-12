## 3D asset importers (`.glb`, `.obj`, `.stl`).
##
## Port of `drawingbadger-core/src/import.rs`.

import std/[json, math, options, os, sets, strutils, tables]
import std/unicode except splitWhitespace
import ./[boolean, errors, exporters, invariants, mesh, vecmath]

const
  MaxImportBytes = 32 * 1024 * 1024
  MaxImportFaces = 200_000

proc ensureOutwardWindingIfClosed(m: var PolyMesh) =
  let inv = compute(m)
  if inv.boundaryEdges == 0 and inv.signedVolume < 0.0:
    m.flipWinding()

## Scale-adaptive quantization multiplier from mesh bounds so micro-scale
## imports never collapse vertices.
func weldQuantFromAabb(bb: Aabb): float =
  if not bb.isValid:
    return 1e5
  let extent = bb.size.len
  if not extent.isFinite or extent <= 0.0:
    return 1e5
  let scale = clamp(extent, 1e-12, 1.0)
  fmin(1e5 / scale, 1e12)

func weldKeyQ(v: Vec3, quant: float): (int64, int64, int64) =
  (
    int64(round(v.x * quant)),
    int64(round(v.y * quant)),
    int64(round(v.z * quant)),
  )

# ---------------------------------------------------------------------------
# Byte helpers
# ---------------------------------------------------------------------------

func bytesToString(bytes: openArray[byte]): string =
  result = newString(bytes.len)
  for i, b in bytes:
    result[i] = char(b)

func readU32Le(bytes: openArray[byte], off: int): uint32 =
  uint32(bytes[off]) or (uint32(bytes[off + 1]) shl 8) or
    (uint32(bytes[off + 2]) shl 16) or (uint32(bytes[off + 3]) shl 24)

func readI16Le(bytes: openArray[byte], off: int): int16 =
  cast[int16](uint16(bytes[off]) or (uint16(bytes[off + 1]) shl 8))

func readU16Le(bytes: openArray[byte], off: int): uint16 =
  uint16(bytes[off]) or (uint16(bytes[off + 1]) shl 8)

func readF32Le(bytes: openArray[byte], off: int): float32 =
  cast[float32](readU32Le(bytes, off))

# ---------------------------------------------------------------------------
# OBJ
# ---------------------------------------------------------------------------

## Import a Wavefront `.obj` mesh from bytes (supports `v`, `f`, `v/vt/vn`,
## negative indices, n-gons).
proc readObjBytes*(bytes: openArray[byte]): PolyMesh =
  if bytes.len > MaxImportBytes:
    raise newException(ImportError, "OBJ exceeds max size (" & $MaxImportBytes & " bytes)")
  let text = bytesToString(bytes)
  if validateUtf8(text) != -1:
    raise newException(ImportError, "OBJ invalid UTF-8")
  var rawVerts: seq[Vec3] = @[]
  var rawBb = emptyAabb()
  var rawFaces: seq[seq[int]] = @[]

  for line in text.splitLines():
    let l = line.split('#')[0].strip()
    if l.len == 0:
      continue
    var parts = l.splitWhitespace()
    if parts.len == 0:
      continue
    let tag = parts[0]
    if tag == "v":
      if parts.len < 4:
        raise newException(ImportError, "OBJ v missing coordinate")
      var x, y, z: float
      try:
        x = parseFloat(parts[1])
        y = parseFloat(parts[2])
        z = parseFloat(parts[3])
      except ValueError as e:
        raise newException(ImportError, "OBJ v: " & e.msg)
      if not x.isFinite or not y.isFinite or not z.isFinite:
        raise newException(ImportError, "OBJ contains non-finite vertex coordinate")
      let p = vec3(x, y, z)
      rawBb.includePoint(p)
      rawVerts.add(p)
    elif tag == "f":
      if rawFaces.len >= MaxImportFaces:
        raise newException(ImportError, "OBJ exceeds max face budget (" & $MaxImportFaces & ")")
      var faceVerts: seq[int] = @[]
      for tok in parts[1..^1]:
        let idxStr = tok.split('/')[0]
        if idxStr.len == 0:
          continue
        var rawIdx: int
        try:
          rawIdx = parseInt(idxStr)
        except ValueError as e:
          raise newException(ImportError, "OBJ face index '" & tok & "': " & e.msg)
        var vi: int
        if rawIdx > 0:
          vi = rawIdx - 1
        elif rawIdx < 0:
          let ab = abs(rawIdx)
          if ab > rawVerts.len:
            raise newException(
              DrawingbadgerError, "OBJ negative vertex index " & $rawIdx & " out of range")
          vi = rawVerts.len - ab
        else:
          raise newException(ImportError, "OBJ vertex index 0 is invalid")
        if vi >= rawVerts.len:
          raise newException(ImportError, "OBJ vertex index " & $rawIdx & " out of range")
        faceVerts.add(vi)
      if faceVerts.len >= 3:
        rawFaces.add(faceVerts)

  let quant = weldQuantFromAabb(rawBb)
  var m = newPolyMesh()
  var weld: Table[(int64, int64, int64), int]
  for rawFace in rawFaces:
    var faceVerts: seq[int] = @[]
    for vi in rawFace:
      let p = rawVerts[vi]
      let key = weldKeyQ(p, quant)
      var mapped: int
      if weld.hasKey(key):
        mapped = weld[key]
      else:
        mapped = m.addVert(p)
        weld[key] = mapped
      if faceVerts.len == 0 or faceVerts[^1] != mapped:
        faceVerts.add(mapped)
    if faceVerts.len >= 3 and faceVerts[0] == faceVerts[^1]:
      discard faceVerts.pop()
    if faceVerts.len >= 3:
      discard m.addFace(faceVerts, 0, some("imported"))
  if m.faces.len == 0:
    raise newException(ImportError, "OBJ contained no valid faces")
  ensureOutwardWindingIfClosed(m)
  m

# ---------------------------------------------------------------------------
# STL
# ---------------------------------------------------------------------------

## Import a binary or ASCII `.stl` mesh from bytes with automatic vertex welding.
proc readStlBytes*(bytes: openArray[byte]): PolyMesh =
  if bytes.len > MaxImportBytes:
    raise newException(ImportError, "STL exceeds max size (" & $MaxImportBytes & " bytes)")
  # Binary STL: exact length match.
  if bytes.len >= 84:
    let nTris = int(readU32Le(bytes, 80))
    if nTris > 0 and nTris <= MaxImportFaces and 84 + nTris * 50 == bytes.len:
      var rawPts: seq[array[3, Vec3]] = @[]
      var bb = emptyAabb()
      for i in 0..<nTris:
        let base = 84 + i * 50 + 12 # skip normal (12 bytes)
        var triPts: array[3, Vec3]
        for k in 0..2:
          let off = base + k * 12
          let x = float(readF32Le(bytes, off))
          let y = float(readF32Le(bytes, off + 4))
          let z = float(readF32Le(bytes, off + 8))
          if not x.isFinite or not y.isFinite or not z.isFinite:
            raise newException(ImportError, "STL contains non-finite vertex")
          let p = vec3(x, y, z)
          bb.includePoint(p)
          triPts[k] = p
        rawPts.add(triPts)
      let quant = weldQuantFromAabb(bb)
      var m = newPolyMesh()
      var weld: Table[(int64, int64, int64), int]
      for triPts in rawPts:
        var tri: array[3, int]
        for k in 0..2:
          let p = triPts[k]
          let key = weldKeyQ(p, quant)
          if weld.hasKey(key):
            tri[k] = weld[key]
          else:
            tri[k] = m.addVert(p)
            weld[key] = tri[k]
        if tri[0] != tri[1] and tri[1] != tri[2] and tri[2] != tri[0]:
          discard m.addFace(@[tri[0], tri[1], tri[2]], 0, some("imported"))
      if m.faces.len == 0:
        raise newException(ImportError, "binary STL contained no valid triangles")
      ensureOutwardWindingIfClosed(m)
      return m

  # Fallback: ASCII STL.
  let text = bytesToString(bytes)
  if validateUtf8(text) != -1:
    raise newException(ImportError, "STL is neither valid binary nor UTF-8 ASCII")
  var rawTris: seq[array[3, Vec3]] = @[]
  var bb = emptyAabb()
  var cur: seq[Vec3] = @[]
  for line in text.splitLines():
    let l = line.strip()
    if l.startsWith("vertex"):
      let rest = l[len("vertex")..^1]
      let nums = rest.splitWhitespace()
      if nums.len < 3:
        raise newException(ImportError, "ASCII STL vertex missing coordinate")
      var x, y, z: float
      try:
        x = parseFloat(nums[0])
        y = parseFloat(nums[1])
        z = parseFloat(nums[2])
      except ValueError as e:
        raise newException(ImportError, "STL vertex: " & e.msg)
      if not x.isFinite or not y.isFinite or not z.isFinite:
        raise newException(ImportError, "ASCII STL contains non-finite vertex")
      let p = vec3(x, y, z)
      bb.includePoint(p)
      cur.add(p)
      if cur.len == 3:
        if rawTris.len >= MaxImportFaces:
          raise newException(ImportError, "STL exceeds max face budget (" & $MaxImportFaces & ")")
        rawTris.add([cur[0], cur[1], cur[2]])
        cur.setLen(0)
  let quant = weldQuantFromAabb(bb)
  var m = newPolyMesh()
  var weld: Table[(int64, int64, int64), int]
  for triPts in rawTris:
    var tri: array[3, int]
    for k in 0..2:
      let p = triPts[k]
      let key = weldKeyQ(p, quant)
      if weld.hasKey(key):
        tri[k] = weld[key]
      else:
        tri[k] = m.addVert(p)
        weld[key] = tri[k]
    if tri[0] != tri[1] and tri[1] != tri[2] and tri[2] != tri[0]:
      discard m.addFace(@[tri[0], tri[1], tri[2]], 0, some("imported"))
  if m.faces.len == 0:
    raise newException(ImportError, "STL contained no valid triangles")
  ensureOutwardWindingIfClosed(m)
  m

# ---------------------------------------------------------------------------
# GLB / glTF JSON
# ---------------------------------------------------------------------------

type Mat4 = array[4, array[4, float]]

func mat4Identity(): Mat4 =
  [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
  ]

func mat4Mul(a, b: Mat4): Mat4 =
  for r in 0..3:
    for c in 0..3:
      result[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] +
        a[r][2] * b[2][c] + a[r][3] * b[3][c]

func mat4TransformPt(m: Mat4, p: Vec3): Vec3 =
  vec3(
    m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3],
    m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
    m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3],
  )

func mat4Det3(m: Mat4): float =
  m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
    m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])

# JSON accessors mirroring serde_json's Option-returning ones.
func jObj(n: JsonNode, key: string): JsonNode =
  if n == nil or n.kind != JObject:
    return nil
  n.getOrDefault(key)

func jArr(n: JsonNode): JsonNode =
  if n != nil and n.kind == JArray: n else: nil

func jElem(n: JsonNode, i: int): JsonNode =
  if n != nil and n.kind == JArray and i >= 0 and i < n.len: n[i] else: nil

func jU64(n: JsonNode): Option[uint64] =
  if n != nil and n.kind == JInt:
    some(uint64(n.getInt))
  else:
    none(uint64)

func jStr(n: JsonNode): Option[string] =
  if n != nil and n.kind == JString:
    some(n.getStr)
  else:
    none(string)

func jBool(n: JsonNode): Option[bool] =
  if n != nil and n.kind == JBool:
    some(n.getBool)
  else:
    none(bool)

func jF64(n: JsonNode, default: float = 0.0): float =
  if n == nil:
    return default
  if n.kind == JInt:
    float(n.getInt)
  elif n.kind == JFloat:
    n.getFloat
  else:
    default

func jEqStr(n: JsonNode, s: string): bool =
  n != nil and n.kind == JString and n.getStr == s

func jEqBool(n: JsonNode, b: bool): bool =
  n != nil and n.kind == JBool and n.getBool == b

func trsMatrix(t: array[3, float], q: array[4, float], s: array[3, float]): Mat4

func nodeLocalMatrix(node: JsonNode): Mat4 =
  let matrix = jArr(jObj(node, "matrix"))
  if matrix != nil and matrix.len == 16:
    # glTF column-major matrix.
    result = mat4Identity()
    for c in 0..3:
      for r in 0..3:
        result[r][c] = jF64(matrix[c * 4 + r], if r == c: 1.0 else: 0.0)
    return result
  let tArr = jArr(jObj(node, "translation"))
  let t =
    if tArr != nil and tArr.len == 3:
      [jF64(tArr[0]), jF64(tArr[1]), jF64(tArr[2])]
    else:
      [0.0, 0.0, 0.0]
  let sArr = jArr(jObj(node, "scale"))
  let s =
    if sArr != nil and sArr.len == 3:
      [jF64(sArr[0], 1.0), jF64(sArr[1], 1.0), jF64(sArr[2], 1.0)]
    else:
      [1.0, 1.0, 1.0]
  let qArr = jArr(jObj(node, "rotation"))
  let q =
    if qArr != nil and qArr.len == 4:
      [jF64(qArr[0]), jF64(qArr[1]), jF64(qArr[2]), jF64(qArr[3], 1.0)]
    else:
      [0.0, 0.0, 0.0, 1.0]
  trsMatrix(t, q, s)

func trsMatrix(t: array[3, float], q: array[4, float], s: array[3, float]): Mat4 =
  let qlen = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
  var qx, qy, qz, qw: float
  if qlen > 1e-12:
    qx = q[0] / qlen
    qy = q[1] / qlen
    qz = q[2] / qlen
    qw = q[3] / qlen
  else:
    qx = 0.0
    qy = 0.0
    qz = 0.0
    qw = 1.0
  let r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
  let r01 = 2.0 * (qx * qy - qz * qw)
  let r02 = 2.0 * (qx * qz + qy * qw)
  let r10 = 2.0 * (qx * qy + qz * qw)
  let r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
  let r12 = 2.0 * (qy * qz - qx * qw)
  let r20 = 2.0 * (qx * qz - qy * qw)
  let r21 = 2.0 * (qy * qz + qx * qw)
  let r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
  [
    [r00 * s[0], r01 * s[1], r02 * s[2], t[0]],
    [r10 * s[0], r11 * s[1], r12 * s[2], t[1]],
    [r20 * s[0], r21 * s[1], r22 * s[2], t[2]],
    [0.0, 0.0, 0.0, 1.0],
  ]

## Expand a GPU batch before the ordinary world-space import and welding.
proc gpuInstanceMatrices(
    extension: JsonNode,
    accessors, views: seq[JsonNode],
    bin: seq[byte],
    remaining: int,
): seq[Mat4] =
  let attrs = jObj(extension, "attributes")
  if attrs == nil or attrs.kind != JObject:
    raise newException(ImportError, "missing GPU instance attributes")
  type InstTrs = (array[3, float], array[4, float], array[3, float])
  var transforms: seq[InstTrs] = @[]
  for semantic, indexNode in attrs.pairs:
    let indexOpt = jU64(indexNode)
    if indexOpt.isNone:
      raise newException(ImportError, "invalid instance accessor")
    let index = int(indexOpt.get)
    if index >= accessors.len:
      raise newException(ImportError, "missing instance accessor")
    let acc = accessors[index]
    let countOpt = jU64(jObj(acc, "count"))
    if countOpt.isNone:
      raise newException(ImportError, "invalid instance count")
    let count = int(countOpt.get)
    if count == 0 or count > remaining:
      raise newException(ImportError, "GLB instance count outside import budget")
    if transforms.len == 0:
      transforms = newSeq[InstTrs](count)
      for i in 0..<count:
        transforms[i] = ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], [1.0, 1.0, 1.0])
    elif transforms.len != count:
      raise newException(ImportError, "inconsistent GPU instance counts")
    let isRotation = semantic == "ROTATION"
    if not isRotation and semantic != "TRANSLATION" and semantic != "SCALE":
      continue # Custom attributes still determine the batch count.
    let componentNode = jObj(acc, "componentType")
    if componentNode == nil:
      raise newException(ImportError, "missing instance component type")
    let component = uint64(jF64(componentNode))
    var width: int
    case component
    of 5126'u64:
      width = 4
    of 5120'u64:
      if isRotation and jEqBool(jObj(acc, "normalized"), true): width = 1
      else: raise newException(ImportError, "unsupported " & semantic & " component type")
    of 5122'u64:
      if isRotation and jEqBool(jObj(acc, "normalized"), true): width = 2
      else: raise newException(ImportError, "unsupported " & semantic & " component type")
    else:
      raise newException(ImportError, "unsupported " & semantic & " component type")
    let lanes = if isRotation: 4 else: 3
    if not jEqStr(jObj(acc, "type"), if isRotation: "VEC4" else: "VEC3") or
        jObj(acc, "sparse") != nil:
      raise newException(ImportError, "unsupported " & semantic & " accessor layout")
    let number = proc(n: JsonNode): int =
      let v = jU64(n)
      if v.isNone:
        raise newException(ImportError, "invalid instance accessor offset")
      int(v.get)
    let viewIdx = number(jObj(acc, "bufferView"))
    if viewIdx >= views.len:
      raise newException(ImportError, "missing instance buffer view")
    let view = views[viewIdx]
    if jF64(jObj(view, "buffer")) != 0.0:
      raise newException(ImportError, "external instance buffer is unsupported")
    let start =
      if jObj(view, "byteOffset") != nil: number(jObj(view, "byteOffset"))
      else: 0
    let length = number(jObj(view, "byteLength"))
    if start > bin.len or length > bin.len - start:
      raise newException(ImportError, "instance buffer view out of bounds")
    let bytes = bin[start..<start + length]
    let stride =
      if jObj(view, "byteStride") != nil: number(jObj(view, "byteStride"))
      else: lanes * width
    let accOffset =
      if jObj(acc, "byteOffset") != nil: number(jObj(acc, "byteOffset"))
      else: 0
    let span = (count - 1) * stride + lanes * width
    if stride < lanes * width or accOffset + span > bytes.len:
      raise newException(ImportError, "instance accessor out of bounds")
    for i in 0..<transforms.len:
      let rowStart = accOffset + i * stride
      for k in 0..<lanes:
        let raw = rowStart + k * width
        var value: float
        case component
        of 5120'u64:
          value = fmax(float(cast[int8](bytes[raw])) / 127.0, -1.0)
        of 5122'u64:
          value = fmax(float(readI16Le(bytes, raw)) / 32767.0, -1.0)
        else:
          value = float(readF32Le(bytes, raw))
        if not value.isFinite:
          raise newException(ImportError, "non-finite GPU instance transform")
        case semantic
        of "TRANSLATION": transforms[i][0][k] = value
        of "ROTATION": transforms[i][1][k] = value
        else: transforms[i][2][k] = value
  if transforms.len == 0:
    raise newException(ImportError, "empty GPU instance attributes")
  for (t, q, s) in transforms:
    result.add(trsMatrix(t, q, s))

func isHelperNode(name: string): bool =
  let upper = name.toUpperAscii()
  if upper.startsWith("UCX_"):
    return true
  let us = name.rfind('_')
  let suffix = if us >= 0: name[us + 1..^1] else: name
  if suffix.startsWith("LOD"):
    let levelStr = suffix[len("LOD")..^1]
    try:
      return parseInt(levelStr) > 0
    except ValueError:
      return false
  false

type GlbPart = (string, PolyMesh)

proc dropUnusedDefaultSlot(outp: var PolyMesh)

proc readGlbGeometry(
    bytes: openArray[byte], yupOverride: Option[bool], separateParts: bool,
): seq[GlbPart] =
  if bytes.len < 20:
    raise newException(ImportError, "GLB too short")
  if bytes.len > MaxImportBytes:
    raise newException(ImportError, "GLB exceeds max size (" & $MaxImportBytes & " bytes)")
  let magic = readU32Le(bytes, 0)
  if magic != 0x4654_6C67'u32:
    raise newException(ImportError, "GLB invalid magic header (expected 'glTF')")
  let version = readU32Le(bytes, 4)
  if version != 2'u32:
    raise newException(ImportError, "unsupported GLB version " & $version & " (expected 2)")
  var off = 12
  var jsonSlice = none((int, int))
  var binSlice = none((int, int))
  while bytes.len - off >= 8:
    let clen = int(readU32Le(bytes, off))
    let ctype = readU32Le(bytes, off + 4)
    off += 8
    if clen > bytes.len - off:
      raise newException(ImportError, "GLB chunk length out of bounds")
    let chunkStart = off
    let chunkEnd = off + clen
    if ctype == 0x4E4F_534A'u32:
      jsonSlice = some((chunkStart, chunkEnd))
    elif ctype == 0x004E_4942'u32:
      binSlice = some((chunkStart, chunkEnd))
    off = chunkEnd
  if jsonSlice.isNone:
    raise newException(ImportError, "GLB missing JSON chunk")
  if binSlice.isNone:
    raise newException(ImportError, "GLB missing BIN chunk")
  let jsonBytes = bytes[jsonSlice.get[0]..<jsonSlice.get[1]]
  let bin = bytes[binSlice.get[0]..<binSlice.get[1]]
  var gltf: JsonNode
  try:
    gltf = parseJson(bytesToString(jsonBytes))
  except JsonParsingError as e:
    raise newException(ImportError, "GLB JSON parse: " & e.msg)

  # Determine whether to convert glTF Y-up -> Z-up: (x, y, z) -> (x, -z, y).
  # Legacy GLBs without the yup flag in asset.extras were emitted Z-up and
  # are preserved for backwards compatibility. The legacy generator
  # prefixes below are the pre-rename spellings, kept so files written by
  # the reference exporter still import with the correct orientation.
  var convertYup: bool
  if yupOverride.isSome:
    convertYup = yupOverride.get
  else:
    var flag = jBool(jObj(jObj(jObj(gltf, "asset"), "extras"), "drawingbadger_yup"))
    if flag.isNone:
      flag = jBool(jObj(jObj(jObj(gltf, "asset"), "extras"), "sculta_yup"))
    if flag.isSome:
      convertYup = flag.get
    else:
      let gen = jStr(jObj(jObj(gltf, "asset"), "generator"))
      let genStr = if gen.isSome: gen.get else: ""
      convertYup = not (genStr.startsWith("drawingbadger-core 0.1") or
        genStr.startsWith("sculta-core 0.2") or
        genStr.startsWith("sculta-core 0.4"))

  let accessorsNode = jArr(jObj(gltf, "accessors"))
  if accessorsNode == nil:
    raise newException(ImportError, "GLB missing accessors")
  let bufferViewsNode = jArr(jObj(gltf, "bufferViews"))
  if bufferViewsNode == nil:
    raise newException(ImportError, "GLB missing bufferViews")
  let meshesNode = jArr(jObj(gltf, "meshes"))
  if meshesNode == nil:
    raise newException(ImportError, "GLB missing meshes")
  let matsNode = jArr(jObj(gltf, "materials"))
  var accessors: seq[JsonNode] = @[]
  for a in accessorsNode:
    accessors.add(a)
  var bufferViews: seq[JsonNode] = @[]
  for v in bufferViewsNode:
    bufferViews.add(v)
  var meshesArr: seq[JsonNode] = @[]
  for v in meshesNode:
    meshesArr.add(v)

  # Node world transforms -> (meshIdx, worldMatrix) from active scene roots.
  var meshInstances: seq[(int, Mat4, Option[string])] = @[]
  let activeSceneIdx = int(jF64(jObj(gltf, "scene")))
  let scenesNode = jArr(jObj(gltf, "scenes"))
  var activeScene: JsonNode = nil
  if scenesNode != nil:
    if activeSceneIdx < scenesNode.len:
      activeScene = scenesNode[activeSceneIdx]
    elif scenesNode.len > 0:
      activeScene = scenesNode[0]
  let nodesNode = jArr(jObj(gltf, "nodes"))
  if nodesNode != nil:
    var nodes: seq[JsonNode] = @[]
    for v in nodesNode:
      nodes.add(v)
    var stack: seq[(int, Mat4, int)] = @[]
    let rootNodes = jArr(jObj(activeScene, "nodes"))
    if rootNodes != nil:
      for i in countdown(rootNodes.len - 1, 0):
        let rn = rootNodes[i]
        if rn != nil and rn.kind == JInt:
          let ri = int(rn.getInt)
          if ri < nodes.len:
            stack.add((ri, mat4Identity(), 0))
    if activeScene == nil:
      var hasParent = newSeq[bool](nodes.len)
      for n in nodes:
        let ch = jArr(jObj(n, "children"))
        if ch != nil:
          for c in ch:
            if c != nil and c.kind == JInt:
              let ci = int(c.getInt)
              if ci < hasParent.len:
                hasParent[ci] = true
      for i, hp in hasParent:
        if not hp:
          stack.add((i, mat4Identity(), 0))
    const
      MaxGlbNodeVisits = 16_384
      MaxGlbMeshInstances = 4_096
    var visits = 0
    while stack.len > 0:
      let (ni, parentM, depth) = stack.pop()
      if depth > 64 or ni >= nodes.len:
        continue
      inc visits
      if visits > MaxGlbNodeVisits:
        raise newException(
          DrawingbadgerError,
          "GLB node hierarchy exceeds max traversal budget (" & $MaxGlbNodeVisits &
            "; possible cycle or DAG blowup)",
        )
      let local = nodeLocalMatrix(nodes[ni])
      let world = mat4Mul(parentM, local)
      let meshIdxNode = jU64(jObj(nodes[ni], "mesh"))
      if meshIdxNode.isSome:
        if meshInstances.len >= MaxGlbMeshInstances:
          raise newException(
            DrawingbadgerError, "GLB exceeds max mesh instance budget (" & $MaxGlbMeshInstances & ")")
        let meshIdx = int(meshIdxNode.get)
        var name = jStr(jObj(nodes[ni], "name"))
        if name.isNone and meshIdx < meshesArr.len:
          name = jStr(jObj(meshesArr[meshIdx], "name"))
        let ext = jObj(jObj(nodes[ni], "extensions"), "EXT_mesh_gpu_instancing")
        if ext != nil:
          let remaining = MaxGlbMeshInstances - meshInstances.len
          for transform in gpuInstanceMatrices(ext, accessors, bufferViews, bin, remaining):
            meshInstances.add((meshIdx, mat4Mul(world, transform), name))
        else:
          meshInstances.add((meshIdx, world, name))
      let ch = jArr(jObj(nodes[ni], "children"))
      if ch != nil:
        for c in ch:
          if c != nil and c.kind == JInt:
            stack.add((int(c.getInt), world, depth + 1))
  if meshInstances.len == 0:
    if activeScene != nil:
      raise newException(ImportError, "selected GLB scene contains no triangle meshes")
    for i, meshNode in meshesArr:
      meshInstances.add((i, mat4Identity(), jStr(jObj(meshNode, "name"))))

  var outp = newPolyMesh()
  var weld: Table[(int64, int64, int64), int]
  var weldQuant = none(float)
  var matMap: Table[int, uint16]

  var parts: seq[GlbPart] = @[]
  var names = initHashSet[string]()
  var faceCount = 0
  var vertexCount = 0
  for inst in meshInstances:
    let (meshIdx, worldM, nameOpt) = inst
    if separateParts and nameOpt.isSome and isHelperNode(nameOpt.get):
      continue
    if meshIdx >= meshesArr.len:
      continue
    let mobj = meshesArr[meshIdx]
    let prims = jArr(jObj(mobj, "primitives"))
    if prims == nil:
      continue
    let flipWinding = mat4Det3(worldM) < 0.0
    for prim in prims:
      # Mode defaults to 4 (TRIANGLES).
      let mode = jU64(jObj(prim, "mode"))
      if mode.isSome and mode.get != 4'u64:
        continue
      let posAccNode = jU64(jObj(jObj(prim, "attributes"), "POSITION"))
      if posAccNode.isNone:
        continue
      let posAccI = int(posAccNode.get)
      if posAccI >= accessors.len:
        raise newException(ImportError, "GLB POSITION accessor OOB")
      let posAcc = accessors[posAccI]
      let posBvOpt = jU64(jObj(posAcc, "bufferView"))
      if posBvOpt.isNone:
        raise newException(ImportError, "GLB POSITION missing bufferView")
      let posBvI = int(posBvOpt.get)
      if posBvI >= bufferViews.len:
        raise newException(ImportError, "GLB POSITION bufferView OOB")
      let posBv = bufferViews[posBvI]
      let posCount = int(jF64(jObj(posAcc, "count"), 0.0))
      let posBvOff = int(jF64(jObj(posBv, "byteOffset"), 0.0))
      let posAccOff = int(jF64(jObj(posAcc, "byteOffset"), 0.0))
      let posOff = posBvOff + posAccOff
      # KHR_mesh_quantization stores positions as (normalized) integers.
      let posCtype =
        if jObj(posAcc, "componentType") != nil: uint64(jF64(jObj(posAcc, "componentType")))
        else: 5126'u64
      let posNormalized = jEqBool(jObj(posAcc, "normalized"), true)
      var posComp: int
      case posCtype
      of 5126'u64: posComp = 4
      of 5122'u64, 5123'u64: posComp = 2
      of 5120'u64, 5121'u64: posComp = 1
      else:
        raise newException(
          DrawingbadgerError, "GLB unsupported POSITION componentType " & $posCtype)
      let posElem = 3 * posComp
      let posStride =
        if jObj(posBv, "byteStride") != nil: int(jF64(jObj(posBv, "byteStride")))
        else: posElem
      if posStride < posElem or posCount == 0 or
          posOff + (posCount - 1) * posStride + posElem > bin.len:
        raise newException(ImportError, "GLB POSITION buffer slice out of bounds")
      if posCount > MaxImportFaces * 3:
        raise newException(
          DrawingbadgerError, "GLB POSITION vertex count (" & $posCount & ") exceeds budget")
      if separateParts:
        vertexCount += posCount
        if vertexCount > MaxImportFaces * 3:
          raise newException(ImportError, "GLB scene exceeds total position budget")

      var worldPts: seq[Vec3] = @[]
      var primBb = emptyAabb()
      for i in 0..<posCount:
        let pOff = posOff + i * posStride
        var xyz: array[3, float]
        for k in 0..2:
          let raw = pOff + k * posComp
          var value: float
          var maxVal = 1.0
          case posCtype
          of 5120'u64:
            value = float(cast[int8](bin[raw]))
            maxVal = 127.0
          of 5121'u64:
            value = float(bin[raw])
            maxVal = 255.0
          of 5122'u64:
            value = float(readI16Le(bin, raw))
            maxVal = 32767.0
          of 5123'u64:
            value = float(readU16Le(bin, raw))
            maxVal = 65535.0
          else:
            value = float(readF32Le(bin, raw))
          xyz[k] = if posNormalized: fmax(value / maxVal, -1.0) else: value
        let (x, y, z) = (xyz[0], xyz[1], xyz[2])
        if not x.isFinite or not y.isFinite or not z.isFinite:
          raise newException(ImportError, "GLB contains non-finite vertex")
        let wpRaw = mat4TransformPt(worldM, vec3(x, y, z))
        let wp = if convertYup: vec3(wpRaw.x, -wpRaw.z, wpRaw.y) else: wpRaw
        primBb.includePoint(wp)
        worldPts.add(wp)
      var quant: float
      if weldQuant.isSome:
        quant = weldQuant.get
      else:
        quant = weldQuantFromAabb(primBb)
        weldQuant = some(quant)
      var localV: seq[int] = @[]
      for wp in worldPts:
        let key = weldKeyQ(wp, quant)
        if weld.hasKey(key):
          localV.add(weld[key])
        else:
          let vi = outp.addVert(wp)
          weld[key] = vi
          localV.add(vi)

      # Optional per-vertex COLOR_0 (glTF 2.0 linear VEC3/VEC4).
      var localColors = none(seq[array[4, float32]])
      let colAccNode = jU64(jObj(jObj(prim, "attributes"), "COLOR_0"))
      if colAccNode.isSome:
        let colAccI = int(colAccNode.get)
        if colAccI >= accessors.len:
          raise newException(ImportError, "GLB COLOR_0 accessor OOB")
        let colAcc = accessors[colAccI]
        let colBvOpt = jU64(jObj(colAcc, "bufferView"))
        if colBvOpt.isNone:
          raise newException(ImportError, "GLB COLOR_0 missing bufferView")
        let colBvI = int(colBvOpt.get)
        if colBvI >= bufferViews.len:
          raise newException(ImportError, "GLB COLOR_0 bufferView OOB")
        let colBv = bufferViews[colBvI]
        let colCount = int(jF64(jObj(colAcc, "count"), 0.0))
        let ctype =
          if jObj(colAcc, "componentType") != nil: uint64(jF64(jObj(colAcc, "componentType")))
          else: 5126'u64
        var numComps = 0
        if jEqStr(jObj(colAcc, "type"), "VEC3"): numComps = 3
        elif jEqStr(jObj(colAcc, "type"), "VEC4"): numComps = 4
        var compSz = 0
        case ctype
        of 5121'u64: compSz = 1
        of 5123'u64: compSz = 2
        of 5126'u64: compSz = 4
        else: compSz = 0
        if colCount == posCount and numComps >= 3 and compSz > 0:
          let elemSz = numComps * compSz
          let bvOff = int(jF64(jObj(colBv, "byteOffset"), 0.0))
          let accOff = int(jF64(jObj(colAcc, "byteOffset"), 0.0))
          let coff = bvOff + accOff
          let stride =
            if jObj(colBv, "byteStride") != nil: int(jF64(jObj(colBv, "byteStride")))
            else: elemSz
          let endOff = coff + (colCount - 1) * stride + elemSz
          if stride >= elemSz and endOff <= bin.len:
            var cols: seq[array[4, float32]] = @[]
            for i in 0..<colCount:
              let base = coff + i * stride
              var lin: array[4, float32] = [1.0'f32, 1.0'f32, 1.0'f32, 1.0'f32]
              for k in 0..<numComps:
                let o = base + k * compSz
                lin[k] =
                  case ctype
                  of 5121'u64: float32(bin[o]) / 255.0'f32
                  of 5123'u64: float32(readU16Le(bin, o)) / 65535.0'f32
                  of 5126'u64:
                    let v = readF32Le(bin, o)
                    if v.classify in {fcNormal, fcSubnormal, fcZero, fcNegZero}:
                      clamp(v, 0.0'f32, 1.0'f32)
                    else:
                      1.0'f32
                  else: 1.0'f32
              cols.add(linearRgbaToSrgb(lin))
            localColors = some(cols)

      # Optional PBR material.
      var matSlot = none(uint16)
      let matNode = jU64(jObj(prim, "material"))
      if matNode.isSome:
        let mi = int(matNode.get)
        if matMap.hasKey(mi):
          matSlot = some(matMap[mi])
        elif matsNode != nil and mi < matsNode.len:
          let mval = matsNode[mi]
          let pbr = jObj(mval, "pbrMetallicRoughness")
          # glTF 2.0: alpha is ignored unless alphaMode is BLEND or MASK.
          let alphaMode = jStr(jObj(mval, "alphaMode"))
          let usesAlpha = alphaMode.isSome and alphaMode.get in ["BLEND", "MASK"]
          var col: array[4, float32] = [1.0'f32, 1.0'f32, 1.0'f32, 1.0'f32]
          let baseColor = jArr(jObj(pbr, "baseColorFactor"))
          if baseColor != nil and baseColor.len >= 3:
            let alpha =
              if baseColor.len > 3 and usesAlpha: float32(jF64(baseColor[3], 1.0))
              else: 1.0'f32
            col = linearRgbaToSrgb([
              float32(jF64(baseColor[0], 0.7)),
              float32(jF64(baseColor[1], 0.7)),
              float32(jF64(baseColor[2], 0.7)),
              alpha,
            ])
          let metallic = float32(jF64(jObj(pbr, "metallicFactor"), 1.0))
          let roughness = float32(jF64(jObj(pbr, "roughnessFactor"), 1.0))
          var emissive: array[3, float32] = [0.0'f32, 0.0'f32, 0.0'f32]
          let em = jArr(jObj(mval, "emissiveFactor"))
          if em != nil and em.len >= 3:
            emissive = [
              linearToSrgb(float32(jF64(em[0]))),
              linearToSrgb(float32(jF64(em[1]))),
              linearToSrgb(float32(jF64(em[2]))),
            ]
          let exts = jObj(mval, "extensions")
          let emissiveStrength = float32(jF64(
            jObj(jObj(exts, "KHR_materials_emissive_strength"), "emissiveStrength"), 1.0))
          let transmission = float32(jF64(
            jObj(jObj(exts, "KHR_materials_transmission"), "transmissionFactor"), 0.0))
          let ior = float32(jF64(jObj(jObj(exts, "KHR_materials_ior"), "ior"), 1.5))
          let doubleSided = jEqBool(jObj(mval, "doubleSided"), true)
          let nameOpt = jStr(jObj(mval, "name"))
          let name = if nameOpt.isSome: nameOpt.get else: "imported_mat"
          # Slot 0 stays the default material so primitives without one keep it.
          if outp.materials.len == 0:
            outp.materials.add(defaultMaterial())
          let slot = uint16(outp.materials.len)
          outp.materials.add(material(
            name = name,
            color = col,
            metallic = metallic,
            roughness = roughness,
            emissive = emissive,
            emissiveStrength = emissiveStrength,
            transmission = transmission,
            ior = ior,
            doubleSided = doubleSided,
          ))
          matMap[mi] = slot
          matSlot = some(slot)

      # Read triangle local indices (0..posCount) so vertices and COLOR_0 align.
      var localIndices: seq[int] = @[]
      let idxAccNode = jU64(jObj(prim, "indices"))
      if idxAccNode.isSome:
        let idxAccI = int(idxAccNode.get)
        if idxAccI >= accessors.len:
          raise newException(ImportError, "GLB indices accessor OOB")
        let idxAcc = accessors[idxAccI]
        let idxBvOpt = jU64(jObj(idxAcc, "bufferView"))
        if idxBvOpt.isNone:
          raise newException(ImportError, "GLB indices missing bufferView")
        let idxBvI = int(idxBvOpt.get)
        if idxBvI >= bufferViews.len:
          raise newException(ImportError, "GLB indices bufferView OOB")
        let idxBv = bufferViews[idxBvI]
        let count = int(jF64(jObj(idxAcc, "count"), 0.0))
        let ctype =
          if jObj(idxAcc, "componentType") != nil: uint64(jF64(jObj(idxAcc, "componentType")))
          else: 5123'u64
        let idxBvOff = int(jF64(jObj(idxBv, "byteOffset"), 0.0))
        let idxAccOff = int(jF64(jObj(idxAcc, "byteOffset"), 0.0))
        let ioff = idxBvOff + idxAccOff
        var elemSz: int
        case ctype
        of 5121'u64: elemSz = 1
        of 5123'u64: elemSz = 2
        of 5125'u64: elemSz = 4
        else:
          raise newException(
            DrawingbadgerError, "GLB unsupported index componentType " & $ctype)
        let iend = ioff + count * elemSz
        if iend > bin.len:
          raise newException(ImportError, "GLB indices buffer out of bounds")
        if count > MaxImportFaces * 3 + 3:
          raise newException(ImportError, "GLB exceeds max face budget (" & $MaxImportFaces & ")")
        for i in 0..<count:
          let o = ioff + i * elemSz
          let ix =
            case ctype
            of 5121'u64: int(bin[o])
            of 5123'u64: int(readU16Le(bin, o))
            of 5125'u64: int(readU32Le(bin, o))
            else: 0
          if ix >= localV.len:
            raise newException(ImportError, "GLB index exceeds POSITION count")
          localIndices.add(ix)
      else:
        for i in 0..<localV.len:
          localIndices.add(i)

      var ti = 0
      while ti + 2 < localIndices.len:
        if faceCount >= MaxImportFaces:
          raise newException(ImportError, "GLB exceeds max face budget (" & $MaxImportFaces & ")")
        let tri = [localV[localIndices[ti]], localV[localIndices[ti + 1]], localV[localIndices[ti + 2]]]
        if tri[0] != tri[1] and tri[1] != tri[2] and tri[2] != tri[0]:
          var ordered: array[3, int]
          var colOrd: array[3, int]
          if flipWinding:
            ordered = [tri[0], tri[2], tri[1]]
            colOrd = [localIndices[ti], localIndices[ti + 2], localIndices[ti + 1]]
          else:
            ordered = [tri[0], tri[1], tri[2]]
            colOrd = [localIndices[ti], localIndices[ti + 1], localIndices[ti + 2]]
          inc faceCount
          let fi = outp.addFace(@[ordered[0], ordered[1], ordered[2]], 0, some("imported"))
          if matSlot.isSome:
            outp.faces[fi].matId = matSlot.get
          if localColors.isSome:
            let cols = localColors.get
            outp.faces[fi].colors = @[cols[colOrd[0]], cols[colOrd[1]], cols[colOrd[2]]]
        ti += 3
    if separateParts:
      if outp.faces.len > 0:
        let fallback = "part_" & $(parts.len + 1)
        let base =
          if nameOpt.isSome and nameOpt.get.len > 0: nameOpt.get
          else: fallback
        var unique = base
        var suffix = 2
        while names.containsOrIncl(unique):
          unique = base & "_" & $suffix
          inc suffix
        dropUnusedDefaultSlot(outp)
        ensureOutwardWindingIfClosed(outp)
        parts.add((unique, outp))
        outp = newPolyMesh()
      else:
        outp = newPolyMesh()
      weld.clear()
      weldQuant = none(float)
      matMap.clear()
  if not separateParts and outp.faces.len > 0:
    dropUnusedDefaultSlot(outp)
    ensureOutwardWindingIfClosed(outp)
    parts.add(("", outp))
  if parts.len == 0:
    raise newException(
      DrawingbadgerError,
      if separateParts: "GLB contained no visual triangle meshes"
      else: "GLB contained no triangle meshes")
  parts

## Drop the reserved default material slot when every face has a real material.
proc dropUnusedDefaultSlot(outp: var PolyMesh) =
  if outp.materials.len > 0:
    var allReal = true
    for f in outp.faces:
      if f.matId == 0:
        allReal = false
        break
    if allReal:
      outp.materials.delete(0)
      for f in mitems(outp.faces):
        f.matId = f.matId - 1

## Import a glTF 2.0 binary `.glb` mesh from bytes.
proc readGlbBytesWithOpts*(bytes: openArray[byte], yupOverride: Option[bool]): PolyMesh =
  let res = readGlbGeometry(bytes, yupOverride, false)
  if res.len == 0:
    raise newException(ImportError, "GLB contained no triangle meshes")
  res[^1][1]

## Import a glTF 2.0 binary `.glb` mesh from bytes with auto Y-up detection.
proc readGlbBytes*(bytes: openArray[byte]): PolyMesh =
  readGlbBytesWithOpts(bytes, none(bool))

## Read the active glTF scene as named static geometry in world coordinates.
## Collision and lower-detail nodes are excluded from the CAD view.
proc readGlbParts*(bytes: openArray[byte], yupOverride: Option[bool]): seq[GlbPart] =
  readGlbGeometry(bytes, yupOverride, true)

## Load the active scene as named CAD parts from a binary glTF file.
proc readGlbPartsFile*(path: string, yup: Option[bool]): seq[GlbPart] =
  var bytes: seq[byte]
  try:
    let raw = readFile(path)
    bytes = newSeq[byte](raw.len)
    for i, ch in raw:
      bytes[i] = byte(ord(ch))
    if bytes.len > MaxImportBytes + 1:
      bytes.setLen(MaxImportBytes + 1)
  except IOError as e:
    raise newException(ImportError, "read " & path & ": " & e.msg)
  readGlbParts(bytes, yup)

## Import mesh bytes by format extension (`glb`, `obj`, `stl`) with optional
## `yup` override for `.glb`.
proc importMeshBytesWithOpts*(
    bytes: openArray[byte], ext: string, yup: Option[bool]): PolyMesh =
  case ext.strip(leading = true, trailing = false, chars = {'.'}).toLowerAscii()
  of "glb": readGlbBytesWithOpts(bytes, yup)
  of "obj": readObjBytes(bytes)
  of "stl": readStlBytes(bytes)
  else:
    raise newException(
      DrawingbadgerError,
      "unsupported import extension '." & ext & "' (supported: .glb, .obj, .stl)")

## Import mesh bytes by format extension (`glb`, `obj`, `stl`).
proc importMeshBytes*(bytes: openArray[byte], ext: string): PolyMesh =
  importMeshBytesWithOpts(bytes, ext, none(bool))

## Import mesh file from disk by extension with optional `yup` override.
proc importMeshWithOpts*(path: string, yup: Option[bool]): PolyMesh =
  let ext = path.splitFile.ext
  var bytes: seq[byte]
  try:
    let raw = readFile(path)
    bytes = newSeq[byte](raw.len)
    for i, ch in raw:
      bytes[i] = byte(ord(ch))
  except IOError as e:
    raise newException(ImportError, "read " & path & ": " & e.msg)
  importMeshBytesWithOpts(bytes, ext, yup)

## Import mesh file from disk by extension (`.glb`, `.obj`, `.stl`).
proc importMesh*(path: string): PolyMesh =
  importMeshWithOpts(path, none(bool))

## Convert named static geometry into the explicit boolean union of its solids.
## Verified multi-shell parts (including cavities) can be used as a single
## operand.
proc unionGlbParts*(parts: seq[GlbPart]): PolyMesh =
  const MaxOperands = 128
  var operands: seq[PolyMesh] = @[]
  for part in parts:
    let (name, m) = part
    case checkOverlappingComponents(m)
    of ocClear:
      operands.add(m)
    of ocUnverified:
      raise newException(ImportError, "cannot verify shells in '" & name & "'")
    of ocOverlap:
      let groups = connectedFaceGroups(m)
      if operands.len + groups.len > MaxOperands:
        raise newException(
          DrawingbadgerError, "solid conversion exceeds " & $MaxOperands & " operands")
      for group in groups:
        var shell = newPolyMesh()
        var indices: Table[int, int]
        for fi in group:
          let src = m.faces[fi]
          var ring: seq[int] = @[]
          for v in src.verts:
            if indices.hasKey(v):
              ring.add(indices[v])
            else:
              let nv = shell.addVert(m.verts[v])
              indices[v] = nv
              ring.add(nv)
          let sfi = shell.addFace(ring, src.opId, some("imported"))
          shell.faces[sfi].matId = src.matId
        if shell.signedVolume <= 0.0:
          raise newException(
            DrawingbadgerError, "cannot union inward or volume-less shell in '" & name & "'")
        shell.materials = m.materials
        operands.add(shell)
    if operands.len > MaxOperands:
      raise newException(
        DrawingbadgerError, "solid conversion exceeds " & $MaxOperands & " operands")
  for operand in operands:
    let inv = compute(operand)
    if not inv.watertight or not inv.consistentWinding or hasNegligibleVolume(inv):
      raise newException(
        DrawingbadgerError, "solid conversion requires closed, consistently wound operands")
  if operands.len == 0:
    raise newException(ImportError, "no visual solids to union")
  result = operands[0]
  for i in 1..<operands.len:
    result = booleanOp(result, operands[i], boUnion, none(string), 0)
