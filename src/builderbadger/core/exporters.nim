## Native exporters. Currently ported: binary glTF 2.0 (.glb), Wavefront
## (.obj), binary STL (.stl). 3MF, STEP, SVG, PNG and Blender bridge are
## pending with their source modules.
##
## Port of `drawingbadger-core/src/export.rs`.

import std/[algorithm, bitops, json, math, options, os, sets, strutils, tables]
import ./[boolean, errors, instancing, mesh, spatial, step_brep, units, vecmath]

# The Blender bridge spawns a subprocess; the JS backend has no osproc.
when not defined(js):
  import std/[osproc, streams, times]

## Accessor `min`/`max` component for the single-mesh writer, whose Rust
## counterpart formats `f32` with `Display` (`20`, `2.5`): integral values
## stay JSON integers (the provenance patch then preserves them).
func f32SingleJson(x: float32): JsonNode =
  let s = rustF32(x)
  if '.' notin s:
    try:
      return %parseInt(s)
    except ValueError:
      discard
  %parseFloat(s)

func f32TriSingleJson(v: array[3, float32]): JsonNode =
  result = newJArray()
  for x in v:
    result.add(f32SingleJson(x))

## Recursively rebuild a JSON value with object keys sorted, matching
## serde_json's default `BTreeMap` ordering (bytewise lexicographic).
func sortJsonKeys*(node: JsonNode): JsonNode =
  case node.kind
  of JObject:
    var keys: seq[string] = @[]
    for k, _ in node.fields:
      keys.add(k)
    keys.sort()
    result = newJObject()
    for k in keys:
      result.fields[k] = sortJsonKeys(node.fields[k])
  of JArray:
    result = newJArray()
    for elem in node.elems:
      result.elems.add(sortJsonKeys(elem))
  else:
    result = node

# ---------------------------------------------------------------------------
# Colour conversion
# ---------------------------------------------------------------------------

## Convert a single sRGB channel to linear light (IEC 61966-2-1).
func srgbToLinear*(c0: float32): float32 =
  let c = clamp(c0, 0.0'f32, 1.0'f32)
  if c <= 0.04045'f32:
    c / 12.92'f32
  else:
    pow((c + 0.055'f32) / 1.055'f32, 2.4'f32)

## Convert a single linear channel back to sRGB.
func linearToSrgb*(c0: float32): float32 =
  let c = clamp(c0, 0.0'f32, 1.0'f32)
  if c <= 0.0031308'f32:
    c * 12.92'f32
  else:
    1.055'f32 * pow(c, 1.0'f32 / 2.4'f32) - 0.055'f32

## Convert sRGB `[r, g, b, a]` (alpha stays linear) to linear.
func srgbRgbaToLinear*(rgba: array[4, float32]): array[4, float32] =
  [
    srgbToLinear(rgba[0]),
    srgbToLinear(rgba[1]),
    srgbToLinear(rgba[2]),
    clamp(rgba[3], 0.0'f32, 1.0'f32),
  ]

## Convert linear `[r, g, b, a]` to sRGB.
func linearRgbaToSrgb*(rgba: array[4, float32]): array[4, float32] =
  [
    linearToSrgb(rgba[0]),
    linearToSrgb(rgba[1]),
    linearToSrgb(rgba[2]),
    clamp(rgba[3], 0.0'f32, 1.0'f32),
  ]

# ---------------------------------------------------------------------------
# Endian helpers
# ---------------------------------------------------------------------------

proc addU16Le(buf: var seq[byte], v: uint16) =
  buf.add byte(v and 0xFF)
  buf.add byte((v shr 8) and 0xFF)

proc addU32Le(buf: var seq[byte], v: uint32) =
  buf.add byte(v and 0xFF)
  buf.add byte((v shr 8) and 0xFF)
  buf.add byte((v shr 16) and 0xFF)
  buf.add byte((v shr 24) and 0xFF)

proc addF32Le(buf: var seq[byte], v: float32) =
  buf.addU32Le(cast[uint32](v))

proc writeBytes(path: string, bytes: seq[byte]) =
  var f = open(path, fmWrite)
  try:
    if bytes.len > 0:
      discard f.writeBuffer(unsafeAddr bytes[0], bytes.len)
  finally:
    f.close()

proc toBytes(s: string): seq[byte] =
  result = newSeqOfCap[byte](s.len)
  for ch in s:
    result.add byte(ch)

# ---------------------------------------------------------------------------
# glTF materials
# ---------------------------------------------------------------------------

## Build a spec-compliant glTF 2.0 material JSON object from a `Material`.
proc buildGltfMaterial(mat: Material, usedExtensions: var HashSet[string]): JsonNode =
  let baseColor = srgbRgbaToLinear(mat.color)
  result = %*{
    "name": mat.name,
    "pbrMetallicRoughness": {
      "baseColorFactor": [
        float(baseColor[0]), float(baseColor[1]), float(baseColor[2]), float(baseColor[3]),
      ],
      "metallicFactor": float(clamp(mat.metallic, 0.0'f32, 1.0'f32)),
      "roughnessFactor": float(clamp(mat.roughness, 0.0'f32, 1.0'f32)),
    },
  }
  if mat.isAlphaBlended:
    result["alphaMode"] = %"BLEND"
  if mat.doubleSided:
    result["doubleSided"] = %true
  var matExts = newJObject()
  if mat.hasEmissive:
    let em = [
      srgbToLinear(mat.emissive[0]),
      srgbToLinear(mat.emissive[1]),
      srgbToLinear(mat.emissive[2]),
    ]
    result["emissiveFactor"] = %[float(em[0]), float(em[1]), float(em[2])]
    if abs(mat.emissiveStrength - 1.0'f32) > 1e-4'f32:
      usedExtensions.incl("KHR_materials_emissive_strength")
      matExts["KHR_materials_emissive_strength"] =
        %*{"emissiveStrength": float(max(mat.emissiveStrength, 0.0'f32))}
  let trans = clamp(mat.transmission, 0.0'f32, 1.0'f32)
  if trans > 1e-4'f32:
    usedExtensions.incl("KHR_materials_transmission")
    matExts["KHR_materials_transmission"] = %*{"transmissionFactor": float(trans)}
  let ior = clamp(mat.ior, 1.0'f32, 3.0'f32)
  if abs(ior - 1.5'f32) > 1e-4'f32:
    usedExtensions.incl("KHR_materials_ior")
    matExts["KHR_materials_ior"] = %*{"ior": float(ior)}
  if matExts.len > 0:
    result["extensions"] = matExts
  result = sortJsonKeys(result)

func gltfMaterialDedupKey(mat: Material): string =
  mat.name & ":" & $mat.color & ":" & $mat.metallic & ":" & $mat.roughness & ":" &
    $mat.emissive & ":" & $mat.emissiveStrength & ":" & $mat.transmission & ":" &
    $mat.ior & ":" & $mat.doubleSided

# ---------------------------------------------------------------------------
# GLB packing
# ---------------------------------------------------------------------------

## Deterministic triplanar box UV coordinates for vertex `p` on a face with normal `n`.
func triplanarUv(p, n: Vec3): array[2, float32] =
  let ax = abs(n.x)
  let ay = abs(n.y)
  let az = abs(n.z)
  if az >= ax and az >= ay:
    [float32(p.x), float32(p.y)]
  elif ax >= ay:
    [float32(p.y), float32(p.z)]
  else:
    [float32(p.x), float32(p.z)]

func normalizeF32Unit(n, fallback: array[3, float32], yup: bool): array[3, float32] =
  if not n[0].isNaN and not n[1].isNaN and not n[2].isNaN and
      n[0] != Inf and n[1] != Inf and n[2] != Inf and
      n[0] != NegInf and n[1] != NegInf and n[2] != NegInf:
    let l2 = float(n[0]) * float(n[0]) + float(n[1]) * float(n[1]) + float(n[2]) * float(n[2])
    if l2 > 1e-12:
      let inv = 1.0 / sqrt(l2)
      return [
        float32(float(n[0]) * inv),
        float32(float(n[1]) * inv),
        float32(float(n[2]) * inv),
      ]
  if not fallback[0].isNaN and not fallback[1].isNaN and not fallback[2].isNaN and
      fallback[0] != Inf and fallback[1] != Inf and fallback[2] != Inf and
      fallback[0] != NegInf and fallback[1] != NegInf and fallback[2] != NegInf:
    let l2 = float(fallback[0]) * float(fallback[0]) +
      float(fallback[1]) * float(fallback[1]) + float(fallback[2]) * float(fallback[2])
    if l2 > 1e-12:
      let inv = 1.0 / sqrt(l2)
      return [
        float32(float(fallback[0]) * inv),
        float32(float(fallback[1]) * inv),
        float32(float(fallback[2]) * inv),
      ]
  if yup: [0.0'f32, 1.0'f32, 0.0'f32] else: [0.0'f32, 0.0'f32, 1.0'f32]

type
  PackedGlbPrim* = object
    gid*: int
    positions*: seq[array[3, float32]]
    normals*: seq[array[3, float32]]
    uvs*: seq[array[2, float32]]
    colors*: seq[array[4, uint16]]
    indices*: seq[uint32]
    bmin*: array[3, float32]
    bmax*: array[3, float32]

  WeldKey = tuple
    p: array[3, int64]
    n: array[3, int64]
    uv: array[2, uint32]
    col: array[4, uint16]

  GroupBuilder = object
    positions: seq[array[3, float32]]
    normals: seq[array[3, float32]]
    uvs: seq[array[2, float32]]
    colors: seq[array[4, uint16]]
    indices: seq[uint32]
    bmin: array[3, float32]
    bmax: array[3, float32]
    keys: seq[WeldKey]
    slots: seq[uint32]
    mask: int

func hashWeldKey(k: WeldKey): uint64 =
  var h = uint64(k.p[0]) * 0x9E37_79B9_7F4A_7C15'u64 xor
    rotateLeftBits(uint64(k.p[1]), 17) * 0xBF58_476D_1CE4_E5B9'u64 xor
    rotateLeftBits(uint64(k.p[2]), 34) * 0x94D0_49BB_1331_11EB'u64
  h = h xor (uint64(k.n[0]) * 0xD6E8_FEB8_6659_FD93'u64 xor
    rotateLeftBits(uint64(k.n[1]), 23) * 0xA076_1D64_78BD_642F'u64 xor
    rotateLeftBits(uint64(k.n[2]), 41) * 0xE703_7ED1_A0B4_28DB'u64)
  h = h xor ((uint64(k.uv[0]) or (uint64(k.uv[1]) shl 32)) * 0x8EBC_6AF0_9C88_C6E3'u64)
  let col64 = uint64(k.col[0]) or (uint64(k.col[1]) shl 16) or
    (uint64(k.col[2]) shl 32) or (uint64(k.col[3]) shl 48)
  h = h xor (col64 * 0x5899_65CC_7537_4CC3'u64)
  h xor (h shr 32)

func nextPow2(x: int): int =
  var v = 1
  while v < x:
    v = v shl 1
  max(v, 64)

func withFaceHint(nf: int, hasUvs, hasCols: bool): GroupBuilder =
  let vEst = nf * 4
  let cap = nextPow2(vEst * 2)
  result = GroupBuilder(
    positions: newSeqOfCap[array[3, float32]](vEst),
    normals: newSeqOfCap[array[3, float32]](vEst),
    indices: newSeqOfCap[uint32](nf * 6),
    bmin: [Inf.float32, Inf.float32, Inf.float32],
    bmax: [NegInf.float32, NegInf.float32, NegInf.float32],
    keys: newSeqOfCap[WeldKey](vEst),
    slots: newSeq[uint32](cap),
    mask: cap - 1,
  )
  for s in mitems(result.slots):
    s = high(uint32)
  if hasUvs:
    result.uvs = newSeqOfCap[array[2, float32]](vEst)
  if hasCols:
    result.colors = newSeqOfCap[array[4, uint16]](vEst)

proc growTable(g: var GroupBuilder) =
  let newCap = max(g.slots.len * 2, 64)
  let newMask = newCap - 1
  var newSlots = newSeq[uint32](newCap)
  for s in mitems(newSlots):
    s = high(uint32)
  for id, key in g.keys:
    var pos = int(hashWeldKey(key) and uint64(newMask))
    while newSlots[pos] != high(uint32):
      pos = (pos + 1) and newMask
    newSlots[pos] = uint32(id)
  g.slots = newSlots
  g.mask = newMask

## Build per-material-group compacted, welded triangle primitives with
## unit-length normals. Positions are scaled to glTF metres.
proc packGlbPrimitives(mesh: PolyMesh, yup: bool, scale: float): seq[PackedGlbPrim] =
  let posQuant = 1e6 / clamp(scale, 1e-12, 1.0)
  let conv = proc(p: Vec3): array[3, float32] =
    if yup:
      [float32(p.x), float32(p.z), float32(-p.y)]
    else:
      p.toF32Array()

  let hasMats = mesh.materials.len > 0
  let numGroups = if hasMats: mesh.materials.len else: 1
  var groupHasUvs = newSeq[bool](numGroups)
  var groupHasColors = newSeq[bool](numGroups)
  var groupFaceCounts = newSeq[int](numGroups)
  for f in mesh.faces:
    let gid =
      if hasMats: min(int(f.matId), numGroups - 1)
      else: 0
    inc groupFaceCounts[gid]
    if f.uvs.len > 0 and f.uvs.len == f.verts.len:
      groupHasUvs[gid] = true
    if f.colors.len > 0 and f.colors.len == f.verts.len:
      groupHasColors[gid] = true
  let (cornerNormalsFlat, cornerOffsets) = mesh.computeCornerNormalsFlat()

  var groups: seq[GroupBuilder] = newSeqOfCap[GroupBuilder](numGroups)
  for gid in 0..<numGroups:
    groups.add(withFaceHint(groupFaceCounts[gid], groupHasUvs[gid], groupHasColors[gid]))

  for fi, f in mesh.faces:
    let rawN = mesh.faceNormal(fi)
    let gid =
      if hasMats: min(int(f.matId), numGroups - 1)
      else: 0
    let emitGroupUvs = groupHasUvs[gid]
    let emitGroupColors = groupHasColors[gid]
    let hasFaceUvs = f.uvs.len == f.verts.len
    let hasFaceColors = f.colors.len == f.verts.len

    for tri in mesh.triangulateFaceCorners(fi):
      let va = mesh.verts[f.verts[tri[0]]]
      let vb = mesh.verts[f.verts[tri[1]]]
      let vc = mesh.verts[f.verts[tri[2]]]
      let triN = (vb - va).cross(vc - va).normalized()
      let fallbackN =
        if triN.lenSq() > 1e-18: conv(triN)
        else: conv(rawN)
      let projN =
        if rawN.lenSq() > 1e-18: rawN
        elif triN.lenSq() > 1e-18: triN
        else: cornerNormalsFlat[cornerOffsets[fi] + tri[0]]

      var triIdx: array[3, uint32]
      for slot, ci in [tri[0], tri[1], tri[2]]:
        let vi = f.verts[ci]
        let v = mesh.verts[vi] * scale
        let p = conv(v)
        let n = normalizeF32Unit(conv(cornerNormalsFlat[cornerOffsets[fi] + ci]), fallbackN, yup)
        var uvOpt: Option[array[2, float32]] = none(array[2, float32])
        if emitGroupUvs:
          var uv: array[2, float32]
          if hasFaceUvs:
            let u = f.uvs[ci]
            uv = [
              if not u[0].isNaN and u[0] != Inf and u[0] != NegInf: u[0] else: 0.0'f32,
              if not u[1].isNaN and u[1] != Inf and u[1] != NegInf: u[1] else: 0.0'f32,
            ]
          else:
            uv = triplanarUv(v, projN)
          # glTF's V axis points down; Drawingbadger's unwrap is V-up.
          uvOpt = some([uv[0], 1.0'f32 - uv[1]])
        var colOpt: Option[array[4, uint16]] = none(array[4, uint16])
        if emitGroupColors:
          var rgba: array[4, float32]
          if hasFaceColors:
            let c = f.colors[ci]
            rgba = srgbRgbaToLinear([
              if not c[0].isNaN and c[0] != Inf and c[0] != NegInf: c[0] else: 1.0'f32,
              if not c[1].isNaN and c[1] != Inf and c[1] != NegInf: c[1] else: 1.0'f32,
              if not c[2].isNaN and c[2] != Inf and c[2] != NegInf: c[2] else: 1.0'f32,
              if not c[3].isNaN and c[3] != Inf and c[3] != NegInf: c[3] else: 1.0'f32,
            ])
          else:
            rgba = [1.0'f32, 1.0'f32, 1.0'f32, 1.0'f32]
          let q = proc(x: float32): uint16 =
            uint16(round(clamp(x, 0.0'f32, 1.0'f32) * 65535.0'f32))
          colOpt = some([q(rgba[0]), q(rgba[1]), q(rgba[2]), q(rgba[3])])
        let uvBits = proc(x: float32): uint32 =
          if x == 0.0'f32: 0'u32 else: cast[uint32](x)
        let uvKey: array[2, uint32] =
          if uvOpt.isSome: [uvBits(uvOpt.get[0]), uvBits(uvOpt.get[1])]
          else: [0'u32, 0'u32]
        let colKey: array[4, uint16] =
          if colOpt.isSome: colOpt.get
          else: [0'u16, 0'u16, 0'u16, 0'u16]
        let key: WeldKey = (
          p: [
            int64(round(float(p[0]) * posQuant)),
            int64(round(float(p[1]) * posQuant)),
            int64(round(float(p[2]) * posQuant)),
          ],
          n: [
            int64(round(float(n[0]) * 1e4)),
            int64(round(float(n[1]) * 1e4)),
            int64(round(float(n[2]) * 1e4)),
          ],
          uv: uvKey,
          col: colKey,
        )
        if (groups[gid].keys.len + 1) * 2 > groups[gid].slots.len:
          groups[gid].growTable()
        var pos = int(hashWeldKey(key) and uint64(groups[gid].mask))
        var idx: uint32
        while true:
          let entry = groups[gid].slots[pos]
          if entry == high(uint32):
            let id = uint32(groups[gid].positions.len)
            groups[gid].slots[pos] = id
            groups[gid].keys.add(key)
            for k in 0..<3:
              groups[gid].bmin[k] = min(groups[gid].bmin[k], p[k])
              groups[gid].bmax[k] = max(groups[gid].bmax[k], p[k])
            groups[gid].positions.add(p)
            groups[gid].normals.add(n)
            if uvOpt.isSome:
              groups[gid].uvs.add(uvOpt.get)
            if colOpt.isSome:
              groups[gid].colors.add(colOpt.get)
            idx = id
            break
          if groups[gid].keys[int(entry)] == key:
            idx = entry
            break
          pos = (pos + 1) and groups[gid].mask
        triIdx[slot] = idx
      if triIdx[0] != triIdx[1] and triIdx[1] != triIdx[2] and triIdx[2] != triIdx[0]:
        groups[gid].indices.add triIdx

  for gid, g in groups:
    if g.indices.len > 0 and g.positions.len > 0:
      result.add(PackedGlbPrim(
        gid: gid,
        positions: g.positions,
        normals: g.normals,
        uvs: g.uvs,
        colors: g.colors,
        indices: g.indices,
        bmin: g.bmin,
        bmax: g.bmax,
      ))

# ---------------------------------------------------------------------------
# GLB serialization
# ---------------------------------------------------------------------------

proc writeNamedGlbBytes*(mesh: PolyMesh, yup: bool, unit: Unit, name: string): seq[byte] =
  let hasMats = mesh.materials.len > 0
  let prims = packGlbPrimitives(mesh, yup, unit.metersPerUnit())
  if prims.len == 0:
    raise newException(ExportError, "cannot export empty mesh to GLB")

  var bin: seq[byte]
  var bviews = newJArray()
  var accs = newJArray()
  var primsJson = newJArray()
  var bvIdx = 0
  var accIdx = 0

  for k, p in prims:
    while (bin.len and 3) != 0:
      bin.add 0'u8
    let posOff = bin.len
    for v in p.positions:
      bin.addF32Le(v[0])
      bin.addF32Le(v[1])
      bin.addF32Le(v[2])
    let posBlen = p.positions.len * 12

    let nrmOff = bin.len
    for n in p.normals:
      bin.addF32Le(n[0])
      bin.addF32Le(n[1])
      bin.addF32Le(n[2])
    let nrmBlen = p.normals.len * 12

    var uvSlice: Option[(int, int)] = none((int, int))
    if p.uvs.len > 0:
      let uvOff = bin.len
      for uv in p.uvs:
        bin.addF32Le(uv[0])
        bin.addF32Le(uv[1])
      uvSlice = some((uvOff, p.uvs.len * 8))

    var colSlice: Option[(int, int)] = none((int, int))
    if p.colors.len > 0:
      let colOff = bin.len
      for col in p.colors:
        for ch in col:
          bin.addU16Le(ch)
      colSlice = some((colOff, p.colors.len * 8))

    let idxOff = bin.len
    let useU16 = p.positions.len < int(high(uint16))
    var idxCtype: uint32
    var idxBlen: int
    if useU16:
      for ix in p.indices:
        bin.addU16Le(uint16(ix))
      idxCtype = 5123'u32
      idxBlen = p.indices.len * 2
    else:
      for ix in p.indices:
        bin.addU32Le(ix)
      idxCtype = 5125'u32
      idxBlen = p.indices.len * 4
    while (bin.len and 3) != 0:
      bin.add 0'u8

    let posBv = bvIdx
    let posAcc = accIdx
    let nrmBv = bvIdx + 1
    let nrmAcc = accIdx + 1
    bvIdx += 2
    accIdx += 2

    bviews.add %*{
      "buffer": 0, "byteOffset": posOff, "byteLength": posBlen, "target": 34962,
    }
    bviews.add %*{
      "buffer": 0, "byteOffset": nrmOff, "byteLength": nrmBlen, "target": 34962,
    }
    accs.add %*{
      "bufferView": posBv,
      "componentType": 5126,
      "count": p.positions.len,
      "type": "VEC3",
      "min": f32TriSingleJson(p.bmin),
      "max": f32TriSingleJson(p.bmax),
    }
    accs.add %*{
      "bufferView": nrmBv, "componentType": 5126, "count": p.normals.len, "type": "VEC3",
    }

    var uvAcc: Option[int] = none(int)
    if uvSlice.isSome:
      let uvBv = bvIdx
      let acc = accIdx
      inc bvIdx
      inc accIdx
      bviews.add %*{
        "buffer": 0, "byteOffset": uvSlice.get[0], "byteLength": uvSlice.get[1],
        "target": 34962,
      }
      accs.add %*{
        "bufferView": uvBv, "componentType": 5126, "count": p.uvs.len, "type": "VEC2",
      }
      uvAcc = some(acc)

    var colAcc: Option[int] = none(int)
    if colSlice.isSome:
      let colBv = bvIdx
      let acc = accIdx
      inc bvIdx
      inc accIdx
      bviews.add %*{
        "buffer": 0, "byteOffset": colSlice.get[0], "byteLength": colSlice.get[1],
        "target": 34962,
      }
      accs.add %*{
        "bufferView": colBv, "componentType": 5123, "normalized": true,
        "count": p.colors.len, "type": "VEC4",
      }
      colAcc = some(acc)

    let idxBv = bvIdx
    let idxAcc = accIdx
    inc bvIdx
    inc accIdx
    bviews.add %*{
      "buffer": 0, "byteOffset": idxOff, "byteLength": idxBlen, "target": 34963,
    }
    accs.add %*{
      "bufferView": idxBv, "componentType": idxCtype, "count": p.indices.len,
      "type": "SCALAR",
    }

    var attrs = %*{"POSITION": posAcc, "NORMAL": nrmAcc}
    if uvAcc.isSome:
      attrs["TEXCOORD_0"] = %uvAcc.get
    if colAcc.isSome:
      attrs["COLOR_0"] = %colAcc.get
    if hasMats:
      primsJson.add %*{
        "attributes": attrs, "indices": idxAcc, "material": p.gid, "mode": 4,
      }
    else:
      primsJson.add %*{"attributes": attrs, "indices": idxAcc, "mode": 4}

  var usedExtensions: HashSet[string]
  var root = %*{
    "asset": {
      "version": "2.0",
      "generator": "drawingbadger-core 0.1.0",
      "extras": {"drawingbadger_yup": yup},
    },
    "scene": 0,
    "scenes": [{"nodes": [0]}],
    "nodes": [{"mesh": 0, "name": name}],
    "meshes": [{"name": name, "primitives": primsJson}],
  }
  if hasMats:
    var mats = newJArray()
    var seen = initHashSet[string]()
    for mat in mesh.materials:
      let key = gltfMaterialDedupKey(mat)
      if seen.contains(key):
        continue
      seen.incl(key)
      mats.add buildGltfMaterial(mat, usedExtensions)
    root["materials"] = mats
  if usedExtensions.len > 0:
    var exts = newJArray()
    var sorted: seq[string] = @[]
    for e in usedExtensions:
      sorted.add e
    sorted.sort()
    for e in sorted:
      exts.add %e
    root["extensionsUsed"] = exts
  root["buffers"] = %*{"byteLength": bin.len} # placeholder replaced below
  root["buffers"] = %[%*{"byteLength": bin.len}]
  root["bufferViews"] = bviews
  root["accessors"] = accs

  var jsonBytes = toBytes($root)
  while jsonBytes.len mod 4 != 0:
    jsonBytes.add byte(' ')

  let totalLen = 12 + 8 + jsonBytes.len + 8 + bin.len
  result = newSeqOfCap[byte](totalLen)
  result.addU32Le(0x46546C67'u32) # "glTF"
  result.addU32Le(2'u32)
  result.addU32Le(uint32(totalLen))
  result.addU32Le(uint32(jsonBytes.len))
  result.addU32Le(0x4E4F534A'u32) # "JSON"
  result.add jsonBytes
  result.addU32Le(uint32(bin.len))
  result.addU32Le(0x004E4942'u32) # "BIN\0"
  result.add bin

## Serialize a mesh to GLB bytes, treating model coordinates as metres.
proc writeGlbBytes*(mesh: PolyMesh, yup: bool): seq[byte] =
  writeNamedGlbBytes(mesh, yup, Unit.Meter, "drawingbadger_mesh")

## Serialize a mesh to GLB bytes, scaling positions from `unit` to metres.
proc writeGlbBytesWithUnit*(mesh: PolyMesh, yup: bool, unit: Unit): seq[byte] =
  writeNamedGlbBytes(mesh, yup, unit, "drawingbadger_mesh")

proc writeGlb*(mesh: PolyMesh, path: string, yup: bool) =
  writeBytes(path, writeGlbBytes(mesh, yup))

proc writeGlbWithUnit*(mesh: PolyMesh, path: string, yup: bool, unit: Unit) =
  writeBytes(path, writeGlbBytesWithUnit(mesh, yup, unit))

# ---------------------------------------------------------------------------
# OBJ
# ---------------------------------------------------------------------------

proc writeObjBytes*(mesh: PolyMesh): seq[byte] =
  var s = "# Exported by drawingbadger-core 0.1.0\n"
  for v in mesh.verts:
    s.add "v " & formatFloat(v.x, ffDecimal, 6) & " " &
      formatFloat(v.y, ffDecimal, 6) & " " & formatFloat(v.z, ffDecimal, 6) & "\n"
  for face in mesh.faces:
    s.add "f"
    for vi in face.verts:
      s.add " " & $(vi + 1)
    s.add "\n"
  toBytes(s)

proc writeObj*(mesh: PolyMesh, path: string) =
  writeBytes(path, writeObjBytes(mesh))

# ---------------------------------------------------------------------------
# STL
# ---------------------------------------------------------------------------

proc writeStlBinaryBytes*(mesh: PolyMesh): seq[byte] =
  type StlTri = (array[3, float32], array[3, float32], array[3, float32], array[3, float32])
  var tris: seq[StlTri] = @[]
  for fi in 0..<mesh.faces.len:
    let n = mesh.faceNormal(fi).toF32Array()
    for tri in mesh.triangulateFace(fi):
      tris.add((
        n,
        mesh.verts[tri[0]].toF32Array(),
        mesh.verts[tri[1]].toF32Array(),
        mesh.verts[tri[2]].toF32Array(),
      ))
  result = newSeqOfCap[byte](84 + tris.len * 50)
  var header = newSeq[byte](80)
  let msg = "drawingbadger-core 0.1.0 binary STL"
  for i, ch in msg:
    header[i] = byte(ch)
  result.add header
  result.addU32Le(uint32(tris.len))
  for tri in tris:
    for v in [tri[0], tri[1], tri[2], tri[3]]:
      for x in v:
        result.addF32Le(x)
    result.addU16Le(0'u16)

proc writeStlBinary*(mesh: PolyMesh, path: string) =
  writeBytes(path, writeStlBinaryBytes(mesh))

# ---------------------------------------------------------------------------
# Dispatch
# ---------------------------------------------------------------------------

proc exportMeshBytes*(mesh: PolyMesh, ext: string): seq[byte] =
  case ext.toLowerAscii()
  of "glb": writeGlbBytes(mesh, true)
  of "obj": writeObjBytes(mesh)
  of "stl": writeStlBinaryBytes(mesh)
  else:
    raise newException(ExportError, "unsupported export format: " & ext)

proc exportMesh*(mesh: PolyMesh, path: string) =
  let ext = splitFile(path).ext[1..^1]
  writeBytes(path, exportMeshBytes(mesh, ext))

# ---------------------------------------------------------------------------
# Multi-object scene OBJ
# ---------------------------------------------------------------------------

## Serialize a named multi-object scene to Wavefront OBJ bytes.
proc writeSceneObjBytes*(parts: seq[(string, PolyMesh)]): seq[byte] =
  if parts.len == 0:
    raise newException(ExportError, "cannot export empty scene to OBJ")
  var totalV = 0
  var totalF = 0
  for (_, m) in parts:
    totalV += m.verts.len
    totalF += m.faces.len
  if totalV == 0 or totalF == 0:
    raise newException(ExportError, "scene had no non-empty meshes to export")
  var s = "# Exported by drawingbadger-core 0.1.0 (multi-object scene)\n"
  var vOffset = 0
  for (name, m) in parts:
    if m.verts.len == 0 or m.faces.len == 0:
      continue
    var cleanName = ""
    for ch in name:
      if ch in Whitespace: cleanName.add '_'
      else: cleanName.add ch
    s.add "o " & (if cleanName.len == 0: "part" else: cleanName) & "\n"
    for v in m.verts:
      s.add "v " & formatFloat(v.x, ffDecimal, 6) & " " &
        formatFloat(v.y, ffDecimal, 6) & " " & formatFloat(v.z, ffDecimal, 6) & "\n"
    for face in m.faces:
      s.add "f"
      for vi in face.verts:
        s.add " " & $(vOffset + vi + 1)
      s.add "\n"
    vOffset += m.verts.len
  toBytes(s)

# ---------------------------------------------------------------------------
# 3MF (OPC ZIP + XML)
# ---------------------------------------------------------------------------

func xmlEscapeAttr(s: string): string =
  for ch in s:
    case ch
    of '&': result.add "&amp;"
    of '<': result.add "&lt;"
    of '>': result.add "&gt;"
    of '"': result.add "&quot;"
    of '\'': result.add "&apos;"
    else:
      if ord(ch) < 0x20: result.add ' '
      else: result.add ch

func zipCrc32(data: openArray[byte]): uint32 =
  var crc = 0xFFFF_FFFF'u32
  for b in data:
    crc = crc xor uint32(b)
    for _ in 0..<8:
      let mask = uint32(0) - (crc and 1)
      crc = (crc shr 1) xor (0xEDB8_8320'u32 and mask)
  not crc

proc addU16LeRaw(buf: var seq[byte], v: uint16) =
  buf.add byte(v and 0xFF)
  buf.add byte((v shr 8) and 0xFF)

proc addU32LeRaw(buf: var seq[byte], v: uint32) =
  buf.add byte(v and 0xFF)
  buf.add byte((v shr 8) and 0xFF)
  buf.add byte((v shr 16) and 0xFF)
  buf.add byte((v shr 24) and 0xFF)

proc package3mfZip(model: string): seq[byte] =
  let contentTypes = """<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>"""
  let rels = """<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>"""
  var files: seq[(string, seq[byte])] = @[
    ("[Content_Types].xml", toBytes(contentTypes)),
    ("_rels/.rels", toBytes(rels)),
    ("3D/3dmodel.model", toBytes(model)),
  ]

  var zip: seq[byte] = @[]
  var central: seq[byte] = @[]
  for (name, data) in files:
    let off = uint32(zip.len)
    let crc = zipCrc32(data)
    let len = uint32(data.len)
    let nb = toBytes(name)
    zip.addU32LeRaw(0x0403_4B50'u32)
    zip.addU16LeRaw(20'u16)
    zip.addU16LeRaw(0'u16)
    zip.addU16LeRaw(0'u16)
    zip.addU16LeRaw(0'u16)
    zip.addU16LeRaw(0'u16)
    zip.addU32LeRaw(crc)
    zip.addU32LeRaw(len)
    zip.addU32LeRaw(len)
    zip.addU16LeRaw(uint16(nb.len))
    zip.addU16LeRaw(0'u16)
    zip.add(nb)
    zip.add(data)

    central.addU32LeRaw(0x0201_4B50'u32)
    central.addU16LeRaw(20'u16)
    central.addU16LeRaw(20'u16)
    central.addU16LeRaw(0'u16)
    central.addU16LeRaw(0'u16)
    central.addU16LeRaw(0'u16)
    central.addU16LeRaw(0'u16)
    central.addU32LeRaw(crc)
    central.addU32LeRaw(len)
    central.addU32LeRaw(len)
    central.addU16LeRaw(uint16(nb.len))
    central.addU16LeRaw(0'u16)
    central.addU16LeRaw(0'u16)
    central.addU16LeRaw(0'u16)
    central.addU16LeRaw(0'u16)
    central.addU32LeRaw(0'u32)
    central.addU32LeRaw(off)
    central.add(nb)
  let cdOff = uint32(zip.len)
  let cdLen = uint32(central.len)
  zip.add(central)
  zip.addU32LeRaw(0x0605_4B50'u32)
  zip.addU16LeRaw(0'u16)
  zip.addU16LeRaw(0'u16)
  zip.addU16LeRaw(uint16(files.len))
  zip.addU16LeRaw(uint16(files.len))
  zip.addU32LeRaw(cdLen)
  zip.addU32LeRaw(cdOff)
  zip.addU16LeRaw(0'u16)
  zip

func formatVertex(v: Vec3): string =
  "<vertex x=\"" & formatFloat(v.x, ffDecimal, 6) & "\" y=\"" &
    formatFloat(v.y, ffDecimal, 6) & "\" z=\"" &
    formatFloat(v.z, ffDecimal, 6) & "\"/>"

proc write3mfBytesWithUnit*(m: PolyMesh, unit: Unit): seq[byte]

## Export a PolyMesh to 3MF bytes (OPC ZIP + XML), declaring metres.
proc write3mfBytes*(m: PolyMesh): seq[byte] =
  write3mfBytesWithUnit(m, Unit.Meter)

## Export a PolyMesh to 3MF bytes with `model/@unit` declaring `unit`.
proc write3mfBytesWithUnit*(m: PolyMesh, unit: Unit): seq[byte] =
  if m.faces.len == 0 or m.verts.len == 0:
    raise newException(ExportError, "cannot export empty mesh to 3MF")
  var model = "<?xml version=\"1.0\" encoding=\"UTF-8\"?><model unit=\"" & unit.threemfName &
    "\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources><object id=\"1\" type=\"model\"><mesh><vertices>"
  for v in m.verts:
    model.add formatVertex(v)
  model.add "</vertices><triangles>"
  for fi in 0..<m.faces.len:
    for tri in m.triangulateFace(fi):
      model.add "<triangle v1=\"" & $tri[0] & "\" v2=\"" & $tri[1] & "\" v3=\"" &
        $tri[2] & "\"/>"
  model.add """</triangles></mesh></object></resources><build><item objectid="1"/></build></model>"""
  package3mfZip(model)

## Export a multi-object named scene to 3MF bytes with named `<object>` entries.
proc writeScene3mfBytesWithUnit*(parts: seq[(string, PolyMesh)], unit: Unit): seq[byte] =
  var nonEmpty: seq[(string, PolyMesh)] = @[]
  for part in parts:
    if part[1].verts.len > 0 and part[1].faces.len > 0:
      nonEmpty.add(part)
  if nonEmpty.len == 0:
    raise newException(ExportError, "cannot export empty scene to 3MF")
  var model = "<?xml version=\"1.0\" encoding=\"UTF-8\"?><model unit=\"" & unit.threemfName &
    "\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources>"
  var ids: seq[int] = @[]
  for idx, part in nonEmpty:
    let (name, mm) = part
    let oid = idx + 1
    ids.add(oid)
    model.add "<object id=\"" & $oid & "\" name=\"" & xmlEscapeAttr(name) &
      "\" type=\"model\"><mesh><vertices>"
    for v in mm.verts:
      model.add formatVertex(v)
    model.add "</vertices><triangles>"
    for fi in 0..<mm.faces.len:
      for tri in mm.triangulateFace(fi):
        model.add "<triangle v1=\"" & $tri[0] & "\" v2=\"" & $tri[1] & "\" v3=\"" &
          $tri[2] & "\"/>"
    model.add "</triangles></mesh></object>"
  model.add "</resources><build>"
  for oid in ids:
    model.add "<item objectid=\"" & $oid & "\"/>"
  model.add "</build></model>"
  package3mfZip(model)

## Export a PolyMesh to a 3MF file (metres).
proc write3mf*(m: PolyMesh, path: string) =
  writeBytes(path, write3mfBytes(m))

## Export a PolyMesh to a 3MF file declaring `unit`.
proc write3mfWithUnit*(m: PolyMesh, path: string, unit: Unit) =
  writeBytes(path, write3mfBytesWithUnit(m, unit))

# ---------------------------------------------------------------------------
# Scene GLB
# ---------------------------------------------------------------------------

func sortedKeys[K, V](t: Table[K, V]): seq[K] =
  for k in t.keys:
    result.add(k)
  result.sort()

func sortOptionStr(a, b: Option[string]): int =
  if a.isNone and b.isNone: 0
  elif a.isNone: -1
  elif b.isNone: 1
  else: cmp(a.get, b.get)

## Hierarchical multi-node glTF 2.0 export with O(V) deduplication, nested
## slash-path group nodes, and the quantized packaging policy.
proc writeSceneGlbBytesWithOptions*(
    nodes: seq[SceneExportNode],
    unit: Unit,
    opts: GlbSceneOptions,
): seq[byte] =
  let k = unit.metersPerUnit()
  if nodes.len == 0:
    raise newException(ExportError, "cannot export empty scene to GLB")

  var prototypes: seq[ref PolyMesh] = @[]
  var instances: seq[DedupInstance] = @[]
  if opts.deduplicate:
    let dedup = deduplicateSceneNodes(nodes)
    prototypes = dedup.prototypes
    instances = dedup.instances
  else:
    var ptrMap: Table[uint, int]
    for n in nodes:
      if n.mesh[].faces.len == 0 or n.mesh[].verts.len == 0:
        continue
      let pkey = meshRefKey(n.mesh)
      var protoIdx: int
      if ptrMap.hasKey(pkey):
        protoIdx = ptrMap[pkey]
      else:
        protoIdx = prototypes.len
        prototypes.add(n.mesh)
        ptrMap[pkey] = protoIdx
      instances.add(DedupInstance(
        name: n.name, group: n.group, protoIdx: protoIdx, trs: n.trs))

  if prototypes.len == 0 or instances.len == 0:
    raise newException(ExportError, "scene had no non-empty meshes to export")

  var bin: seq[byte]
  var bviews = newJArray()
  var accessors = newJArray()
  var gltfMaterials = newJArray()
  var matDedup: Table[string, int]
  var usedExtensions: HashSet[string]
  var gltfMeshes = newJArray()
  var protoToGltfMesh = newSeq[Option[int]](prototypes.len)

  var protoClusters = newSeq[seq[int]](prototypes.len)
  for ii, inst in instances:
    protoClusters[inst.protoIdx].add(ii)

  for pi, arcMesh in prototypes:
    let mesh = arcMesh[]
    let hasMats = mesh.materials.len > 0
    let packed = packGlbPrimitives(mesh, opts.yup, k)
    if packed.len == 0:
      continue

    var prims: seq[JsonNode] = @[]
    for p in packed:
      while (bin.len and 3) != 0:
        bin.add 0'u8
      let posOff = bin.len
      for v in p.positions:
        bin.addF32Le(v[0])
        bin.addF32Le(v[1])
        bin.addF32Le(v[2])
      let posBv = bviews.len
      bviews.add %*{
        "buffer": 0, "byteOffset": posOff, "byteLength": p.positions.len * 12,
        "target": 34962,
      }
      let posAcc = accessors.len
      accessors.add %*{
        "bufferView": posBv, "componentType": 5126, "count": p.positions.len,
        "type": "VEC3",
        "min": [float(p.bmin[0]), float(p.bmin[1]), float(p.bmin[2])],
        "max": [float(p.bmax[0]), float(p.bmax[1]), float(p.bmax[2])],
      }

      let nrmOff = bin.len
      for n in p.normals:
        bin.addF32Le(n[0])
        bin.addF32Le(n[1])
        bin.addF32Le(n[2])
      let nrmBv = bviews.len
      bviews.add %*{
        "buffer": 0, "byteOffset": nrmOff, "byteLength": p.normals.len * 12,
        "target": 34962,
      }
      let nrmAcc = accessors.len
      accessors.add %*{
        "bufferView": nrmBv, "componentType": 5126, "count": p.normals.len,
        "type": "VEC3",
      }

      var attrs = %*{"POSITION": posAcc, "NORMAL": nrmAcc}
      if p.uvs.len > 0:
        let uvOff = bin.len
        for uv in p.uvs:
          bin.addF32Le(uv[0])
          bin.addF32Le(uv[1])
        let uvBv = bviews.len
        bviews.add %*{
          "buffer": 0, "byteOffset": uvOff, "byteLength": p.uvs.len * 8,
          "target": 34962,
        }
        let uvAcc = accessors.len
        accessors.add %*{
          "bufferView": uvBv, "componentType": 5126, "count": p.uvs.len,
          "type": "VEC2",
        }
        attrs["TEXCOORD_0"] = %uvAcc
      if p.colors.len > 0:
        let colOff = bin.len
        for col in p.colors:
          for ch in col:
            bin.addU16Le(ch)
        let colBv = bviews.len
        bviews.add %*{
          "buffer": 0, "byteOffset": colOff, "byteLength": p.colors.len * 8,
          "target": 34962,
        }
        let colAcc = accessors.len
        accessors.add %*{
          "bufferView": colBv, "componentType": 5123, "normalized": true,
          "count": p.colors.len, "type": "VEC4",
        }
        attrs["COLOR_0"] = %colAcc

      let idxOff = bin.len
      let useU16 = p.positions.len < int(high(uint16))
      var idxCtype: uint32
      var idxBlen: int
      if useU16:
        for ix in p.indices:
          bin.addU16Le(uint16(ix))
        idxCtype = 5123'u32
        idxBlen = p.indices.len * 2
      else:
        for ix in p.indices:
          bin.addU32Le(ix)
        idxCtype = 5125'u32
        idxBlen = p.indices.len * 4
      while (bin.len and 3) != 0:
        bin.add 0'u8
      let idxBv = bviews.len
      bviews.add %*{
        "buffer": 0, "byteOffset": idxOff, "byteLength": idxBlen, "target": 34963,
      }
      let idxAcc = accessors.len
      accessors.add %*{
        "bufferView": idxBv, "componentType": idxCtype, "count": p.indices.len,
        "type": "SCALAR",
      }

      var prim = %*{"attributes": attrs, "indices": idxAcc, "mode": 4}
      if hasMats:
        let mat = mesh.materials[p.gid]
        let key = gltfMaterialDedupKey(mat)
        var mslot: int
        if matDedup.hasKey(key):
          mslot = matDedup[key]
        else:
          mslot = gltfMaterials.len
          gltfMaterials.add buildGltfMaterial(mat, usedExtensions)
          matDedup[key] = mslot
        prim["material"] = %mslot
      prims.add(prim)

    var meshName = "mesh"
    if protoClusters[pi].len > 0:
      meshName = instances[protoClusters[pi][0]].name
    let mid = gltfMeshes.len
    gltfMeshes.add %*{"name": meshName, "primitives": prims}
    protoToGltfMesh[pi] = some(mid)

  var gltfNodes = newJArray()
  var rootNodeIndices: seq[int] = @[]
  var groupNodeMap: Table[string, int]
  var groupChildren: Table[int, seq[int]]

  proc ensureGroup(groupPath: string): Option[int] =
    var curPath = ""
    var parentIdx = -1
    for rawSeg in groupPath.split('/'):
      let seg = rawSeg.strip()
      if seg.len == 0:
        continue
      if curPath.len > 0:
        curPath.add '/'
      curPath.add seg
      var idx: int
      if groupNodeMap.hasKey(curPath):
        idx = groupNodeMap[curPath]
      else:
        idx = gltfNodes.len
        gltfNodes.add %*{"name": seg}
        groupNodeMap[curPath] = idx
        if parentIdx >= 0:
          groupChildren.mgetOrPut(parentIdx, @[]).add(idx)
        else:
          rootNodeIndices.add(idx)
      parentIdx = idx
    if parentIdx >= 0: some(parentIdx) else: none(int)

  proc pushChildNode(nodeObj: JsonNode, group: Option[string]) =
    var parent = none(int)
    if group.isSome:
      parent = ensureGroup(group.get)
    let nodeIdx = gltfNodes.len
    gltfNodes.add nodeObj
    if parent.isSome:
      groupChildren.mgetOrPut(parent.get, @[]).add(nodeIdx)
    else:
      rootNodeIndices.add(nodeIdx)

  proc emitTrsNode(name: string, meshIdx: int, trs: Trs): JsonNode =
    result = %*{"name": name, "mesh": meshIdx}
    if trs.hasTranslation:
      result["translation"] = %[
        float32(trs.translation[0]), float32(trs.translation[1]),
        float32(trs.translation[2]),
      ]
    if trs.hasRotation:
      result["rotation"] = %[
        float32(trs.rotation[0]), float32(trs.rotation[1]),
        float32(trs.rotation[2]), float32(trs.rotation[3]),
      ]
    if trs.hasScale:
      result["scale"] = %[
        float32(trs.scale[0]), float32(trs.scale[1]), float32(trs.scale[2]),
      ]

  var usedGpuInstancing = false

  var protoStrategies = newSeq[ScenePackStrategy](prototypes.len)
  for pi in 0..<prototypes.len:
    protoStrategies[pi] = spsStandalone
  for pi, idxs in protoClusters:
    if protoToGltfMesh[pi].isNone:
      continue
    let proto = prototypes[pi]
    let protoBb = proto[].aabb()
    let protoDiag = fmax(protoBb.size.len, 1e-6)
    let protoCenter = (protoBb.min + protoBb.max) * 0.5

    var cmin = [Inf, Inf, Inf]
    var cmax = [NegInf, NegInf, NegInf]
    var hasRot = false
    var hasNonunif = false
    var groupCounts: Table[Option[string], int]
    for ii in idxs:
      let inst = instances[ii]
      let c = inst.trs.applyPoint(protoCenter)
      cmin[0] = fmin(cmin[0], c.x)
      cmin[1] = fmin(cmin[1], c.y)
      cmin[2] = fmin(cmin[2], c.z)
      cmax[0] = fmax(cmax[0], c.x)
      cmax[1] = fmax(cmax[1], c.y)
      cmax[2] = fmax(cmax[2], c.z)
      hasRot = hasRot or inst.trs.hasRotation
      hasNonunif = hasNonunif or inst.trs.isNonuniformScale
      groupCounts[inst.group] = groupCounts.getOrDefault(inst.group, 0) + 1
    let spreadDiag = sqrt(
      (cmax[0] - cmin[0]) * (cmax[0] - cmin[0]) +
      (cmax[1] - cmin[1]) * (cmax[1] - cmin[1]) +
      (cmax[2] - cmin[2]) * (cmax[2] - cmin[2]))
    var maxGrp = 0
    for v in groupCounts.values:
      maxGrp = max(maxGrp, v)
    var hasUvs = false
    for f in proto[].faces:
      if f.uvs.len > 0:
        hasUvs = true
        break
    let feats = ClusterPackFeatures(
      instanceCount: idxs.len,
      facesPerInstance: proto[].faces.len,
      vertsPerInstance: proto[].verts.len,
      materialCount: max(proto[].materials.len, 1),
      hasUvs: hasUvs,
      hasRotation: hasRot,
      hasNonuniformScale: hasNonunif,
      spatialSpreadRatio: spreadDiag / protoDiag,
      sameGroupFraction: if idxs.len == 0: 0.0 else: float(maxGrp) / float(idxs.len),
      allowGpuInstancing: opts.gpuInstancing,
      preserveNodeNames: opts.preserveNodeNames,
    )
    protoStrategies[pi] = chooseScenePackStrategy(feats)

  var worldCenters: seq[array[3, float]] = @[]
  for it in instances:
    discard
  var emittedGpuProto = newSeq[bool](prototypes.len)
  for instIdx in 0..<instances.len:
    let inst = instances[instIdx]
    if protoToGltfMesh[inst.protoIdx].isNone:
      continue
    let meshIdx = protoToGltfMesh[inst.protoIdx].get
    let strat = protoStrategies[inst.protoIdx]
    case strat
    of spsStandalone, spsDataInstance:
      let gtrs = inst.trs.toGltfSpace(opts.yup, k)
      pushChildNode(emitTrsNode(inst.name, meshIdx, gtrs), inst.group)
    of spsGpuInstance, spsGpuInstanceSpatialCells:
      if emittedGpuProto[inst.protoIdx]:
        continue
      emittedGpuProto[inst.protoIdx] = true
      let cluster = protoClusters[inst.protoIdx]
      let proto = prototypes[inst.protoIdx]
      let protoBb = proto[].aabb()
      let protoCenter = (protoBb.min + protoBb.max) * 0.5
      var byGroup: Table[Option[string], seq[int]]
      for ii in cluster:
        byGroup.mgetOrPut(instances[ii].group, @[]).add(ii)

      var wc: seq[array[3, float]] = @[]
      for it in instances:
        let c = it.trs.applyPoint(protoCenter)
        wc.add([c.x, c.y, c.z])

      var groupKeys: seq[Option[string]] = @[]
      for key in byGroup.keys:
        groupKeys.add(key)
      groupKeys.sort(sortOptionStr)
      for grpOpt in groupKeys:
        let grpIdxs = byGroup[grpOpt]
        var batches: seq[seq[int]]
        if strat == spsGpuInstanceSpatialCells:
          batches = partitionSpatialCells(wc, grpIdxs)
        else:
          batches = @[grpIdxs]
        let multiCell = batches.len > 1
        for cellI, batch in batches:
          if batch.len == 1:
            let one = instances[batch[0]]
            let gtrs = one.trs.toGltfSpace(opts.yup, k)
            pushChildNode(emitTrsNode(one.name, meshIdx, gtrs), grpOpt)
            continue
          var gtrsList: seq[Trs] = @[]
          for ii in batch:
            gtrsList.add(instances[ii].trs.toGltfSpace(opts.yup, k))
          var anyRot = false
          var anyScale = false
          for t in gtrsList:
            anyRot = anyRot or t.hasRotation
            anyScale = anyScale or t.hasScale

          var instAttrs = newJObject()

          while (bin.len and 3) != 0:
            bin.add 0'u8
          let tOff = bin.len
          for t in gtrsList:
            for c in t.translation:
              bin.addF32Le(float32(c))
          let tBv = bviews.len
          bviews.add %*{
            "buffer": 0, "byteOffset": tOff, "byteLength": gtrsList.len * 12,
          }
          let tAcc = accessors.len
          accessors.add %*{
            "bufferView": tBv, "componentType": 5126, "count": gtrsList.len,
            "type": "VEC3",
          }
          instAttrs["TRANSLATION"] = %tAcc

          if anyRot:
            let rOff = bin.len
            for t in gtrsList:
              for c in t.rotation:
                bin.addF32Le(float32(c))
            let rBv = bviews.len
            bviews.add %*{
              "buffer": 0, "byteOffset": rOff, "byteLength": gtrsList.len * 16,
            }
            let rAcc = accessors.len
            accessors.add %*{
              "bufferView": rBv, "componentType": 5126, "count": gtrsList.len,
              "type": "VEC4",
            }
            instAttrs["ROTATION"] = %rAcc

          if anyScale:
            let sOff = bin.len
            for t in gtrsList:
              for c in t.scale:
                bin.addF32Le(float32(c))
            let sBv = bviews.len
            bviews.add %*{
              "buffer": 0, "byteOffset": sOff, "byteLength": gtrsList.len * 12,
            }
            let sAcc = accessors.len
            accessors.add %*{
              "bufferView": sBv, "componentType": 5126, "count": gtrsList.len,
              "type": "VEC3",
            }
            instAttrs["SCALE"] = %sAcc

          let baseName = instances[batch[0]].name
          let nodeName =
            if multiCell: baseName & "_cell" & $cellI
            else: baseName & "_instances"
          pushChildNode(%*{
            "name": nodeName,
            "mesh": meshIdx,
            "extensions": {
              "EXT_mesh_gpu_instancing": {"attributes": instAttrs}
            },
          }, grpOpt)
          usedGpuInstancing = true

  for pidx in sortedKeys(groupChildren):
    let children = groupChildren[pidx]
    if children.len > 0:
      gltfNodes[pidx]["children"] = %children

  if gltfNodes.len == 0 or rootNodeIndices.len == 0:
    raise newException(ExportError, "scene had no non-empty meshes to export")
  while bin.len mod 4 != 0:
    bin.add 0'u8

  var root = %*{
    "asset": {
      "version": "2.0",
      "generator": "drawingbadger-core 0.1.0",
      "extras": {"drawingbadger_yup": opts.yup},
    },
    "scene": 0,
    "scenes": [{"nodes": rootNodeIndices}],
    "nodes": gltfNodes,
    "meshes": gltfMeshes,
    "accessors": accessors,
    "bufferViews": bviews,
    "buffers": [{"byteLength": bin.len}],
  }
  if gltfMaterials.len > 0:
    root["materials"] = gltfMaterials
  if usedGpuInstancing:
    usedExtensions.incl("EXT_mesh_gpu_instancing")
    root["extensionsRequired"] = %["EXT_mesh_gpu_instancing"]
  if usedExtensions.len > 0:
    var list: seq[string] = @[]
    for e in usedExtensions:
      list.add e
    list.sort()
    root["extensionsUsed"] = %list

  var jsonBytes = toBytes($sortJsonKeys(root))
  while jsonBytes.len mod 4 != 0:
    jsonBytes.add byte(' ')

  let totalLen = 12 + 8 + jsonBytes.len + 8 + bin.len
  result = newSeqOfCap[byte](totalLen)
  result.addU32Le(0x46546C67'u32) # "glTF"
  result.addU32Le(2'u32)
  result.addU32Le(uint32(totalLen))
  result.addU32Le(uint32(jsonBytes.len))
  result.addU32Le(0x4E4F534A'u32) # "JSON"
  result.add jsonBytes
  result.addU32Le(uint32(bin.len))
  result.addU32Le(0x004E4942'u32) # "BIN\0"
  result.add bin

proc writeSceneGlbBytesWithUnit*(
    nodes: seq[(string, ref PolyMesh, array[3, float])],
    yup: bool,
    unit: Unit,
): seq[byte]

## Multi-node glTF export from `(name, mesh, translation)` triples.
proc writeSceneGlbBytes*(nodes: seq[(string, ref PolyMesh, array[3, float])],
    yup: bool): seq[byte] =
  writeSceneGlbBytesWithUnit(nodes, yup, Unit.Meter)

## Multi-node glTF export with positions/translations scaled from `unit` to
## metres.
proc writeSceneGlbBytesWithUnit*(
    nodes: seq[(string, ref PolyMesh, array[3, float])],
    yup: bool,
    unit: Unit,
): seq[byte] =
  var wrapped: seq[SceneExportNode] = @[]
  for node in nodes:
    let (name, mesh, trans) = node
    wrapped.add(SceneExportNode(
      name: name, group: none(string), mesh: mesh,
      trs: fromTranslation(vec3(trans[0], trans[1], trans[2]))))
  var opts = defaultGlbSceneOptions()
  opts.yup = yup
  writeSceneGlbBytesWithOptions(wrapped, unit, opts)

## Export by extension string into memory bytes for a model authored in
## `unit`. 3MF keeps model units and declares the unit; GLB scales to metres;
## OBJ/STL have no unit field and keep model units.
proc writeStepBytesWithUnit*(m: PolyMesh, unit: Unit): seq[byte] {.gcsafe.}

proc exportMeshBytesWithUnit*(m: PolyMesh, ext: string, unit: Unit): seq[byte] =
  case ext.strip(leading = true, trailing = false, chars = {'.'}).toLowerAscii()
  of "glb": writeGlbBytesWithUnit(m, true, unit)
  of "obj": writeObjBytes(m)
  of "stl": writeStlBinaryBytes(m)
  of "3mf": write3mfBytesWithUnit(m, unit)
  of "step", "stp": writeStepBytesWithUnit(m, unit)
  else:
    raise newException(
      ExportError,
      "unsupported export extension '." & ext &
        "' (supported: .glb, .obj, .stl, .3mf, .step)")

## Export a mesh to a path by extension, honouring `unit`.
proc exportMeshWithUnit*(m: PolyMesh, path: string, unit: Unit) =
  let ext = splitFile(path).ext
  let bytes = exportMeshBytesWithUnit(m, ext, unit)
  writeBytes(path, bytes)

# ---------------------------------------------------------------------------
# STEP (AP214)
# ---------------------------------------------------------------------------

## STEP `#9` LENGTH_UNIT entity (plus helper entities for non-SI units).
func stepLengthUnitEntities(unit: Unit): string =
  let si = proc(prefix: string): string =
    "#9=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(" & prefix & ",.METRE.));\n"
  let imperial = proc(name, mm: string): string =
    "#9=(CONVERSION_BASED_UNIT('" & name & "',#14)LENGTH_UNIT()NAMED_UNIT(#15));\n" &
      "#14=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(" & mm & "),#16);\n" &
      "#15=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n" &
      "#16=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n"
  case unit
  of Unit.Meter: si("$")
  of Unit.Centimeter: si(".CENTI.")
  of Unit.Millimeter: si(".MILLI.")
  of Unit.Micrometer: si(".MICRO.")
  of Unit.Inch: imperial("INCH", "25.4")
  of Unit.Foot: imperial("FOOT", "304.8")

type
  ## One connected shell of a mesh, with local-origin signed volume.
  StepShell = object
    faces: seq[int]
    bounds: Aabb
    volume: float

proc newStepShell(m: PolyMesh, faces: seq[int]): StepShell =
  result.bounds = emptyAabb()
  result.volume = 0.0
  result.faces = faces
  var origin = Vec3Zero
  block findOrigin:
    for fi in faces:
      if m.faces[fi].verts.len > 0:
        origin = m.verts[m.faces[fi].verts[0]]
        break findOrigin
  for fi in faces:
    for tri in m.triangulateFace(fi):
      let a = m.verts[tri[0]]
      let b = m.verts[tri[1]]
      let c = m.verts[tri[2]]
      for p in [a, b, c]:
        result.bounds.includePoint(p)
      result.volume += (a - origin).dot((b - origin).cross(c - origin)) / 6.0

proc contains(self: StepShell, m: PolyMesh, p: Vec3): bool =
  if not self.bounds.overlaps(Aabb(min: p, max: p), 0.0):
    return false
  var triList: seq[array[3, Vec3]] = @[]
  for fi in self.faces:
    for tri in m.triangulateFace(fi):
      triList.add([m.verts[tri[0]], m.verts[tri[1]], m.verts[tri[2]]])
  pointInsideTriangles(triList, p)

proc extractShellSubmesh(m: PolyMesh, faceIndices: seq[int]): PolyMesh =
  var sub = newPolyMesh()
  sub.materials = m.materials
  sub.surfaces = m.surfaces
  sub.smoothAngleDeg = m.smoothAngleDeg
  sub.weightedNormals = m.weightedNormals
  var vmap: Table[int, int]
  for fi in faceIndices:
    var nf = m.faces[fi]
    for vi in mitems(nf.verts):
      let orig = vi
      if vmap.hasKey(orig):
        vi = vmap[orig]
      else:
        let nextIdx = sub.verts.len
        discard sub.addVert(m.verts[orig])
        vmap[orig] = nextIdx
        vi = nextIdx
    sub.faces.add(nf)
  sub

proc appendStepSolids(
    m: PolyMesh, solidName: string, s: var string, nextId: var int,
): seq[StepSolidInfo] =
  var nextIdLocal = nextId
  if m.verts.len == 0 or m.faces.len == 0:
    return @[]
  var shells: seq[StepShell] = @[]
  for faces in connectedFaceGroups(m):
    shells.add(newStepShell(m, faces))
  if shells.len == 1 and shells[0].volume > 0.0:
    let info = appendAnalyticStepSolid(m, solidName, s, nextIdLocal)
    if info.isSome:
      nextId = nextIdLocal
      return @[info.get]
  elif shells.len > 1:
    var allPositive = true
    for sh in shells:
      if sh.volume <= 0.0:
        allPositive = false
        break
    if allPositive:
      let savedLen = s.len
      let savedId = nextIdLocal
      var lifted: seq[StepSolidInfo] = @[]
      var allOk = true
      for sh in shells:
        let sub = extractShellSubmesh(m, sh.faces)
        let info = appendAnalyticStepSolid(sub, solidName, s, nextIdLocal)
        if info.isSome:
          lifted.add(info.get)
        else:
          allOk = false
          break
      if allOk and lifted.len > 0:
        nextId = nextIdLocal
        return lifted
      s.setLen(savedLen)
      nextIdLocal = savedId

  let alloc = proc(): int =
    result = nextIdLocal
    inc nextIdLocal

  var vpIds: seq[int] = @[]
  var cpIds: seq[int] = @[]
  for v in m.verts:
    let cpid = alloc()
    let vpid = alloc()
    s.add "#" & $cpid & "=CARTESIAN_POINT('',(" & formatFloat(v.x, ffDecimal, 8) &
      "," & formatFloat(v.y, ffDecimal, 8) & "," & formatFloat(v.z, ffDecimal, 8) & "));\n"
    s.add "#" & $vpid & "=VERTEX_POINT('',#" & $cpid & ");\n"
    cpIds.add(cpid)
    vpIds.add(vpid)

  var planarFaces: seq[(int, seq[int], uint16)] = @[]
  for shellId, shell in shells:
    for fi in shell.faces:
      let f = m.faces[fi]
      let n = f.verts.len
      if n < 3:
        continue
      if n == 3:
        planarFaces.add((shellId, f.verts, f.matId))
        continue
      let fnrm = m.faceNormal(fi)
      let p0 = m.verts[f.verts[0]]
      var maxDev = 0.0
      for k in 1..<f.verts.len:
        maxDev = fmax(maxDev, abs((m.verts[f.verts[k]] - p0).dot(fnrm)))
      if fnrm.lenSq >= 0.5 and maxDev <= 1e-6:
        planarFaces.add((shellId, f.verts, f.matId))
      else:
        for tri in m.triangulateFace(fi):
          planarFaces.add((shellId, @[tri[0], tri[1], tri[2]], f.matId))

  var edgeMap: Table[(int, int), int]
  for pf in planarFaces:
    let fv = pf[1]
    let n = fv.len
    for i in 0..<n:
      let u = fv[i]
      let v = fv[(i + 1) mod n]
      if u == v:
        continue
      let key = if u < v: (u, v) else: (v, u)
      let diff = m.verts[key[1]] - m.verts[key[0]]
      if diff.lenSq <= 1e-18:
        continue
      if not edgeMap.hasKey(key):
        let d = diff.normalized
        let dirId = alloc()
        let vecId = alloc()
        let lineId = alloc()
        let ecId = alloc()
        s.add "#" & $dirId & "=DIRECTION('',(" & formatFloat(d.x, ffDecimal, 8) & "," &
          formatFloat(d.y, ffDecimal, 8) & "," & formatFloat(d.z, ffDecimal, 8) & "));\n"
        s.add "#" & $vecId & "=VECTOR('',#" & $dirId & ",1.0);\n"
        s.add "#" & $lineId & "=LINE('',#" & $cpIds[key[0]] & ",#" & $vecId & ");\n"
        s.add "#" & $ecId & "=EDGE_CURVE('',#" & $vpIds[key[0]] & ",#" & $vpIds[key[1]] &
          ",#" & $lineId & ",.T.);\n"
        edgeMap[key] = ecId

  var faceIds = newSeq[seq[int]](shells.len)
  var shellFaceMats = newSeq[seq[(int, uint16)]](shells.len)
  for pi in 0..<planarFaces.len:
    var (shellId, fv, matId) = planarFaces[pi]
    # STEP voids reference an outward closed shell with reversed orientation.
    if shells[shellId].volume < 0.0:
      reverse(fv)
    let n = fv.len
    if n < 3:
      continue
    let v0 = m.verts[fv[0]]
    var nsum = Vec3Zero
    for k in 1..<n - 1:
      nsum = nsum + (m.verts[fv[k]] - v0).cross(m.verts[fv[k + 1]] - v0)
    let fnrm = nsum.normalized
    if fnrm.lenSq < 0.5:
      continue
    var refDir = none(Vec3)
    for i in 0..<n:
      let edge = m.verts[fv[(i + 1) mod n]] - m.verts[fv[i]]
      let ortho = edge - fnrm * edge.dot(fnrm)
      if ortho.lenSq > 1e-20:
        refDir = some(ortho.normalized)
        break
    var rd: Vec3
    if refDir.isSome:
      rd = refDir.get
    else:
      let fallback = if abs(fnrm.x) < 0.9: Vec3X else: Vec3Y
      rd = fnrm.cross(fallback).normalized
    var oeIds: seq[int] = @[]
    for i in 0..<n:
      let u = fv[i]
      let v = fv[(i + 1) mod n]
      if u == v:
        continue
      var key: (int, int)
      var sameSense: string
      if u < v:
        key = (u, v)
        sameSense = ".T."
      else:
        key = (v, u)
        sameSense = ".F."
      if not edgeMap.hasKey(key):
        continue
      let ecId = edgeMap[key]
      let oeId = alloc()
      s.add "#" & $oeId & "=ORIENTED_EDGE('',*,*,#" & $ecId & "," & sameSense & ");\n"
      oeIds.add(oeId)
    if oeIds.len < 3:
      continue
    let elId = alloc()
    var oeList: seq[string] = @[]
    for id in oeIds:
      oeList.add("#" & $id)
    s.add "#" & $elId & "=EDGE_LOOP('',(" & oeList.join(",") & "));\n"
    let fbId = alloc()
    s.add "#" & $fbId & "=FACE_OUTER_BOUND('',#" & $elId & ",.T.);\n"
    let nDir = alloc()
    let rDir = alloc()
    let axId = alloc()
    let plId = alloc()
    let afId = alloc()
    s.add "#" & $nDir & "=DIRECTION('',(" & formatFloat(fnrm.x, ffDecimal, 8) & "," &
      formatFloat(fnrm.y, ffDecimal, 8) & "," & formatFloat(fnrm.z, ffDecimal, 8) & "));\n"
    s.add "#" & $rDir & "=DIRECTION('',(" & formatFloat(rd.x, ffDecimal, 8) & "," &
      formatFloat(rd.y, ffDecimal, 8) & "," & formatFloat(rd.z, ffDecimal, 8) & "));\n"
    s.add "#" & $axId & "=AXIS2_PLACEMENT_3D('',#" & $cpIds[fv[0]] & ",#" & $nDir &
      ",#" & $rDir & ");\n"
    s.add "#" & $plId & "=PLANE('',#" & $axId & ");\n"
    s.add "#" & $afId & "=ADVANCED_FACE('',(#" & $fbId & "),#" & $plId & ",.T.);\n"
    faceIds[shellId].add(afId)
    shellFaceMats[shellId].add((afId, matId))

  var shellIds: seq[int] = @[]
  for faces in faceIds:
    if faces.len == 0:
      raise newException(ExportError, "empty STEP shell in '" & solidName & "'")
    let id = alloc()
    var refs: seq[string] = @[]
    for f in faces:
      refs.add("#" & $f)
    s.add "#" & $id & "=CLOSED_SHELL('',(" & refs.join(",") & "));\n"
    shellIds.add(id)
  var voids = newSeq[seq[string]](shells.len)
  var voidMats = newSeq[seq[(int, uint16)]](shells.len)
  for i, shell in shells:
    if shell.volume >= 0.0:
      continue
    let sample = m.verts[m.faces[shell.faces[0]].verts[0]]
    var owner = -1
    var ownerVol = Inf
    for j, outer in shells:
      if outer.volume > 0.0 and outer.contains(m, sample):
        if outer.volume < ownerVol:
          ownerVol = outer.volume
          owner = j
    if owner == -1:
      raise newException(ExportError, "orphan inward STEP shell in '" & solidName & "'")
    let id = alloc()
    s.add "#" & $id & "=ORIENTED_CLOSED_SHELL('',*,#" & $shellIds[i] & ",.F.);\n"
    voids[owner].add("#" & $id)
    voidMats[owner].add(shellFaceMats[i])
  let name = stepEscapeStr(solidName)
  var solids: seq[StepSolidInfo] = @[]
  for i, shell in shells:
    if shell.volume < 0.0:
      continue
    if shell.volume == 0.0:
      raise newException(ExportError, "zero-volume STEP shell in '" & solidName & "'")
    let id = alloc()
    let outer = shellIds[i]
    if voids[i].len == 0:
      s.add "#" & $id & "=MANIFOLD_SOLID_BREP('" & name & "',#" & $outer & ");\n"
    else:
      s.add "#" & $id & "=BREP_WITH_VOIDS('" & name & "',#" & $outer & ",(" &
        voids[i].join(",") & "));\n"
    var fm = shellFaceMats[i]
    fm.add(voidMats[i])
    solids.add(StepSolidInfo(msbId: id, faceMats: fm))
  nextId = nextIdLocal
  solids

## Emit STEP `COLOUR_RGB` / `STYLED_ITEM` presentation styles for solids with
## materials.
proc emitStepPresentationStyles(
    solids: seq[(StepSolidInfo, PolyMesh)], s: var string, nextId: var int) =
  var nextIdLocal = nextId
  let alloc = proc(): int =
    result = nextIdLocal
    inc nextIdLocal
  var styleCache: Table[(string, int, int, int), int]
  var styledItems: seq[int] = @[]

  let getPsa = proc(name: string, rgb: array[3, float32], s: var string): int =
    let r = clamp(float(rgb[0]), 0.0, 1.0)
    let g = clamp(float(rgb[1]), 0.0, 1.0)
    let b = clamp(float(rgb[2]), 0.0, 1.0)
    let key = (stepEscapeStr(name), int(round(r * 10000.0)),
      int(round(g * 10000.0)), int(round(b * 10000.0)))
    if styleCache.hasKey(key):
      return styleCache[key]
    let colId = alloc()
    let fascId = alloc()
    let fasId = alloc()
    let ssfaId = alloc()
    let sssId = alloc()
    let ssuId = alloc()
    let psaId = alloc()
    s.add "#" & $colId & "=COLOUR_RGB('" & key[0] & "'," & formatFloat(r, ffDecimal, 6) &
      "," & formatFloat(g, ffDecimal, 6) & "," & formatFloat(b, ffDecimal, 6) & ");\n"
    s.add "#" & $fascId & "=FILL_AREA_STYLE_COLOUR('',#" & $colId & ");\n"
    s.add "#" & $fasId & "=FILL_AREA_STYLE('',(#" & $fascId & "));\n"
    s.add "#" & $ssfaId & "=SURFACE_STYLE_FILL_AREA(#" & $fasId & ");\n"
    s.add "#" & $sssId & "=SURFACE_SIDE_STYLE('',(#" & $ssfaId & "));\n"
    s.add "#" & $ssuId & "=SURFACE_STYLE_USAGE(.BOTH.,#" & $sssId & ");\n"
    s.add "#" & $psaId & "=PRESENTATION_STYLE_ASSIGNMENT((#" & $ssuId & "));\n"
    styleCache[key] = psaId
    psaId

  for item in solids:
    let (info, mesh) = item
    if mesh.materials.len == 0 or info.faceMats.len == 0:
      continue
    let firstMid = info.faceMats[0][1]
    var uniform = true
    for (_, mid) in info.faceMats:
      if mid != firstMid:
        uniform = false
        break
    if uniform:
      let mat = mesh.materials[min(int(firstMid), mesh.materials.len - 1)]
      let psaId = getPsa(mat.name, [mat.color[0], mat.color[1], mat.color[2]], s)
      let siId = alloc()
      s.add "#" & $siId & "=STYLED_ITEM('" & stepEscapeStr(mat.name) & "',(#" &
        $psaId & "),#" & $info.msbId & ");\n"
      styledItems.add(siId)
    else:
      for (afId, mid) in info.faceMats:
        let mat = mesh.materials[min(int(mid), mesh.materials.len - 1)]
        let psaId = getPsa(mat.name, [mat.color[0], mat.color[1], mat.color[2]], s)
        let siId = alloc()
        s.add "#" & $siId & "=STYLED_ITEM('" & stepEscapeStr(mat.name) & "',(#" &
          $psaId & "),#" & $afId & ");\n"
        styledItems.add(siId)

  if styledItems.len > 0:
    let mdgprId = alloc()
    var list: seq[string] = @[]
    for id in styledItems:
      list.add("#" & $id)
    s.add "#" & $mdgprId &
      "=MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(" &
      list.join(",") & "),#13);\n"
  nextId = nextIdLocal

## Export a multi-solid analytic B-Rep STEP (AP214) scene declaring `unit`.
proc writeSceneStepBytesWithUnit*(
    parts: seq[(string, PolyMesh)], unit: Unit): seq[byte] =
  var nonEmpty: seq[(string, PolyMesh)] = @[]
  for p in parts:
    if p[1].verts.len > 0 and p[1].faces.len > 0:
      nonEmpty.add(p)
  if nonEmpty.len == 0:
    raise newException(ExportError, "cannot export empty scene to STEP")
  let isAssembly = nonEmpty.len > 1
  let repName = if isAssembly: "drawingbadger_scene" else: "drawingbadger_part"
  var s = ""
  s.add "ISO-10303-21;\nHEADER;\n" &
    "FILE_DESCRIPTION(('Drawingbadger Pure-Rust Manifold Solid B-Rep'),'2;1');\n" &
    "FILE_NAME('" & repName & ".step','2026-12-03T00:00:00',('drawingbadger'),('drawingbadger-core 0.1.0'),'drawingbadger-core','drawingbadger','');\n" &
    "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\n" &
    "ENDSEC;\nDATA;\n#1=APPLICATION_CONTEXT('automotive design');\n" &
    "#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);\n" &
    "#3=PRODUCT_CONTEXT('',#1,'mechanical');\n" &
    "#4=PRODUCT('" & repName & "','" & repName & "','',(#3));\n" &
    "#5=PRODUCT_DEFINITION_FORMATION('','',#4);\n" &
    "#6=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n" &
    "#7=PRODUCT_DEFINITION('design','',#5,#6);\n" &
    "#8=PRODUCT_DEFINITION_SHAPE('','',#7);\n"
  s.add stepLengthUnitEntities(unit)
  let uncertainty = rustExp(1e-6 / unit.metersPerUnit(), 6).toUpperAscii()
  s.add "#10=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));\n" &
    "#11=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());\n" &
    "#12=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(" & uncertainty &
    "),#9,'distance_accuracy_value','');\n" &
    "#13=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#12))GLOBAL_UNIT_ASSIGNED_CONTEXT((#9,#10,#11))REPRESENTATION_CONTEXT('Context3D','3D Context'));\n"

  var nextId = 20
  var emitted: seq[(string, seq[StepSolidInfo], PolyMesh)] = @[]
  for p in nonEmpty:
    let (name, mesh) = p
    let infos = appendStepSolids(mesh, name, s, nextId)
    if infos.len > 0:
      emitted.add((name, infos, mesh))
  if emitted.len == 0:
    raise newException(ExportError, "cannot export empty scene to STEP")

  let alloc = proc(): int =
    result = nextId
    inc nextId

  if emitted.len == 1:
    let repId = alloc()
    let sdrId = alloc()
    let prpcId = alloc()
    var itemRefs: seq[string] = @[]
    for info in emitted[0][1]:
      itemRefs.add("#" & $info.msbId)
    s.add "#" & $repId & "=ADVANCED_BREP_SHAPE_REPRESENTATION('" & repName & "',(" &
      itemRefs.join(",") & "),#13);\n"
    s.add "#" & $sdrId & "=SHAPE_DEFINITION_REPRESENTATION(#8,#" & $repId & ");\n"
    s.add "#" & $prpcId & "=PRODUCT_RELATED_PRODUCT_CATEGORY('part','',(#4));\n"
  else:
    # Multi-part AP214 assembly hierarchy.
    let origCp = alloc()
    let dirZ = alloc()
    let dirX = alloc()
    let rootAx = alloc()
    let rootRep = alloc()
    let rootSdr = alloc()
    s.add "#" & $origCp & "=CARTESIAN_POINT('',(0.00000000,0.00000000,0.00000000));\n"
    s.add "#" & $dirZ & "=DIRECTION('',(0.00000000,0.00000000,1.00000000));\n"
    s.add "#" & $dirX & "=DIRECTION('',(1.00000000,0.00000000,0.00000000));\n"
    s.add "#" & $rootAx & "=AXIS2_PLACEMENT_3D('world',#" & $origCp & ",#" & $dirZ &
      ",#" & $dirX & ");\n"
    s.add "#" & $rootRep & "=SHAPE_REPRESENTATION('" & repName & "',(#" & $rootAx &
      "),#13);\n"
    s.add "#" & $rootSdr & "=SHAPE_DEFINITION_REPRESENTATION(#8,#" & $rootRep & ");\n"

    var allProdIds: seq[int] = @[4]
    for part in emitted:
      let (partName, infos, _) = part
      let esc = stepEscapeStr(partName)
      let pId = alloc()
      let pdfId = alloc()
      let pdId = alloc()
      let pdsId = alloc()
      let pAx = alloc()
      let pRep = alloc()
      let pSdr = alloc()
      let idtId = alloc()
      let srrId = alloc()
      let nauoId = alloc()
      let npdsId = alloc()
      let cdsrId = alloc()
      allProdIds.add(pId)
      s.add "#" & $pId & "=PRODUCT('" & esc & "','" & esc & "','',(#3));\n"
      s.add "#" & $pdfId & "=PRODUCT_DEFINITION_FORMATION('','',#" & $pId & ");\n"
      s.add "#" & $pdId & "=PRODUCT_DEFINITION('design','',#" & $pdfId & ",#6);\n"
      s.add "#" & $pdsId & "=PRODUCT_DEFINITION_SHAPE('','',#" & $pdId & ");\n"
      s.add "#" & $pAx & "=AXIS2_PLACEMENT_3D('" & esc & "',#" & $origCp & ",#" &
        $dirZ & ",#" & $dirX & ");\n"
      var repItems: seq[string] = @[]
      for info in infos:
        repItems.add("#" & $info.msbId)
      repItems.add("#" & $pAx)
      s.add "#" & $pRep & "=ADVANCED_BREP_SHAPE_REPRESENTATION('" & esc & "',(" &
        repItems.join(",") & "),#13);\n"
      s.add "#" & $pSdr & "=SHAPE_DEFINITION_REPRESENTATION(#" & $pdsId & ",#" & $pRep & ");\n"
      s.add "#" & $idtId & "=ITEM_DEFINED_TRANSFORMATION('','',#" & $rootAx & ",#" &
        $pAx & ");\n"
      s.add "#" & $srrId & "=(REPRESENTATION_RELATIONSHIP('','',#" & $pRep & ",#" &
        $rootRep & ")REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#" & $idtId &
        ")SHAPE_REPRESENTATION_RELATIONSHIP());\n"
      s.add "#" & $nauoId & "=NEXT_ASSEMBLY_USAGE_OCCURRENCE('" & esc & "','" & esc &
        "','',#7,#" & $pdId & ",$);\n"
      s.add "#" & $npdsId & "=PRODUCT_DEFINITION_SHAPE('','',#" & $nauoId & ");\n"
      s.add "#" & $cdsrId & "=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#" & $srrId &
        ",#" & $npdsId & ");\n"
    let prpcId = alloc()
    var prodList: seq[string] = @[]
    for id in allProdIds:
      prodList.add("#" & $id)
    s.add "#" & $prpcId & "=PRODUCT_RELATED_PRODUCT_CATEGORY('part','',(" &
      prodList.join(",") & "));\n"

  var styleInputs: seq[(StepSolidInfo, PolyMesh)] = @[]
  for (_, infos, mesh) in emitted:
    for info in infos:
      styleInputs.add((info, mesh))
  emitStepPresentationStyles(styleInputs, s, nextId)

  s.add "ENDSEC;\nEND-ISO-10303-21;\n"
  toBytes(s)

## Export a PolyMesh to analytic B-Rep STEP (AP214), falling back to
## planar-face STEP on untagged or non-manifold meshes.
proc writeStepBytesWithUnit*(m: PolyMesh, unit: Unit): seq[byte] {.gcsafe.} =
  if m.faces.len == 0 or m.verts.len == 0:
    raise newException(ExportError, "cannot export empty mesh to STEP")
  writeSceneStepBytesWithUnit(@[("drawingbadger_solid", m)], unit)

## Export a PolyMesh to ISO 10303-21 STEP (AP214) analytic B-Rep solid.
proc writeStepBytes*(m: PolyMesh): seq[byte] =
  writeStepBytesWithUnit(m, Unit.Meter)

## Export a PolyMesh to an analytic B-Rep STEP file declaring `unit`.
proc writeStepWithUnit*(m: PolyMesh, path: string, unit: Unit) =
  writeBytes(path, writeStepBytesWithUnit(m, unit))

## Export a PolyMesh to a STEP file (metres).
proc writeStep*(m: PolyMesh, path: string) =
  writeStepWithUnit(m, path, Unit.Meter)

# ---------------------------------------------------------------------------
# Blender .blend bridge
# ---------------------------------------------------------------------------

func rustDebugStr(s: string): string =
  result = "\""
  for ch in s:
    case ch
    of '\\': result.add "\\\\"
    of '"': result.add "\\\""
    of '\n': result.add "\\n"
    of '\t': result.add "\\t"
    else: result.add ch
  result.add "\""

## Convert glTF 2.0 binary bytes into a native Blender `.blend` file via the
## optional Blender CLI bridge.
when not defined(js):
  proc writeBlendNative(glbBytes: seq[byte], outPath: string) =
    let absOut = if outPath.isAbsolute: outPath else: getCurrentDir() / outPath
    let parent = parentDir(absOut)
    if parent.len > 0:
      createDir(parent)

    let tmpGlb = getTempDir() / ("drawingbadger_blend_bridge_" & $getCurrentProcessId() & "_0.glb")
    try:
      writeBytes(tmpGlb, glbBytes)
    except IOError as e:
      raise newException(ExportError, "write temp glb " & tmpGlb & ": " & e.msg)

    let py = "import bpy; bpy.ops.wm.read_factory_settings(use_empty=True); " &
      "bpy.ops.import_scene.gltf(filepath=" & rustDebugStr(tmpGlb) & "); " &
      "bpy.ops.wm.save_as_mainfile(filepath=" & rustDebugStr(absOut) & ")"

    var candidates: seq[string] = @[]
    let envBin = getEnv("BLENDER_BIN")
    if envBin.strip().len > 0:
      candidates = @[envBin]
    else:
      candidates = @["blender"]

    var timeoutSecs = 60
    let envTimeout = getEnv("BLENDER_TIMEOUT_SECS")
    if envTimeout.len > 0:
      try:
        timeoutSecs = parseInt(envTimeout)
      except ValueError:
        discard
    timeoutSecs = clamp(timeoutSecs, 5, 600)

    var lastNotFound = false
    var found = false
    var binUsed = ""
    var output = ""
    var exitCode = 0
    for bin in candidates:
      var p: Process
      try:
        p = startProcess(bin,
          args = @["--background", "--factory-startup", "--python-expr", py],
          options = {poStdErrToStdOut, poUsePath})
      except OSError as e:
        if int(e.errorCode) == 2:
          lastNotFound = true
          continue
        removeFile(tmpGlb)
        raise newException(
          ExportError, "failed to invoke Blender bridge (" & bin & "): " & e.msg)
      let start = epochTime()
      while running(p):
        if epochTime() - start >= float(timeoutSecs):
          terminate(p)
          kill(p)
          close(p)
          removeFile(tmpGlb)
          raise newException(
            ExportError, "Blender .blend export timed out after " & $timeoutSecs &
              "s (" & bin & ")")
        sleep(25)
      exitCode = waitForExit(p)
      output = p.outputStream.readAll()
      close(p)
      binUsed = bin
      found = true
      break
    removeFile(tmpGlb)

    if not found:
      let tried = candidates.join(", ")
      let hint =
        if lastNotFound: "install Blender or set BLENDER_BIN=/path/to/blender"
        else: "set BLENDER_BIN=/path/to/blender"
      raise newException(
        ExportError, "Blender executable not found for .blend export (tried: " &
          tried & "; " & hint & ")")

    if exitCode != 0:
      let detail = output.strip()
      raise newException(
        ExportError, "Blender .blend export failed (" & binUsed & "): " & detail)

proc writeBlendFromGlbBytes*(glbBytes: seq[byte], outPath: string) =
  when defined(js):
    raise newException(ExportError,
      "Blender .blend export failed (blender): subprocesses are unavailable in the JS backend")
  else:
    writeBlendNative(glbBytes, outPath)

## Export a mesh to a Blender `.blend` file via the optional CLI bridge.
proc writeBlendWithUnit*(m: PolyMesh, path: string, unit: Unit) =
  let glbBytes = writeGlbBytesWithUnit(m, true, unit)
  writeBlendFromGlbBytes(glbBytes, path)
