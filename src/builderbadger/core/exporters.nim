## Native exporters. Currently ported: binary glTF 2.0 (.glb), Wavefront
## (.obj), binary STL (.stl). 3MF, STEP, SVG, PNG and Blender bridge are
## pending with their source modules.
##
## Port of `sculta-core/src/export.rs`.

import std/[algorithm, bitops, json, math, options, os, sets, strutils]
import ./[errors, mesh, units, vecmath]

# ---------------------------------------------------------------------------
# Colour conversion
# ---------------------------------------------------------------------------

## Convert a single sRGB channel to linear light (IEC 61966-2-1).
func srgbToLinear*(c0: float32): float32 =
  let c = clamp(c0, 0.0'f32, 1.0'f32)
  if c <= 0.04045'f32:
    c / 12.92'f32
  else:
    float32(pow(float((c + 0.055'f32) / 1.055'f32), 2.4))

## Convert a single linear channel back to sRGB.
func linearToSrgb*(c0: float32): float32 =
  let c = clamp(c0, 0.0'f32, 1.0'f32)
  if c <= 0.0031308'f32:
    c * 12.92'f32
  else:
    float32(1.055 * pow(float(c), 1.0 / 2.4) - 0.055)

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
          # glTF's V axis points down; Sculta's unwrap is V-up.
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

proc writeNamedGlbBytes(mesh: PolyMesh, yup: bool, unit: Unit, name: string): seq[byte] =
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
      "min": [float(p.bmin[0]), float(p.bmin[1]), float(p.bmin[2])],
      "max": [float(p.bmax[0]), float(p.bmax[1]), float(p.bmax[2])],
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
      "generator": "sculta-core 0.4",
      "extras": {"sculta_yup": yup},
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
  writeNamedGlbBytes(mesh, yup, Unit.Meter, "sculta_mesh")

## Serialize a mesh to GLB bytes, scaling positions from `unit` to metres.
proc writeGlbBytesWithUnit*(mesh: PolyMesh, yup: bool, unit: Unit): seq[byte] =
  writeNamedGlbBytes(mesh, yup, unit, "sculta_mesh")

proc writeGlb*(mesh: PolyMesh, path: string, yup: bool) =
  writeBytes(path, writeGlbBytes(mesh, yup))

proc writeGlbWithUnit*(mesh: PolyMesh, path: string, yup: bool, unit: Unit) =
  writeBytes(path, writeGlbBytesWithUnit(mesh, yup, unit))

# ---------------------------------------------------------------------------
# OBJ
# ---------------------------------------------------------------------------

proc writeObjBytes*(mesh: PolyMesh): seq[byte] =
  var s = "# Exported by sculta-core 0.4\n"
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
  let msg = "sculta-core 0.4 binary STL"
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
