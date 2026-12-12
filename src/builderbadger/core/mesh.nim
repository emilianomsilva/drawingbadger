## Polyhedral B-Rep mesh with double-precision vertices, adjacency queries,
## persistent topological lineage, and semantic face tags.
##
## Port of `drawingbadger-core/src/mesh.rs`.

import std/[algorithm, bitops, math, options, strutils, tables]
import ./[analytic, errors, vecmath]

type
  LineageId* = uint64

  ## Semantic face tag (Rust interns it behind `Arc<str>`; Nim strings are
  ## value types managed by ORC, so a plain string is equivalent here).
  Tag* = string

  Material* = object
    name*: string
    ## Display sRGB `[r, g, b]` plus linear `alpha` in `0.0..=1.0`.
    color*: array[4, float32]
    metallic*: float32
    roughness*: float32
    ## Display sRGB emissive color (all zeros = non-emissive).
    emissive*: array[3, float32]
    emissiveStrength*: float32
    transmission*: float32
    ior*: float32
    doubleSided*: bool

  PivotKind* = enum
    pkOrigin, pkCenter, pkBase, pkPoint

  ## Where a part's exported glTF node origin sits.
  Pivot* = object
    kind*: PivotKind
    point*: array[3, float]
    pointLabel*: string

  Face* = object
    verts*: seq[int]
    lineage*: LineageId
    tags*: seq[Tag]
    opId*: uint32
    matId*: uint16
    uvs*: seq[array[2, float32]]
    colors*: seq[array[4, float32]]
    surface*: Option[SurfaceRef]

  Fingerprint* = object
    a*, b*: uint64

  EdgeAdjacency* = object
    ## Undirected edge -> list of incident face indices.
    edgeFaces*: Table[(int, int), seq[int]]
    ## Directed half-edge (u, v) -> count of faces using it in that direction.
    directedCounts*: Table[(int, int), int]

  PolyMesh* = object
    verts*: seq[Vec3]
    faces*: seq[Face]
    materials*: seq[Material]
    smoothAngleDeg*: Option[float]
    weightedNormals*: bool
    pivot*: Option[Pivot]
    surfaces*: seq[AnalyticSurface]
    nextLineage*: LineageId
    ## Geometry fingerprint of the state in which this mesh was last proven
    ## free of self-intersections.
    siCert: Option[Fingerprint]
    ## Geometry fingerprint of the state in which this mesh was last proven a
    ## closed, consistently oriented 2-manifold.
    manifoldCert: Option[Fingerprint]

const
  ## Default auto-smooth dihedral threshold in degrees.
  DefaultSmoothAngleDeg* = 35.0

# ---------------------------------------------------------------------------
# Material
# ---------------------------------------------------------------------------

func defaultMaterial*(): Material =
  Material(
    name: "default",
    color: [0.78'f32, 0.80'f32, 0.84'f32, 1.0'f32],
    metallic: 0.0'f32,
    roughness: 0.55'f32,
    emissive: [0.0'f32, 0.0'f32, 0.0'f32],
    emissiveStrength: 1.0'f32,
    transmission: 0.0'f32,
    ior: 1.5'f32,
    doubleSided: false,
  )

func material*(
    name: string,
    color: array[4, float32],
    metallic: float32 = 0.0,
    roughness: float32 = 0.55,
    emissive: array[3, float32] = [0.0'f32, 0.0'f32, 0.0'f32],
    emissiveStrength: float32 = 1.0,
    transmission: float32 = 0.0,
    ior: float32 = 1.5,
    doubleSided: bool = false,
): Material =
  Material(
    name: name,
    color: color,
    metallic: metallic,
    roughness: roughness,
    emissive: emissive,
    emissiveStrength: emissiveStrength,
    transmission: transmission,
    ior: ior,
    doubleSided: doubleSided,
  )

## True when the material uses alpha blending.
func isAlphaBlended*(m: Material): bool =
  m.color[3] < 1.0'f32 - 1e-4'f32

## True when any emissive channel is non-zero with positive strength.
func hasEmissive*(m: Material): bool =
  m.emissiveStrength > 1e-4'f32 and
    (m.emissive[0] > 1e-6'f32 or m.emissive[1] > 1e-6'f32 or m.emissive[2] > 1e-6'f32)

# ---------------------------------------------------------------------------
# Pivot
# ---------------------------------------------------------------------------

## Parse a named pivot mode: `origin`, `center`/`centre`, or `base`/`bottom`.
func parsePivot*(name: string): Pivot =
  let other = name.strip().toLowerAscii()
  case other
  of "origin", "world": Pivot(kind: pkOrigin)
  of "center", "centre": Pivot(kind: pkCenter)
  of "base", "bottom": Pivot(kind: pkBase)
  else:
    raise newException(
      DrawingbadgerError,
      "unknown pivot '" & other & "' (expected origin, center, base, or a point (x,y,z))",
    )

# ---------------------------------------------------------------------------
# Face
# ---------------------------------------------------------------------------

func newFace*(verts: seq[int], lineage: LineageId, opId: uint32): Face =
  Face(verts: verts, lineage: lineage, tags: @[], opId: opId, matId: 0)

proc addTag*(f: var Face, tag: Tag) =
  for t in f.tags:
    if t == tag:
      return
  f.tags.add(tag)

func withTag*(f: Face, tag: Tag): Face =
  result = f
  result.addTag(tag)

func hasTag*(f: Face, tag: string): bool =
  for t in f.tags:
    if t == tag:
      return true
  false

# ---------------------------------------------------------------------------
# PolyMesh
# ---------------------------------------------------------------------------

## Construct a fresh mesh. Do not rely on `default(PolyMesh)`: it would leave
## `nextLineage` at zero and the smooth angle unset.
func newPolyMesh*(): PolyMesh =
  PolyMesh(
    verts: @[],
    faces: @[],
    materials: @[],
    smoothAngleDeg: some(DefaultSmoothAngleDeg),
    weightedNormals: true,
    pivot: none(Pivot),
    surfaces: @[],
    nextLineage: 1,
    siCert: none(Fingerprint),
    manifoldCert: none(Fingerprint),
  )

# ---------------------------------------------------------------------------
# Geometry fingerprint
# ---------------------------------------------------------------------------

type
  GeomHasher = object
    a, b: uint64

func initGeomHasher(): GeomHasher =
  GeomHasher(a: 0x243F_6A88_85A3_08D3'u64, b: 0x1319_8A2E_0370_7344'u64)

func word(h: var GeomHasher, x: uint64) =
  # Unsigned arithmetic wraps modulo 2^64 in Nim, matching Rust's wrapping_mul.
  h.a = (rotateLeftBits(h.a, 23) xor x) * 0x9E37_79B9_7F4A_7C15'u64
  h.b = ((h.b xor rotateLeftBits(x, 31)) * 0xC2B2_AE3D_27D4_EB4F'u64).rotateLeftBits(29)

func fmix(k0: uint64): uint64 =
  var k = k0
  k = k xor (k shr 33)
  k = k * 0xFF51_AFD7_ED55_8CCD'u64
  k = k xor (k shr 33)
  k = k * 0xC4CE_B9FE_1A85_EC53'u64
  k xor (k shr 33)

func finish(h: GeomHasher): Fingerprint =
  Fingerprint(
    a: fmix(h.a xor rotateLeftBits(h.b, 17)),
    b: fmix(h.b xor h.a),
  )

## 128-bit fingerprint of everything the self-intersection check reads:
## vertex positions (exact bits) and every face's vertex list in order.
func geometryFingerprint*(m: PolyMesh): Fingerprint =
  var h = initGeomHasher()
  h.word(uint64(m.verts.len))
  for v in m.verts:
    h.word(cast[uint64](v.x))
    h.word(cast[uint64](v.y))
    h.word(cast[uint64](v.z))
  h.word(uint64(m.faces.len))
  for f in m.faces:
    h.word(uint64(f.verts.len) or (1'u64 shl 63))
    for vi in f.verts:
      h.word(uint64(vi))
  h.finish()

## True if this exact geometry was proven free of self-intersections.
func selfIntersectionCertified*(m: PolyMesh): bool =
  m.siCert.isSome and m.siCert.get == m.geometryFingerprint()

## True if this exact geometry was proven a closed manifold.
func manifoldCertified*(m: PolyMesh): bool =
  m.manifoldCert.isSome and m.manifoldCert.get == m.geometryFingerprint()

## `(selfIntersectionCertified, manifoldCertified)` for one fingerprint pass.
func certificates*(m: PolyMesh): (bool, bool) =
  if m.siCert.isNone and m.manifoldCert.isNone:
    return (false, false)
  let fp = m.geometryFingerprint()
  (m.siCert == some(fp), m.manifoldCert == some(fp))

## Record the certificates just proven for the current geometry.
proc addCertificates*(m: var PolyMesh, selfIntersectionFree, manifold: bool) =
  if not selfIntersectionFree and not manifold:
    return
  let fp = m.geometryFingerprint()
  if selfIntersectionFree:
    m.siCert = some(fp)
  if manifold:
    m.manifoldCert = some(fp)

## True if no face from `from` on lists a vertex twice.
func facesHaveDistinctVerts*(m: PolyMesh, fromIndex: int): bool =
  for fi in min(fromIndex, m.faces.len)..<m.faces.len:
    let v = m.faces[fi].verts
    let n = v.len
    if n <= 2:
      return false
    elif n == 3:
      if v[0] == v[1] or v[1] == v[2] or v[0] == v[2]:
        return false
    else:
      for i in 1..<n:
        for j in 0..<i:
          if v[j] == v[i]:
            return false
  true

## Append an analytic surface entry and return its ID.
func addSurface*(m: var PolyMesh, surf: AnalyticSurface): uint32 =
  let id = uint32(m.surfaces.len)
  m.surfaces.add(surf)
  id

## Clear all analytic surface metadata.
proc clearSurfaces*(m: var PolyMesh) =
  m.surfaces.setLen(0)
  for f in mitems(m.faces):
    f.surface = none(SurfaceRef)

# ---------------------------------------------------------------------------
# Basic queries
# ---------------------------------------------------------------------------

func allocLineage*(m: var PolyMesh): LineageId =
  result = m.nextLineage
  m.nextLineage += 1

func addVert*(m: var PolyMesh, p: Vec3): int =
  result = m.verts.len
  m.verts.add(p)

func addFace*(m: var PolyMesh, verts: seq[int], opId: uint32, tag: Option[string] = none(string)): int =
  let lid = m.allocLineage()
  var f = newFace(verts, lid, opId)
  if tag.isSome:
    f.addTag(tag.get)
  result = m.faces.len
  m.faces.add(f)

proc addFaceWithTags*(
    m: var PolyMesh,
    verts: seq[int],
    opId: uint32,
    lineage: Option[LineageId],
    tags: seq[Tag],
): int =
  let lid =
    if lineage.isSome: lineage.get
    else: m.allocLineage()
  var f = newFace(verts, lid, opId)
  for t in tags:
    f.addTag(t)
  result = m.faces.len
  m.faces.add(f)

proc tagAllFaces*(m: var PolyMesh, tag: string) =
  for f in mitems(m.faces):
    f.addTag(tag)

func aabb*(m: PolyMesh): Aabb =
  result = emptyAabb()
  for v in m.verts:
    result.includePoint(v)

## Origin-shifted Newell's method for a translation-invariant polygon normal.
func faceNormal*(m: PolyMesh, fi: int): Vec3 =
  let fv = m.faces[fi].verts
  let n = fv.len
  if n < 3:
    return Vec3Zero
  let origin = m.verts[fv[0]]
  if n == 3:
    let e1 = m.verts[fv[1]] - origin
    let e2 = m.verts[fv[2]] - origin
    return e1.cross(e2).normalized()
  var norm = Vec3Zero
  for i in 0..<n:
    let a = m.verts[fv[i]] - origin
    let b = m.verts[fv[(i + 1) mod n]] - origin
    norm.x += (a.y - b.y) * (a.z + b.z)
    norm.y += (a.z - b.z) * (a.x + b.x)
    norm.z += (a.x - b.x) * (a.y + b.y)
  norm.normalized()

func faceArea*(m: PolyMesh, fi: int): float =
  let fv = m.faces[fi].verts
  if fv.len < 3:
    return 0.0
  var areaVec = Vec3Zero
  let v0 = m.verts[fv[0]]
  for i in 1..<(fv.len - 1):
    let e1 = m.verts[fv[i]] - v0
    let e2 = m.verts[fv[i + 1]] - v0
    areaVec = areaVec + e1.cross(e2)
  0.5 * areaVec.len()

func faceCentroid*(m: PolyMesh, fi: int): Vec3 =
  let fv = m.faces[fi].verts
  if fv.len == 0:
    return Vec3Zero
  var sum = Vec3Zero
  for vi in fv:
    sum = sum + m.verts[vi]
  sum / float(fv.len)

## Canonical undirected edge key (min_v, max_v).
func edgeKey*(a, b: int): (int, int) =
  if a < b: (a, b) else: (b, a)

proc buildAdjacency*(m: PolyMesh): EdgeAdjacency =
  var edgeFaces: Table[(int, int), seq[int]]
  var directedCounts: Table[(int, int), int]
  for fi, f in m.faces:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u == v:
        continue
      edgeFaces.mgetOrPut(edgeKey(u, v), @[]).add(fi)
      directedCounts[(u, v)] = directedCounts.getOrDefault((u, v), 0) + 1
  EdgeAdjacency(edgeFaces: edgeFaces, directedCounts: directedCounts)

## Dihedral angle in radians (0 = coplanar, pi/2 = 90 degree corner).
func dihedralAngle*(m: PolyMesh, f0, f1: int): float =
  let n0 = m.faceNormal(f0)
  let n1 = m.faceNormal(f1)
  arccos(clamp(n0.dot(n1), -1.0, 1.0))

# ---------------------------------------------------------------------------
# Triangulation
# ---------------------------------------------------------------------------

func pointInTri2d(p, a, b, c: (float, float)): bool =
  let s1 = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
  let s2 = (c[0] - b[0]) * (p[1] - b[1]) - (c[1] - b[1]) * (p[0] - b[0])
  let s3 = (a[0] - c[0]) * (p[1] - c[1]) - (a[1] - c[1]) * (p[0] - c[0])
  s1 >= -1e-12 and s2 >= -1e-12 and s3 >= -1e-12

## Triangulate face `fi` into local corner index triples.
func triangulateFaceCorners*(m: PolyMesh, fi: int): seq[array[3, int]] =
  let fv = m.faces[fi].verts
  let n = fv.len
  if n < 3:
    return @[]
  if n == 3:
    return @[[0, 1, 2]]
  if n == 4:
    let v0 = m.verts[fv[0]]
    let v1 = m.verts[fv[1]]
    let v2 = m.verts[fv[2]]
    let v3 = m.verts[fv[3]]
    let normal = m.faceNormal(fi)
    let split02Ok = (v1 - v0).cross(v2 - v0).dot(normal) >= 0.0 and
      (v2 - v0).cross(v3 - v0).dot(normal) >= 0.0
    let split13Ok = (v2 - v1).cross(v3 - v1).dot(normal) >= 0.0 and
      (v3 - v1).cross(v0 - v1).dot(normal) >= 0.0
    let use02 =
      if split02Ok and not split13Ok: true
      elif not split02Ok and split13Ok: false
      else: (v0 - v2).lenSq() <= (v1 - v3).lenSq()
    if use02:
      return @[[0, 1, 2], [0, 2, 3]]
    else:
      return @[[1, 2, 3], [1, 3, 0]]

  let normal = m.faceNormal(fi)
  if normal.lenSq() < 1e-18:
    return @[]
  let uAxis =
    if abs(normal.x) < 0.9: normal.cross(Vec3X).normalized()
    else: normal.cross(Vec3Y).normalized()
  let vAxis = normal.cross(uAxis).normalized()
  let origin = m.verts[fv[0]]

  var pts2d: seq[(float, float)]
  pts2d.setLen(n)
  for i, vi in fv:
    let d = m.verts[vi] - origin
    pts2d[i] = (d.dot(uAxis), d.dot(vAxis))

  var poly: seq[int]
  for i in 0..<n:
    poly.add(i)
  var guard = n * n + 10
  while poly.len > 3 and guard > 0:
    guard -= 1
    let mlen = poly.len
    var clipped = false
    for i in 0..<mlen:
      let prev = poly[(i + mlen - 1) mod mlen]
      let curr = poly[i]
      let next = poly[(i + 1) mod mlen]
      let a = pts2d[prev]
      let b = pts2d[curr]
      let c = pts2d[next]
      let crossVal = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
      if crossVal <= 1e-12:
        continue
      let (vPrev, vCurr, vNext) = (fv[prev], fv[curr], fv[next])
      var anyInside = false
      for j in 0..<mlen:
        let vj = fv[poly[j]]
        if vj == vPrev or vj == vCurr or vj == vNext:
          continue
        if pointInTri2d(pts2d[poly[j]], a, b, c):
          anyInside = true
          break
      if not anyInside:
        result.add([prev, curr, next])
        poly.delete(i)
        clipped = true
        break
    if not clipped:
      for i in 1..<(poly.len - 1):
        result.add([poly[0], poly[i], poly[i + 1]])
      poly.setLen(0)
      break
  if poly.len == 3:
    result.add([poly[0], poly[1], poly[2]])

## Triangulate a single face using fan (convex) or ear clipping (concave).
func triangulateFace*(m: PolyMesh, fi: int): seq[array[3, int]] =
  let fv = m.faces[fi].verts
  let n = fv.len
  if n < 3:
    return @[]
  if n == 3:
    return @[[fv[0], fv[1], fv[2]]]
  if n == 4:
    let v0 = m.verts[fv[0]]
    let v1 = m.verts[fv[1]]
    let v2 = m.verts[fv[2]]
    let v3 = m.verts[fv[3]]
    let normal = m.faceNormal(fi)
    let split02Ok = (v1 - v0).cross(v2 - v0).dot(normal) >= 0.0 and
      (v2 - v0).cross(v3 - v0).dot(normal) >= 0.0
    let split13Ok = (v2 - v1).cross(v3 - v1).dot(normal) >= 0.0 and
      (v3 - v1).cross(v0 - v1).dot(normal) >= 0.0
    let use02 =
      if split02Ok and not split13Ok: true
      elif not split02Ok and split13Ok: false
      else: (v0 - v2).lenSq() <= (v1 - v3).lenSq()
    if use02:
      return @[[fv[0], fv[1], fv[2]], [fv[0], fv[2], fv[3]]]
    else:
      return @[[fv[1], fv[2], fv[3]], [fv[1], fv[3], fv[0]]]

  let normal = m.faceNormal(fi)
  if normal.lenSq() < 1e-18:
    return @[]
  let uAxis =
    if abs(normal.x) < 0.9: normal.cross(Vec3X).normalized()
    else: normal.cross(Vec3Y).normalized()
  let vAxis = normal.cross(uAxis).normalized()
  let origin = m.verts[fv[0]]

  # A template, not a closure: a closure here captures the whole `m` and its
  # environment copy costs more than the triangulation itself.
  template proj(vi: int): (float, float) =
    block:
      let d = m.verts[vi] - origin
      (d.dot(uAxis), d.dot(vAxis))

  var poly: seq[int] = fv
  var guard = poly.len * poly.len + 10
  while poly.len > 3 and guard > 0:
    guard -= 1
    let mlen = poly.len
    var clipped = false
    for i in 0..<mlen:
      let prev = poly[(i + mlen - 1) mod mlen]
      let curr = poly[i]
      let next = poly[(i + 1) mod mlen]
      let a = proj(prev)
      let b = proj(curr)
      let c = proj(next)
      let crossVal = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
      if crossVal <= 1e-12:
        continue
      var anyInside = false
      for j in 0..<mlen:
        let vj = poly[j]
        if vj == prev or vj == curr or vj == next:
          continue
        if pointInTri2d(proj(vj), a, b, c):
          anyInside = true
          break
      if not anyInside:
        result.add([prev, curr, next])
        poly.delete(i)
        clipped = true
        break
    if not clipped:
      for i in 1..<(poly.len - 1):
        result.add([poly[0], poly[i], poly[i + 1]])
      poly.setLen(0)
      break
  if poly.len == 3:
    result.add([poly[0], poly[1], poly[2]])

# ---------------------------------------------------------------------------
# Normals
# ---------------------------------------------------------------------------

## Per-face-corner shading normals in flat contiguous buffers, where face
## `fi`'s corner normals occupy `normals[offsets[fi]..<offsets[fi + 1]]`.
proc computeCornerNormalsFlat*(m: PolyMesh): (seq[Vec3], seq[int]) =
  let nf = m.faces.len
  var faceOffsets: seq[int] = newSeqOfCap[int](nf + 1)
  var totalCorners = 0
  faceOffsets.add(0)
  for f in m.faces:
    totalCorners += f.verts.len
    faceOffsets.add(totalCorners)

  var faceN: seq[Vec3]
  faceN.setLen(nf)
  for fi in 0..<nf:
    faceN[fi] = m.faceNormal(fi)
  var anyDegen = false
  for n in faceN:
    if n.lenSq() <= 1e-18:
      anyDegen = true
      break

  if m.smoothAngleDeg.isNone and not anyDegen:
    var flat = newSeqOfCap[Vec3](totalCorners)
    for fi, f in m.faces:
      let n = faceN[fi]
      for _ in 0..<f.verts.len:
        flat.add(n)
    return (flat, faceOffsets)

  let cosThresh =
    if m.smoothAngleDeg.isSome: some(cos(toRadians(clamp(m.smoothAngleDeg.get, 0.0, 180.0))))
    else: none(float)
  var faceAreaBuf: seq[float]
  if m.weightedNormals or anyDegen:
    faceAreaBuf.setLen(nf)
    for fi in 0..<nf:
      faceAreaBuf[fi] = fmax(m.faceArea(fi), 1e-12)
  else:
    faceAreaBuf = newSeq[float](nf)
    for i in 0..<nf:
      faceAreaBuf[i] = 1.0

  # Flat CSR vertex -> incident (faceIdx, globalCornerIdx) table.
  let nv = m.verts.len
  var vPtr = newSeq[uint32](nv + 1)
  for f in m.faces:
    for vi in f.verts:
      if vi < nv:
        vPtr[vi + 1] += 1
  for i in 0..<nv:
    vPtr[i + 1] += vPtr[i]
  var vFill = vPtr
  var vInc = newSeq[(uint32, uint32)](int(vPtr[nv]))
  for fi, f in m.faces:
    let base = faceOffsets[fi]
    for ci, vi in f.verts:
      if vi < nv:
        let slot = int(vFill[vi])
        vInc[slot] = (uint32(fi), uint32(base + ci))
        vFill[vi] += 1

  var cornerWeightedN = newSeq[Vec3](totalCorners)
  var fnValid = newSeq[bool](nf)
  for fi, f in m.faces:
    let fn0 = faceN[fi]
    if fn0.lenSq() <= 1e-18:
      continue
    fnValid[fi] = true
    if cosThresh.isSome:
      let base = faceOffsets[fi]
      let k = f.verts.len
      let wBase = if m.weightedNormals: faceAreaBuf[fi] else: 1.0
      for ci in 0..<k:
        var w = wBase
        if k >= 3:
          let p = m.verts[f.verts[ci]]
          let prev = m.verts[f.verts[(ci + k - 1) mod k]]
          let next = m.verts[f.verts[(ci + 1) mod k]]
          let e1 = (prev - p).normalized()
          let e2 = (next - p).normalized()
          let ang = fmax(arccos(clamp(e1.dot(e2), -1.0, 1.0)), 1e-4)
          w *= ang
        cornerWeightedN[base + ci] = fn0 * w

  let incidentFallback = proc(vi: int): Vec3 =
    var acc = Vec3Zero
    if vi < nv:
      for j in int(vPtr[vi])..<int(vPtr[vi + 1]):
        let nfi = int(vInc[j][0])
        if fnValid[nfi]:
          acc = acc + faceN[nfi] * faceAreaBuf[nfi]
    acc

  var flat = newSeqOfCap[Vec3](totalCorners)
  for fi, f in m.faces:
    let fn0 = faceN[fi]
    let fn0Valid = fnValid[fi]
    for vi in f.verts:
      var acc = Vec3Zero
      if cosThresh.isSome:
        let thresh = cosThresh.get - 1e-6
        if fn0Valid and vi < nv:
          for j in int(vPtr[vi])..<int(vPtr[vi + 1]):
            let nfi = int(vInc[j][0])
            let ngci = int(vInc[j][1])
            if fnValid[nfi] and fn0.dot(faceN[nfi]) >= thresh:
              acc = acc + cornerWeightedN[ngci]
      elif fn0Valid:
        acc = fn0

      var n: Vec3
      if acc.lenSq() > 1e-18:
        n = acc.normalized()
      elif fn0Valid:
        n = fn0.normalized()
      else:
        let fb = incidentFallback(vi)
        if fb.lenSq() > 1e-18:
          n = fb.normalized()
        else:
          var faceFb = Vec3Zero
          for ovi in f.verts:
            faceFb = faceFb + incidentFallback(ovi)
          if faceFb.lenSq() > 1e-18:
            n = faceFb.normalized()
          else:
            n = Vec3Z
      flat.add(n)
  (flat, faceOffsets)

## Per-face-corner shading normals as nested sequences.
func computeCornerNormals*(m: PolyMesh): seq[seq[Vec3]] =
  let (flat, offsets) = m.computeCornerNormalsFlat()
  result.setLen(m.faces.len)
  for fi in 0..<m.faces.len:
    result[fi] = flat[offsets[fi]..<offsets[fi + 1]]

# ---------------------------------------------------------------------------
# Transforms
# ---------------------------------------------------------------------------

proc translate*(m: var PolyMesh, delta: Vec3) =
  let hadMf = m.manifoldCertified()
  for v in mitems(m.verts):
    v = v + delta
  for s in mitems(m.surfaces):
    s = s.translated(delta)
  if hadMf:
    var allFinite = true
    for v in m.verts:
      if not v.isFinite:
        allFinite = false
        break
    if allFinite:
      m.addCertificates(false, true)

proc scale*(m: var PolyMesh, s: Vec3) =
  for v in mitems(m.verts):
    v.x *= s.x
    v.y *= s.y
    v.z *= s.z
  if m.surfaces.len > 0:
    var valid = newSeqOfCap[bool](m.surfaces.len)
    for surf in mitems(m.surfaces):
      let next = surf.scaled(s)
      if next.isSome:
        surf = next.get
        valid.add(true)
      else:
        valid.add(false)
    if valid.contains(false):
      for f in mitems(m.faces):
        if f.surface.isSome:
          let id = int(f.surface.get.id)
          if id >= valid.len or not valid[id]:
            f.surface = none(SurfaceRef)
  # Flip vertex winding if an odd number of negative scale axes.
  if s.x * s.y * s.z < 0.0:
    for f in mitems(m.faces):
      reverse(f.verts)
      if f.uvs.len == f.verts.len:
        reverse(f.uvs)
      if f.colors.len == f.verts.len:
        reverse(f.colors)

proc rotateDeg*(m: var PolyMesh, rx, ry, rz: float) =
  let hadMf = m.manifoldCertified()
  let mat = eulerXyzDegMatrix(rx, ry, rz)
  for v in mitems(m.verts):
    v = v.mulMat3(mat)
  for s in mitems(m.surfaces):
    s = s.rotatedMat3(mat)
  if hadMf:
    var allFinite = true
    for v in m.verts:
      if not v.isFinite:
        allFinite = false
        break
    if allFinite:
      m.addCertificates(false, true)

proc flipWinding*(m: var PolyMesh) =
  for f in mitems(m.faces):
    reverse(f.verts)
    if f.uvs.len == f.verts.len:
      reverse(f.uvs)
    if f.colors.len == f.verts.len:
      reverse(f.colors)
    if f.surface.isSome:
      f.surface = some(f.surface.get.flipped())

func signedVolume*(m: PolyMesh): float =
  let origin = if m.verts.len > 0: m.verts[0] else: Vec3Zero
  var vol6 = 0.0
  for fi in 0..<m.faces.len:
    for tri in m.triangulateFace(fi):
      let va = m.verts[tri[0]] - origin
      let vb = m.verts[tri[1]] - origin
      let vc = m.verts[tri[2]] - origin
      vol6 += va.dot(vb.cross(vc))
  vol6 / 6.0

proc ensureOutwardWinding*(m: var PolyMesh): bool =
  if m.signedVolume() < 0.0:
    m.flipWinding()
    true
  else:
    false

# ---------------------------------------------------------------------------
# Weld
# ---------------------------------------------------------------------------

type
  WeldRemap* = object
    verts*: seq[Vec3]
    remap*: seq[int]
    indexAttempts*: int
    indexedAt*: Option[int]

  WeldIndex* = object
    h: float
    heads: Table[(int64, int64), int]
    prev: seq[int]
    lastX: float

proc insert(idx: var WeldIndex, p: Vec3, i: int)

## Long enough that ordinary sweeps never pay the index's hashing cost.
const WeldScanWindow = 2048

proc initWeldIndex*(verts: seq[Vec3], tol: float, reps: seq[Vec3]): Option[WeldIndex] =
  let h = 4.0 * tol
  if not tol.isFinite or tol <= 0.0 or classify(tol * tol) != fcNormal or not h.isFinite:
    return none(WeldIndex)
  let limit = float(1'u64 shl 40)
  for p in verts:
    let y = p.y / h
    let z = p.z / h
    if not (p.isFinite and y.isFinite and z.isFinite and abs(y) <= limit and abs(z) <= limit):
      return none(WeldIndex)
  var index = WeldIndex(
    h: h,
    heads: initTable[(int64, int64), int](),
    prev: newSeqOfCap[int](reps.len),
    lastX: if reps.len > 0: reps[^1].x else: NegInf,
  )
  for i, p in reps:
    index.insert(p, i)
  some(index)

proc key(idx: WeldIndex, p: Vec3): (int64, int64) =
  (int64(floor(p.y / idx.h)), int64(floor(p.z / idx.h)))

proc insert(idx: var WeldIndex, p: Vec3, i: int) =
  doAssert idx.prev.len == i
  let previous = idx.heads.getOrDefault(idx.key(p), -1)
  idx.heads[idx.key(p)] = i
  idx.prev.add(previous)
  idx.lastX = p.x

proc find(idx: WeldIndex, p: Vec3, reps: seq[Vec3], tol, tolSq: float): Option[int] =
  if p.x - idx.lastX > tol:
    return none(int)
  let (y, z) = idx.key(p)
  var found = -1
  for dy in -1..1:
    for dz in -1..1:
      var k = idx.heads.getOrDefault((y + int64(dy), z + int64(dz)), -1)
      while k != -1:
        let q = reps[k]
        if p.x - q.x > tol:
          break
        if (p - q).lenSq() <= tolSq:
          # The latest emitted representative wins, not the first bucket visited.
          found = if found == -1: k else: max(found, k)
          break
        k = idx.prev[k]
  if found == -1: none(int) else: some(found)

proc weldRemap*(verts: seq[Vec3], tol: float): WeldRemap =
  let nv = verts.len
  let tolSq = tol * tol
  var order: seq[(float, uint32)] = newSeqOfCap[(float, uint32)](nv)
  for i, v in verts:
    order.add((v.x, uint32(i)))
  order.sort(proc(a, b: (float, uint32)): int =
    result = totalCmp(a[0], b[0])
    if result == 0:
      let va = verts[int(a[1])]
      let vb = verts[int(b[1])]
      result = totalCmp(va.y, vb.y)
      if result == 0:
        result = totalCmp(va.z, vb.z)
        if result == 0:
          result = cmp(a[1], b[1])
  )

  var remap = newSeq[int](nv)
  var newVerts = newSeqOfCap[Vec3](nv)
  var index: Option[WeldIndex] = none(WeldIndex)
  var mayIndex = true
  var indexAttempts = 0
  var indexedAt: Option[int] = none(int)
  for item in order:
    let origI = int(item[1])
    let p = verts[origI]
    var found = -1
    if index.isSome:
      let r = index.get.find(p, newVerts, tol, tolSq)
      if r.isSome:
        found = r.get
    else:
      let start = newVerts.len
      var k = start
      while k > 0:
        k -= 1
        let q = newVerts[k]
        if p.x - q.x > tol:
          break
        if (p - q).lenSq() <= tolSq:
          found = k
          break
      if found == -1 and mayIndex and start - k >= WeldScanWindow:
        mayIndex = false
        inc indexAttempts
        index = initWeldIndex(verts, tol, newVerts)
        if index.isSome:
          indexedAt = some(newVerts.len)
    if found != -1:
      remap[origI] = found
    else:
      let ni = newVerts.len
      newVerts.add(p)
      if index.isSome:
        index.get.insert(p, ni)
      remap[origI] = ni
  WeldRemap(verts: newVerts, remap: remap, indexAttempts: indexAttempts, indexedAt: indexedAt)

proc compactUnusedVerts*(m: var PolyMesh)

## Weld vertices within `tol` using a deterministic X-sorted sweep, drop
## degenerate faces, and compact vertices.
proc weldAndClean*(m: var PolyMesh, tol: float) =
  let nv = m.verts.len
  if nv == 0:
    return
  let wr = weldRemap(m.verts, tol)
  m.verts = wr.verts
  var cleanFaces = newSeqOfCap[Face](m.faces.len)
  for f0 in m.faces:
    var f = f0
    let hasUvs = f.uvs.len == f.verts.len
    let hasColors = f.colors.len == f.verts.len
    var dedup: seq[int]
    var dedupUvs = newSeqOfCap[array[2, float32]](f.uvs.len)
    var dedupColors = newSeqOfCap[array[4, float32]](f.colors.len)
    for idx, vi in f.verts:
      let nvi = wr.remap[vi]
      if dedup.len == 0 or dedup[^1] != nvi:
        dedup.add(nvi)
        if hasUvs:
          dedupUvs.add(f.uvs[idx])
        if hasColors:
          dedupColors.add(f.colors[idx])
    if dedup.len > 1 and dedup[0] == dedup[^1]:
      discard dedup.pop()
      if hasUvs:
        discard dedupUvs.pop()
      if hasColors:
        discard dedupColors.pop()
    if dedup.len < 3:
      continue
    f.verts = dedup
    if hasUvs:
      f.uvs = dedupUvs
    if hasColors:
      f.colors = dedupColors
    let v0 = m.verts[f.verts[0]]
    var area2 = Vec3Zero
    for k in 1..<(f.verts.len - 1):
      area2 = area2 + (m.verts[f.verts[k]] - v0).cross(m.verts[f.verts[k + 1]] - v0)
    if area2.lenSq() > 1e-24:
      cleanFaces.add(f)
  m.faces = cleanFaces
  m.compactUnusedVerts()

proc compactUnusedVerts*(m: var PolyMesh) =
  var used = newSeq[bool](m.verts.len)
  for f in m.faces:
    for vi in f.verts:
      if vi < used.len:
        used[vi] = true
  var allUsed = true
  for u in used:
    if not u:
      allUsed = false
      break
  if allUsed:
    return
  var remap = newSeq[int](m.verts.len)
  for i in 0..<remap.len:
    remap[i] = -1
  var newVerts = newSeqOfCap[Vec3](m.verts.len)
  for i, u in used:
    if u:
      remap[i] = newVerts.len
      newVerts.add(m.verts[i])
  m.verts = newVerts
  for f in mitems(m.faces):
    for vi in mitems(f.verts):
      vi = remap[vi]

func addMaterial*(m: var PolyMesh, mat: Material): uint16

## Merge another mesh's geometry, materials, and analytic surfaces into self.
proc appendMesh*(m: var PolyMesh, other: PolyMesh) =
  let offset = m.verts.len
  m.verts.add(other.verts)
  let surfOffset = uint32(m.surfaces.len)
  m.surfaces.add(other.surfaces)
  var defaultOtherMat = -1
  if other.materials.len == 0 and m.materials.len > 0 and other.faces.len > 0:
    defaultOtherMat = int(m.addMaterial(defaultMaterial()))
  var matRemap: seq[uint16]
  if other.materials.len > 0:
    if m.materials.len == 0 and m.faces.len > 0:
      m.materials.add(defaultMaterial())
    for mat in other.materials:
      matRemap.add(m.addMaterial(mat))
  for f0 in other.faces:
    var nf = f0
    for vi in mitems(nf.verts):
      vi += offset
    if matRemap.len > 0:
      nf.matId = if int(nf.matId) < matRemap.len: matRemap[int(nf.matId)] else: 0
    elif defaultOtherMat != -1:
      nf.matId = uint16(defaultOtherMat)
    if nf.surface.isSome:
      let sr = nf.surface.get
      nf.surface = some(newSurfaceRef(sr.id + surfOffset, sr.sameSense))
    nf.lineage = m.allocLineage()
    m.faces.add(nf)

func tagHistogram*(m: PolyMesh): OrderedTable[string, int] =
  ## Count faces per tag, iterated in sorted key order (Rust returns BTreeMap).
  var counts: Table[string, int]
  for f in m.faces:
    for t in f.tags:
      counts[t] = counts.getOrDefault(t, 0) + 1
  var keys: seq[string] = newSeqOfCap[string](counts.len)
  for k in counts.keys:
    keys.add(k)
  keys.sort()
  result = initOrderedTable[string, int](counts.len)
  for k in keys:
    result[k] = counts[k]

# ---------------------------------------------------------------------------
# Materials
# ---------------------------------------------------------------------------

## Register a PBR material, deduplicating by value, and return its slot index.
func addMaterial*(m: var PolyMesh, mat: Material): uint16 =
  for pos, existing in m.materials:
    if existing == mat:
      return uint16(pos)
  let idx = uint16(m.materials.len)
  m.materials.add(mat)
  idx

## Triangulate every face, preserving UVs/colors when their lengths match.
proc triangulated*(m: PolyMesh): PolyMesh =
  var res = newPolyMesh()
  res.verts = m.verts
  res.materials = m.materials
  res.smoothAngleDeg = m.smoothAngleDeg
  res.weightedNormals = m.weightedNormals
  res.pivot = m.pivot
  res.surfaces = m.surfaces
  res.nextLineage = m.nextLineage
  for fi, f in m.faces:
    let hasUvs = f.uvs.len == f.verts.len
    let hasColors = f.colors.len == f.verts.len
    if hasUvs or hasColors:
      for tri in m.triangulateFaceCorners(fi):
        let vs = @[f.verts[tri[0]], f.verts[tri[1]], f.verts[tri[2]]]
        var nf = newFace(vs, f.lineage, f.opId)
        nf.tags = f.tags
        nf.matId = f.matId
        if hasUvs:
          nf.uvs = @[f.uvs[tri[0]], f.uvs[tri[1]], f.uvs[tri[2]]]
        if hasColors:
          nf.colors = @[f.colors[tri[0]], f.colors[tri[1]], f.colors[tri[2]]]
        nf.surface = f.surface
        res.faces.add(nf)
    else:
      for tri in m.triangulateFace(fi):
        let vs = @[tri[0], tri[1], tri[2]]
        var nf = newFace(vs, f.lineage, f.opId)
        nf.tags = f.tags
        nf.matId = f.matId
        nf.surface = f.surface
        res.faces.add(nf)
  res

# ---------------------------------------------------------------------------
# Pivot resolution
# ---------------------------------------------------------------------------

## Resolve the pivot to a point in model coordinates for `m`.
func resolve*(p: Pivot, m: PolyMesh): Vec3 =
  case p.kind
  of pkOrigin: Vec3Zero
  of pkPoint: vec3(p.point[0], p.point[1], p.point[2])
  of pkCenter, pkBase:
    if m.verts.len == 0:
      return Vec3Zero
    let bb = m.aabb()
    let c = (bb.min + bb.max) * 0.5
    if p.kind == pkBase: vec3(c.x, c.y, bb.min.z) else: c

## Short label used in diagnostics and glTF extras.
func label*(p: Pivot): string =
  case p.kind
  of pkOrigin: "origin"
  of pkCenter: "center"
  of pkBase: "base"
  of pkPoint:
    if p.pointLabel.len > 0: p.pointLabel
    else: "(" & rustFloat(p.point[0]) & ", " & rustFloat(p.point[1]) & ", " & rustFloat(p.point[2]) & ")"
