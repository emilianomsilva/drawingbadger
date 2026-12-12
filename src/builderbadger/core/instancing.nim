## Structural/geometric scene deduplication, glTF TRS recovery, and a tiny
## quantized (`int4`) export-packaging decision model.
##
## Port of `drawingbadger-core/src/instancing.rs`.

import std/[math, options, tables]
import ./[mesh, vecmath]

# ---------------------------------------------------------------------------
# TRS transform
# ---------------------------------------------------------------------------

## glTF-ready Translation / Rotation (unit quaternion `[x,y,z,w]`) / Scale.
type
  Trs* = object
    translation*: array[3, float]
    ## Unit quaternion `[x, y, z, w]` (glTF 2.0 order).
    rotation*: array[4, float]
    scale*: array[3, float]

  MatchKind = enum
    mkIdentical, mkTranslation, mkRigidScale

const TrsIdentity* = Trs(
  translation: [0.0, 0.0, 0.0],
  rotation: [0.0, 0.0, 0.0, 1.0],
  scale: [1.0, 1.0, 1.0],
)

func hasTranslation*(self: Trs): bool
func hasRotation*(self: Trs): bool
func hasScale*(self: Trs): bool
func isIdentity*(self: Trs): bool

func fromTranslation*(t: Vec3): Trs =
  Trs(
    translation: [t.x, t.y, t.z],
    rotation: [0.0, 0.0, 0.0, 1.0],
    scale: [1.0, 1.0, 1.0],
  )

func mat3Det(m: array[3, array[3, float]]): float =
  m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
    m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])

func mat3Mul(a, b: array[3, array[3, float]]): array[3, array[3, float]] =
  for i in 0..2:
    for j in 0..2:
      result[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]

func mat3Inv(m: array[3, array[3, float]]): Option[array[3, array[3, float]]] =
  let det = mat3Det(m)
  if not det.isFinite or abs(det) <= 1e-18:
    return none(array[3, array[3, float]])
  let invD = 1.0 / det
  some([
    [
      (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * invD,
      (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * invD,
      (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * invD,
    ],
    [
      (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * invD,
      (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * invD,
      (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * invD,
    ],
    [
      (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * invD,
      (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * invD,
      (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * invD,
    ],
  ])

## Convert proper 3x3 rotation matrix to unit quaternion `[x, y, z, w]`
## (Shepperd's method).
func mat3ToQuat*(m: array[3, array[3, float]]): array[4, float] =
  let tr = m[0][0] + m[1][1] + m[2][2]
  var x, y, z, w: float
  if tr > 0.0:
    let s = sqrt(tr + 1.0) * 2.0
    x = (m[2][1] - m[1][2]) / s
    y = (m[0][2] - m[2][0]) / s
    z = (m[1][0] - m[0][1]) / s
    w = 0.25 * s
  elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
    let s = sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
    x = 0.25 * s
    y = (m[0][1] + m[1][0]) / s
    z = (m[0][2] + m[2][0]) / s
    w = (m[2][1] - m[1][2]) / s
  elif m[1][1] > m[2][2]:
    let s = sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
    x = (m[0][1] + m[1][0]) / s
    y = 0.25 * s
    z = (m[1][2] + m[2][1]) / s
    w = (m[0][2] - m[2][0]) / s
  else:
    let s = sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
    x = (m[0][2] + m[2][0]) / s
    y = (m[1][2] + m[2][1]) / s
    z = 0.25 * s
    w = (m[1][0] - m[0][1]) / s
  let len = sqrt(x * x + y * y + z * z + w * w)
  if len > 1e-12:
    let inv = 1.0 / len
    x *= inv
    y *= inv
    z *= inv
    w *= inv
  else:
    return [0.0, 0.0, 0.0, 1.0]
  # Canonical hemisphere (w >= 0) so identical rotations give identical quaternions.
  if w < 0.0:
    [-x, -y, -z, -w]
  else:
    [x, y, z, w]

func quatToMat3*(q: array[4, float]): array[3, array[3, float]] =
  let (x, y, z, w) = (q[0], q[1], q[2], q[3])
  let x2 = x + x
  let y2 = y + y
  let z2 = z + z
  let xx = x * x2
  let xy = x * y2
  let xz = x * z2
  let yy = y * y2
  let yz = y * z2
  let zz = z * z2
  let wx = w * x2
  let wy = w * y2
  let wz = w * z2
  [
    [1.0 - (yy + zz), xy - wz, xz + wy],
    [xy + wz, 1.0 - (xx + zz), yz - wx],
    [xz - wy, yz + wx, 1.0 - (xx + yy)],
  ]

## Construct from Drawingbadger's exact Euler XYZ degrees, scale, and translation:
## applies scale -> Euler XYZ rotation -> translation (`p' = R * (s * p) + t`).
func fromTranslationRotDegScale*(t, rotDeg, scale: Vec3): Trs =
  let r = eulerXyzDegMatrix(rotDeg.x, rotDeg.y, rotDeg.z)
  let q = mat3ToQuat(r)
  Trs(translation: [t.x, t.y, t.z], rotation: q, scale: [scale.x, scale.y, scale.z])

## Extract exact glTF `Trs` (`L = R * diag(s)`) from a 3x3 linear matrix and
## translation. Returns `none` if the matrix is singular, reflected, or sheared.
func fromMat3Translation*(l: array[3, array[3, float]], t: Vec3): Option[Trs] =
  let det = mat3Det(l)
  if not det.isFinite or det <= 1e-12:
    return none(Trs)
  let c0 = vec3(l[0][0], l[1][0], l[2][0])
  let c1 = vec3(l[0][1], l[1][1], l[2][1])
  let c2 = vec3(l[0][2], l[1][2], l[2][2])
  let sx = c0.len
  let sy = c1.len
  let sz = c2.len
  if sx <= 1e-9 or sy <= 1e-9 or sz <= 1e-9:
    return none(Trs)
  let r0 = c0 * (1.0 / sx)
  let r1 = c1 * (1.0 / sy)
  let r2 = c2 * (1.0 / sz)

  # Reject shear: columns of R must be mutually orthogonal and right-handed.
  if abs(r0.dot(r1)) > 1e-3 or abs(r0.dot(r2)) > 1e-3 or abs(r1.dot(r2)) > 1e-3:
    return none(Trs)
  if r0.cross(r1).dot(r2) < 0.999:
    return none(Trs)

  # Orthonormalize cleanly via Gram-Schmidt polish for an exact unit quaternion.
  let u0 = r0.normalized
  let u1 = (r1 - u0 * u0.dot(r1)).normalized
  let u2 = u0.cross(u1).normalized
  let r = [
    [u0.x, u1.x, u2.x],
    [u0.y, u1.y, u2.y],
    [u0.z, u1.z, u2.z],
  ]
  let q = mat3ToQuat(r)
  some(Trs(translation: [t.x, t.y, t.z], rotation: q, scale: [sx, sy, sz]))

func rotationMat3*(self: Trs): array[3, array[3, float]] =
  quatToMat3(self.rotation)

func linearMat3*(self: Trs): array[3, array[3, float]] =
  let r = self.rotationMat3
  let (sx, sy, sz) = (self.scale[0], self.scale[1], self.scale[2])
  [
    [r[0][0] * sx, r[0][1] * sy, r[0][2] * sz],
    [r[1][0] * sx, r[1][1] * sy, r[1][2] * sz],
    [r[2][0] * sx, r[2][1] * sy, r[2][2] * sz],
  ]

func applyPoint*(self: Trs, p: Vec3): Vec3 =
  let sp = vec3(p.x * self.scale[0], p.y * self.scale[1], p.z * self.scale[2])
  let r = self.rotationMat3
  let rp = sp.mulMat3(r)
  vec3(
    rp.x + self.translation[0],
    rp.y + self.translation[1],
    rp.z + self.translation[2],
  )

## Conservatively transform an AABB by transforming all 8 corners.
func transformAabb*(self: Trs, bb: Aabb): Aabb =
  if not bb.isValid:
    return bb
  result = emptyAabb()
  for x in [bb.min.x, bb.max.x]:
    for y in [bb.min.y, bb.max.y]:
      for z in [bb.min.z, bb.max.z]:
        result.includePoint(self.applyPoint(vec3(x, y, z)))

## Compose `self * inner` (applying `inner` first, then `self`). Returns `none`
## if the composition introduces shear.
func compose*(self, inner: Trs): Option[Trs] =
  if self.isIdentity:
    return some(inner)
  if inner.isIdentity:
    return some(self)
  let lA = self.linearMat3
  let lB = inner.linearMat3
  let l = mat3Mul(lA, lB)
  let tb = vec3(inner.translation[0], inner.translation[1], inner.translation[2])
  let t = tb.mulMat3(lA) +
    vec3(self.translation[0], self.translation[1], self.translation[2])
  fromMat3Translation(l, t)

## Convert Z-up model-unit TRS to glTF coordinate space (`yup`, `unitScale`).
func toGltfSpace*(self: Trs, yup: bool, unitScale: float): Trs =
  if not yup:
    return Trs(
      translation: [
        self.translation[0] * unitScale,
        self.translation[1] * unitScale,
        self.translation[2] * unitScale,
      ],
      rotation: self.rotation,
      scale: self.scale,
    )
  let t = [
    self.translation[0] * unitScale,
    self.translation[2] * unitScale,
    -self.translation[1] * unitScale,
  ]
  let s = [self.scale[0], self.scale[2], self.scale[1]]
  let q =
    if self.hasRotation:
      # Exact C * R * C^T for C = [[1,0,0],[0,0,1],[0,-1,0]].
      let r = self.rotationMat3
      let rYup = [
        [r[0][0], r[0][2], -r[0][1]],
        [r[2][0], r[2][2], -r[2][1]],
        [-r[1][0], -r[1][2], r[1][1]],
      ]
      mat3ToQuat(rYup)
    else:
      [0.0, 0.0, 0.0, 1.0]
  Trs(translation: t, rotation: q, scale: s)

func hasTranslation*(self: Trs): bool =
  abs(self.translation[0]) > 1e-9 or abs(self.translation[1]) > 1e-9 or
    abs(self.translation[2]) > 1e-9

func hasRotation*(self: Trs): bool =
  abs(self.rotation[0]) > 1e-7 or abs(self.rotation[1]) > 1e-7 or
    abs(self.rotation[2]) > 1e-7 or abs(abs(self.rotation[3]) - 1.0) > 1e-7

func hasScale*(self: Trs): bool =
  abs(self.scale[0] - 1.0) > 1e-7 or abs(self.scale[1] - 1.0) > 1e-7 or
    abs(self.scale[2] - 1.0) > 1e-7

func isNonuniformScale*(self: Trs): bool =
  abs(self.scale[0] - self.scale[1]) > 1e-5 or abs(self.scale[0] - self.scale[2]) > 1e-5

func isIdentity*(self: Trs): bool =
  not self.hasTranslation and not self.hasRotation and not self.hasScale

## Transformed copy of `m` with this TRS baked into vertex positions.
func transformMesh*(self: Trs, m: PolyMesh): PolyMesh =
  if self.isIdentity:
    return m
  result = m
  let l = self.linearMat3
  let t = vec3(self.translation[0], self.translation[1], self.translation[2])
  for v in mitems(result.verts):
    v = v.mulMat3(l) + t
  if self.scale[0] * self.scale[1] * self.scale[2] < 0.0:
    result.flipWinding()

# ---------------------------------------------------------------------------
# Layer 1: O(V) deduplication
# ---------------------------------------------------------------------------

type
  MeshSignature = object
    nVerts: int
    nFaces: int
    smoothBits: uint64
    weightedNormals: bool
    matHash: uint64
    topoUvHash: uint64

func fnvMix(h0: uint64, v: uint64): uint64 =
  var h = h0 xor v
  h = h * 0x100000001b3'u64
  h

func float32Bits(f: float32): uint64 =
  cast[uint32](f)

func float64Bits(f: float): uint64 =
  cast[uint64](f)

proc computeMeshSignature(m: PolyMesh): MeshSignature =
  const FnvOffset = 0xcbf29ce484222325'u64

  var matHash = FnvOffset
  matHash = fnvMix(matHash, uint64(m.materials.len))
  for mat in m.materials:
    for b in mat.name:
      matHash = fnvMix(matHash, uint64(uint8(ord(b))))
    for c in mat.color:
      matHash = fnvMix(matHash, float32Bits(c))
    matHash = fnvMix(matHash, float32Bits(mat.metallic))
    matHash = fnvMix(matHash, float32Bits(mat.roughness))
    for e in mat.emissive:
      matHash = fnvMix(matHash, float32Bits(e))
    matHash = fnvMix(matHash, float32Bits(mat.emissiveStrength))
    matHash = fnvMix(matHash, float32Bits(mat.transmission))
    matHash = fnvMix(matHash, float32Bits(mat.ior))
    matHash = fnvMix(matHash, uint64(ord(mat.doubleSided)))

  var topoUvHash = FnvOffset
  for f in m.faces:
    topoUvHash = fnvMix(topoUvHash, uint64(f.verts.len))
    topoUvHash = fnvMix(topoUvHash, uint64(f.matId))
    for vi in f.verts:
      topoUvHash = fnvMix(topoUvHash, uint64(vi))
    topoUvHash = fnvMix(topoUvHash, uint64(f.uvs.len))
    for uv in f.uvs:
      let uq = uint64(int64(round(uv[0] * 1e4'f32)))
      let vq = uint64(int64(round(uv[1] * 1e4'f32)))
      topoUvHash = fnvMix(topoUvHash, uq)
      topoUvHash = fnvMix(topoUvHash, vq)
    topoUvHash = fnvMix(topoUvHash, uint64(f.colors.len))
    for c in f.colors:
      for ch in c:
        let cq = uint64(int64(round(ch * 1e4'f32)))
        topoUvHash = fnvMix(topoUvHash, cq)

  MeshSignature(
    nVerts: m.verts.len,
    nFaces: m.faces.len,
    smoothBits:
      if m.smoothAngleDeg.isSome: float64Bits(m.smoothAngleDeg.get)
      else: high(uint64),
    weightedNormals: m.weightedNormals,
    matHash: matHash,
    topoUvHash: topoUvHash,
  )

type CanonicalFrame = (array[4, int], array[3, array[3, float]], float)

## Select 4 well-conditioned spanning vertex indices using greedy
## max-distance / max-area / max-volume selection with a 1.01 tie margin.
proc selectCanonicalFrame(m: PolyMesh): Option[CanonicalFrame] =
  let nv = m.verts.len
  if nv < 4:
    return none(CanonicalFrame)
  let bb = m.aabb()
  let diag = bb.size.len
  if diag <= 1e-12:
    return none(CanonicalFrame)

  let i0 = 0
  let p0 = m.verts[i0]

  var i1 = 0
  var bestD1 = 0.0
  for i, p in m.verts:
    let d2 = (p - p0).lenSq
    if d2 > bestD1 * 1.01:
      bestD1 = d2
      i1 = i
  if bestD1 <= 1e-18 * diag * diag:
    return none(CanonicalFrame)
  let e1 = m.verts[i1] - p0

  var i2 = 0
  var bestA2 = 0.0
  for i, p in m.verts:
    let a2 = e1.cross(p - p0).lenSq
    if a2 > bestA2 * 1.01:
      bestA2 = a2
      i2 = i
  if bestA2 <= 1e-18 * diag * diag * diag * diag:
    return none(CanonicalFrame)
  let e2 = m.verts[i2] - p0
  let n12 = e1.cross(e2)

  var i3 = 0
  var bestV = 0.0
  for i, p in m.verts:
    let v = abs(n12.dot(p - p0))
    if v > bestV * 1.01:
      bestV = v
      i3 = i
  if bestV <= 1e-12 * diag * diag * diag:
    return none(CanonicalFrame)
  let e3 = m.verts[i3] - p0

  let a = [
    [e1.x, e2.x, e3.x],
    [e1.y, e2.y, e3.y],
    [e1.z, e2.z, e3.z],
  ]
  let aInv = mat3Inv(a)
  if aInv.isNone:
    return none(CanonicalFrame)
  some(([i0, i1, i2, i3], aInv.get, diag))

## Recover an exact `Trs` mapping `proto` vertices onto `cand` vertices
## (`cand ~= trs(proto)`) in O(V) with strict full-mesh verification.
proc solveTrsBetween(
    proto: PolyMesh, protoFrame: Option[CanonicalFrame], cand: PolyMesh,
): Option[(Trs, MatchKind)] =
  let nv = proto.verts.len
  if nv == 0 or nv != cand.verts.len or proto.faces.len != cand.faces.len:
    return none((Trs, MatchKind))
  # Verify identical face-vertex topology (guards against hash collisions).
  for i in 0..<proto.faces.len:
    if proto.faces[i].verts != cand.faces[i].verts or
        proto.faces[i].matId != cand.faces[i].matId:
      return none((Trs, MatchKind))

  let diag =
    if protoFrame.isSome: fmax(protoFrame.get[2], 1e-6)
    else: fmax(proto.aabb().size.len, 1e-6)
  let candDiag = fmax(cand.aabb().size.len, 1e-6)
  let tol = 1e-4 * fmax(diag, candDiag)
  let tolSq = tol * tol

  # Fast paths 1 & 2: pure translation (including identity).
  let dt = cand.verts[0] - proto.verts[0]
  var pureTrans = true
  for i in 1..<nv:
    let diff = (proto.verts[i] + dt) - cand.verts[i]
    if diff.lenSq > tolSq:
      pureTrans = false
      break
  if pureTrans:
    let kind = if dt.lenSq <= 1e-18: mkIdentical else: mkTranslation
    return some((fromTranslation(dt), kind))

  # General path 3: 4-point canonical frame -> L = B * A^-1, t = q0 - L * p0.
  if protoFrame.isNone:
    return none((Trs, MatchKind))
  let frame = protoFrame.get
  let (i0, i1, i2, i3) = (frame[0][0], frame[0][1], frame[0][2], frame[0][3])
  let aInv = frame[1]
  let p0 = proto.verts[i0]
  let q0 = cand.verts[i0]
  let f1 = cand.verts[i1] - q0
  let f2 = cand.verts[i2] - q0
  let f3 = cand.verts[i3] - q0
  let b = [
    [f1.x, f2.x, f3.x],
    [f1.y, f2.y, f3.y],
    [f1.z, f2.z, f3.z],
  ]
  let l = mat3Mul(b, aInv)
  let t = q0 - p0.mulMat3(l)
  let trsOpt = fromMat3Translation(l, t)
  if trsOpt.isNone:
    return none((Trs, MatchKind))
  let trs = trsOpt.get
  let lClean = trs.linearMat3
  let tClean = vec3(trs.translation[0], trs.translation[1], trs.translation[2])

  # Full O(V) verification pass.
  for i in 0..<nv:
    let pred = proto.verts[i].mulMat3(lClean) + tClean
    if (pred - cand.verts[i]).lenSq > tolSq:
      return none((Trs, MatchKind))
  some((trs, mkRigidScale))

# ---------------------------------------------------------------------------
# Scene export nodes & deduplication
# ---------------------------------------------------------------------------

## Input node for scene GLB export (baked parts and explicit instances).
type
  SceneExportNode* = object
    name*: string
    group*: Option[string]
    mesh*: ref PolyMesh
    trs*: Trs

  DedupInstance* = object
    name*: string
    group*: Option[string]
    protoIdx*: int
    trs*: Trs

  DedupStats* = object
    inputNodes*: int
    uniqueMeshes*: int
    deduplicatedInstances*: int
    ptrHits*: int
    translationHits*: int
    rigidScaleHits*: int

  DeduplicatedScene* = object
    prototypes*: seq[ref PolyMesh]
    instances*: seq[DedupInstance]
    stats*: DedupStats

## Borrow the prototype when possible, or bake the placement into world coords.
func worldMesh*(self: SceneExportNode): PolyMesh =
  if self.trs.isIdentity:
    self.mesh[]
  else:
    self.trs.transformMesh(self.mesh[])

func meshRefKey*(m: ref PolyMesh): uint =
  cast[uint](m)

## Deduplicate scene nodes in O(N * V) by structural signature + exact TRS.
proc deduplicateSceneNodes*(nodes: seq[SceneExportNode]): DeduplicatedScene =
  type ProtoEntry = object
    protoIdx: int
    mesh: ref PolyMesh
    frame: Option[CanonicalFrame]
    frameComputed: bool

  var prototypes: seq[ref PolyMesh] = @[]
  var instances: seq[DedupInstance] = @[]
  var stats = DedupStats(inputNodes: nodes.len)

  var ptrProto: Table[uint, int]
  var ptrSig: Table[uint, MeshSignature]
  var buckets: seq[(MeshSignature, seq[ProtoEntry])] = @[]

  for node in nodes:
    if node.mesh[].faces.len == 0 or node.mesh[].verts.len == 0:
      continue
    let pkey = meshRefKey(node.mesh)

    # O(1) pointer fast path (explicit instances share the exact mesh ref).
    if ptrProto.hasKey(pkey):
      let protoIdx = ptrProto[pkey]
      inc stats.ptrHits
      inc stats.deduplicatedInstances
      instances.add(DedupInstance(
        name: node.name, group: node.group, protoIdx: protoIdx, trs: node.trs))
      continue

    var sig: MeshSignature
    if ptrSig.hasKey(pkey):
      sig = ptrSig[pkey]
    else:
      sig = computeMeshSignature(node.mesh[])
      ptrSig[pkey] = sig

    var bucketIdx = -1
    for bi, bucket in buckets:
      if bucket[0] == sig:
        bucketIdx = bi
        break
    if bucketIdx == -1:
      buckets.add((sig, @[]))
      bucketIdx = buckets.len - 1

    var matched = false
    var matchedProto = 0
    var matchedTrs: Trs
    for ei in 0..<buckets[bucketIdx][1].len:
      var entry = buckets[bucketIdx][1][ei]
      if not entry.frameComputed:
        entry.frame = selectCanonicalFrame(entry.mesh[])
        entry.frameComputed = true
        buckets[bucketIdx][1][ei] = entry
      let solved = solveTrsBetween(entry.mesh[], entry.frame, node.mesh[])
      if solved.isSome:
        let (recovered, kind) = solved.get
        let combined = node.trs.compose(recovered)
        if combined.isSome:
          case kind
          of mkIdentical, mkTranslation:
            inc stats.translationHits
          of mkRigidScale:
            inc stats.rigidScaleHits
          inc stats.deduplicatedInstances
          matched = true
          matchedProto = entry.protoIdx
          matchedTrs = combined.get
          break

    if matched:
      instances.add(DedupInstance(
        name: node.name, group: node.group, protoIdx: matchedProto, trs: matchedTrs))
    else:
      let protoIdx = prototypes.len
      prototypes.add(node.mesh)
      ptrProto[pkey] = protoIdx
      buckets[bucketIdx][1].add(ProtoEntry(
        protoIdx: protoIdx, mesh: node.mesh, frame: none(CanonicalFrame),
        frameComputed: false))
      instances.add(DedupInstance(
        name: node.name, group: node.group, protoIdx: protoIdx, trs: node.trs))

  stats.uniqueMeshes = prototypes.len
  DeduplicatedScene(prototypes: prototypes, instances: instances, stats: stats)

# ---------------------------------------------------------------------------
# Layer 3: quantized scene packaging bandit
# ---------------------------------------------------------------------------

## glTF scene packaging strategy chosen per deduplicated prototype cluster.
type
  ScenePackStrategy* = enum
    ## Single unique instance: standard standalone glTF node.
    spsStandalone = 0
    ## Core glTF 2.0 data instancing: universal compatibility with per-node naming.
    spsDataInstance = 1
    ## Single-batch `EXT_mesh_gpu_instancing` node.
    spsGpuInstance = 2
    ## Spatial 2x2x2 cell-partitioned `EXT_mesh_gpu_instancing`.
    spsGpuInstanceSpatialCells = 3

  ## Export options controlling glTF 2.0 scene packaging & instancing.
  GlbSceneOptions* = object
    ## Convert Z-up model coordinates to glTF Y-up.
    yup*: bool
    ## Enable automatic O(V) structural/geometric deduplication.
    deduplicate*: bool
    ## Allow `EXT_mesh_gpu_instancing` when the policy selects it.
    gpuInstancing*: bool
    ## Force per-instance named glTF nodes.
    preserveNodeNames*: bool

  ## 12 compact cluster features fed to the quantized packaging policy.
  ClusterPackFeatures* = object
    instanceCount*: int
    facesPerInstance*: int
    vertsPerInstance*: int
    materialCount*: int
    hasUvs*: bool
    hasRotation*: bool
    hasNonuniformScale*: bool
    ## Ratio of cluster centroid AABB diagonal to prototype AABB diagonal.
    spatialSpreadRatio*: float
    ## Fraction of instances in the dominant group path.
    sameGroupFraction*: float
    allowGpuInstancing*: bool
    preserveNodeNames*: bool

func defaultGlbSceneOptions*(): GlbSceneOptions =
  GlbSceneOptions(
    yup: true, deduplicate: true, gpuInstancing: false, preserveNodeNames: false)

## Realtime web/engine profile enabling GPU instancing via the int4 policy.
func realtimeGlbSceneOptions*(): GlbSceneOptions =
  GlbSceneOptions(
    yup: true, deduplicate: true, gpuInstancing: true, preserveNodeNames: false)

func packI4Pair(a, b: int8): uint8 =
  (uint8(a and 0x0F'i8) shl 4) or uint8(b and 0x0F'i8)

func unpackI4(byte: uint8, high: bool): int =
  let nibble = if high: (byte shr 4) and 0x0F else: byte and 0x0F
  if nibble >= 8: int(nibble) - 16 else: int(nibble)

# Layer 1: 8 hidden units x 12 inputs = 96 signed int4 weights = 48 packed bytes.
# Hidden units encode clean regime detectors.
const PackW1: array[48, uint8] = [
  # h0: +7*f0 - 4*f1
  packI4Pair(7, -4), packI4Pair(0, 0), packI4Pair(0, 0), packI4Pair(0, 0), packI4Pair(0, 0), packI4Pair(0, 0),
  # h1: -6*f0 + 6*f1 + 1*f8
  packI4Pair(-6, 6), packI4Pair(0, 0), packI4Pair(0, 0), packI4Pair(0, 0), packI4Pair(1, 0), packI4Pair(0, 0),
  # h2: +5*f2 + 6*f9 - 7*f10
  packI4Pair(0, 0), packI4Pair(5, 0), packI4Pair(0, 0), packI4Pair(0, 0), packI4Pair(0, 6), packI4Pair(-7, 0),
  # h3: +4*f3 + 2*f4 + 4*f9 - 7*f10
  packI4Pair(0, 0), packI4Pair(0, 4), packI4Pair(2, 0), packI4Pair(0, 0), packI4Pair(0, 4), packI4Pair(-7, 0),
  # h4: +4*f3 + 5*f6 + 4*f9 - 7*f10
  packI4Pair(0, 0), packI4Pair(0, 4), packI4Pair(0, 0), packI4Pair(5, 0), packI4Pair(0, 4), packI4Pair(-7, 0),
  # h5: +3*f3 + 4*f7 + 3*f9 - 7*f10
  packI4Pair(0, 0), packI4Pair(0, 3), packI4Pair(0, 0), packI4Pair(0, 4), packI4Pair(0, 3), packI4Pair(-7, 0),
  # h6: +7*f10 - 2*f0
  packI4Pair(-2, 0), packI4Pair(0, 0), packI4Pair(0, 0), packI4Pair(0, 0), packI4Pair(0, 0), packI4Pair(7, 0),
  # h7: +2*f2 + 2*f4 - 1*f5 + 3*f9 - 6*f10
  packI4Pair(0, 0), packI4Pair(2, 0), packI4Pair(2, -1), packI4Pair(0, 0), packI4Pair(0, 3), packI4Pair(-6, 0),
]
const PackB1: array[8, int32] = [-16, -8, -96, -96, -128, -96, -16, -64]

# Layer 2: 4 arms x 8 hidden units = 32 signed int4 weights = 16 packed bytes.
const PackW2: array[16, uint8] = [
  # Arm 0: Standalone
  packI4Pair(7, -5), packI4Pair(-3, -3), packI4Pair(-3, -3), packI4Pair(0, -2),
  # Arm 1: DataInstance
  packI4Pair(-6, 6), packI4Pair(-2, -1), packI4Pair(-1, -1), packI4Pair(6, -1),
  # Arm 2: GpuInstance
  packI4Pair(-7, 1), packI4Pair(7, 4), packI4Pair(-4, -3), packI4Pair(-7, 3),
  # Arm 3: GpuInstanceSpatialCells
  packI4Pair(-7, 1), packI4Pair(3, 3), packI4Pair(7, 5), packI4Pair(-7, 1),
]
const PackB2: array[4, int32] = [0, 8, -4, -12]

## Select glTF scene packaging strategy for a deduplicated mesh cluster using
## the 64-byte `int4` MLP.
func chooseScenePackStrategy*(f: ClusterPackFeatures): ScenePackStrategy =
  let n = f.instanceCount
  let spread = if f.spatialSpreadRatio.isFinite: fmax(f.spatialSpreadRatio, 0.0) else: 0.0
  let grpFrac = if f.sameGroupFraction.isFinite: clamp(f.sameGroupFraction, 0.0, 1.0) else: 0.0
  let logN =
    if n > 1: int(clamp(round(log2(float(n)) * 2.0), 0.0, 16.0))
    else: 0

  let x: array[12, int32] = [
    int32(if n <= 1: 16 else: 0),
    int32(if n >= 2: 16 else: 0),
    int32(if n >= 4: 16 else: 0),
    int32(if n >= 16: 16 else: 0),
    int32(logN),
    int32(if f.facesPerInstance >= 8: 16 else: 4),
    int32(if spread >= 8.0: 16 else: 0),
    int32(if spread >= 20.0: 16 else: 0),
    int32(round(grpFrac * 16.0)),
    int32(if f.allowGpuInstancing: 16 else: 0),
    int32(if f.preserveNodeNames: 16 else: 0),
    int32(if f.hasNonuniformScale: 16 else: 0),
  ]

  var h: array[8, int32]
  for hi in 0..<8:
    var acc = PackB1[hi]
    let rowOff = hi * 6
    for xi in 0..<12:
      let w = unpackI4(PackW1[rowOff + (xi shr 1)], (xi and 1) == 0)
      acc += int32(w) * x[xi]
    # ReLU + right-shift by 4 (integer fixed-point activation).
    h[hi] = if acc > 0: acc shr 4 else: 0

  var scores: array[4, int32]
  for arm in 0..<4:
    var acc = PackB2[arm]
    let rowOff = arm * 4
    for hi in 0..<8:
      let w = unpackI4(PackW2[rowOff + (hi shr 1)], (hi and 1) == 0)
      acc += int32(w) * h[hi]
    scores[arm] = acc

  # Hard safety guard: never pick GPU instancing unless enabled and N >= 4.
  if not f.allowGpuInstancing or f.preserveNodeNames or n < 4:
    scores[2] = low(int32) div 2
    scores[3] = low(int32) div 2
  if n <= 1:
    return spsStandalone

  var bestArm = 1
  var bestScore = scores[1]
  for arm in [0, 2, 3]:
    if scores[arm] > bestScore:
      bestScore = scores[arm]
      bestArm = arm
  case bestArm
  of 0: spsStandalone
  of 1: spsDataInstance
  of 2: spsGpuInstance
  else: spsGpuInstanceSpatialCells

## Partition instance indices into up to 8 compact octant spatial cells
## (2x2x2 around centroid midpoint) for frustum-culling-friendly GPU batches.
func partitionSpatialCells*(
    positions: seq[array[3, float]], indices: seq[int]): seq[seq[int]] =
  if indices.len < 8:
    return @[indices]
  var bmin = [Inf, Inf, Inf]
  var bmax = [NegInf, NegInf, NegInf]
  for idx in indices:
    let p = positions[idx]
    for k in 0..2:
      bmin[k] = fmin(bmin[k], p[k])
      bmax[k] = fmax(bmax[k], p[k])
  let mid = [
    0.5 * (bmin[0] + bmax[0]),
    0.5 * (bmin[1] + bmax[1]),
    0.5 * (bmin[2] + bmax[2]),
  ]
  var cells: array[8, seq[int]]
  for idx in indices:
    let p = positions[idx]
    let bx = int(p[0] >= mid[0])
    let by = int(p[1] >= mid[1])
    let bz = int(p[2] >= mid[2])
    cells[(bz shl 2) or (by shl 1) or bx].add(idx)
  for c in cells:
    if c.len > 0:
      result.add(c)
