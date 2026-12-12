## Triangle BVH over a `PolyMesh`: Moller-Trumbore raycasting, Ericson
## closest-point surface distance, and AABB overlap queries.
##
## Port of `drawingbadger-print/src/bvh.rs`. The 4-wide tree itself is the core
## `bvh4` module (same traversal callbacks); this module owns the triangle
## soup, the per-triangle AABB pre-test, and the hit records, exactly like
## the Rust wrapper. Closest-point math reuses `core/spatial.closestPtOnTri`.

import std/[math, options]

import ../core/bvh4 as bvh4mod
import ../core/[mesh, spatial, vecmath]
export bvh4mod.Bvh4

type
  BvhTri* = object
    faceIdx*: int
    v0*, v1*, v2*: Vec3
    normal*: Vec3
    aabb*: Aabb
    centroid*: Vec3

  RayHit* = object
    t*: float
    point*: Vec3
    faceIdx*: int
    triIdx*: int
    normal*: Vec3
    u*: float
    v*: float

  ClosestPointHit* = object
    distSq*: float
    dist*: float
    point*: Vec3
    faceIdx*: int
    triIdx*: int
    normal*: Vec3

  TriBvh* = object
    tris*: seq[BvhTri]
    tree*: bvh4mod.Bvh4
    rootAabb*: Aabb

proc buildTriBvh*(mesh: PolyMesh): TriBvh =
  var tris: seq[BvhTri] = @[]
  var rootAabb = emptyAabb()
  for fi in 0..<mesh.faces.len:
    for tri in mesh.triangulateFace(fi):
      let ia = tri[0]
      let ib = tri[1]
      let ic = tri[2]
      if ia >= mesh.verts.len or ib >= mesh.verts.len or
          ic >= mesh.verts.len:
        continue
      let v0 = mesh.verts[ia]
      let v1 = mesh.verts[ib]
      let v2 = mesh.verts[ic]
      if not v0.isFinite or not v1.isFinite or not v2.isFinite:
        continue
      let cr = (v1 - v0).cross(v2 - v0)
      let len = cr.len
      if not len.isFinite or len < 1e-12:
        continue
      let normal = cr / len
      let aabb = Aabb(min: v0.min(v1).min(v2), max: v0.max(v1).max(v2))
      let centroid = (v0 + v1 + v2) * (1.0 / 3.0)
      rootAabb.includePoint(aabb.min)
      rootAabb.includePoint(aabb.max)
      tris.add(BvhTri(
        faceIdx: fi, v0: v0, v1: v1, v2: v2, normal: normal,
        aabb: aabb, centroid: centroid))
  let captured = tris
  let tree = bvh4mod.build(tris.len,
    proc(i: int): Aabb = captured[i].aabb,
    proc(i: int): Vec3 = captured[i].centroid)
  TriBvh(tris: tris, tree: tree, rootAabb: rootAabb)

func isEmpty*(b: TriBvh): bool =
  b.tris.len == 0

func len*(b: TriBvh): int =
  b.tris.len

func rayTriMt(
    origin: Vec3, dir: Vec3, tri: BvhTri, minT: float, bestT: float
): Option[(float, float, float)] =
  let e1 = tri.v1 - tri.v0
  let e2 = tri.v2 - tri.v0
  let h = dir.cross(e2)
  let a = e1.dot(h)
  if abs(a) < 1e-12:
    return none((float, float, float))
  let f = 1.0 / a
  let s = origin - tri.v0
  let u = f * s.dot(h)
  if u < -1e-7 or u > 1.0 + 1e-7:
    return none((float, float, float))
  let q = s.cross(e1)
  let v = f * dir.dot(q)
  if v < -1e-7 or u + v > 1.0 + 1e-7:
    return none((float, float, float))
  let t = f * e2.dot(q)
  if t > minT and t < bestT:
    some((t, clamp(u, 0.0, 1.0), clamp(v, 0.0, 1.0)))
  else:
    none((float, float, float))

proc raycastMinT*(
    b: TriBvh, origin: Vec3, dir: Vec3, minTIn: float,
    skipFace: Option[int],
): Option[RayHit] =
  if bvh4mod.isEmpty(b.tree) or not origin.isFinite or not dir.isFinite:
    return none(RayHit)
  let lenSq = dir.lenSq
  if not lenSq.isFinite or lenSq < 1e-24:
    return none(RayHit)
  let d = dir / sqrt(lenSq)
  let minT = if minTIn.isFinite and minTIn > 0.0: minTIn else: 1e-7
  var bestT = Inf
  var bestHit = none(RayHit)
  let tris = b.tris
  bvh4mod.traverseRayOrdered(b.tree,origin, d, 1e-7, bestT,
    proc(leaf: openArray[uint32], curBestT: var float) =
      for tiU in leaf:
        let ti = int(tiU)
        let tri = tris[ti]
        if skipFace.isSome and tri.faceIdx == skipFace.get:
          continue
        let hit = rayTriMt(origin, d, tri, minT, curBestT)
        if hit.isSome:
          let (t, u, v) = hit.get
          curBestT = t
          bestHit = some(RayHit(
            t: t, point: origin + d * t, faceIdx: tri.faceIdx,
            triIdx: ti, normal: tri.normal, u: u, v: v)))
  bestHit

proc raycast*(
    b: TriBvh, origin: Vec3, dir: Vec3, skipFace: Option[int]
): Option[RayHit] =
  raycastMinT(b, origin, dir, 1e-7, skipFace)

func pointAabbDistSq(p: Vec3, bb: Aabb): float =
  let dx = fmax(fmax(bb.min.x - p.x, 0.0), p.x - bb.max.x)
  let dy = fmax(fmax(bb.min.y - p.y, 0.0), p.y - bb.max.y)
  let dz = fmax(fmax(bb.min.z - p.z, 0.0), p.z - bb.max.z)
  dx * dx + dy * dy + dz * dz

proc closestPoint*(b: TriBvh, p: Vec3): Option[ClosestPointHit] =
  if b.tree.isEmpty or not p.isFinite:
    return none(ClosestPointHit)
  var bestD2 = Inf
  var bestHit = none(ClosestPointHit)
  let query = Aabb(min: p, max: p)
  let tris = b.tris
  discard bvh4mod.traverseClosest(b.tree,query, bestD2, false,
    proc(leaf: openArray[uint32], curBestD2: var float): bool =
      for tiU in leaf:
        let ti = int(tiU)
        let tri = tris[ti]
        if pointAabbDistSq(p, tri.aabb) >= curBestD2:
          continue
        let cp = closestPtOnTri(p, tri.v0, tri.v1, tri.v2)
        let d2 = (cp - p).lenSq
        if d2 < curBestD2:
          curBestD2 = d2
          bestHit = some(ClosestPointHit(
            distSq: d2, dist: sqrt(d2), point: cp,
            faceIdx: tri.faceIdx, triIdx: ti, normal: tri.normal))
      false)
  bestHit

proc surfaceDistance*(b: TriBvh, p: Vec3): Option[float] =
  let hit = b.closestPoint(p)
  if hit.isSome: some(hit.get.dist) else: none(float)

proc queryAabb*(b: TriBvh, query: Aabb, eps: float, outp: var seq[int]) =
  var accRef = new(seq[int])
  accRef[] = @[]
  let tris = b.tris
  bvh4mod.forEachAabbOverlap(b.tree, query, eps,
    proc(leaf: openArray[uint32]) =
      for tiU in leaf:
        let ti = int(tiU)
        if tris[ti].aabb.overlaps(query, eps):
          accRef[].add(ti))
  outp = accRef[]

# `closestPtOnTri` in core/spatial is the same Ericson routine the Rust
# print BVH used privately (`closest_pt_on_tri`); re-exported here so DFM
# helpers name one entry point.
export spatial.closestPtOnTri
