## BVH-localized CSG boolean engine.
##
## Port of `sculta-core/src/boolean.rs` in dependency layers. This file
## currently contains the exact point-classification layer: hot triangle
## geometry, the triangle BVH wrapper, ray/AABB prefilters, the exact
## ray/triangle predicate, ray-parity inside tests, and the Generalized
## Winding Number fallback. The arrangement/split/repair stages follow.

import std/[math, options]
import ./[analytic, bvh4, mesh, vecmath]

const PlaneEps = 1e-7

type
  BoolOp* = enum
    boUnion, boDifference, boIntersect

  ## Hot triangle geometry, kept separate from cold emission metadata.
  Tri* = object
    v*: array[3, Vec3]
    normal*: Vec3
    w*: float
    aabb*: Aabb

  ## Cold per-triangle provenance, touched only when emitting fragments.
  TriMeta* = object
    tagIdx*: uint32
    matId*: uint16
    surface*: Option[SurfaceRef]
    lineage*: LineageId

  RayHit* = enum
    rhMiss, rhHit, rhGraze

  ## Triangle BVH plus ray-parity bookkeeping.
  TriBvh* = object
    bvh*: Bvh4
    rootAabb*: Aabb
    rayPad*: float
    uniformRayPad*: bool
    ## Built over only the triangles the parity rays of the queried points can
    ## reach: the winding-number fallback is then unavailable and
    ## `pointInside` records `neededFallback` instead.
    partial*: bool
    neededFallback*: bool


func centroid*(t: Tri): Vec3 =
  (t.v[0] + t.v[1] + t.v[2]) * (1.0 / 3.0)

func centerSum*(t: Tri): Vec3 =
  t.v[0] + t.v[1] + t.v[2]

func fromVerts*(v0, v1, v2: Vec3): Option[Tri] =
  let n = (v1 - v0).cross(v2 - v0)
  let l = n.len()
  if l < 1e-13:
    return none(Tri)
  let normal = n / l
  some(Tri(
    v: [v0, v1, v2],
    normal: normal,
    w: normal.dot(v0),
    aabb: Aabb(min: v0.min(v1).min(v2), max: v0.max(v1).max(v2)),
  ))

## Scale-invariant builder: normalizes edge lengths before the cross product.
func fromVertsRel*(v0, v1, v2: Vec3): Option[Tri] =
  let e1 = v1 - v0
  let e2 = v2 - v0
  let maxC = fmax(
    fmax(fmax(abs(e1.x), abs(e1.y)), abs(e1.z)),
    fmax(fmax(abs(e2.x), abs(e2.y)), abs(e2.z)),
  )
  if not maxC.isFinite or maxC <= 0.0:
    return none(Tri)
  let inv = 1.0 / maxC
  let n = (e1 * inv).cross(e2 * inv)
  let l = n.len()
  if not l.isFinite or l < 1e-13:
    return none(Tri)
  let normal = n / l
  some(Tri(
    v: [v0, v1, v2],
    normal: normal,
    w: normal.dot(v0),
    aabb: Aabb(min: v0.min(v1).min(v2), max: v0.max(v1).max(v2)),
  ))

# ---------------------------------------------------------------------------
# Ray helpers
# ---------------------------------------------------------------------------

## Directions (and reciprocals) of the two parity rays. Every component is
## positive, which `LocalPatch` relies on to bound reachable triangles.
const InsideRays = [
  (
    vec3(0.7310552815, 0.5178911243, 0.4442371891),
    vec3(1.0 / 0.7310552815, 1.0 / 0.5178911243, 1.0 / 0.4442371891),
  ),
  (
    vec3(0.3917284512, 0.8129471638, 0.4309184726),
    vec3(1.0 / 0.3917284512, 1.0 / 0.8129471638, 1.0 / 0.4309184726),
  ),
]

func rayHitsAabbPreshifted(pLo, pHi, invD: Vec3, bb: Aabb): bool =
  let tx0 = (bb.min.x - pLo.x) * invD.x
  let tx1 = (bb.max.x - pHi.x) * invD.x
  let ty0 = (bb.min.y - pLo.y) * invD.y
  let ty1 = (bb.max.y - pHi.y) * invD.y
  let tz0 = (bb.min.z - pLo.z) * invD.z
  let tz1 = (bb.max.z - pHi.z) * invD.z
  let tmin = fmax(fmax(fmax(tx0, ty0), tz0), 0.0)
  let tmax = fmin(fmin(tx1, ty1), tz1)
  tmax >= tmin

func rayHitsAabb(p: Vec3, invD: Vec3, bb: Aabb): bool =
  # invD > 0 on all axes, so tmin/tmax are branchless.
  let tx0 = (bb.min.x - p.x) * invD.x
  let tx1 = (bb.max.x - p.x) * invD.x
  let ty0 = (bb.min.y - p.y) * invD.y
  let ty1 = (bb.max.y - p.y) * invD.y
  let tz0 = (bb.min.z - p.z) * invD.z
  let tz1 = (bb.max.z - p.z) * invD.z
  let tmin = fmax(fmax(tx0, ty0), tz0)
  let tmax = fmin(fmin(tx1, ty1), tz1)
  tmax >= fmax(tmin, 0.0) - 1e-9

## Exact `max(1e-4, 1e-5 * bb.size().len())` without `sqrt` in the common case.
func aabbRayPad(bb: Aabb): float =
  let lenSq = bb.size().lenSq()
  if lenSq > 100.0: 1e-5 * sqrt(lenSq) else: 1e-4

## Conservative padded slab test used as a pure Miss-prefilter.
func rayHitsAabbPadded(p: Vec3, invD: Vec3, bb: Aabb, pad: float): bool =
  let tx0 = (bb.min.x - p.x - pad) * invD.x
  let tx1 = (bb.max.x - p.x + pad) * invD.x
  let ty0 = (bb.min.y - p.y - pad) * invD.y
  let ty1 = (bb.max.y - p.y + pad) * invD.y
  let tz0 = (bb.min.z - p.z - pad) * invD.z
  let tz1 = (bb.max.z - p.z + pad) * invD.z
  let tmin = fmax(fmax(fmax(tx0, ty0), tz0), 0.0)
  let tmax = fmin(fmin(tx1, ty1), tz1)
  tmax >= tmin

func rayTriIntersect*(orig, dir, v0, v1, v2: Vec3): RayHit =
  let e1 = v1 - v0
  let e2 = v2 - v0
  let h = dir.cross(e2)
  let a = e1.dot(h)
  if abs(a) < 1e-11:
    # Ray parallel to the triangle plane.
    let dist = abs((orig - v0).dot(e1.cross(e2).normalized()))
    return if dist < 1e-7: rhGraze else: rhMiss
  let f = 1.0 / a
  let s = orig - v0
  let u = f * s.dot(h)
  if u < -1e-6 or u > 1.0 + 1e-6:
    return rhMiss
  let q = s.cross(e1)
  let v = f * dir.dot(q)
  if v < -1e-6 or u + v > 1.0 + 1e-6:
    return rhMiss
  let t = f * e2.dot(q)
  if t < -1e-6:
    return rhMiss
  if t < 1e-6 or u < 1e-6 or v < 1e-6 or u + v > 1.0 - 1e-6:
    return rhGraze
  rhHit

## Half solid angle `atan2(det, denom)` subtended by triangle `t` at `p`.
func triHalfSolidAngle(t: Tri, p: Vec3): float =
  let a = t.v[0] - p
  let b = t.v[1] - p
  let c = t.v[2] - p
  let la = a.len()
  let lb = b.len()
  let lc = c.len()
  let det = a.dot(b.cross(c))
  let denom = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb
  arctan2(det, denom)

## Generalized winding number (Jacobson et al. 2013); 1 inside a closed solid.
func windingNumber*(tris: seq[Tri], p: Vec3): float =
  var sum = 0.0
  for t in tris:
    sum += triHalfSolidAngle(t, p)
  sum / (2.0 * PI)

# ---------------------------------------------------------------------------
# TriBvh
# ---------------------------------------------------------------------------

proc build*(tris: seq[Tri]): TriBvh =
  let bvh = bvh4.build(
    tris.len,
    proc(i: int): Aabb = tris[i].aabb,
    proc(i: int): Vec3 = tris[i].centerSum,
  )
  let rootAabb = bvh.rootAabb
  let uniformRayPad = not rootAabb.isValid or rootAabb.size().lenSq() <= 100.0
  TriBvh(
    bvh: bvh,
    rootAabb: rootAabb,
    rayPad: if uniformRayPad: 1e-4 else: aabbRayPad(rootAabb),
    uniformRayPad: uniformRayPad,
    partial: false,
    neededFallback: false,
  )

## Mark this BVH as covering only the ray-reachable part of a solid whose
## bounds are `fullBounds`.
func intoPartial*(self: TriBvh, fullBounds: Aabb): TriBvh =
  if self.bvh.isEmpty:
    return self
  result = self
  result.bvh = self.bvh.withRootAabb(fullBounds)
  result.rootAabb = fullBounds
  result.uniformRayPad = fullBounds.size().lenSq() <= 100.0
  result.rayPad = if result.uniformRayPad: 1e-4 else: aabbRayPad(fullBounds)
  result.partial = true

## Collect triangle indices whose leaf lane AABB overlaps `query`.
proc queryAabb*(self: TriBvh, query: Aabb, eps: float, outp: var seq[uint32]) =
  self.bvh.queryAabb(query, eps, outp)

## Exact ray-parity inside test, with a second irrational ray on a graze and
## the exact Generalized Winding Number fallback.
proc pointInside*(self: var TriBvh, tris: seq[Tri], p: Vec3): bool =
  if self.bvh.isEmpty or not self.rootAabb.overlaps(Aabb(min: p, max: p), 1e-6):
    return false
  let pLo = p + splat(self.rayPad)
  let pHi = p - splat(self.rayPad)
  let uniform = self.uniformRayPad
  for rayIdx in 0..<InsideRays.len:
    let rayDir = InsideRays[rayIdx][0]
    let invDir = InsideRays[rayIdx][1]
    var hits = 0'u32
    let completed = self.bvh.traversePosRay(pLo, pHi, invDir,
      proc(leaf: openArray[uint32]): bool =
        for ti in leaf:
          let lt = tris[int(ti)]
          let hitBb =
            if uniform: rayHitsAabbPreshifted(pLo, pHi, invDir, lt.aabb)
            else: rayHitsAabbPadded(p, invDir, lt.aabb, aabbRayPad(lt.aabb))
          if not hitBb:
            continue
          case rayTriIntersect(p, rayDir, lt.v[0], lt.v[1], lt.v[2])
          of rhHit:
            inc hits
          of rhGraze:
            return false
          of rhMiss:
            discard
        true)
    if completed:
      return (hits and 1) == 1
  if self.partial:
    # The winding number needs the whole solid; the caller retries globally.
    self.neededFallback = true
    return false
  abs(windingNumber(tris, p)) > 0.5
