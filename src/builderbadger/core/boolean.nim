## BVH-localized CSG boolean engine.
##
## Port of `drawingbadger-core/src/boolean.rs` in dependency layers. This file
## currently contains the exact point-classification layer: hot triangle
## geometry, the triangle BVH wrapper, ray/AABB prefilters, the exact
## ray/triangle predicate, ray-parity inside tests, and the Generalized
## Winding Number fallback. The arrangement/split/repair stages follow.

import std/[algorithm, bitops, deques, math, options, os, sets, strutils]
import ./[analytic, bvh4, cdt, errors, mesh, vecmath]
import ./spatial as spatial

const PlaneEps = 1e-7

type
  ## Verdict of the incremental certifier.
  SiVerdict* = enum
    svClear   ## Proven free of self-intersections.
    svOverlap ## A pair of faces passes through each other.
    svUnknown ## Not proven either way (budget, or no certified operand).

  ## How the result's manifoldness was proven.
  Proof* = enum
    prNone    ## Not proven.
    prWhole   ## The result was proven a closed, oriented, pinch-free 2-manifold.
    prGivenA  ## Proven given that operand A is one (a localized splice).

  ## Which faces of a boolean result may be verbatim faces of operand A.
  Provenance* = object
    ## The leading `keptPrefix` faces are copies of faces of A (0 = unknown).
    keptPrefix*: int
    ## With a known prefix: the faces of A the remaining faces were rebuilt from.
    rebuiltFrom*: seq[int]
    ## Optional precomputed geometry signatures of `rebuiltFrom` when `prev`
    ## was consumed in place.
    oldSigs*: Option[seq[Fingerprint]]
    ## Manifoldness proof of the result.
    proof*: Proof

## Faces at most this many may be proven clean from scratch when an
## uncertified operand enters a boolean.
const SiCertifySmallFaces = 1024

func defaultProvenance*(): Provenance =
  Provenance(keptPrefix: 0, rebuiltFrom: @[], oldSigs: none(seq[Fingerprint]), proof: prNone)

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

# ---------------------------------------------------------------------------
# Plane splitting and coplanar overlap
# ---------------------------------------------------------------------------

type
  PolyVerts* = seq[Vec3]

  CutPlane* = object
    n*: Vec3
    w*: float
    lineDir*: Vec3
    segLo*: float
    segHi*: float
    aabb*: Aabb

## Compute the 1D interval along `dir` where triangle `v` intersects a plane
## given vertex signed distances `d`. None if all vertices are strictly on one side.
func triPlaneInterval*(v: array[3, Vec3], d: array[3, float], dir: Vec3): Option[(float, float)] =
  var lo = Inf
  var hi = NegInf
  var any = false
  for i in 0..<3:
    let di = d[i]
    if abs(di) <= PlaneEps:
      let t = dir.dot(v[i])
      lo = fmin(lo, t)
      hi = fmax(hi, t)
      any = true
    let j = (i + 1) mod 3
    let dj = d[j]
    if (di > PlaneEps and dj < -PlaneEps) or (di < -PlaneEps and dj > PlaneEps):
      let s = clamp(di / (di - dj), 0.0, 1.0)
      let p = v[i].lerp(v[j], s)
      let t = dir.dot(p)
      lo = fmin(lo, t)
      hi = fmax(hi, t)
      any = true
  if any: some((lo, hi)) else: none((float, float))

## Fast 2D separating axis test for two coplanar triangles sharing normal `n`.
func coplanarTrisOverlap*(ta, tb: Tri): bool =
  let n = ta.normal
  for pair in [(ta, tb), (tb, ta)]:
    let p = pair[0]
    let q = pair[1]
    for i in 0..<3:
      let a = p.v[i]
      let b = p.v[(i + 1) mod 3]
      let c = p.v[(i + 2) mod 3]
      var en = (b - a).cross(n)
      if en.dot(c - a) > 0.0:
        en = -en
      let l = en.len()
      if l < 1e-12:
        continue
      let enu = en / l
      let w = enu.dot(a)
      if enu.dot(q.v[0]) - w > PlaneEps and enu.dot(q.v[1]) - w > PlaneEps and
          enu.dot(q.v[2]) - w > PlaneEps:
        return false
  true

## Split a convex polygon by plane `(n, w)` only if its AABB overlaps `cutAabb`
## and its cut segment along `lineDir` overlaps `[segLo, segHi]` within 1e-5.
func splitPolyByPlaneGuarded*(
    poly: PolyVerts,
    pBb: Aabb,
    n: Vec3,
    w: float,
    lineDir: Vec3,
    segLo, segHi: float,
    cutAabb: Aabb,
    outp: var seq[(PolyVerts, Aabb)],
) =
  if not pBb.overlaps(cutAabb, 1e-5):
    outp.add((poly, pBb))
    return
  let length = poly.len()
  var hasPos = false
  var hasNeg = false
  var dists = newSeqOfCap[float](length)
  for v in poly:
    let d = n.dot(v) - w
    dists.add d
    if d > PlaneEps:
      hasPos = true
    elif d < -PlaneEps:
      hasNeg = true
  if not (hasPos and hasNeg):
    outp.add((poly, pBb))
    return

  # Pre-check the cut interval and cache crossing points.
  var pLo = Inf
  var pHi = NegInf
  var crossings = newSeqOfCap[(int, Vec3)](2)
  for i in 0..<length:
    let di = dists[i]
    if abs(di) <= PlaneEps:
      let t = lineDir.dot(poly[i])
      pLo = fmin(pLo, t)
      pHi = fmax(pHi, t)
    let j = (i + 1) mod length
    let dj = dists[j]
    if (di > PlaneEps and dj < -PlaneEps) or (di < -PlaneEps and dj > PlaneEps):
      let s = clamp(di / (di - dj), 0.0, 1.0)
      let p = poly[i].lerp(poly[j], s)
      crossings.add((i, p))
      let t = lineDir.dot(p)
      pLo = fmin(pLo, t)
      pHi = fmax(pHi, t)
  if pHi < segLo - 1e-5 or pLo > segHi + 1e-5:
    outp.add((poly, pBb))
    return

  var front: PolyVerts = newSeqOfCap[Vec3](length + 1)
  var back: PolyVerts = newSeqOfCap[Vec3](length + 1)
  var fBb = emptyAabb()
  var bBb = emptyAabb()
  var cCursor = 0
  for i in 0..<length:
    let di = dists[i]
    let vi = poly[i]
    if di >= -PlaneEps:
      front.add vi
      fBb.includePoint(vi)
    if di <= PlaneEps:
      back.add vi
      bBb.includePoint(vi)
    if cCursor < crossings.len and crossings[cCursor][0] == i:
      let p = crossings[cCursor][1]
      inc cCursor
      front.add p
      fBb.includePoint(p)
      back.add p
      bBb.includePoint(p)
  if front.len >= 3:
    outp.add((front, fBb))
  if back.len >= 3:
    outp.add((back, bBb))

## Canonicalize a cut plane and merge it with an existing coplanar cut when
## their intervals overlap or touch.
func pushOrMergeCut(
    cuts: var seq[CutPlane],
    n0: Vec3,
    w0: float,
    lineDir0: Vec3,
    segLo0, segHi0: float,
    aabb: Aabb,
) =
  var n = n0
  var w = w0
  var lineDir = lineDir0
  var segLo = segLo0
  var segHi = segHi0
  # Canonicalize normal sign so coplanar opposing tris merge cleanly.
  let flip =
    if abs(n.x) > 1e-7: n.x < 0.0
    elif abs(n.y) > 1e-7: n.y < 0.0
    else: n.z < 0.0
  if flip:
    n = -n
    w = -w
  for c in cuts.mitems:
    if c.n.dot(n) > 1.0 - 1e-8 and abs(c.w - w) < 1e-6:
      # Same plane: align line_dir sign and merge overlapping/adjacent intervals.
      let d = c.lineDir.dot(lineDir)
      if abs(d) > 1.0 - 1e-6:
        if d < 0.0:
          let (lo, hi) = (-segHi, -segLo)
          segLo = lo
          segHi = hi
          lineDir = -lineDir
        if segHi >= c.segLo - 1e-4 and segLo <= c.segHi + 1e-4:
          c.segLo = fmin(c.segLo, segLo)
          c.segHi = fmax(c.segHi, segHi)
          c.aabb.min = c.aabb.min.min(aabb.min)
          c.aabb.max = c.aabb.max.max(aabb.max)
          return
  cuts.add(CutPlane(n: n, w: w, lineDir: lineDir, segLo: segLo, segHi: segHi, aabb: aabb))

## Clip triangle `ta` against the deduplicated local planes of opposing
## triangles `otherTris[cands]` that actually intersect it in 3D.
proc subdivideTriLocal*(
    ta: Tri,
    cands: openArray[uint32],
    otherTris: seq[Tri],
    scratchA, scratchB: var seq[(PolyVerts, Aabb)],
    cuts: var seq[CutPlane],
    coplanarCands: var seq[uint32],
): bool =
  scratchA.setLen(0)
  cuts.setLen(0)
  coplanarCands.setLen(0)

  for ci in cands:
    let tb = otherTris[int(ci)]
    let d0 = ta.normal.dot(tb.v[0]) - ta.w
    let d1 = ta.normal.dot(tb.v[1]) - ta.w
    let d2 = ta.normal.dot(tb.v[2]) - ta.w
    if (d0 > PlaneEps and d1 > PlaneEps and d2 > PlaneEps) or
        (d0 < -PlaneEps and d1 < -PlaneEps and d2 < -PlaneEps):
      continue
    let dotN = abs(ta.normal.dot(tb.normal))
    if dotN > 1.0 - 1e-6:
      if not coplanarTrisOverlap(ta, tb):
        continue
      coplanarCands.add ci
      for ei in 0..<3:
        let va = tb.v[ei]
        let vb = tb.v[(ei + 1) mod 3]
        let edge = vb - va
        let elen = edge.len()
        if elen < 1e-12:
          continue
        let edgeDir = edge / elen
        let en = edge.cross(tb.normal).normalized()
        if en.lenSq() < 1e-12:
          continue
        let ew = en.dot(va)
        let s0 = edgeDir.dot(va)
        let s1 = edgeDir.dot(vb)
        let (segLo, segHi) = if s0 <= s1: (s0, s1) else: (s1, s0)
        let ebb = Aabb(min: va.min(vb), max: va.max(vb))
        pushOrMergeCut(cuts, en, ew, edgeDir, segLo, segHi, ebb)
    else:
      let e0 = tb.normal.dot(ta.v[0]) - tb.w
      let e1 = tb.normal.dot(ta.v[1]) - tb.w
      let e2 = tb.normal.dot(ta.v[2]) - tb.w
      if (e0 > PlaneEps and e1 > PlaneEps and e2 > PlaneEps) or
          (e0 < -PlaneEps and e1 < -PlaneEps and e2 < -PlaneEps):
        continue
      let lineDirRaw = ta.normal.cross(tb.normal)
      let llen = lineDirRaw.len()
      if llen < 1e-12:
        continue
      let lineDir = lineDirRaw / llen
      let tbInterval = triPlaneInterval(tb.v, [d0, d1, d2], lineDir)
      if tbInterval.isNone:
        continue
      let taInterval = triPlaneInterval(ta.v, [e0, e1, e2], lineDir)
      if taInterval.isNone:
        continue
      let (tbLo, tbHi) = tbInterval.get
      let (taLo, taHi) = taInterval.get
      if taHi < tbLo - 1e-5 or tbHi < taLo - 1e-5:
        continue
      pushOrMergeCut(cuts, tb.normal, tb.w, lineDir, tbLo, tbHi, tb.aabb)

  if cuts.len == 0:
    return false

  var initial: PolyVerts = @[]
  for x in ta.v:
    initial.add x
  scratchA.add((initial, ta.aabb))

  var didSplit = false
  for cut in cuts:
    # Hard OOM guard on pathological/self-intersecting fuzzed meshes.
    if scratchA.len >= 4096:
      break
    let prevLen = scratchA.len
    scratchB.setLen(0)
    for item in scratchA:
      splitPolyByPlaneGuarded(
        item[0], item[1], cut.n, cut.w, cut.lineDir, cut.segLo, cut.segHi, cut.aabb, scratchB)
    if scratchB.len > prevLen:
      didSplit = true
    swap(scratchA, scratchB)
  didSplit

## Point-in-triangle test in 3D, tolerant near edges.
func pointInTri3d*(p: Vec3, t: Tri): bool =
  let e0 = t.v[1] - t.v[0]
  let e1 = t.v[2] - t.v[1]
  let e2 = t.v[0] - t.v[2]
  let c0 = e0.cross(p - t.v[0]).dot(t.normal)
  let c1 = e1.cross(p - t.v[1]).dot(t.normal)
  let c2 = e2.cross(p - t.v[2]).dot(t.normal)
  if c0 >= 0.0 and c1 >= 0.0 and c2 >= 0.0:
    return true
  # Outside, `p` is in when within 1e-7 of an edge and not past its endpoints.
  let q = p - t.normal * (t.normal.dot(p) - t.w)
  for (a, e) in [(t.v[0], e0), (t.v[1], e1), (t.v[2], e2)]:
    let s = (q - a).dot(e) / fmax(e.lenSq(), 1e-300)
    if (q - (a + e * clamp(s, 0.0, 1.0))).lenSq() <= 1e-14:
      return true
  false

type
  Loc* = enum
    locOutside, locInside, locCoplanarSame, locCoplanarOpp

## Classify a point against the opposing mesh: coplanar first, then winding.
proc classifyPointVsMesh*(
    p: Vec3,
    nP: Vec3,
    otherTris: seq[Tri],
    otherBvh: var TriBvh,
    localCands: openArray[uint32],
): Loc =
  for ci in localCands:
    let tb = otherTris[int(ci)]
    let dn = nP.dot(tb.normal)
    if abs(dn) > 1.0 - 1e-6 and abs(tb.normal.dot(p) - tb.w) < 1e-5 and
        pointInTri3d(p, tb):
      return if dn > 0.0: locCoplanarSame else: locCoplanarOpp
  if otherBvh.pointInside(otherTris, p):
    locInside
  else:
    locOutside

## Decide whether a fragment is kept, and whether its winding is flipped.
func keepDecision*(op: BoolOp, isA: bool, loc: Loc): Option[bool] =
  case op
  of boUnion:
    if isA:
      if loc in {locOutside, locCoplanarSame}: return some(false)
    else:
      if loc == locOutside: return some(false)
  of boDifference:
    if isA:
      if loc in {locOutside, locCoplanarOpp}: return some(false)
    else:
      if loc == locInside: return some(true)
  of boIntersect:
    if isA:
      if loc in {locInside, locCoplanarSame}: return some(false)
    else:
      if loc == locInside: return some(false)
  none(bool)

type
  OutTri* = object
    v*: array[3, Vec3]
    tagIdx*: uint32
    lineage*: LineageId
    matId*: uint16
    surface*: Option[SurfaceRef]

## Emit a convex polygon as triangles, deduplicating corners and dropping
## collinear boundary points.
proc emitPolyTris*(
    poly: PolyVerts,
    normal: Vec3,
    flip: bool,
    tagIdx: uint32,
    lineage: LineageId,
    matId: uint16,
    surface0: Option[SurfaceRef],
    outp: var seq[OutTri],
) =
  let surface = if flip and surface0.isSome: some(surface0.get.flipped()) else: surface0
  var pts: PolyVerts = newSeqOfCap[Vec3](poly.len)
  for v in poly:
    if pts.len == 0 or (v - pts[^1]).lenSq() > 1e-14:
      pts.add v
  while pts.len > 1 and (pts[0] - pts[^1]).lenSq() <= 1e-14:
    discard pts.pop()
  var changed = true
  while changed and pts.len >= 3:
    changed = false
    let n = pts.len
    for i in 0..<n:
      let prev = pts[(i + n - 1) mod n]
      let curr = pts[i]
      let next = pts[(i + 1) mod n]
      let seg = next - prev
      let sl = seg.len()
      let h = if sl > 1e-12: (curr - prev).cross(seg).len() / sl else: 0.0
      if h < 1e-7:
        pts.delete(i)
        changed = true
        break
  if pts.len < 3:
    return
  template emitOne(a, b, c: Vec3) =
    block:
      let area2 = (b - a).cross(c - a).len()
      let maxE = fmax(fmax((b - a).len(), (c - b).len()), fmax((a - c).len(), 1e-12))
      if area2 / maxE > 1e-8:
        outp.add(OutTri(
          v: [a, b, c], tagIdx: tagIdx, lineage: lineage, matId: matId, surface: surface))
  if pts.len == 3:
    if flip: emitOne(pts[0], pts[2], pts[1])
    else: emitOne(pts[0], pts[1], pts[2])
    return
  # Max-min-height ear triangulation of a convex polygon.
  while pts.len > 3:
    let k = pts.len
    var bestI = 0
    var bestH = -1.0
    for i in 0..<k:
      let a = pts[(i + k - 1) mod k]
      let b = pts[i]
      let c = pts[(i + 1) mod k]
      let crossVal = (b - a).cross(c - a)
      if crossVal.dot(normal) <= 0.0:
        continue
      let area2 = crossVal.len()
      let maxE = fmax(fmax((b - a).len(), (c - b).len()), fmax((a - c).len(), 1e-12))
      let h = area2 / maxE
      if h > bestH:
        bestH = h
        bestI = i
    let a = pts[(bestI + k - 1) mod k]
    let b = pts[bestI]
    let c = pts[(bestI + 1) mod k]
    if bestH > 1e-8:
      if flip: emitOne(a, c, b)
      else: emitOne(a, b, c)
    pts.delete(bestI)
  if flip: emitOne(pts[0], pts[2], pts[1])
  else: emitOne(pts[0], pts[1], pts[2])

# ---------------------------------------------------------------------------
# Arrangement split stage
# ---------------------------------------------------------------------------

## Intern a tag set (plus an optional extra tag) into a deduplicated table.
func internTags*(
    tags: seq[Tag], extraTag: Option[string], tagTable: var seq[seq[Tag]]): uint32 =
  if extraTag.isNone:
    for pos, existing in tagTable:
      if existing == tags:
        return uint32(pos)
    let id = uint32(tagTable.len)
    tagTable.add tags
    return id
  let et = extraTag.get
  var hasEt = false
  for x in tags:
    if x == et:
      hasEt = true
      break
  if hasEt:
    for pos, existing in tagTable:
      if existing == tags:
        return uint32(pos)
    let id = uint32(tagTable.len)
    tagTable.add tags
    return id
  var full = tags
  full.add et
  for pos, existing in tagTable:
    if existing == full:
      return uint32(pos)
  let id = uint32(tagTable.len)
  tagTable.add full
  id

## Where triangle `v` meets a plane (signed distances `d`), as the extent along
## a line: `(lo, loRef, hi, hiRef)` with params `t = dir . p` from projections `pv`.
## A ref is a vertex (`0..3`) or an edge crossing (`3 + edge`).
func planeMeetExtent*(d: array[3, float], pv: array[3, float]): Option[(float, uint8, float, uint8)] =
  var lo = (Inf, 0'u8)
  var hi = (NegInf, 0'u8)
  for i in 0..<3:
    if abs(d[i]) <= PlaneEps:
      if pv[i] < lo[0]:
        lo = (pv[i], uint8(i))
      if pv[i] > hi[0]:
        hi = (pv[i], uint8(i))
    let j = (i + 1) mod 3
    let (di, dj) = (d[i], d[j])
    if (di > PlaneEps and dj < -PlaneEps) or (di < -PlaneEps and dj > PlaneEps):
      let t = pv[i] + (pv[j] - pv[i]) * (di / (di - dj))
      if t < lo[0]:
        lo = (t, uint8(3 + i))
      if t > hi[0]:
        hi = (t, uint8(3 + i))
  if lo[0] <= hi[0]: some((lo[0], lo[1], hi[0], hi[1])) else: none((float, uint8, float, uint8))

## The 3D point behind a `planeMeetExtent` ref, interpolated from the edge's
## lexicographically smaller end for bit-identical shared points.
func planeMeetPoint*(v: array[3, Vec3], d: array[3, float], r: uint8): Vec3 =
  if r < 3:
    return v[int(r)]
  let i = int(r) - 3
  let j = (i + 1) mod 3
  var p: Vec3
  var q: Vec3
  var dp: float
  var dq: float
  if (v[i].x, v[i].y, v[i].z) <= (v[j].x, v[j].y, v[j].z):
    (p, q, dp, dq) = (v[i], v[j], d[i], d[j])
  else:
    (p, q, dp, dq) = (v[j], v[i], d[j], d[i])
  p.lerp(q, clamp(dp / (dp - dq), 0.0, 1.0))

## Point-merge distance of the arrangement split (the boolean's weld distance).
const ArrMerge = 1e-6
## Distance at which a point counts as lying on a line.
const ArrOnLine = 1e-9
## Most points one triangle's arrangement may hold before the plane splitter takes over.
const ArrMaxPoints = 192
## Sine of the smallest angle between crossing planes the exact split handles.
const ArrMinSin = 0.05

func allGt(d: array[3, float], eps: float): bool =
  d[0] > eps and d[1] > eps and d[2] > eps

func allLt(d: array[3, float], eps: float): bool =
  d[0] < -eps and d[1] < -eps and d[2] < -eps

## Intersection segments of `t` with candidate triangles `cands` of the other
## operand, plus overlapping coplanar candidate indices. False when a crossing
## is outside what the exact split proves.
func arrangementSegments*(
    t: Tri,
    cands: openArray[uint32],
    otherTris: seq[Tri],
    segs: var seq[(Vec3, Vec3)],
    coplanarCands: var seq[uint32],
): bool =
  segs.setLen(0)
  coplanarCands.setLen(0)
  for ci in cands:
    let tb = otherTris[int(ci)]
    let d = [
      t.normal.dot(tb.v[0]) - t.w,
      t.normal.dot(tb.v[1]) - t.w,
      t.normal.dot(tb.v[2]) - t.w,
    ]
    if allGt(d, PlaneEps) or allLt(d, PlaneEps):
      continue
    if abs(t.normal.dot(tb.normal)) > 1.0 - 1e-6:
      if abs(d[0]) > PlaneEps or abs(d[1]) > PlaneEps or abs(d[2]) > PlaneEps:
        return false
      if coplanarTrisOverlap(t, tb):
        coplanarCands.add ci
      continue
    let e = [
      tb.normal.dot(t.v[0]) - tb.w,
      tb.normal.dot(t.v[1]) - tb.w,
      tb.normal.dot(t.v[2]) - tb.w,
    ]
    if allGt(e, PlaneEps) or allLt(e, PlaneEps):
      continue
    let dirRaw = t.normal.cross(tb.normal)
    let dl = dirRaw.len()
    if dl < ArrMinSin:
      # Planes meeting at a grazing angle: the meeting line is ill-conditioned.
      return false
    let dir = dirRaw / dl
    let aExt = planeMeetExtent(e, [dir.dot(t.v[0]), dir.dot(t.v[1]), dir.dot(t.v[2])])
    if aExt.isNone:
      continue
    let bExt = planeMeetExtent(d, [dir.dot(tb.v[0]), dir.dot(tb.v[1]), dir.dot(tb.v[2])])
    if bExt.isNone:
      continue
    let (alo, alr, ahi, ahr) = aExt.get
    let (blo, blr, bhi, bhr) = bExt.get
    let loT = fmax(alo, blo)
    let hiT = fmin(ahi, bhi)
    if hiT - loT <= 1e-12:
      continue
    if hiT - loT <= 0.5 * ArrMerge:
      return false
    let loP = if alo >= blo: planeMeetPoint(t.v, e, alr) else: planeMeetPoint(tb.v, d, blr)
    let hiP = if ahi <= bhi: planeMeetPoint(t.v, e, ahr) else: planeMeetPoint(tb.v, d, bhr)
    if (hiP - loP).len() <= ArrMerge:
      return false
    segs.add((loP, hiP))
  true

## Constrained triangulation of `t` with segments `segs` and extra boundary
## points `steiner`, writing the triangulation and 3D positions into `scratch`.
proc arrangementCdt*(
    t: Tri,
    segs: seq[(Vec3, Vec3)],
    steiner: seq[Vec3],
    scratch: var CdtScratch,
): bool =
  # 2D frame: drop the dominant normal axis, mirrored so `t` stays counter-clockwise.
  let n = t.normal
  var ax, ay: int
  var sgn: float
  if abs(n.x) >= abs(n.y) and abs(n.x) >= abs(n.z):
    (ax, ay, sgn) = (1, 2, n.x)
  elif abs(n.y) >= abs(n.z):
    (ax, ay, sgn) = (2, 0, n.y)
  else:
    (ax, ay, sgn) = (0, 1, n.z)
  let comp = proc(p: Vec3, k: int): float =
    case k
    of 0: p.x
    of 1: p.y
    else: p.z
  let to2 = proc(p: Vec3): array[2, float] =
    let u = comp(p, ax)
    [if sgn < 0.0: -u else: u, comp(p, ay)]
  let e0 = t.v[1] - t.v[0]
  let e1 = t.v[2] - t.v[1]
  let e2 = t.v[0] - t.v[2]
  let l0 = e0.len()
  let l1 = e1.len()
  let l2 = e2.len()
  let maxEdge = fmax(fmax(l0, l1), l2)
  if maxEdge < 1e-5:
    return false
  if not scratch.cdt.reset([to2(t.v[0]), to2(t.v[1]), to2(t.v[2])], ArrOnLine):
    return false
  scratch.pts3.setLen(0)
  for x in t.v:
    scratch.pts3.add x
  # Inserted points, merged within the weld distance, with their CDT index.
  var ends: seq[(Vec3, uint32)] = @[]
  for k, v in t.v:
    ends.add((v, uint32(k)))
  let edges = [
    (t.v[0], e0, 1.0 / fmax(l0, 1e-300)),
    (t.v[1], e1, 1.0 / fmax(l1, 1e-300)),
    (t.v[2], e2, 1.0 / fmax(l2, 1e-300)),
  ]
  let onLineSq = ArrOnLine * ArrOnLine
  let isInterior = proc(p: Vec3): bool =
    for (a, ab, invLen) in edges:
      let cSq = (p - a).cross(ab).lenSq()
      if not (cSq * (invLen * invLen) > onLineSq):
        return false
    true
  # Boundary points go in before interior ones (fewer flips).
  # slot == 0 is a steiner point; slot > 0 writes the resolved vertex ID into segIdx[slot - 1].
  var order: seq[(bool, uint32, Vec3)] = @[]
  for p in steiner:
    order.add((false, 0'u32, p))
  for si, seg in segs:
    let base = uint32(2 * si + 1)
    order.add((isInterior(seg[0]), base, seg[0]))
    order.add((isInterior(seg[1]), base + 1, seg[1]))
  order.sort(proc(a, b: (bool, uint32, Vec3)): int = cmp(a[0], b[0]))
  var segIdx = newSeq[uint32](segs.len * 2)
  for x in mitems(segIdx):
    x = high(uint32)
  let mergeSq = ArrMerge * ArrMerge
  for item in order:
    let (_, slot, p) = item
    var existing = -1
    for j, endItem in ends:
      if (endItem[0] - p).lenSq() <= mergeSq:
        existing = j
        break
    if existing >= 0:
      if slot > 0:
        segIdx[int(slot) - 1] = ends[existing][1]
      continue
    if scratch.cdt.p.len >= ArrMaxPoints:
      return false
    let viOpt = scratch.cdt.insert(to2(p))
    if viOpt.isNone:
      return false
    let vi = viOpt.get
    if int(vi) == scratch.pts3.len:
      scratch.pts3.add p
    elif int(vi) > scratch.pts3.len:
      return false
    ends.add((p, vi))
    if slot > 0:
      segIdx[int(slot) - 1] = vi
  for si in 0..<segs.len:
    let a = segIdx[2 * si]
    let b = segIdx[2 * si + 1]
    if a == high(uint32) or b == high(uint32):
      return false
    if a != b and not scratch.constrain(a, b):
      return false
  let nt = scratch.cdt.t.len
  var areaSum = 0.0
  for ti in 0..<nt:
    let a2 = scratch.cdt.area2(ti)
    if a2 <= 0.0 or a2.isNaN:
      return false
    areaSum += a2
  let total = scratch.cdt.area2OfCorners()
  let err = abs(areaSum - total)
  if err > 1e-9 * abs(total) or err.isNaN:
    return false
  # Intersection curves end only on t's boundary: an interior vertex with an
  # odd number of constraint edges is a dangling curve.
  scratch.deg.setLen(0)
  scratch.deg.setLen(scratch.cdt.p.len)
  for ti in 0..<nt:
    let fx = scratch.cdt.fixed[ti]
    let tri = scratch.cdt.t[ti]
    for k in 0..<3:
      if fx[k]:
        inc scratch.deg[int(tri[(k + 1) mod 3])]
        inc scratch.deg[int(tri[(k + 2) mod 3])]
  for vi in 3..<scratch.deg.len:
    let dg = scratch.deg[vi]
    # Each interior constraint edge was counted from both sides.
    if ((dg div 2) mod 2) == 1 and isInterior(scratch.pts3[vi]):
      return false
  true

## Emit one triangle with provenance, flipping winding and surface sense.
func pushOutTri*(meta: TriMeta, v: array[3, Vec3], flip: bool, outp: var seq[OutTri]) =
  let vv = if flip: [v[0], v[2], v[1]] else: v
  let surface =
    if flip and meta.surface.isSome: some(meta.surface.get.flipped())
    else: meta.surface
  outp.add(OutTri(
    v: vv, tagIdx: meta.tagIdx, lineage: meta.lineage, matId: meta.matId, surface: surface))

## Emit `t` whole (no cut), split at its `steiner` edge points when there are any.
proc emitWholeTri*(
    t: Tri,
    meta: TriMeta,
    steiner: seq[Vec3],
    flip: bool,
    outp: var seq[OutTri],
    cdtScratch: var CdtScratch,
) =
  if steiner.len > 0 and arrangementCdt(t, @[], steiner, cdtScratch):
    for tri in cdtScratch.cdt.t:
      pushOutTri(meta, [
        cdtScratch.pts3[int(tri[0])],
        cdtScratch.pts3[int(tri[1])],
        cdtScratch.pts3[int(tri[2])],
      ], flip, outp)
    return
  pushOutTri(meta, t.v, flip, outp)

## Split `t` exactly along its intersection segments with `other`, classify
## each region once, and emit kept triangles. Returns false (emitting nothing)
## when the input is outside what the exact split proves.
proc splitTriArrangement*(
    t: Tri,
    tm: TriMeta,
    cands: openArray[uint32],
    otherTris: seq[Tri],
    otherBvh: var TriBvh,
    op: BoolOp,
    isA: bool,
    steiner: seq[Vec3],
    outTris: var seq[OutTri],
    segs: var seq[(Vec3, Vec3)],
    coplanarCands: var seq[uint32],
    cdtScratch: var CdtScratch,
): bool =
  if not arrangementSegments(t, cands, otherTris, segs, coplanarCands):
    return false
  if segs.len == 0:
    let tc = t.centroid()
    let loc = classifyPointVsMesh(tc, t.normal, otherTris, otherBvh, coplanarCands)
    if coplanarCands.len > 0:
      for v in t.v:
        let p = tc.lerp(v, 0.9)
        if classifyPointVsMesh(p, t.normal, otherTris, otherBvh, coplanarCands) != loc:
          return false
    let flip = keepDecision(op, isA, loc)
    if flip.isSome:
      emitWholeTri(t, tm, steiner, flip.get, outTris, cdtScratch)
    return true
  if not arrangementCdt(t, segs, steiner, cdtScratch):
    return false
  let nt = cdtScratch.cdt.t.len
  let nRegions = cdtScratch.computeRegions()
  cdtScratch.rep.setLen(0)
  cdtScratch.rep.setLen(nRegions)
  for i in 0..<nRegions:
    cdtScratch.rep[i] = (-1.0, 0)
  for ti in 0..<nt:
    let a2 = cdtScratch.cdt.area2(ti)
    let ri = int(cdtScratch.label[ti])
    if a2 > cdtScratch.rep[ri][0]:
      cdtScratch.rep[ri] = (a2, ti)
  cdtScratch.keep.setLen(0)
  for rIdx in 0..<nRegions:
    let ti = cdtScratch.rep[rIdx][1]
    let tri = cdtScratch.cdt.t[ti]
    let c = (cdtScratch.pts3[int(tri[0])] + cdtScratch.pts3[int(tri[1])] +
      cdtScratch.pts3[int(tri[2])]) * (1.0 / 3.0)
    cdtScratch.keep.add keepDecision(
      op, isA, classifyPointVsMesh(c, t.normal, otherTris, otherBvh, coplanarCands))
  for ti in 0..<nt:
    let decision = cdtScratch.keep[int(cdtScratch.label[ti])]
    if decision.isSome:
      let tri = cdtScratch.cdt.t[ti]
      pushOutTri(tm, [
        cdtScratch.pts3[int(tri[0])],
        cdtScratch.pts3[int(tri[1])],
        cdtScratch.pts3[int(tri[2])],
      ], decision.get, outTris)
  true

# ---------------------------------------------------------------------------
# Normalization frame, frozen seam data, and repair helpers
# ---------------------------------------------------------------------------

## Shared unit-cube normalization around the combined AABB center.
type
  NormFrame* = object
    center*: Vec3
    scale*: float
    invScale*: float
    active*: bool

func identityNormFrame*(): NormFrame =
  NormFrame(center: Vec3Zero, scale: 1.0, invScale: 1.0, active: false)

func toNorm*(f: NormFrame, p: Vec3): Vec3 =
  if f.active: (p - f.center) * f.invScale else: p

func toWorld*(f: NormFrame, p: Vec3): Vec3 =
  if f.active: p * f.scale + f.center else: p

func cmpVec*(a, b: Vec3): int =
  result = totalCmp(a.x, b.x)
  if result == 0:
    result = totalCmp(a.y, b.y)
    if result == 0:
      result = totalCmp(a.z, b.z)

func cmpKey3*(a, b: array[3, uint64]): int =
  for i in 0..<3:
    if a[i] < b[i]: return -1
    if a[i] > b[i]: return 1
  0

func cmpKeyPair*(a, b: (array[3, uint64], array[3, uint64])): int =
  result = cmpKey3(a[0], b[0])
  if result == 0:
    result = cmpKey3(a[1], b[1])

## Frozen seam vertices and edges of a localized rebuild.
type
  Frozen* = object
    keys*: seq[array[3, uint64]]
    ## Seam edges as sorted, canonically ordered endpoint key pairs.
    edges*: seq[(array[3, uint64], array[3, uint64])]

func noFrozen*(): Frozen =
  Frozen(keys: @[], edges: @[])

func frozenKey*(p: Vec3): array[3, uint64] =
  [cast[uint64](p.x), cast[uint64](p.y), cast[uint64](p.z)]

func hasKey(keys: seq[array[3, uint64]], k: array[3, uint64]): bool =
  ## Binary search over sorted keys.
  var lo = 0
  var hi = keys.len - 1
  while lo <= hi:
    let mid = (lo + hi) div 2
    let c = cmpKey3(keys[mid], k)
    if c == 0: return true
    if c < 0: lo = mid + 1
    else: hi = mid - 1
  false

func hasEdgePair(edges: seq[(array[3, uint64], array[3, uint64])],
    pair: (array[3, uint64], array[3, uint64])): bool =
  var lo = 0
  var hi = edges.len - 1
  while lo <= hi:
    let mid = (lo + hi) div 2
    let c = cmpKeyPair(edges[mid], pair)
    if c == 0: return true
    if c < 0: lo = mid + 1
    else: hi = mid - 1
  false

## Per-vertex frozen flags for `verts` (empty, i.e. all false, when nothing is frozen).
func mask*(fz: Frozen, verts: seq[Vec3]): seq[bool] =
  if fz.keys.len == 0:
    return @[]
  result = newSeqOfCap[bool](verts.len)
  for p in verts:
    result.add hasKey(fz.keys, frozenKey(p))

func isFrozen*(mask: openArray[bool], v: int): bool =
  v >= 0 and v < mask.len and mask[v]

## True if undirected edge key `(lo shl 32) or hi` is a seam edge.
func seamEdge*(fz: Frozen, mask: openArray[bool], verts: seq[Vec3], ek: uint64): bool =
  let u = int(ek shr 32)
  let v = int(ek and 0xFFFF_FFFF'u64)
  if mask.len == 0 or not isFrozen(mask, u) or not isFrozen(mask, v):
    return false
  let (ku, kv) = (frozenKey(verts[u]), frozenKey(verts[v]))
  let pair = if cmpKey3(ku, kv) <= 0: (ku, kv) else: (kv, ku)
  hasEdgePair(fz.edges, pair)

## Counting sort on the high bits, then a per-bucket sort.
proc sortEdgeKeys*(keys: var seq[uint64], shift: uint32) =
  let nKeys = keys.len
  var nBuckets = 0
  for k in keys:
    let b = int(k shr shift) + 1
    if b > nBuckets:
      nBuckets = b
  if nKeys < 256 or nBuckets > nKeys * 4:
    sort(keys)
    return
  var start = newSeq[uint32](nBuckets + 1)
  for k in keys:
    inc start[int(k shr shift) + 1]
  for b in 0..<nBuckets:
    start[b + 1] += start[b]
  var fill = start
  var outp = newSeq[uint64](nKeys)
  for k in keys:
    let bucket = int(k shr shift)
    outp[int(fill[bucket])] = k
    inc fill[bucket]
  for b in 0..<nBuckets:
    let lo = int(start[b])
    let hi = int(start[b + 1])
    if hi - lo > 1:
      sort(outp.toOpenArray(lo, hi - 1))
  keys = outp

## Count edges that are not used exactly twice (a seam edge may be used once).
proc countBadEdges*(mesh: PolyMesh, fz: Frozen): int =
  if mesh.faces.len == 0:
    return 1
  let fmask = fz.mask(mesh.verts)
  var edges: seq[uint64] = newSeqOfCap[uint64](mesh.faces.len * 3)
  for f in mesh.faces:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u != v:
        let (a, b) = if u < v: (u, v) else: (v, u)
        edges.add((uint64(a) shl 32) or uint64(b))
  sortEdgeKeys(edges, 32)
  var i = 0
  let m = edges.len
  while i < m:
    let e = edges[i]
    var j = i + 1
    while j < m and edges[j] == e:
      inc j
    if j - i != 2 and not (j - i == 1 and fz.seamEdge(fmask, mesh.verts, e)):
      inc result
    i = j

## Edge length near the tool, in tool extents, beyond which edges are split.
const ArrGrade = 4.0
## Most pieces one edge is split into.
const ArrMaxEdgePieces = 32

## Points that split edges of `t` longer than `splitLen` and touching `near`
## into equal pieces, from the lexicographically smaller end so both triangles
## sharing an edge add bit-identical points (no T-junctions).
func longEdgePoints*(
    t: Tri, splitLen: float, near: Aabb, fz: Frozen, outp: var seq[Vec3]) =
  outp.setLen(0)
  if not splitLen.isFinite or splitLen <= 0.0:
    return
  for k in 0..<3:
    let a = t.v[k]
    let b = t.v[(k + 1) mod 3]
    let length = (b - a).len()
    if length <= splitLen or length.isNaN:
      continue
    let eb = Aabb(min: a.min(b), max: a.max(b))
    if not eb.overlaps(near, 1e-5):
      continue
    if fz.keys.len > 0:
      let (ka, kb) = (frozenKey(a), frozenKey(b))
      let pair = if cmpKey3(ka, kb) <= 0: (ka, kb) else: (kb, ka)
      if hasEdgePair(fz.edges, pair):
        continue
    let n = min(int(ceil(length / splitLen)), ArrMaxEdgePieces)
    let (p, q) = if cmpVec(a, b) <= 0: (a, b) else: (b, a)
    for i in 1..<n:
      outp.add(p + (q - p) * (float(i) / float(n)))

# ---------------------------------------------------------------------------
# Localization helpers
# ---------------------------------------------------------------------------

## Exact (separating-axis) triangle / axis-aligned box overlap test
## (Akenine-Moeller), with a tiny relative slack so touching overlaps.
func triOverlapsAabb*(t: array[3, Vec3], bb: Aabb): bool =
  let c = (bb.min + bb.max) * 0.5
  let h = (bb.max - bb.min) * 0.5
  let v = [t[0] - c, t[1] - c, t[2] - c]
  let slack = 1e-12 * (h.x + h.y + h.z + 1.0)
  let axisSep = proc(ax: Vec3): bool =
    let p = [v[0].dot(ax), v[1].dot(ax), v[2].dot(ax)]
    let r = h.x * abs(ax.x) + h.y * abs(ax.y) + h.z * abs(ax.z)
    fmin(fmin(p[0], p[1]), p[2]) > r + slack or
      fmax(fmax(p[0], p[1]), p[2]) < -r - slack
  let e = [v[1] - v[0], v[2] - v[1], v[0] - v[2]]
  let units = [Vec3X, Vec3Y, Vec3Z]
  for u in units:
    if axisSep(u):
      return false
  let n = e[0].cross(e[1])
  if axisSep(n):
    return false
  for ei in e:
    for u in units:
      let ax = u.cross(ei)
      if ax.lenSq() > 1e-300 and axisSep(ax):
        return false
  true

## Connected face groups of a mesh, by shared edges (union-find over faces).
proc connectedFaceGroups*(mesh: PolyMesh): seq[seq[int]] =
  let nFaces = mesh.faces.len
  var edges: seq[(uint32, uint32, uint32)] =
    newSeqOfCap[(uint32, uint32, uint32)](nFaces * 4)
  for fi, f in mesh.faces:
    let n = f.verts.len
    let fi32 = uint32(fi)
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u != v:
        let (a, b) =
          if u < v: (uint32(u), uint32(v))
          else: (uint32(v), uint32(u))
        edges.add((a, b, fi32))
  edges.sort(proc(x, y: (uint32, uint32, uint32)): int =
    result = cmp(x[0], y[0])
    if result == 0:
      result = cmp(x[1], y[1])
  )

  var parent = newSeq[uint32](nFaces)
  for i in 0..<nFaces:
    parent[i] = uint32(i)
  proc find(parent: var seq[uint32], x0: uint32): uint32 =
    var x = x0
    while parent[int(x)] != x:
      let gp = parent[int(parent[int(x)])]
      parent[int(x)] = gp
      x = gp
    x

  var i = 0
  let m = edges.len
  while i < m:
    let (u, v, f0) = edges[i]
    var j = i + 1
    while j < m and edges[j][0] == u and edges[j][1] == v:
      let ra = find(parent, f0)
      let rb = find(parent, edges[j][2])
      if ra != rb:
        parent[int(rb)] = ra
      inc j
    i = j

  var rootToCid = newSeq[uint32](nFaces)
  for x in mitems(rootToCid):
    x = high(uint32)
  for fi in 0..<nFaces:
    let r = int(find(parent, uint32(fi)))
    if rootToCid[r] == high(uint32):
      rootToCid[r] = uint32(result.len)
      result.add @[]
    result[int(rootToCid[r])].add fi

# ---------------------------------------------------------------------------
# Operand preparation
# ---------------------------------------------------------------------------

## Extract triangulated geometry and provenance from a whole mesh.
proc extractTris*(
    mesh: PolyMesh,
    nfFrame: NormFrame,
    extraTag: Option[string],
    matRemap: seq[uint16],
    surfOffset: uint32,
    tagTable: var seq[seq[Tag]],
): (seq[Tri], seq[TriMeta]) =
  let cap = mesh.faces.len * 2
  var outp = newSeqOfCap[Tri](cap)
  var meta = newSeqOfCap[TriMeta](cap)
  for fi, f in mesh.faces:
    let tid = internTags(f.tags, extraTag, tagTable)
    let mid =
      if matRemap.len == 0: f.matId
      elif int(f.matId) < matRemap.len: matRemap[int(f.matId)]
      else: 0'u16
    var surf: Option[SurfaceRef] = none(SurfaceRef)
    if f.surface.isSome:
      let sr = f.surface.get
      surf = some(newSurfaceRef(sr.id + surfOffset, sr.sameSense))
    let tm = TriMeta(tagIdx: tid, matId: mid, surface: surf, lineage: f.lineage)
    for tri in mesh.triangulateFace(fi):
      let t = fromVerts(
        nfFrame.toNorm(mesh.verts[tri[0]]),
        nfFrame.toNorm(mesh.verts[tri[1]]),
        nfFrame.toNorm(mesh.verts[tri[2]]),
      )
      if t.isSome:
        outp.add t.get
        meta.add tm
  (outp, meta)

## Extract triangles (with provenance) of selected faces only.
proc extractTrisOf*(
    mesh: PolyMesh,
    faces: openArray[int],
    nfFrame: NormFrame,
    tagTable: var seq[seq[Tag]],
): (seq[Tri], seq[TriMeta]) =
  let cap = faces.len * 2
  var outp = newSeqOfCap[Tri](cap)
  var meta = newSeqOfCap[TriMeta](cap)
  for fi in faces:
    let f = mesh.faces[fi]
    let tid = internTags(f.tags, none(string), tagTable)
    let tm = TriMeta(tagIdx: tid, matId: f.matId, surface: f.surface, lineage: f.lineage)
    for tri in mesh.triangulateFace(fi):
      let t = fromVerts(
        nfFrame.toNorm(mesh.verts[tri[0]]),
        nfFrame.toNorm(mesh.verts[tri[1]]),
        nfFrame.toNorm(mesh.verts[tri[2]]),
      )
      if t.isSome:
        outp.add t.get
        meta.add tm
  (outp, meta)

## Extract only hot triangle geometry for classification-only faces.
proc extractTrisGeomOnly*(
    mesh: PolyMesh,
    faces: openArray[int],
    nfFrame: NormFrame,
    outp: var seq[Tri],
) =
  for fi in faces:
    for tri in mesh.triangulateFace(fi):
      let t = fromVerts(
        nfFrame.toNorm(mesh.verts[tri[0]]),
        nfFrame.toNorm(mesh.verts[tri[1]]),
        nfFrame.toNorm(mesh.verts[tri[2]]),
      )
      if t.isSome:
        outp.add t.get

## Output-sensitive split bookkeeping for operand A.
type
  LocalPatch* = object
    ## Faces of A rebuilt by the boolean, in face order.
    patch*: seq[int]
    ## Faces of A copied unchanged, in face order.
    keep*: seq[int]
    ## Indices into `keep` of kept faces touching at least one seam vertex.
    seamKeepPos*: seq[int]
    ## Exact working-space position key of each seam vertex, sorted, with its index in A.
    seamKeys*: seq[(array[3, uint64], int)]
    ## The same for every patch vertex (seam included).
    patchVkeys*: seq[(array[3, uint64], int)]
    ## Seam edges as sorted position-key pairs.
    seamEdges*: seq[(array[3, uint64], array[3, uint64])]
    ## Kept faces a parity ray from a point of B can reach.
    classify*: seq[int]
    ## Bounds of all of A (root box of the partial classification BVH).
    aBounds*: Aabb

  PreparedCsgA* = object
    a*: ref PolyMesh
    nfFrame*: NormFrame
    trisA*: seq[Tri]
    metaA*: seq[TriMeta]
    bvhA*: TriBvh
    ## Leading `nSrcA` triangles of `trisA` are subdivided and emitted; the
    ## rest only classify B's fragments.
    nSrcA*: int
    ## Seam with untouched faces (empty for a global boolean).
    frozen*: Frozen
    ## Split triangles exactly along intersection segments.
    arrangement*: bool
    tagTable*: seq[seq[Tag]]
    tagTableALen*: int
    mergedMats*: seq[Material]
    bMatRemap*: seq[uint16]

## Prepare operand A for a global (`local == none`) or localized boolean.
proc withFaces*(
    a: ref PolyMesh,
    b: PolyMesh,
    nfFrame: NormFrame,
    local: Option[LocalPatch],
): PreparedCsgA =
  # Merge material palettes from A and B (invariant across vertex perturbations of B).
  var mergedMats = a.materials
  var bMatRemap: seq[uint16] = @[]
  if b.materials.len > 0:
    if mergedMats.len == 0 and a.faces.len > 0:
      mergedMats.add defaultMaterial()
    for bm in b.materials:
      var pos = -1
      for i, m in mergedMats:
        if m == bm:
          pos = i
          break
      if pos >= 0:
        bMatRemap.add uint16(pos)
      else:
        let idx = uint16(mergedMats.len)
        mergedMats.add bm
        bMatRemap.add idx

  var tagTable: seq[seq[Tag]] = newSeqOfCap[seq[Tag]](16)
  var trisA: seq[Tri]
  var metaA: seq[TriMeta]
  var nSrcA: int
  var frozen: Frozen
  if local.isNone:
    (trisA, metaA) = extractTris(a[], nfFrame, none(string), @[], 0'u32, tagTable)
    nSrcA = trisA.len
    frozen = noFrozen()
  else:
    let lp = local.get
    (trisA, metaA) = extractTrisOf(a[], lp.patch, nfFrame, tagTable)
    nSrcA = trisA.len
    extractTrisGeomOnly(a[], lp.classify, nfFrame, trisA)
    var keys: seq[array[3, uint64]] = @[]
    for item in lp.seamKeys:
      keys.add item[0]
    frozen = Frozen(keys: keys, edges: lp.seamEdges)

  let tagTableALen = tagTable.len
  let bvhA =
    if local.isNone: build(trisA)
    else: build(trisA).intoPartial(local.get.aBounds)

  PreparedCsgA(
    a: a,
    nfFrame: nfFrame,
    trisA: trisA,
    metaA: metaA,
    bvhA: bvhA,
    nSrcA: nSrcA,
    frozen: frozen,
    arrangement: true,
    tagTable: tagTable,
    tagTableALen: tagTableALen,
    mergedMats: mergedMats,
    bMatRemap: bMatRemap,
  )

func isLocal*(p: PreparedCsgA): bool =
  p.nSrcA < p.trisA.len or p.frozen.keys.len > 0

# ---------------------------------------------------------------------------
# Local patch selection
# ---------------------------------------------------------------------------

## Smallest operand A worth localizing.
const LocalMinAFaces = 64
## Clearance between B and any untouched face of A.
const LocalWindowPad = 2e-3
## Distinct windows tested per face before falling back to one window around all of B.
const LocalMaxWindows = 64

func sortedContainsU64(s: seq[uint64], x: uint64): bool =
  var lo = 0
  var hi = s.len - 1
  while lo <= hi:
    let mid = (lo + hi) div 2
    if s[mid] == x: return true
    if s[mid] < x: lo = mid + 1
    else: hi = mid - 1
  false

func sortedContainsKey(s: seq[(array[3, uint64], int)], k: array[3, uint64]): bool =
  var lo = 0
  var hi = s.len - 1
  while lo <= hi:
    let mid = (lo + hi) div 2
    let c = cmpKey3(s[mid][0], k)
    if c == 0: return true
    if c < 0: lo = mid + 1
    else: hi = mid - 1
  false

## Output-sensitive split of operand A for a boolean with a comparatively
## small operand B. None when localizing cannot pay off or cannot be done
## exactly (duplicate seam positions).
proc selectLocalPatch*(
    a, b: PolyMesh, nfFrame: NormFrame, wide: bool): Option[LocalPatch] =
  let nf = a.faces.len
  if nf < LocalMinAFaces or b.faces.len == 0:
    return none(LocalPatch)
  var windows: seq[Aabb] = @[]
  for comp in connectedFaceGroups(b):
    var bb = emptyAabb()
    for fi in comp:
      for vi in b.faces[fi].verts:
        bb.includePoint(b.verts[vi])
    if bb.isValid:
      windows.add bb
  if windows.len == 0:
    return none(LocalPatch)
  if windows.len > LocalMaxWindows:
    windows = @[b.aabb()]

  let nv = a.verts.len
  var padded: seq[Aabb] = @[]
  for w in windows:
    padded.add Aabb(
      min: w.min - splat(LocalWindowPad), max: w.max + splat(LocalWindowPad))
  # Union of all padded windows mapped to A's world space for fast face rejection.
  var allPadNorm = emptyAabb()
  for w in padded:
    allPadNorm.includePoint(w.min)
    allPadNorm.includePoint(w.max)
  let ulpPad = splat(1e-11 * fmax(nfFrame.scale, 1.0))
  let allPadWorld = Aabb(
    min: nfFrame.toWorld(allPadNorm.min) - ulpPad,
    max: nfFrame.toWorld(allPadNorm.max) + ulpPad,
  )
  var minWinNorm = splat(Inf)
  for w in windows:
    minWinNorm = minWinNorm.min(w.min)
  let rayMinWorld = nfFrame.toWorld(minWinNorm)

  # Patch = faces with a triangle that truly meets a padded window.
  var inPatch = newSeq[bool](nf)
  for fi, f in a.faces:
    var fbW = emptyAabb()
    for vi in f.verts:
      if vi < 0 or vi >= a.verts.len:
        return none(LocalPatch)
      fbW.includePoint(a.verts[vi])
    if not fbW.overlaps(allPadWorld, 0.0):
      continue
    var fb: Aabb
    if nfFrame.active:
      var bN = emptyAabb()
      for vi in f.verts:
        bN.includePoint(nfFrame.toNorm(a.verts[vi]))
      fb = bN
    else:
      fb = fbW
    var near: seq[Aabb] = @[]
    for w in padded:
      if w.overlaps(fb, 0.0):
        near.add w
    if near.len == 0:
      continue
    var hit = f.verts.len < 3
    if not hit:
      for tri in a.triangulateFace(fi):
        let t = [
          nfFrame.toNorm(a.verts[tri[0]]),
          nfFrame.toNorm(a.verts[tri[1]]),
          nfFrame.toNorm(a.verts[tri[2]]),
        ]
        for w in near:
          if triOverlapsAabb(t, w):
            hit = true
            break
        if hit:
          break
    inPatch[fi] = hit

  # Plus the faces across each edge of a touched face.
  var touchedV = newSeq[bool](nv)
  var touchedE: seq[uint64] = @[]
  for fi, f in a.faces:
    if not inPatch[fi]:
      continue
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      touchedV[u] = true
      touchedE.add(
        if u < v: (uint64(u) shl 32) or uint64(v)
        else: (uint64(v) shl 32) or uint64(u))
  sort(touchedE)
  var dedupE: seq[uint64] = @[]
  for e in touchedE:
    if dedupE.len == 0 or dedupE[^1] != e:
      dedupE.add e
  touchedE = dedupE
  for fi, f in a.faces:
    if inPatch[fi]:
      continue
    if wide:
      var anyTouched = false
      for v in f.verts:
        if touchedV[v]:
          anyTouched = true
          break
      inPatch[fi] = anyTouched
      continue
    var touchedCount = 0
    for v in f.verts:
      if touchedV[v]:
        inc touchedCount
    if touchedCount < 2:
      continue
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      let ek =
        if u < v: (uint64(u) shl 32) or uint64(v)
        else: (uint64(v) shl 32) or uint64(u)
      if sortedContainsU64(touchedE, ek):
        inPatch[fi] = true
        break
  var nPatch = 0
  for p in inPatch:
    if p:
      inc nPatch
  if nPatch * 2 > nf:
    return none(LocalPatch)

  var usedPatch = newSeq[bool](nv)
  var usedKeep = newSeq[bool](nv)
  var patch = newSeqOfCap[int](nPatch)
  var keep = newSeqOfCap[int](nf - nPatch)
  for fi, f in a.faces:
    let used = if inPatch[fi]:
      patch.add fi
      addr usedPatch
    else:
      keep.add fi
      addr usedKeep
    for vi in f.verts:
      used[][vi] = true

  var seamKeys: seq[(array[3, uint64], int)] = @[]
  for v in 0..<nv:
    if usedPatch[v] and usedKeep[v]:
      seamKeys.add (frozenKey(nfFrame.toNorm(a.verts[v])), v)
  sort(seamKeys, proc(x, y: (array[3, uint64], int)): int = cmpKey3(x[0], y[0]))
  var patchVkeys: seq[(array[3, uint64], int)] = @[]
  for v in 0..<nv:
    if usedPatch[v]:
      patchVkeys.add (frozenKey(nfFrame.toNorm(a.verts[v])), v)
  sort(patchVkeys, proc(x, y: (array[3, uint64], int)): int = cmpKey3(x[0], y[0]))

  # Exact splicing needs every patch position to name exactly one vertex of A,
  # and no kept vertex to sit on a seam position.
  for i in 0..<max(patchVkeys.len - 1, 0):
    if patchVkeys[i][0] == patchVkeys[i + 1][0]:
      return none(LocalPatch)
  if seamKeys.len > 0:
    var seamBbW = emptyAabb()
    for item in seamKeys:
      seamBbW.includePoint(a.verts[item[1]])
    for v, p in a.verts:
      if usedKeep[v] and not usedPatch[v] and
          p.x >= seamBbW.min.x and p.x <= seamBbW.max.x and
          p.y >= seamBbW.min.y and p.y <= seamBbW.max.y and
          p.z >= seamBbW.min.z and p.z <= seamBbW.max.z and
          sortedContainsKey(seamKeys, frozenKey(nfFrame.toNorm(p))):
        return none(LocalPatch)

  # Seam edges: used by both a kept and a patch face.
  let isSeamV = proc(v: int): bool = usedPatch[v] and usedKeep[v]
  var seamKeepPos: seq[int] = @[]
  var seamKeepFaces: seq[int] = @[]
  for ki, fi in keep:
    var touches = false
    for v in a.faces[fi].verts:
      if isSeamV(v):
        touches = true
        break
    if touches:
      seamKeepPos.add ki
      seamKeepFaces.add fi
  let edgeList = proc(faces: seq[int]): seq[uint64] =
    var outp: seq[uint64] = @[]
    for fi in faces:
      let fv = a.faces[fi].verts
      let n = fv.len
      for i in 0..<n:
        let u = fv[i]
        let v = fv[(i + 1) mod n]
        if u != v and isSeamV(u) and isSeamV(v):
          outp.add(
            if u < v: (uint64(u) shl 32) or uint64(v)
            else: (uint64(v) shl 32) or uint64(u))
    sort(outp)
    var dedup: seq[uint64] = @[]
    for e in outp:
      if dedup.len == 0 or dedup[^1] != e:
        dedup.add e
    dedup
  let keepE = edgeList(seamKeepFaces)
  var seamEdges: seq[(array[3, uint64], array[3, uint64])] = @[]
  for e in edgeList(patch):
    if sortedContainsU64(keepE, e):
      let ku = frozenKey(nfFrame.toNorm(a.verts[int(e shr 32)]))
      let kv = frozenKey(nfFrame.toNorm(a.verts[int(e and 0xFFFF_FFFF'u64)]))
      seamEdges.add(if cmpKey3(ku, kv) <= 0: (ku, kv) else: (kv, ku))
  sort(seamEdges, proc(x, y: (array[3, uint64], array[3, uint64])): int = cmpKeyPair(x, y))

  # A kept face can only be hit by a parity ray if its padded box meets the
  # box a window sweeps along a ray direction for t >= 0.
  let reach = proc(fb: Aabb): bool =
    let pad = 1e-3 + 1e-4 * fb.size().len()
    for w in windows:
      for ray in InsideRays:
        let inv = ray[1]
        var t0 = 0.0
        var t1 = Inf
        for (fmin, fmax, wmin, wmax, iv) in [
          (fb.min.x, fb.max.x, w.min.x, w.max.x, inv.x),
          (fb.min.y, fb.max.y, w.min.y, w.max.y, inv.y),
          (fb.min.z, fb.max.z, w.min.z, w.max.z, inv.z),
        ]:
          t0 = fmax(t0, (fmin - pad - wmax) * iv)
          t1 = fmin(t1, (fmax + pad - wmin) * iv)
        if t0 <= t1:
          return true
    false

  var aBoundsW = emptyAabb()
  for p in a.verts:
    aBoundsW.includePoint(p)
  let aBounds =
    if aBoundsW.isValid:
      Aabb(min: nfFrame.toNorm(aBoundsW.min), max: nfFrame.toNorm(aBoundsW.max))
    else:
      emptyAabb()
  let worldRaySlack = 2e-3 * nfFrame.scale + 1e-3 * aBoundsW.size().len()
  var classify: seq[int] = @[]
  for fi in keep:
    var fbW = emptyAabb()
    for vi in a.faces[fi].verts:
      fbW.includePoint(a.verts[vi])
    if fbW.max.x + worldRaySlack < rayMinWorld.x or
        fbW.max.y + worldRaySlack < rayMinWorld.y or
        fbW.max.z + worldRaySlack < rayMinWorld.z:
      continue
    let fb =
      if nfFrame.active:
        Aabb(min: nfFrame.toNorm(fbW.min), max: nfFrame.toNorm(fbW.max))
      else:
        fbW
    if reach(fb):
      classify.add fi

  some(LocalPatch(
    patch: patch,
    keep: keep,
    seamKeepPos: seamKeepPos,
    seamKeys: seamKeys,
    patchVkeys: patchVkeys,
    seamEdges: seamEdges,
    classify: classify,
    aBounds: aBounds,
  ))

# ---------------------------------------------------------------------------
# Splice proof
# ---------------------------------------------------------------------------

## Vertices (restricted to `only` when given) whose incident corner wedges do
## not chain into exactly one closed fan: pinched / bow-tie vertices that
## edge-based manifold counts miss. Expects a closed mesh around them.
func pinchedVertexCountFaces*(
    faces: openArray[Face], faceHint: int, only: Option[seq[bool]]): int =
  var wedges: seq[(int, int, int)] = newSeqOfCap[(int, int, int)](faceHint * 3)
  for f in faces:
    let n = f.verts.len
    for i in 0..<n:
      let v = f.verts[i]
      if only.isNone or (v < only.get.len and only.get[v]):
        wedges.add((v, f.verts[(i + n - 1) mod n], f.verts[(i + 1) mod n]))
  sort(wedges)
  var i = 0
  while i < wedges.len:
    var j = i + 1
    while j < wedges.len and wedges[j][0] == wedges[i][0]:
      inc j
    let fan = wedges[i..<j]
    # Walk wedge -> the wedge whose `prev` is this one's `next`; one cycle must cover all.
    var singleCycle = true
    for k in 0..<max(fan.len - 1, 0):
      if fan[k][1] == fan[k + 1][1]:
        singleCycle = false
        break
    if singleCycle:
      var cur = fan[0][2]
      var steps = 1
      while cur != fan[0][1] and steps <= fan.len:
        var lo = 0
        var hi = fan.len - 1
        var found = -1
        while lo <= hi:
          let mid = (lo + hi) div 2
          if fan[mid][1] == cur:
            found = mid
            break
          if fan[mid][1] < cur: lo = mid + 1
          else: hi = mid - 1
        if found < 0:
          break
        cur = fan[found][2]
        inc steps
      singleCycle = cur == fan[0][1] and steps == fan.len
    if not singleCycle:
      inc result
    i = j

func pinchedVertexCount*(mesh: PolyMesh, only: Option[seq[bool]]): int =
  pinchedVertexCountFaces(mesh.faces, mesh.faces.len, only)

type
  PreparedSplice* = object
    shell*: PolyMesh
    newWorldVerts*: seq[Vec3]
    patchFaces*: seq[Face]

## Validate and prepare splicing the rebuilt patch `m` (working coordinates,
## `toWorld` maps back) onto the kept faces of operand `a`. None unless every
## seam vertex survives, every seam edge is shared by exactly two oppositely
## oriented faces, and every touched vertex has a single closed fan.
proc prepareSplice*(
    lp: LocalPatch,
    a: PolyMesh,
    m0: PolyMesh,
    toWorld: proc(p: Vec3): Vec3 {.closure.},
): Option[PreparedSplice] =
  var shell = m0
  let patchVerts = shell.verts
  shell.verts.setLen(0)
  var patchFaces = shell.faces
  shell.faces.setLen(0)
  let origNv = a.verts.len
  var newWorldVerts: seq[Vec3] = @[]
  var seamHit = newSeq[bool](lp.seamKeys.len)
  var remap = newSeqOfCap[int](patchVerts.len)
  for p in patchVerts:
    let key = frozenKey(p)
    let seamIdx = block:
      var found = -1
      var lo = 0
      var hi = lp.seamKeys.len - 1
      while lo <= hi:
        let mid = (lo + hi) div 2
        let c = cmpKey3(lp.seamKeys[mid][0], key)
        if c == 0:
          found = mid
          break
        if c < 0: lo = mid + 1
        else: hi = mid - 1
      found
    if seamIdx >= 0:
      seamHit[seamIdx] = true
    var pvIdx = -1
    var lo = 0
    var hi = lp.patchVkeys.len - 1
    while lo <= hi:
      let mid = (lo + hi) div 2
      let c = cmpKey3(lp.patchVkeys[mid][0], key)
      if c == 0:
        pvIdx = mid
        break
      if c < 0: lo = mid + 1
      else: hi = mid - 1
    if pvIdx >= 0:
      remap.add lp.patchVkeys[pvIdx][1]
    else:
      remap.add origNv + newWorldVerts.len
      newWorldVerts.add toWorld(p)
  # A seam vertex the patch lost would leave a T-junction.
  for hit in seamHit:
    if not hit:
      return none(PreparedSplice)
  for f in mitems(patchFaces):
    for vi in mitems(f.verts):
      vi = remap[vi]

  let totalNv = origNv + newWorldVerts.len
  # Seam proof: every edge between two seam vertices must be used exactly
  # twice, in opposite directions, across kept and rebuilt faces together.
  var isSeam = newSeq[bool](totalNv)
  for item in lp.seamKeys:
    isSeam[item[1]] = true
  var half: seq[uint64] = newSeqOfCap[uint64](lp.seamEdges.len * 2 + 16)
  var relevant: seq[Face] = @[]
  for ki in lp.seamKeepPos:
    relevant.add a.faces[lp.keep[ki]]
  for f in patchFaces:
    relevant.add f
  for f in relevant:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u != v and isSeam[u] and isSeam[v]:
        if u < v:
          half.add((uint64(u) shl 33) or (uint64(v) shl 1))
        else:
          half.add((uint64(v) shl 33) or (uint64(u) shl 1) or 1'u64)
  sort(half)
  var i = 0
  while i < half.len:
    var j = i + 1
    while j < half.len and (half[j] shr 1) == (half[i] shr 1):
      inc j
    if j - i != 2 or (half[i] xor half[i + 1]) != 1:
      return none(PreparedSplice)
    i = j
  # Vertex links: every vertex the rebuilt faces use must have one closed fan.
  var inPatchV = newSeq[bool](totalNv)
  for f in patchFaces:
    for vi in f.verts:
      inPatchV[vi] = true
  if pinchedVertexCountFaces(relevant, relevant.len, some(inPatchV)) > 0:
    return none(PreparedSplice)
  some(PreparedSplice(shell: shell, newWorldVerts: newWorldVerts, patchFaces: patchFaces))

## Finish the splice without consuming `a`: kept faces cloned, patch appended.
proc finishSpliceBorrowed*(
    lp: LocalPatch, a: PolyMesh, prep: PreparedSplice, opId: uint32): PolyMesh =
  result = prep.shell
  result.verts.add a.verts
  result.verts.add prep.newWorldVerts
  for fi in lp.keep:
    let src = a.faces[fi]
    # Same attributes a global boolean gives every surviving face of A,
    # built field-wise so uvs/colors are dropped without copying them.
    result.faces.add Face(
      verts: src.verts,
      lineage: src.lineage,
      tags: src.tags,
      opId: opId,
      matId: src.matId,
      surface: src.surface,
    )
  result.faces.add prep.patchFaces
  result.compactUnusedVerts()

# ---------------------------------------------------------------------------
# Owned splice and undo token
# ---------------------------------------------------------------------------

## 128-bit geometry signature of a face, used to match rebuilt faces.
## Written without a nested closure: this runs once per face of the operand on
## every boolean, and a closure environment there dominates the run.
func faceGeomSignature*(mesh: PolyMesh, fi: int): Fingerprint =
  let fv = mesh.faces[fi].verts
  var start = 0
  if fv.len == 3:
    let p0 = mesh.verts[fv[0]]
    var best = [cast[uint64](p0.x), cast[uint64](p0.y), cast[uint64](p0.z)]
    for k in 1..<3:
      let p = mesh.verts[fv[k]]
      let kk = [cast[uint64](p.x), cast[uint64](p.y), cast[uint64](p.z)]
      if (kk[0], kk[1], kk[2]) < (best[0], best[1], best[2]):
        best = kk
        start = k
  var a = 0x6A09_E667_F3BC_C908'u64 xor uint64(fv.len)
  var b = 0xBB67_AE85_84CA_A73B'u64
  for k in 0..<fv.len:
    let p = mesh.verts[fv[(start + k) mod fv.len]]
    for w in [cast[uint64](p.x), cast[uint64](p.y), cast[uint64](p.z)]:
      a = (rotateLeftBits(a, 23) xor w) * 0x9E37_79B9_7F4A_7C15'u64
      b = ((b xor rotateLeftBits(w, 31)) * 0xC2B2_AE3D_27D4_EB4F'u64).rotateLeftBits(29)
  Fingerprint(a: a xor (b shr 7), b: b xor rotateLeftBits(a, 13))

type
  SavedFaceAttr* = tuple[keptIdx: int, uvs: seq[array[2, float32]], colors: seq[array[4, float32]]]

  ## Undo token for rare post-boolean fallbacks after an owned splice.
  SavedSplice* = object
    origNv*: int
    origNf*: int
    origVerts*: seq[Vec3]
    keptLen*: int
    keptToOrigV*: Option[seq[int]]
    removedPatch*: seq[(int, Face)]
    keptOpIds*: seq[uint32]
    savedAttrs*: seq[SavedFaceAttr]
    materials*: seq[Material]
    surfaces*: seq[AnalyticSurface]
    shellA*: PolyMesh

## Reconstruct operand A from a finished splice result and its undo token.
proc reconstructA*(saved: SavedSplice, res: PolyMesh): PolyMesh =
  result = saved.shellA
  result.verts = saved.origVerts
  result.materials = saved.materials
  result.surfaces = saved.surfaces
  result.faces = newSeqOfCap[Face](saved.origNf)
  var patchIdx = 0
  var attrIdx = 0
  var ki = 0
  for fi in 0..<saved.origNf:
    if patchIdx < saved.removedPatch.len and saved.removedPatch[patchIdx][0] == fi:
      result.faces.add saved.removedPatch[patchIdx][1]
      inc patchIdx
    elif ki < saved.keptLen:
      var f = res.faces[ki]
      if saved.keptToOrigV.isSome:
        let invV = saved.keptToOrigV.get
        for vi in mitems(f.verts):
          vi = invV[vi]
      f.opId = saved.keptOpIds[ki]
      if attrIdx < saved.savedAttrs.len and saved.savedAttrs[attrIdx][0] == ki:
        f.uvs = saved.savedAttrs[attrIdx][1]
        f.colors = saved.savedAttrs[attrIdx][2]
        inc attrIdx
      result.faces.add f
      inc ki

## Consume `a` in place after `prepareSplice` succeeded, moving kept faces
## without cloning and returning an undo token for rare fallbacks.
proc finishSpliceOwned*(
    lp: LocalPatch,
    a: var PolyMesh,
    prep: PreparedSplice,
    opId: uint32,
): (PolyMesh, seq[Fingerprint], SavedSplice) =
  var oldSigs: seq[Fingerprint] = newSeqOfCap[Fingerprint](lp.patch.len)
  for fi in lp.patch:
    oldSigs.add faceGeomSignature(a, fi)
  let origNv = a.verts.len
  let origNf = a.faces.len
  let origVerts = a.verts
  var outp = prep.shell
  var verts = move(a.verts)
  verts.add prep.newWorldVerts
  outp.verts = verts

  let keptLen = lp.keep.len
  var keptFaces = newSeqOfCap[Face](keptLen + prep.patchFaces.len)
  var keptOpIds = newSeqOfCap[uint32](keptLen)
  var removedPatch = newSeqOfCap[(int, Face)](lp.patch.len)
  var savedAttrs: seq[SavedFaceAttr] = @[]
  var ki = 0
  var oldFaces = move(a.faces)
  for fi in 0 ..< oldFaces.len:
    var f = move(oldFaces[fi])
    if ki < keptLen and lp.keep[ki] == fi:
      keptOpIds.add f.opId
      if f.uvs.len > 0 or f.colors.len > 0:
        savedAttrs.add((ki, move(f.uvs), move(f.colors)))
      f.opId = opId
      keptFaces.add f
      inc ki
    else:
      removedPatch.add((fi, f))
  doAssert ki == keptLen
  keptFaces.add prep.patchFaces
  outp.faces = keptFaces

  # Record the inverse compaction map only if compaction drops any vertex.
  let preNv = outp.verts.len
  var used = newSeq[bool](preNv)
  var usedCount = 0
  for f in outp.faces:
    for vi in f.verts:
      if not used[vi]:
        used[vi] = true
        inc usedCount
  var keptToOrigV: Option[seq[int]] = none(seq[int])
  if usedCount < preNv:
    var invV = newSeqOfCap[int](min(origNv, usedCount))
    for oldVi in 0..<origNv:
      if used[oldVi]:
        invV.add oldVi
    outp.compactUnusedVerts()
    keptToOrigV = some(invV)

  let materials = move(a.materials)
  let surfaces = move(a.surfaces)
  let shellA = move(a)
  let saved = SavedSplice(
    origNv: origNv,
    origNf: origNf,
    origVerts: origVerts,
    keptLen: keptLen,
    keptToOrigV: keptToOrigV,
    removedPatch: removedPatch,
    keptOpIds: keptOpIds,
    savedAttrs: savedAttrs,
    materials: materials,
    surfaces: surfaces,
    shellA: shellA,
  )
  (outp, oldSigs, saved)

# ---------------------------------------------------------------------------
# Per-side CSG driver
# ---------------------------------------------------------------------------

## Split, classify and emit one operand's triangles against the other solid.
proc processCsgSide*(
    srcTris: seq[Tri],
    srcMeta: seq[TriMeta],
    otherTris: seq[Tri],
    otherBvh: var TriBvh,
    op: BoolOp,
    isA: bool,
    splitLen: float,
    fz: Frozen,
    arrangement: bool,
): seq[OutTri] =
  result = newSeqOfCap[OutTri](srcTris.len)
  var cands: seq[uint32] = newSeqOfCap[uint32](32)
  var scratchA: seq[(PolyVerts, Aabb)] = newSeqOfCap[(PolyVerts, Aabb)](16)
  var scratchB: seq[(PolyVerts, Aabb)] = newSeqOfCap[(PolyVerts, Aabb)](16)
  var cuts: seq[CutPlane] = newSeqOfCap[CutPlane](16)
  var coplanarCands: seq[uint32] = newSeqOfCap[uint32](8)
  var segs: seq[(Vec3, Vec3)] = newSeqOfCap[(Vec3, Vec3)](32)
  var steiner: seq[Vec3] = @[]
  var cdtScratch = CdtScratch.withCapacity(64, 128)
  let rootBb = otherBvh.rootAabb

  for ti, t in srcTris:
    # Root-AABB rejection: guaranteed strictly outside the opposing solid.
    if not t.aabb.overlaps(rootBb, 1e-5):
      let flip = keepDecision(op, isA, locOutside)
      if flip.isSome:
        pushOutTri(srcMeta[ti], t.v, flip.get, result)
      continue
    let tm = srcMeta[ti]
    longEdgePoints(t, splitLen, rootBb, fz, steiner)
    otherBvh.queryAabb(t.aabb, 1e-5, cands)
    if cands.len == 0:
      let loc =
        if otherBvh.pointInside(otherTris, t.centroid()): locInside
        else: locOutside
      let flip = keepDecision(op, isA, loc)
      if flip.isSome:
        emitWholeTri(t, tm, steiner, flip.get, result, cdtScratch)
      continue
    if arrangement and splitTriArrangement(
        t, tm, cands, otherTris, otherBvh, op, isA, steiner, result,
        segs, coplanarCands, cdtScratch):
      continue
    discard subdivideTriLocal(t, cands, otherTris, scratchA, scratchB, cuts, coplanarCands)
    if scratchA.len == 0:
      # No cutting plane intersected t: classify its centroid directly.
      let loc = classifyPointVsMesh(
        t.centroid(), t.normal, otherTris, otherBvh, coplanarCands)
      let flip = keepDecision(op, isA, loc)
      if flip.isSome:
        pushOutTri(tm, t.v, flip.get, result)
      continue
    for item in scratchA:
      let poly = item[0]
      var c = Vec3Zero
      for v in poly:
        c = c + v
      c = c / float(poly.len)
      let loc = classifyPointVsMesh(c, t.normal, otherTris, otherBvh, coplanarCands)
      let flip = keepDecision(op, isA, loc)
      if flip.isSome:
        emitPolyTris(
          poly, t.normal, flip.get, tm.tagIdx, tm.lineage, tm.matId, tm.surface, result)

# ---------------------------------------------------------------------------
# Assembly cleanup
# ---------------------------------------------------------------------------

## Canonical rotation/orientation of a triangle: (sorted vertex triple, sign).
func canonicalTri*(a, b, c: int): (array[3, int], int) =
  let rot =
    if a <= b and a <= c: [a, b, c]
    elif b <= a and b <= c: [b, c, a]
    else: [c, a, b]
  if rot[1] < rot[2]:
    (rot, 1)
  else:
    ([rot[0], rot[2], rot[1]], -1)

func cmpTriKey(a, b: array[3, uint32]): int =
  for i in 0..<3:
    if a[i] < b[i]: return -1
    if a[i] > b[i]: return 1
  0

## Sort-based deterministic opposing/duplicate triangle cancellation.
## Groups triangles by canonical vertex triple, keeps the representative with
## the net orientation, and preserves its metadata.
proc cancelOpposingAndDupTris*(mesh: var PolyMesh) =
  var oldFaces: seq[Option[Face]] = newSeqOfCap[Option[Face]](mesh.faces.len)
  for f in mesh.faces:
    oldFaces.add some(f)
  mesh.faces.setLen(0)
  var entries: seq[(array[3, uint32], uint32)] =
    newSeqOfCap[(array[3, uint32], uint32)](oldFaces.len)
  for idx, optF in oldFaces:
    if optF.isNone:
      continue
    let f = optF.get
    if f.verts.len != 3:
      continue
    let (a, b, c) = (f.verts[0], f.verts[1], f.verts[2])
    if a == b or b == c or c == a:
      continue
    let (key, sign) = canonicalTri(a, b, c)
    let idxSign = (uint32(idx) shl 1) or (if sign > 0: 1'u32 else: 0'u32)
    entries.add(([uint32(key[0]), uint32(key[1]), uint32(key[2])], idxSign))
  entries.sort(proc(x, y: (array[3, uint32], uint32)): int =
    result = cmpTriKey(x[0], y[0])
    if result == 0:
      result = cmp(x[1] shr 1, y[1] shr 1)
  )

  var i = 0
  while i < entries.len:
    let key = entries[i][0]
    let repIdx = int(entries[i][1] shr 1)
    var cnt: int = if (entries[i][1] and 1) != 0: 1 else: -1
    var j = i + 1
    while j < entries.len and entries[j][0] == key:
      cnt += (if (entries[j][1] and 1) != 0: 1 else: -1)
      inc j
    if cnt != 0:
      if oldFaces[repIdx].isSome:
        var f = oldFaces[repIdx].get
        oldFaces[repIdx] = none(Face)
        let (a, b, cc) = (int(key[0]), int(key[1]), int(key[2]))
        f.verts = if cnt > 0: @[a, b, cc] else: @[a, cc, b]
        mesh.faces.add f
    i = j

# ---------------------------------------------------------------------------
# Boundary edge accounting and point BVH
# ---------------------------------------------------------------------------

## Count edges not used exactly twice in opposite directions (seams excepted).
proc countBadOrUnorientedEdges*(mesh: PolyMesh, fz: Frozen): int =
  if mesh.faces.len == 0:
    return 1
  let fmask = fz.mask(mesh.verts)
  # Pack (lo: 31 bits, hi: 32 bits, dir: 1 bit) into one u64.
  var halfEdges: seq[uint64] = newSeqOfCap[uint64](mesh.faces.len * 3)
  for f in mesh.faces:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u == v:
        continue
      if u < v:
        halfEdges.add((uint64(u) shl 33) or (uint64(v) shl 1))
      else:
        halfEdges.add((uint64(v) shl 33) or (uint64(u) shl 1) or 1'u64)
  sortEdgeKeys(halfEdges, 33)
  var i = 0
  let m = halfEdges.len
  while i < m:
    let ek = halfEdges[i] shr 1
    var j = i + 1
    while j < m and (halfEdges[j] shr 1) == ek:
      inc j
    # `ek` is exactly the (lo shl 32) or hi undirected key.
    if j - i == 1 and fz.seamEdge(fmask, mesh.verts, ek):
      i = j
      continue
    if j - i != 2 or (halfEdges[i] xor halfEdges[i + 1]) != 1:
      inc result
    i = j

type
  PtBvhNode* = object
    aabb*: Aabb
    left*: uint32
    right*: uint32
    count*: uint32

  ## Compact 3D point BVH over boundary vertex indices.
  PointBvh* = object
    nodes*: seq[PtBvhNode]
    verts*: seq[int]

proc buildNode(
    positions: seq[Vec3],
    verts: var seq[int],
    start, stop: int,
    nodes: var seq[PtBvhNode],
): uint32 =
  var aabb = emptyAabb()
  for i in start..<stop:
    aabb.includePoint(positions[verts[i]])
  let nodeIdx = uint32(nodes.len)
  let count = stop - start
  if count <= 8:
    nodes.add PtBvhNode(aabb: aabb, left: uint32(start), right: 0'u32, count: uint32(count))
    return nodeIdx
  let ext = aabb.size()
  let axis =
    if ext.x >= ext.y and ext.x >= ext.z: 0
    elif ext.y >= ext.z: 1
    else: 2
  let mid = start + count div 2
  # Deterministic full sort instead of select_nth_unstable: same two-way split by key.
  sort(verts.toOpenArray(start, stop - 1), proc(a, b: int): int =
    let pa = positions[a]
    let pb = positions[b]
    let (ca, cb) =
      case axis
      of 0: (pa.x, pb.x)
      of 1: (pa.y, pb.y)
      else: (pa.z, pb.z)
    result = totalCmp(ca, cb)
    if result == 0:
      result = cmp(a, b)
  )
  nodes.add PtBvhNode(aabb: aabb, left: 0'u32, right: 0'u32, count: 0'u32)
  let left = buildNode(positions, verts, start, mid, nodes)
  let right = buildNode(positions, verts, mid, stop, nodes)
  nodes[int(nodeIdx)].left = left
  nodes[int(nodeIdx)].right = right
  nodeIdx

proc build*(T: typedesc[PointBvh], positions: seq[Vec3], indices: seq[int]): PointBvh =
  var verts = indices
  var nodes = newSeqOfCap[PtBvhNode](verts.len div 4 + 1)
  if verts.len > 0:
    discard buildNode(positions, verts, 0, verts.len, nodes)
  PointBvh(nodes: nodes, verts: verts)

proc queryAabb*(pb: PointBvh, q: Aabb, pad: float): seq[int] =
  if pb.nodes.len == 0:
    return @[]
  var stack: seq[uint32] = @[0'u32]
  while stack.len > 0:
    let ni = stack.pop()
    let node = pb.nodes[int(ni)]
    if not node.aabb.overlaps(q, pad):
      continue
    if node.count > 0:
      let s = int(node.left)
      let e = s + int(node.count)
      for i in s..<e:
        result.add pb.verts[i]
    else:
      stack.add node.left
      stack.add node.right

## Every face edge `(lo shl 32) or hi`, once per face side, sorted.
proc sortedUndirectedEdges*(mesh: PolyMesh): seq[uint64] =
  var edges: seq[uint64] = newSeqOfCap[uint64](mesh.faces.len * 3)
  for f in mesh.faces:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u != v:
        let (lo, hi) = if u < v: (uint64(u), uint64(v)) else: (uint64(v), uint64(u))
        edges.add((lo shl 32) or hi)
  sortEdgeKeys(edges, 32)
  edges

## Bad edges (not used exactly twice, seams excepted), their sorted vertices,
## and a vertex mask, from `sortedUndirectedEdges`.
proc badEdgesOfSorted*(
    mesh: PolyMesh, fz: Frozen, edges: seq[uint64]): (seq[uint64], seq[int], seq[bool]) =
  let fmask = fz.mask(mesh.verts)
  var badEdges: seq[uint64] = @[]
  var badVerts: seq[int] = @[]
  var badMask = newSeq[bool](mesh.verts.len)
  var i = 0
  while i < edges.len:
    let e = edges[i]
    var j = i + 1
    while j < edges.len and edges[j] == e:
      inc j
    if j - i != 2 and not (j - i == 1 and fz.seamEdge(fmask, mesh.verts, e)):
      badEdges.add e
      let u = int(e shr 32)
      let v = int(e and 0xFFFF_FFFF'u64)
      if not badMask[u]:
        badMask[u] = true
        badVerts.add u
      if not badMask[v]:
        badMask[v] = true
        badVerts.add v
    i = j
  sort(badVerts)
  (badEdges, badVerts, badMask)

func sortedContainsInt(s: seq[int], x: int): bool =
  var lo = 0
  var hi = s.len - 1
  while lo <= hi:
    let mid = (lo + hi) div 2
    if s[mid] == x: return true
    if s[mid] < x: lo = mid + 1
    else: hi = mid - 1
  false

## 3D point-BVH incremental T-junction resolver: splits boundary/unmatched
## triangle edges passing through seam vertices, with a full-edge fallback
## when a pinch sits on an interior edge.
proc eliminateTJunctions*(mesh: var PolyMesh, segTol: float, fz: Frozen) =
  let segTolSq = segTol * segTol
  let endTolSq = pow(fmax(segTol * 0.25, 1e-6), 2.0)
  let pad = fmax(segTol, 1e-4)
  let maxFaces = min(mesh.faces.len * 4 + 2048, 250_000)
  var prevBverts: seq[int] = @[]
  var faceIsNew = newSeq[bool](mesh.faces.len)
  for x in mitems(faceIsNew):
    x = true
  var candVerts: seq[int] = newSeqOfCap[int](32)
  var badEdgesOnly = true

  for pass in 0..<8:
    if mesh.faces.len >= maxFaces:
      return
    let allUndir = sortedUndirectedEdges(mesh)
    let (badEdges, bverts, badMask) = badEdgesOfSorted(mesh, fz, allUndir)
    if bverts.len == 0:
      return
    # Saturated undirected edges (`count >= 2`) as per-vertex CSR adjacency.
    let nV = mesh.verts.len
    var satStart = newSeq[uint32](nV + 1)
    var satHi: seq[uint32] = newSeqOfCap[uint32](allUndir.len div 2)
    block:
      var idx = 0
      while idx < allUndir.len:
        let ek = allUndir[idx]
        var stop = idx + 1
        while stop < allUndir.len and allUndir[stop] == ek:
          inc stop
        if stop - idx >= 2:
          let lo = int(ek shr 32)
          if lo < nV:
            inc satStart[lo + 1]
            satHi.add(uint32(ek))
        idx = stop
      for k in 0..<nV:
        satStart[k + 1] += satStart[k]
    let isSat = proc(u, v: int): bool =
      let (lo, hi) = if u < v: (u, v) else: (v, u)
      if lo >= nV:
        return false
      for k in int(satStart[lo])..<int(satStart[lo + 1]):
        if satHi[k] == uint32(hi):
          return true
      false
    var passNewDir: HashSet[uint64] = initHashSet[uint64]()
    var bvhAll: Option[PointBvh] = none(PointBvh)
    if bverts.len > 16:
      bvhAll = some(PointBvh.build(mesh.verts, bverts))
    var bvhNew: Option[PointBvh] = none(PointBvh)
    if pass > 0 and not badEdgesOnly:
      var newBv: seq[int] = @[]
      for vi in bverts:
        if not sortedContainsInt(prevBverts, vi):
          newBv.add vi
      if newBv.len > 0:
        bvhNew = some(PointBvh.build(mesh.verts, newBv))

    var newFaces: seq[Face] = newSeqOfCap[Face](mesh.faces.len + 64)
    var nextIsNew: seq[bool] = newSeqOfCap[bool](mesh.faces.len + 64)
    var didSplit = false
    type DeferredSplit = tuple[ei: int, hitIds: seq[int], isBad: bool]
    var deferredSplits: seq[Option[DeferredSplit]]
    if not badEdgesOnly:
      deferredSplits = newSeq[Option[DeferredSplit]](mesh.faces.len)

    let nfCur = mesh.faces.len
    var curFaces = if badEdgesOnly: move(mesh.faces) else: mesh.faces

    for fiOld in 0..<nfCur:
      let fRef = curFaces[fiOld]
      let isNew = if fiOld < faceIsNew.len: faceIsNew[fiOld] else: true
      if fRef.verts.len != 3 or (badEdgesOnly and newFaces.len >= maxFaces):
        if badEdgesOnly:
          newFaces.add fRef
          nextIsNew.add false
        continue
      let tri = [fRef.verts[0], fRef.verts[1], fRef.verts[2]]
      var edgeBadFlags = [true, true, true]
      var badEdgeCnt = 3
      if badEdgesOnly:
        # O(1) reject: most faces have no boundary vertex.
        if not badMask[tri[0]] and not badMask[tri[1]] and not badMask[tri[2]]:
          newFaces.add fRef
          nextIsNew.add false
          continue
        badEdgeCnt = 0
        for ei in 0..<3:
          let u = tri[ei]
          let v = tri[(ei + 1) mod 3]
          var isBad = false
          if badMask[u] and badMask[v]:
            let (lo, hi) = if u < v: (uint64(u), uint64(v)) else: (uint64(v), uint64(u))
            isBad = sortedContainsU64(badEdges, (lo shl 32) or hi)
          edgeBadFlags[ei] = isBad
          if isBad:
            inc badEdgeCnt
        if badEdgeCnt == 0:
          newFaces.add fRef
          nextIsNew.add false
          continue
      if not badEdgesOnly and not isNew and bvhNew.isNone:
        continue
      let p0 = mesh.verts[tri[0]]
      let p1 = mesh.verts[tri[1]]
      let p2 = mesh.verts[tri[2]]
      # Tight edge AABB when only one edge is bad.
      var queryBb: Aabb
      if badEdgeCnt == 1:
        let ei = if edgeBadFlags[0]: 0 elif edgeBadFlags[1]: 1 else: 2
        let a = mesh.verts[tri[ei]]
        let b = mesh.verts[tri[(ei + 1) mod 3]]
        queryBb = Aabb(min: a.min(b), max: a.max(b))
      else:
        queryBb = Aabb(min: p0.min(p1).min(p2), max: p0.max(p1).max(p2))
      var vertsSlice: seq[int]
      if not badEdgesOnly and not isNew:
        vertsSlice = bvhNew.get.queryAabb(queryBb, pad)
      elif bvhAll.isSome:
        vertsSlice = bvhAll.get.queryAabb(queryBb, pad)
      else:
        vertsSlice = bverts
      if vertsSlice.len == 0:
        if badEdgesOnly:
          newFaces.add fRef
          nextIsNew.add false
        continue

      let nOrig = (p1 - p0).cross(p2 - p0)
      let origArea2Sq = nOrig.lenSq()
      if origArea2Sq < 1e-24:
        if badEdgesOnly:
          newFaces.add fRef
          nextIsNew.add false
        continue
      let minDot = 1e-10 * origArea2Sq

      type EdgeSplitProposal = tuple[ei: int, hits: seq[(float, int)]]
      var bestEdge: Option[EdgeSplitProposal] = none(EdgeSplitProposal)
      for ei in 0..<3:
        if not edgeBadFlags[ei]:
          continue
        let a = mesh.verts[tri[ei]]
        let b = mesh.verts[tri[(ei + 1) mod 3]]
        let cPt = mesh.verts[tri[(ei + 2) mod 3]]
        let ab = b - a
        let abLenSq = ab.lenSq()
        if abLenSq < endTolSq * 4.0:
          continue
        let eMin = a.min(b) - splat(pad)
        let eMax = a.max(b) + splat(pad)
        let tEps = fmin(1e-5, 1e-5 / sqrt(abLenSq))
        var hits: seq[(float, int)] = @[]
        let aId = tri[ei]
        let bId = tri[(ei + 1) mod 3]
        let cId = tri[(ei + 2) mod 3]
        for bv in vertsSlice:
          if bv == tri[0] or bv == tri[1] or bv == tri[2]:
            continue
          let q = mesh.verts[bv]
          if q.x < eMin.x or q.x > eMax.x or q.y < eMin.y or q.y > eMax.y or
              q.z < eMin.z or q.z > eMax.z:
            continue
          # Reject vertices already within snap distance of the endpoints.
          if (q - a).lenSq() <= endTolSq or (q - b).lenSq() <= endTolSq:
            continue
          # Never split if the interior diagonal (bv, c) is already saturated.
          if isSat(bv, cId):
            continue
          let t = (q - a).dot(ab) / abLenSq
          if t > tEps and t < 1.0 - tEps:
            let proj = a + ab * t
            if (q - proj).lenSq() < segTolSq:
              hits.add((t, bv))
        if hits.len > 0:
          hits.sort(proc(x, y: (float, int)): int =
            result = totalCmp(x[0], y[0])
            if result == 0:
              result = cmp(x[1], y[1])
          )
          # Deduplicate hits too close together along the edge.
          var filtered: seq[(float, int)] = @[]
          for (t, bv) in hits:
            if filtered.len == 0 or
                (mesh.verts[bv] - mesh.verts[filtered[^1][1]]).lenSq() > endTolSq:
              filtered.add((t, bv))
          # Strip leading/trailing hits colliding with a saturated edge.
          while filtered.len > 0:
            let firstBv = filtered[0][1]
            let dk = (uint64(aId) shl 32) or uint64(firstBv)
            if isSat(aId, firstBv) or passNewDir.contains(dk):
              filtered.delete(0)
            else:
              break
          while filtered.len > 0:
            let lastBv = filtered[^1][1]
            let dk = (uint64(lastBv) shl 32) or uint64(bId)
            if isSat(lastBv, bId) or passNewDir.contains(dk):
              discard filtered.pop()
            else:
              break
          # Topology + orientation guard.
          if filtered.len > 0:
            var validOrient = true
            var prevId = aId
            var prevPt = a
            for (_, bv) in filtered:
              let dk = (uint64(prevId) shl 32) or uint64(bv)
              if isSat(prevId, bv) or passNewDir.contains(dk):
                validOrient = false
                break
              let curPt = mesh.verts[bv]
              if (curPt - prevPt).cross(cPt - prevPt).dot(nOrig) <= minDot:
                validOrient = false
                break
              prevId = bv
              prevPt = curPt
            let lastDk = (uint64(prevId) shl 32) or uint64(bId)
            if validOrient and
                (isSat(prevId, bId) or passNewDir.contains(lastDk) or
                  (b - prevPt).cross(cPt - prevPt).dot(nOrig) <= minDot):
              validOrient = false
            if validOrient:
              bestEdge = some((ei: ei, hits: filtered))
              break

      if badEdgesOnly:
        let f = fRef
        if bestEdge.isSome:
          didSplit = true
          let (ei, hitList) = bestEdge.get
          let a = tri[ei]
          let b = tri[(ei + 1) mod 3]
          let c = tri[(ei + 2) mod 3]
          var prev = a
          for (_, bv) in hitList:
            passNewDir.incl((uint64(prev) shl 32) or uint64(bv))
            var nf = f
            nf.verts = @[prev, bv, c]
            newFaces.add nf
            nextIsNew.add true
            prev = bv
          passNewDir.incl((uint64(prev) shl 32) or uint64(b))
          var lastF = f
          lastF.verts = @[prev, b, c]
          newFaces.add lastF
          nextIsNew.add true
        else:
          newFaces.add f
          nextIsNew.add false
      elif bestEdge.isSome:
        let (ei, hitList) = bestEdge.get
        let u = tri[ei]
        let v = tri[(ei + 1) mod 3]
        var isBad = false
        if badMask[u] and badMask[v]:
          let (lo, hi) = if u < v: (uint64(u), uint64(v)) else: (uint64(v), uint64(u))
          isBad = sortedContainsU64(badEdges, (lo shl 32) or hi)
        var hitIds: seq[int] = @[]
        for (_, bv) in hitList:
          hitIds.add bv
        deferredSplits[fiOld] = some((ei: ei, hitIds: hitIds, isBad: isBad))

    if not badEdgesOnly:
      # Pair-match proposed splits on interior edges: commit only if both
      # incident faces propose the exact same vertex list.
      var interiorProps: seq[(uint64, int, seq[int])] = @[]
      for fi, prop in deferredSplits:
        if prop.isSome and not prop.get.isBad:
          let fv = mesh.faces[fi].verts
          let u = fv[prop.get.ei]
          let v = fv[(prop.get.ei + 1) mod 3]
          if u < v:
            interiorProps.add(((uint64(u) shl 32) or uint64(v), fi, prop.get.hitIds))
          else:
            var rev = prop.get.hitIds
            reverse(rev)
            interiorProps.add(((uint64(v) shl 32) or uint64(u), fi, rev))
      sort(interiorProps, proc(x, y: (uint64, int, seq[int])): int =
        result = cmp(x[0], y[0])
        if result == 0:
          result = cmp(x[1], y[1])
      )
      var k = 0
      while k < interiorProps.len:
        let ek = interiorProps[k][0]
        var m = k + 1
        while m < interiorProps.len and interiorProps[m][0] == ek:
          inc m
        let matchedPair = (m - k) == 2 and interiorProps[k][2] == interiorProps[k + 1][2]
        if not matchedPair:
          for item in interiorProps[k..<m]:
            deferredSplits[item[1]] = none(DeferredSplit)
        k = m

      for fiOld, f in curFaces:
        if newFaces.len < maxFaces and deferredSplits[fiOld].isSome:
          let (ei, hitIds, _) = deferredSplits[fiOld].get
          didSplit = true
          let tri = [f.verts[0], f.verts[1], f.verts[2]]
          let a = tri[ei]
          let b = tri[(ei + 1) mod 3]
          let c = tri[(ei + 2) mod 3]
          var prev = a
          for bv in hitIds:
            var nf = f
            nf.verts = @[prev, bv, c]
            newFaces.add nf
            nextIsNew.add true
            prev = bv
          var lastF = f
          lastF.verts = @[prev, b, c]
          newFaces.add lastF
          nextIsNew.add true
          continue
        newFaces.add f
        nextIsNew.add false

    mesh.faces = newFaces
    faceIsNew = nextIsNew
    prevBverts = bverts
    if not didSplit:
      if badEdgesOnly:
        # Rare fallback: check interior edges in case a seam vertex sits on a count==2 edge.
        badEdgesOnly = false
        for x in mitems(faceIsNew):
          x = true
        continue
      break

func edgeKeyU64(u, v: int): uint64 =
  let (a, b) = if u < v: (u, v) else: (v, u)
  (uint64(a) shl 32) or uint64(b)

## Binary search a sorted `(edgeKey, count, first, last)` table.
proc foldLookup(
    counts: seq[(uint64, uint32, int, int)],
    fz: Frozen,
    fmask: seq[bool],
    verts: seq[Vec3],
    k: uint64,
): (uint32, int, int) =
  var lo = 0
  var hi = counts.len - 1
  var idx = -1
  while lo <= hi:
    let mid = (lo + hi) div 2
    if counts[mid][0] == k:
      idx = mid
      break
    if counts[mid][0] < k: lo = mid + 1
    else: hi = mid - 1
  if idx < 0:
    return (0'u32, 0, 0)
  var c = counts[idx][1]
  # A frozen seam edge is virtually closed: report it as manifold (count 2).
  if c == 1 and fz.seamEdge(fmask, verts, k):
    c = 2
  (c, counts[idx][2], counts[idx][3])

proc isSliverFace(mesh: PolyMesh, fi: int): bool =
  let f = mesh.faces[fi]
  if f.verts.len != 3:
    return false
  let pa = mesh.verts[f.verts[0]]
  let pb = mesh.verts[f.verts[1]]
  let pc = mesh.verts[f.verts[2]]
  let area2 = (pb - pa).cross(pc - pa).len()
  let maxE = fmax(fmax((pb - pa).len(), (pc - pb).len()), fmax((pa - pc).len(), 1e-12))
  area2 / maxE < 2e-3

## Remove connected sliver flaps whose perimeter leaves the host mesh
## manifold (every outer edge already has mesh count 1 or >= 3).
proc pruneFoldedFlaps*(mesh: var PolyMesh, fz: Frozen) =
  for _ in 0..<8:
    if countBadEdges(mesh, fz) == 0:
      return
    let fmask = fz.mask(mesh.verts)
    let nf = mesh.faces.len
    var edgeInc: seq[(uint64, int)] = newSeqOfCap[(uint64, int)](nf * 3)
    for fi, f in mesh.faces:
      let n = f.verts.len
      for i in 0..<n:
        let u = f.verts[i]
        let v = f.verts[(i + 1) mod n]
        if u != v:
          edgeInc.add((edgeKeyU64(u, v), fi))
    sort(edgeInc)
    var counts: seq[(uint64, uint32, int, int)] =
      newSeqOfCap[(uint64, uint32, int, int)](edgeInc.len div 2 + 1)
    var i = 0
    while i < edgeInc.len:
      let k = edgeInc[i][0]
      var j = i + 1
      while j < edgeInc.len and edgeInc[j][0] == k:
        inc j
      counts.add((k, uint32(j - i), i, j))
      i = j

    var toRemove: HashSet[int] = initHashSet[int]()
    var visited = newSeq[bool](nf)
    for seed in 0..<nf:
      if visited[seed] or not isSliverFace(mesh, seed):
        continue
      let f = mesh.faces[seed]
      let es = [
        edgeKeyU64(f.verts[0], f.verts[1]),
        edgeKeyU64(f.verts[1], f.verts[2]),
        edgeKeyU64(f.verts[2], f.verts[0]),
      ]
      let cs = [
        foldLookup(counts, fz, fmask, mesh.verts, es[0])[0],
        foldLookup(counts, fz, fmask, mesh.verts, es[1])[0],
        foldLookup(counts, fz, fmask, mesh.verts, es[2])[0],
      ]
      # Seed must touch at least one boundary (1) edge.
      if not (1'u32 in cs):
        continue
      # Fast path: classic single-triangle [1, >=3, >=3] flap.
      var csSorted = cs
      sort(csSorted)
      if csSorted[0] == 1'u32 and csSorted[1] >= 3'u32 and csSorted[2] >= 3'u32:
        visited[seed] = true
        toRemove.incl seed
        continue
      # Generalized path: flood-fill a small connected sliver-flap component
      # across internal count==2 edges.
      var comp: seq[int] = @[]
      var queue: seq[int] = @[]
      visited[seed] = true
      queue.add seed
      var validComp = true
      while queue.len > 0:
        let cur = queue.pop()
        comp.add cur
        if comp.len > 16:
          validComp = false
          break
        let cf = mesh.faces[cur]
        for eIdx in 0..<3:
          let ek = edgeKeyU64(cf.verts[eIdx], cf.verts[(eIdx + 1) mod 3])
          let (cnt, s, e) = foldLookup(counts, fz, fmask, mesh.verts, ek)
          if cnt == 2'u32:
            var foundSliverNbr = false
            for idx in s..<e:
              let nbr = edgeInc[idx][1]
              if nbr == cur:
                continue
              if isSliverFace(mesh, nbr):
                foundSliverNbr = true
                if not visited[nbr]:
                  visited[nbr] = true
                  queue.add nbr
            if not foundSliverNbr:
              # Would expose a non-sliver host manifold edge.
              validComp = false
              break
        if not validComp:
          break
      if not validComp or comp.len == 0:
        continue
      # Verify the external boundary of comp.
      var compEdges: seq[uint64] = newSeqOfCap[uint64](comp.len * 3)
      for fi in comp:
        let cf = mesh.faces[fi]
        for eIdx in 0..<3:
          compEdges.add edgeKeyU64(cf.verts[eIdx], cf.verts[(eIdx + 1) mod 3])
      sort(compEdges)
      var hasB = false
      var hasNm = false
      var touchesHost2 = false
      var ei = 0
      while ei < compEdges.len:
        let ek = compEdges[ei]
        var ej = ei + 1
        while ej < compEdges.len and compEdges[ej] == ek:
          inc ej
        if ej - ei == 1:
          let cnt = foldLookup(counts, fz, fmask, mesh.verts, ek)[0]
          if cnt == 1'u32:
            hasB = true
          elif cnt >= 3'u32:
            hasNm = true
          else:
            touchesHost2 = true
            break
        ei = ej
      if hasB and hasNm and not touchesHost2:
        for fi in comp:
          toRemove.incl fi

    if toRemove.len == 0:
      break
    var kept: seq[Face] = @[]
    for idx, f in mesh.faces:
      if not toRemove.contains(idx):
        kept.add f
    mesh.faces = kept

## Flip isolated triangles whose three edges are all paired same-direction
## (a face with reversed winding in an otherwise oriented mesh).
proc fixIsolatedFlippedFaces*(mesh: var PolyMesh) =
  let nf = mesh.faces.len
  if nf < 4:
    return
  var halfEdges: seq[(uint64, uint32, uint8)] =
    newSeqOfCap[(uint64, uint32, uint8)](nf * 3)
  for fi, f in mesh.faces:
    if f.verts.len != 3:
      continue
    for ei in 0..<3:
      let u = f.verts[ei]
      let v = f.verts[(ei + 1) mod 3]
      if u == v:
        continue
      if u < v:
        halfEdges.add(((uint64(u) shl 32) or uint64(v), uint32(fi), 0'u8))
      else:
        halfEdges.add(((uint64(v) shl 32) or uint64(u), uint32(fi), 1'u8))
  sort(halfEdges, proc(x, y: (uint64, uint32, uint8)): int =
    result = cmp(x[0], y[0])
    if result == 0:
      result = cmp(x[1], y[1])
  )
  var badEdgeCnt = newSeq[uint8](nf)
  var i = 0
  while i < halfEdges.len:
    let ek = halfEdges[i][0]
    var j = i + 1
    while j < halfEdges.len and halfEdges[j][0] == ek:
      inc j
    if j - i == 2 and halfEdges[i][2] == halfEdges[i + 1][2]:
      inc badEdgeCnt[int(halfEdges[i][1])]
      inc badEdgeCnt[int(halfEdges[i + 1][1])]
    i = j
  for fi, cnt in badEdgeCnt:
    if cnt == 3 and mesh.faces[fi].verts.len == 3:
      swap(mesh.faces[fi].verts[1], mesh.faces[fi].verts[2])
      if mesh.faces[fi].surface.isSome:
        mesh.faces[fi].surface = some(mesh.faces[fi].surface.get.flipped())

## Seal isolated 3-edge micro-sliver boundary holes `(a -> b -> c -> a)`.
## Adds the matching closing triangle `[a, c, b]` inheriting material/tag from
## the longest adjacent edge. Returns true if anything changed.
proc sealMicroTriHoles*(mesh: var PolyMesh, fz: Frozen): bool =
  let nf = mesh.faces.len
  if nf < 4:
    return false
  let fmask = fz.mask(mesh.verts)
  var halfEdges: seq[(uint64, int, int, uint32)] =
    newSeqOfCap[(uint64, int, int, uint32)](nf * 3)
  for fi, f in mesh.faces:
    if f.verts.len != 3:
      continue
    for ei in 0..<3:
      let u = f.verts[ei]
      let v = f.verts[(ei + 1) mod 3]
      if u == v:
        continue
      let (lo, hi) = if u < v: (uint64(u), uint64(v)) else: (uint64(v), uint64(u))
      halfEdges.add(((lo shl 32) or hi, u, v, uint32(fi)))
  halfEdges.sort(proc(x, y: (uint64, int, int, uint32)): int =
    result = cmp(x[0], y[0])
    if result == 0:
      result = cmp(x[3], y[3])
  )

  # Strictly naked boundary half-edges `(u -> v)` (undirected count == 1).
  var bEdges: seq[(int, int, uint32)] = @[]
  var i = 0
  while i < halfEdges.len:
    let ek = halfEdges[i][0]
    var j = i + 1
    while j < halfEdges.len and halfEdges[j][0] == ek:
      inc j
    if j - i == 1 and not fz.seamEdge(fmask, mesh.verts, ek):
      bEdges.add((halfEdges[i][1], halfEdges[i][2], halfEdges[i][3]))
    i = j
  if bEdges.len < 3 or bEdges.len > 48:
    return false

  # Match 3-cycles `(a -> b), (b -> c), (c -> a)` where each vertex has a unique outgoing edge.
  var used = newSeq[bool](bEdges.len)
  var added = false
  for i0 in 0..<bEdges.len:
    if used[i0]:
      continue
    let (a, b, f0) = bEdges[i0]
    var i1 = -1
    for k in 0..<bEdges.len:
      if not used[k] and bEdges[k][0] == b:
        i1 = k
        break
    if i1 < 0:
      continue
    let c = bEdges[i1][1]
    let f1 = bEdges[i1][2]
    if c == a or c == b:
      continue
    var i2 = -1
    for k in 0..<bEdges.len:
      if not used[k] and bEdges[k][0] == c and bEdges[k][1] == a:
        i2 = k
        break
    if i2 < 0:
      continue
    let f2 = bEdges[i2][2]
    let pa = mesh.verts[a]
    let pb = mesh.verts[b]
    let pc = mesh.verts[c]
    let e0 = (pb - pa).len()
    let e1 = (pc - pb).len()
    let e2 = (pa - pc).len()
    let maxE = fmax(fmax(fmax(e0, e1), e2), 1e-12)
    let h = (pb - pa).cross(pc - pa).len() / maxE
    # Only seal genuine micro-sliver seam holes.
    if h < 1e-4:
      let srcFi =
        if e0 >= e1 and e0 >= e2: int(f0)
        elif e1 >= e2: int(f1)
        else: int(f2)
      let src = mesh.faces[srcFi]
      var nfFace = newFace(@[a, c, b], src.lineage, src.opId)
      nfFace.matId = src.matId
      nfFace.surface = src.surface
      mesh.faces.add nfFace
      used[i0] = true
      used[i1] = true
      used[i2] = true
      added = true

  # Second pass: resolve 4-edge pinched sliver boundary cycles
  # `(m -> b -> a -> c -> m)` by morphing corner `a` to `m`.
  var morphed = false
  for i0 in 0..<bEdges.len:
    if used[i0]:
      continue
    let (b, a, fi) = bEdges[i0]
    var i1 = -1
    for k in 0..<bEdges.len:
      if not used[k] and bEdges[k][0] == a and bEdges[k][2] == fi and bEdges[k][1] != b:
        i1 = k
        break
    if i1 < 0:
      continue
    let c = bEdges[i1][1]
    var i2 = -1
    for k in 0..<bEdges.len:
      if not used[k] and bEdges[k][0] == c and bEdges[k][1] != a and bEdges[k][1] != b:
        i2 = k
        break
    if i2 < 0:
      continue
    let m = bEdges[i2][1]
    var i3 = -1
    for k in 0..<bEdges.len:
      if not used[k] and bEdges[k][0] == m and bEdges[k][1] == b:
        i3 = k
        break
    if i3 < 0:
      continue
    if mesh.faces[fi].verts.len != 3:
      continue
    let pa = mesh.verts[a]
    let pb = mesh.verts[b]
    let pc = mesh.verts[c]
    let pm = mesh.verts[m]
    let maxAb = fmax(fmax(fmax((pb - pa).len(), (pm - pa).len()), (pm - pb).len()), 1e-12)
    let maxAc = fmax(fmax(fmax((pc - pa).len(), (pm - pa).len()), (pm - pc).len()), 1e-12)
    let hAb = (pb - pa).cross(pm - pa).len() / maxAb
    let hAc = (pc - pa).cross(pm - pa).len() / maxAc
    if hAb >= 2e-4 or hAc >= 2e-4:
      continue
    let nOld = (pa - pb).cross(pc - pb)
    let nNew = (pm - pb).cross(pc - pb)
    let oldSq = nOld.lenSq()
    let newSq = nNew.lenSq()
    if oldSq < 1e-24 or newSq < 1e-24 or nNew.dot(nOld) <= 1e-6 * fmin(oldSq, newSq):
      continue
    var pos = -1
    for idx, v in mesh.faces[fi].verts:
      if v == a:
        pos = idx
        break
    if pos >= 0:
      mesh.faces[fi].verts[pos] = m
      used[i0] = true
      used[i1] = true
      used[i2] = true
      used[i3] = true
      morphed = true
  added or morphed

type
  FaceVertsUndo* = seq[(int, seq[int])]

## Unfold 180-degree folded coplanar sliver triangles across shared interior
## manifold edges via exact zero-geometry-change edge flips. When `record` is
## true, logs each face's original vertex list in `undo` before its first edit.
proc unfoldCoplanarSlivers*(mesh: var PolyMesh, undo: var FaceVertsUndo, record: bool = false): bool =
  let nf = mesh.faces.len
  if nf < 4:
    return false
  var everSaved = if record: newSeq[bool](nf) else: @[]
  var anyChanged = false
  for passIdx in 0..<4:
    # Sorted undirected edge -> incident face list.
    var edgeInc: seq[(uint64, uint32, uint8)] =
      newSeqOfCap[(uint64, uint32, uint8)](nf * 3)
    for fi, f in mesh.faces:
      if f.verts.len != 3:
        continue
      for ei in 0..<3:
        let u = f.verts[ei]
        let v = f.verts[(ei + 1) mod 3]
        if u == v:
          continue
        let (lo, hi) = if u < v: (uint64(u), uint64(v)) else: (uint64(v), uint64(u))
        edgeInc.add(((lo shl 32) or hi, uint32(fi), uint8(ei)))
    sort(edgeInc)
    let hasEdge = proc(u, v: int): bool =
      let (lo, hi) = if u < v: (uint64(u), uint64(v)) else: (uint64(v), uint64(u))
      let ek = (lo shl 32) or hi
      for item in edgeInc:
        if item[0] == ek:
          return true
      false

    var flippedFace = newSeq[bool](nf)
    var addedEdges: seq[uint64] = @[]
    var flippedAny = false

    var i = 0
    while i < edgeInc.len:
      let ek = edgeInc[i][0]
      var j = i + 1
      while j < edgeInc.len and edgeInc[j][0] == ek:
        inc j
      if j - i == 2:
        let f1 = int(edgeInc[i][1])
        let e1 = int(edgeInc[i][2])
        let f2 = int(edgeInc[i + 1][1])
        let e2 = int(edgeInc[i + 1][2])
        if not flippedFace[f1] and not flippedFace[f2] and
            mesh.faces[f1].matId == mesh.faces[f2].matId and
            mesh.faces[f1].opId == mesh.faces[f2].opId:
          let a = mesh.faces[f1].verts[e1]
          let b = mesh.faces[f1].verts[(e1 + 1) mod 3]
          let c = mesh.faces[f1].verts[(e1 + 2) mod 3]
          let a2 = mesh.faces[f2].verts[e2]
          let b2 = mesh.faces[f2].verts[(e2 + 1) mod 3]
          let d = mesh.faces[f2].verts[(e2 + 2) mod 3]
          # Consistently opposed half-edges: f1 has (a -> b), f2 has (b -> a).
          if a2 == b and b2 == a and c != d and
              mesh.faces[f1].surface == mesh.faces[f2].surface:
            let pa = mesh.verts[a]
            let pb = mesh.verts[b]
            let pc = mesh.verts[c]
            let pd = mesh.verts[d]
            let n1 = (pb - pa).cross(pc - pa)
            let n2 = (pa - pb).cross(pd - pb)
            let l1 = n1.len()
            let l2 = n2.len()
            let isFolded = l1 > 1e-18 and l2 > 1e-18 and
              n1.dot(n2) < -(1.0 - 1e-4) * l1 * l2
            let isCollinearCap = (l1 > 1e-14 and l2 <= 1e-10 * l1) or
              (l2 > 1e-14 and l1 <= 1e-10 * l2)
            if isFolded or isCollinearCap:
              let nTrue = if l2 >= l1: n2 / l2 else: n1 / l1
              let planeOk = abs((pc - pa).dot(nTrue)) < 1e-6 and
                abs((pd - pa).dot(nTrue)) < 1e-6
              if planeOk:
                let nt1 = (pd - pa).cross(pc - pa)
                let nt2 = (pb - pd).cross(pc - pd)
                let lt1 = nt1.len()
                let lt2 = nt2.len()
                let minA =
                  if isFolded: 1e-12 * fmax(l1, l2)
                  else: fmax(1e-10 * fmax(l1, l2), fmin(l1, l2) * 10.0)
                if lt1 > minA and lt2 > minA and
                    nt1.dot(nTrue) > lt1 * (1.0 - 1e-4) and
                    nt2.dot(nTrue) > lt2 * (1.0 - 1e-4) and
                    not hasEdge(c, d):
                  let (lo, hi) = if c < d: (uint64(c), uint64(d)) else: (uint64(d), uint64(c))
                  let newEk = (lo shl 32) or hi
                  if newEk notin addedEdges:
                    if record:
                      if not everSaved[f1]:
                        everSaved[f1] = true
                        undo.add((f1, mesh.faces[f1].verts))
                      if not everSaved[f2]:
                        everSaved[f2] = true
                        undo.add((f2, mesh.faces[f2].verts))
                    mesh.faces[f1].verts = @[a, d, c]
                    mesh.faces[f2].verts = @[d, b, c]
                    flippedFace[f1] = true
                    flippedFace[f2] = true
                    addedEdges.add newEk
                    flippedAny = true
                    anyChanged = true
      i = j
    if not flippedAny:
      break
  anyChanged

# ---------------------------------------------------------------------------
# Coplanar Delaunay flips
# ---------------------------------------------------------------------------

## Compact open-addressed undirected edge set for incremental edge flips.
type
  FlipEdgeSet* = object
    slots*: seq[uint64]
    mask*: int

const
  FlipEmpty = high(uint64)
  FlipTomb = high(uint64) - 1

func nextPow2Local(x: int): int =
  var v = 1
  while v < x:
    v = v shl 1
  max(v, 64)

func withCapacity*(T: typedesc[FlipEdgeSet], nEdges: int): FlipEdgeSet =
  let cap = nextPow2Local(nEdges * 2)
  result.slots = newSeq[uint64](cap)
  for s in mitems(result.slots):
    s = FlipEmpty
  result.mask = cap - 1

func hashEdge(s: FlipEdgeSet, key: uint64): int =
  var h = key * 0x9E37_79B9_7F4A_7C15'u64
  h = h xor (h shr 32)
  int(h and uint64(s.mask))

func contains*(s: FlipEdgeSet, key: uint64): bool =
  var idx = s.hashEdge(key)
  while true:
    let slot = s.slots[idx]
    if slot == key:
      return true
    if slot == FlipEmpty:
      return false
    idx = (idx + 1) and s.mask

func insert*(s: var FlipEdgeSet, key: uint64) =
  var idx = s.hashEdge(key)
  var firstTomb = -1
  while true:
    let slot = s.slots[idx]
    if slot == key:
      return
    if slot == FlipEmpty:
      let dst = if firstTomb >= 0: firstTomb else: idx
      s.slots[dst] = key
      return
    if slot == FlipTomb and firstTomb < 0:
      firstTomb = idx
    idx = (idx + 1) and s.mask

func remove*(s: var FlipEdgeSet, key: uint64) =
  var idx = s.hashEdge(key)
  while true:
    let slot = s.slots[idx]
    if slot == key:
      s.slots[idx] = FlipTomb
      return
    if slot == FlipEmpty:
      return
    idx = (idx + 1) and s.mask

## Whether the diagonal (c, d) gives a better-shaped pair: coplanar, strictly
## convex quad, and d inside the circumcircle of (a, b, c).
func flipImprovesCoplanar*(pa, pb, pc, pd: Vec3): bool =
  let ab = pb - pa
  let ac = pc - pa
  let ad = pd - pa
  let n1 = ab.cross(ac)
  let n2 = (-ab).cross(pd - pb)
  let l1Sq = n1.lenSq()
  let l2Sq = n2.lenSq()
  let scaleSq = fmax(fmax(ab.lenSq(), ac.lenSq()), ad.lenSq())
  let areaFloorSq = 1e-28 * scaleSq * scaleSq
  if l1Sq <= areaFloorSq or l2Sq <= areaFloorSq:
    return false
  let (l1, l2) = (sqrt(l1Sq), sqrt(l2Sq))
  let n = n1 * (1.0 / l1)
  # Coplanar to round-off, with the same facing.
  if n.dot(n2) < (1.0 - 1e-12) * l2 or
      abs(ad.dot(n)) > 1e-10 * fmax(sqrt(scaleSq), 1.0):
    return false
  # Strictly convex quad: both new triangles keep the facing with real area.
  let dc = pc - pd
  let db = pb - pd
  let t1 = ad.cross(ac)
  let t2 = db.cross(dc)
  let minArea = 1e-9 * (l1 + l2)
  if t1.dot(n) <= minArea or t2.dot(n) <= minArea:
    return false
  # Trig-free Delaunay check.
  let ca = (pa - pc).dot(pb - pc)
  let cb = db.dot(pa - pd)
  let s = l1 * cb + ca * l2
  if s >= 0.0:
    return false
  if ca < 0.0 and cb < 0.0 and ca * cb > l1 * l2:
    return true
  let prodLen = sqrt((l1Sq + ca * ca) * (l2Sq + cb * cb))
  -s > 1e-9 * prodLen

## Delaunay edge flips between coplanar triangles of one planar region using
## a half-edge twin table and a dirty-edge worklist.
proc delaunayFlipCoplanar*(mesh: var PolyMesh): bool =
  let nf = mesh.faces.len
  if nf < 4:
    return false
  var edgeInc: seq[(uint64, uint32)] = newSeqOfCap[(uint64, uint32)](nf * 3)
  for fi, f in mesh.faces:
    if f.verts.len != 3:
      continue
    for ei in 0..<3:
      let (u, v) = (f.verts[ei], f.verts[(ei + 1) mod 3])
      if u != v:
        edgeInc.add((edgeKeyU64(u, v), uint32(3 * fi + ei)))
  sort(edgeInc)

  let nHe = nf * 3
  var twin = newSeq[uint32](nHe)
  for x in mitems(twin):
    x = high(uint32)
  var edgeSet = FlipEdgeSet.withCapacity(edgeInc.len div 2 + 16)
  var queue: Deque[uint32] = initDeque[uint32](nf)
  var inQueue = newSeq[bool](nHe)

  # Copy the grouping metadata out so the comparison never captures `mesh`.
  type FaceGroup = tuple[matId: uint16, opId: uint32, surface: Option[SurfaceRef], lineage: LineageId]
  var faceGroup: seq[FaceGroup] = newSeqOfCap[FaceGroup](nf)
  for f in mesh.faces:
    faceGroup.add((f.matId, f.opId, f.surface, f.lineage))
  let sameGroup = proc(g: seq[FaceGroup], f1, f2: int): bool =
    g[f1].matId == g[f2].matId and g[f1].opId == g[f2].opId and
      g[f1].surface == g[f2].surface and g[f1].lineage == g[f2].lineage

  var i = 0
  while i < edgeInc.len:
    let ek = edgeInc[i][0]
    edgeSet.insert ek
    var j = i + 1
    while j < edgeInc.len and edgeInc[j][0] == ek:
      inc j
    if j - i == 2:
      let h1 = edgeInc[i][1]
      let h2 = edgeInc[i + 1][1]
      let (f1, e1) = (int(h1 div 3), int(h1 mod 3))
      let (f2, e2) = (int(h2 div 3), int(h2 mod 3))
      if f1 != f2 and
          mesh.faces[f1].verts[e1] == mesh.faces[f2].verts[(e2 + 1) mod 3] and
          mesh.faces[f1].verts[(e1 + 1) mod 3] == mesh.faces[f2].verts[e2]:
        twin[int(h1)] = h2
        twin[int(h2)] = h1
        if sameGroup(faceGroup, f1, f2):
          let hc = min(h1, h2)
          inQueue[int(hc)] = true
          queue.addLast hc
    i = j

  var flips = 0
  let maxPops = 48 * nf + 64
  var pops = 0
  while queue.len > 0:
    let h1 = queue.popFirst()
    inQueue[int(h1)] = false
    inc pops
    if pops > maxPops:
      break
    let h2 = twin[int(h1)]
    if h2 == high(uint32):
      continue
    let (f1, e1) = (int(h1 div 3), int(h1 mod 3))
    let (f2, e2) = (int(h2 div 3), int(h2 mod 3))
    if f1 == f2 or not sameGroup(faceGroup, f1, f2):
      continue
    let a = mesh.faces[f1].verts[e1]
    let b = mesh.faces[f1].verts[(e1 + 1) mod 3]
    let c = mesh.faces[f1].verts[(e1 + 2) mod 3]
    let a2 = mesh.faces[f2].verts[e2]
    let b2 = mesh.faces[f2].verts[(e2 + 1) mod 3]
    let d = mesh.faces[f2].verts[(e2 + 2) mod 3]
    if a2 != b or b2 != a or c == d or c == a or c == b or d == a or d == b:
      continue
    let cdKey = edgeKeyU64(c, d)
    if edgeSet.contains(cdKey):
      continue
    if not flipImprovesCoplanar(mesh.verts[a], mesh.verts[b], mesh.verts[c], mesh.verts[d]):
      continue

    let twBc = twin[3 * f1 + (e1 + 1) mod 3]
    let twCa = twin[3 * f1 + (e1 + 2) mod 3]
    let twAd = twin[3 * f2 + (e2 + 1) mod 3]
    let twDb = twin[3 * f2 + (e2 + 2) mod 3]

    mesh.faces[f1].verts = @[a, d, c]
    mesh.faces[f2].verts = @[d, b, c]

    let hAd = uint32(3 * f1)
    let hDc = uint32(3 * f1 + 1)
    let hCa = uint32(3 * f1 + 2)
    let hDb = uint32(3 * f2)
    let hBc = uint32(3 * f2 + 1)
    let hCd = uint32(3 * f2 + 2)

    twin[int(hAd)] = twAd
    if twAd != high(uint32):
      twin[int(twAd)] = hAd
    twin[int(hDc)] = hCd
    twin[int(hCd)] = hDc
    twin[int(hCa)] = twCa
    if twCa != high(uint32):
      twin[int(twCa)] = hCa
    twin[int(hDb)] = twDb
    if twDb != high(uint32):
      twin[int(twDb)] = hDb
    twin[int(hBc)] = twBc
    if twBc != high(uint32):
      twin[int(twBc)] = hBc

    edgeSet.remove(edgeKeyU64(a, b))
    edgeSet.insert cdKey
    inc flips

    for h in [hAd, hCa, hDb, hBc]:
      let tw = twin[int(h)]
      if tw != high(uint32):
        let hc = min(h, tw)
        if not inQueue[int(hc)]:
          inQueue[int(hc)] = true
          queue.addLast hc
  flips > 0

## Strictly manifold-preserving coplanar half-edge collapse: enforces the
## Edelsbrunner link condition plus positive oriented area preservation.
proc simplifyCoplanarMesh*(mesh: var PolyMesh, fz: Frozen): bool =
  let nv = mesh.verts.len
  let nf = mesh.faces.len
  if nf < 12 or nv < 8:
    return false
  # Seam vertices neither collapse nor receive a collapse.
  let fmask = fz.mask(mesh.verts)
  var alive = newSeq[bool](nf)
  for x in mitems(alive):
    x = true
  var fNorm: seq[Vec3] = newSeqOfCap[Vec3](nf)
  var vFaces: seq[seq[uint32]] = newSeq[seq[uint32]](nv)

  for fi, f in mesh.faces:
    if f.verts.len != 3:
      alive[fi] = false
      fNorm.add Vec3Zero
      continue
    let a = mesh.verts[f.verts[0]]
    let b = mesh.verts[f.verts[1]]
    let c = mesh.verts[f.verts[2]]
    fNorm.add (b - a).cross(c - a).normalized()
    for vi in f.verts:
      vFaces[vi].add uint32(fi)

  var totalCollapsed = 0
  var nbrsU: seq[int] = @[]
  var nbrsV: seq[int] = @[]
  var dirtyV = newSeq[bool](nv)
  for x in mitems(dirtyV):
    x = true
  var needsPrune = newSeq[bool](nv)

  for passIdx in 0..<3:
    var passCollapsed = 0
    for u in 0..<nv:
      if not dirtyV[u]:
        continue
      dirtyV[u] = false
      if isFrozen(fmask, u):
        continue
      if needsPrune[u]:
        var kept: seq[uint32] = @[]
        for fi in vFaces[u]:
          if alive[int(fi)]:
            kept.add fi
        vFaces[u] = kept
        needsPrune[u] = false
      if vFaces[u].len < 3:
        continue
      # Distinct plane normals, consistent material, analytic surface groups.
      var planes: seq[Vec3] = @[]
      var surfs: seq[Option[SurfaceRef]] = @[]
      let mat0 = mesh.faces[int(vFaces[u][0])].matId
      var skip = false
      for fi32 in vFaces[u]:
        let fi = int(fi32)
        if mesh.faces[fi].matId != mat0:
          skip = true
          break
        let s = mesh.faces[fi].surface
        if s notin surfs:
          if surfs.len >= 2:
            skip = true
            break
          surfs.add s
        let n = fNorm[fi]
        if n.lenSq() < 0.5:
          skip = true
          break
        var seenPlane = false
        for p in planes:
          if p.dot(n) > 1.0 - 1e-6:
            seenPlane = true
            break
        if not seenPlane:
          if planes.len >= 2:
            # Corner with >= 3 distinct planes: preserve exact geometry.
            skip = true
            break
          planes.add n
      if skip or planes.len == 0 or surfs.len > planes.len:
        continue

      # Deterministic sorted neighbor vertices of u.
      nbrsU.setLen(0)
      for fi32 in vFaces[u]:
        for vi in mesh.faces[int(fi32)].verts:
          if vi != u and vi notin nbrsU:
            nbrsU.add vi
      sort(nbrsU)

      let pu = mesh.verts[u]
      var targetV = -1
      var sharedPair = [0, 0]

      block tryNbr:
        for v in nbrsU:
          if isFrozen(fmask, v):
            continue
          let dir = mesh.verts[v] - pu
          let dlen = dir.len()
          if dlen < 1e-10:
            continue
          let udir = dir / dlen
          # Exact zero-error plane/ridge constraint.
          var offPlane = false
          for p in planes:
            if abs(p.dot(udir)) > 1e-5:
              offPlane = true
              break
          if offPlane:
            continue
          # Shared alive faces between u and v (exactly 2).
          var scnt = 0
          for fi32 in vFaces[u]:
            let fv = mesh.faces[int(fi32)].verts
            if fv[0] == v or fv[1] == v or fv[2] == v:
              if scnt < 2:
                sharedPair[scnt] = int(fi32)
              inc scnt
          if scnt != 2:
            continue
          if needsPrune[v]:
            var kept: seq[uint32] = @[]
            for fi in vFaces[v]:
              if alive[int(fi)]:
                kept.add fi
            vFaces[v] = kept
            needsPrune[v] = false
          nbrsV.setLen(0)
          for fi32 in vFaces[v]:
            for vi in mesh.faces[int(fi32)].verts:
              if vi != v and vi notin nbrsV:
                nbrsV.add vi
          var common = 0
          for x in nbrsU:
            if x in nbrsV:
              inc common
          if common != 2:
            continue

          # Every remaining incident triangle must stay valid and unflipped.
          let pv = mesh.verts[v]
          var valid = true
          for fi32 in vFaces[u]:
            let fi = int(fi32)
            if fi == sharedPair[0] or fi == sharedPair[1]:
              continue
            let fv = mesh.faces[fi].verts
            let a = if fv[0] == u: pv else: mesh.verts[fv[0]]
            let b = if fv[1] == u: pv else: mesh.verts[fv[1]]
            let c = if fv[2] == u: pv else: mesh.verts[fv[2]]
            let crossVal = (b - a).cross(c - a)
            let cl = crossVal.len()
            if cl < 1e-10 or crossVal.dot(fNorm[fi]) < cl * (1.0 - 1e-4):
              valid = false
              break
          if not valid:
            continue
          targetV = v
          break

      if targetV >= 0:
        let v = targetV
        alive[sharedPair[0]] = false
        alive[sharedPair[1]] = false
        for deadFi in sharedPair:
          for vi in mesh.faces[deadFi].verts:
            needsPrune[vi] = true
            dirtyV[vi] = true
        var moved = move(vFaces[u])
        for fi32 in moved:
          let fi = int(fi32)
          if not alive[fi]:
            continue
          for vi in mitems(mesh.faces[fi].verts):
            if vi == u:
              vi = v
            else:
              dirtyV[vi] = true
          vFaces[v].add fi32
        dirtyV[v] = true
        inc passCollapsed
        inc totalCollapsed
    if passCollapsed == 0:
      break

  if totalCollapsed > 0:
    var kept: seq[Face] = @[]
    for idx, f in mesh.faces:
      if alive[idx]:
        kept.add f
    mesh.faces = kept
    mesh.compactUnusedVerts()
    true
  else:
    false

## Merge near-coincident seam vertices at progressively looser tolerances and
## re-run the cleanup passes until the mesh is manifold.
proc repairSeamMicroEdges*(mesh: var PolyMesh, fz: Frozen) =
  for snapTol in [5e-6, 2e-5, 8e-5, 2e-4]:
    let allUndir = sortedUndirectedEdges(mesh)
    var blist = badEdgesOfSorted(mesh, fz, allUndir)[1]
    let fmask = fz.mask(mesh.verts)
    if blist.len == 0:
      return
    # Sort by X (total order, index tie-break) for an O(B log B) sweep.
    var order: seq[(float, int)] = newSeqOfCap[(float, int)](blist.len)
    for v in blist:
      order.add((mesh.verts[v].x, v))
    order.sort(proc(a, b: (float, int)): int =
      result = totalCmp(a[0], b[0])
      if result == 0:
        result = cmp(a[1], b[1])
    )
    blist.setLen(0)
    for item in order:
      blist.add item[1]

    var remap = newSeq[int](mesh.verts.len)
    for i in 0..<remap.len:
      remap[i] = i
    let tolSq = snapTol * snapTol
    var mergedAny = false
    for i in 0..<blist.len:
      let vi = blist[i]
      if remap[vi] != vi:
        continue
      let pi = mesh.verts[vi]
      let maxX = pi.x + snapTol
      for j in i + 1..<blist.len:
        let vj = blist[j]
        if mesh.verts[vj].x > maxX:
          break
        if remap[vj] != vj or isFrozen(fmask, vj):
          continue
        if (mesh.verts[vj] - pi).lenSq() <= tolSq:
          remap[vj] = vi
          mergedAny = true

    if mergedAny:
      for f in mitems(mesh.faces):
        for vi in mitems(f.verts):
          vi = remap[vi]
      var kept: seq[Face] = @[]
      for f in mesh.faces:
        if f.verts.len == 3 and f.verts[0] != f.verts[1] and
            f.verts[1] != f.verts[2] and f.verts[2] != f.verts[0]:
          kept.add f
      mesh.faces = kept
      mesh.cancelOpposingAndDupTris()
      var undo: FaceVertsUndo = @[]
      discard unfoldCoplanarSlivers(mesh, undo)
      eliminateTJunctions(mesh, clamp(snapTol, 1e-5, 2e-5), fz)
      mesh.cancelOpposingAndDupTris()
    elif snapTol > 1e-5 and snapTol <= 2e-5:
      eliminateTJunctions(mesh, snapTol, fz)
      mesh.cancelOpposingAndDupTris()

# ---------------------------------------------------------------------------
# Assembly
# ---------------------------------------------------------------------------

## Assemble emitted triangles into a clean mesh: exact vertex pre-collapse,
## weld, cancellation, and the repair ladder. Returns the mesh and the final
## bad-edge count.
proc assembleCleanMesh*(
    outTris: seq[OutTri],
    tagTable: seq[seq[Tag]],
    opId: uint32,
    fz: Frozen,
): (PolyMesh, int) =
  var m = newPolyMesh()
  # Pre-collapse bit-identical vertex positions as triangles are unpacked.
  let cap = nextPow2Local(outTris.len * 2)
  let mask = cap - 1
  var exactSlots = newSeq[uint32](cap)
  for x in mitems(exactSlots):
    x = high(uint32)
  let hashBits = proc(k: array[3, uint64]): int =
    var h = k[0] * 0x9E37_79B9_7F4A_7C15'u64 xor
      rotateLeftBits(k[1], 21) * 0xBF58_476D_1CE4_E5B9'u64 xor
      rotateLeftBits(k[2], 42) * 0x94D0_49BB_1331_11EB'u64
    h = h xor (h shr 32)
    int(h and uint64(mask))
  let internVert = proc(p: Vec3, verts: var seq[Vec3]): int =
    let key = frozenKey(p)
    var slot = hashBits(key)
    while true:
      let entry = exactSlots[slot]
      if entry == high(uint32):
        let id = verts.len
        verts.add p
        exactSlots[slot] = uint32(id)
        return id
      let idx = int(entry)
      if frozenKey(verts[idx]) == key:
        return idx
      slot = (slot + 1) and mask

  # Stash the tag index in opId until tags are materialized once at the end.
  for ot in outTris:
    let i0 = internVert(ot.v[0], m.verts)
    let i1 = internVert(ot.v[1], m.verts)
    let i2 = internVert(ot.v[2], m.verts)
    if i0 == i1 or i1 == i2 or i0 == i2:
      continue
    var f = newFace(@[i0, i1, i2], ot.lineage, ot.tagIdx)
    f.matId = ot.matId
    f.surface = ot.surface
    m.faces.add f

  m.weldAndClean(1e-6)
  m.cancelOpposingAndDupTris()
  var bad = m.countBadOrUnorientedEdges(fz)
  if bad > 0:
    m.eliminateTJunctions(1e-5, fz)
    m.cancelOpposingAndDupTris()
    bad = m.countBadOrUnorientedEdges(fz)
    if bad > 0:
      m.repairSeamMicroEdges(fz)
      m.pruneFoldedFlaps(fz)
      m.compactUnusedVerts()
      bad = m.countBadOrUnorientedEdges(fz)
      if bad > 0 and bad <= 24 and m.sealMicroTriHoles(fz):
        bad = m.countBadOrUnorientedEdges(fz)
      if bad > 0 and m.countBadEdges(fz) == 0:
        m.fixIsolatedFlippedFaces()
        bad = m.countBadOrUnorientedEdges(fz)
  if bad == 0 and m.faces.len > 12:
    var undo: FaceVertsUndo = @[]
    if m.unfoldCoplanarSlivers(undo, true) and m.countBadOrUnorientedEdges(fz) > 0:
      for (fi, verts) in undo:
        m.faces[fi].verts = verts
  if bad == 0 and m.faces.len > 24:
    let saved = m
    var changed = m.simplifyCoplanarMesh(fz)
    var undo: FaceVertsUndo = @[]
    # Evaluate every stage: `or` short-circuits and would skip the later
    # mesh mutations once an earlier stage reported a change.
    let unfolded2 = m.unfoldCoplanarSlivers(undo)
    changed = changed or unfolded2
    if fz.keys.len > 0:
      # Localized rebuilds only: whole-mesh booleans keep their triangulation.
      let flipped = m.delaunayFlipCoplanar()
      changed = changed or flipped
    if changed and m.countBadOrUnorientedEdges(fz) > 0:
      m = saved
  for f in mitems(m.faces):
    let tid = int(f.opId)
    f.opId = opId
    if tid < tagTable.len:
      f.tags = tagTable[tid]
  (m, bad)

# ---------------------------------------------------------------------------
# Tool perturbations
# ---------------------------------------------------------------------------

type
  ToolPerturbation* = tuple[shift: Vec3, sc: float, rotDeg: array[3, float]]

const ToolPerturbations*: array[4, ToolPerturbation] = [
  (vec3(1.37e-5, -2.11e-5, 1.73e-5), 1.0 + 1.9e-5, [0.0, 0.0, 0.0]),
  (vec3(-2.91e-5, 1.63e-5, -1.49e-5), 1.0 - 2.3e-5, [0.0, 0.0, 0.0]),
  (vec3(3.13e-5, 2.71e-5, -2.29e-5), 1.0 + 3.7e-5, [0.013, -0.017, 0.011]),
  (vec3(-4.19e-5, -3.53e-5, 2.81e-5), 1.0 - 4.1e-5, [-0.019, 0.014, -0.016]),
]

## Write `ToolPerturbations[k]` of working-space tool `b` into `bp` (same
## topology as `b`). `toWorldScale` describes the normalization so analytic
## surfaces (stored in world space) move with the vertices.
proc perturbTool*(
    b: PolyMesh, k: int, bp: var PolyMesh, toWorldScale: Option[(float, Vec3)] = none((float, Vec3))) =
  let (shift, sc, rotDeg) = ToolPerturbations[k]
  let c = b.aabb().center()
  var rot: Option[array[3, array[3, float]]] = none(array[3, array[3, float]])
  if rotDeg[0] != 0.0 or rotDeg[1] != 0.0 or rotDeg[2] != 0.0:
    rot = some(eulerXyzDegMatrix(rotDeg[0], rotDeg[1], rotDeg[2]))
  for i in 0..<min(bp.verts.len, b.verts.len):
    var rel = (b.verts[i] - c) * sc
    if rot.isSome:
      rel = rel.mulMat3(rot.get)
    bp.verts[i] = c + rel + shift
  if b.surfaces.len > 0:
    var wPivot: Vec3
    var wShift: Vec3
    if toWorldScale.isSome:
      let (scale, center) = toWorldScale.get
      wPivot = c * scale + center
      wShift = shift * scale
    else:
      wPivot = c
      wShift = shift
    bp.surfaces.setLen(0)
    for s in b.surfaces:
      let t = s.similarityTransformed(wPivot, sc, rot, wShift)
      bp.surfaces.add(if t.isSome: t.get else: s)

## Run the prepared boolean: split/classify both operands, assemble, and
## return the result with its final bad-edge count.
proc run*(self: var PreparedCsgA, b: PolyMesh, op: BoolOp, bTag: Option[string], opId: uint32): (PolyMesh, int) =
  if self.trisA.len == 0:
    let m =
      case op
      of boUnion: b
      of boDifference, boIntersect: newPolyMesh()
    return (m, countBadEdges(m, noFrozen()))

  self.tagTable.setLen(self.tagTableALen)
  let bSurfOffset = uint32(self.a.surfaces.len)
  let (trisB, metaB) = extractTris(
    b, identityNormFrame(), bTag, self.bMatRemap, bSurfOffset, self.tagTable)
  if trisB.len == 0:
    if self.isLocal:
      # The patch alone is not a result; let the global boolean decide.
      return (newPolyMesh(), high(int))
    var m: PolyMesh
    case op
    of boUnion, boDifference:
      m = self.a[]
      if self.nfFrame.active:
        for v in mitems(m.verts):
          v = self.nfFrame.toNorm(v)
    of boIntersect:
      m = newPolyMesh()
    return (m, countBadEdges(m, noFrozen()))

  var bvhB = build(trisB)
  # Grade A's rebuilt region to the tool.
  var extents = [bvhB.rootAabb.size().x, bvhB.rootAabb.size().y, bvhB.rootAabb.size().z]
  sort(extents, totalCmp)
  let splitLen =
    if self.arrangement: ArrGrade * extents[1]
    else: Inf
  let fz = self.frozen
  let srcA = self.trisA[0..<self.nSrcA]

  var outTris = processCsgSide(
    srcA, self.metaA, trisB, bvhB, op, true, splitLen, fz, self.arrangement)
  let outB = processCsgSide(
    trisB, metaB, self.trisA, self.bvhA, op, false, Inf, noFrozen(), self.arrangement)
  outTris.add outB

  var (m, bad) = assembleCleanMesh(outTris, self.tagTable, opId, self.frozen)
  m.materials = self.mergedMats
  m.smoothAngleDeg = self.a.smoothAngleDeg
  m.weightedNormals = self.a.weightedNormals
  if self.a.surfaces.len > 0 or b.surfaces.len > 0:
    m.surfaces = self.a.surfaces
    m.surfaces.add b.surfaces
  (m, bad)

# ---------------------------------------------------------------------------
# Public boolean entry points
# ---------------------------------------------------------------------------

## True when bad edges of `mesh` lie on or near a frozen seam vertex (so a
## localized failure could depend on the patch boundary).
proc badEdgesNearFrozen*(mesh: PolyMesh, fz: Frozen): bool =
  if fz.keys.len == 0 or mesh.faces.len == 0:
    return true
  let fmask = fz.mask(mesh.verts)
  var halfEdges: seq[uint64] = @[]
  for f in mesh.faces:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u == v:
        continue
      if u < v:
        halfEdges.add((uint64(u) shl 33) or (uint64(v) shl 1))
      else:
        halfEdges.add((uint64(v) shl 33) or (uint64(u) shl 1) or 1)
  sortEdgeKeys(halfEdges, 33)
  var frozenPts: seq[Vec3] = @[]
  for k in fz.keys:
    frozenPts.add(vec3(cast[float](k[0]), cast[float](k[1]), cast[float](k[2])))
  let nearSq = 5e-4 * 5e-4
  let nearFrozen = proc(vi: int): bool =
    if isFrozen(fmask, vi):
      return true
    let p = mesh.verts[vi]
    for fp in frozenPts:
      if (p - fp).lenSq <= nearSq:
        return true
    false
  var i = 0
  let total = halfEdges.len
  while i < total:
    let ek = halfEdges[i] shr 1
    var j = i + 1
    while j < total and (halfEdges[j] shr 1) == ek:
      inc j
    if (j - i) == 1 and fz.seamEdge(fmask, mesh.verts, ek):
      i = j
      continue
    if (j - i) != 2 or (halfEdges[i] xor halfEdges[i + 1]) != 1:
      let u = int(ek shr 32)
      let v = int(ek and 0xFFFF_FFFF'u64)
      if nearFrozen(u) or nearFrozen(v):
        return true
    i = j
  false

## Largest combined-extent / thinnest-operand-dimension ratio handled by
## normalizing to the combined extent.
const BoolFeatureRatio* = 32.0
## Upper bound on normalized coordinates.
const BoolMaxNormExtent* = 1.0e6

## Core boolean returning the result plus its Provenance (which faces came
## verbatim from A and how manifoldness was proven).
proc booleanOpWithProvenance*(
    a, b: PolyMesh,
    op: BoolOp,
    bName: Option[string],
    opId: uint32,
    arrangement: bool = true,
): (PolyMesh, Provenance) =
  let bbA = a.aabb()
  let aValid = bbA.isValid
  let bbB = b.aabb()
  if not aValid or not bbB.isValid:
    case op
    of boUnion: return ((if aValid: a else: b), defaultProvenance())
    of boDifference: return (a, defaultProvenance())
    of boIntersect: return (newPolyMesh(), defaultProvenance())

  let cmin = bbA.min.min(bbB.min)
  let cmax = bbA.max.max(bbB.max)
  let center = (cmin + cmax) * 0.5
  let ext = cmax - cmin
  let scale0 = fmax(fmax(fmax(ext.x, ext.y), ext.z), 1e-9)
  let relEps = 1e-5 * scale0

  if not bbA.overlaps(bbB, relEps):
    case op
    of boUnion:
      var outp = a
      outp.appendMesh(b)
      return (outp, defaultProvenance())
    of boDifference: return (a, defaultProvenance())
    of boIntersect: return (newPolyMesh(), defaultProvenance())

  # Tolerances are absolute in normalized space, so they must be small against
  # the smallest operand feature, not the combined extent.
  let feature = block:
    let floor = scale0 * 1e-12
    var f = scale0
    for bb in [bbA, bbB]:
      let s = bb.size()
      for d in [s.x, s.y, s.z]:
        if d > floor and d < f:
          f = d
    f
  let extremeRatio = scale0 > BoolFeatureRatio * feature
  let scale =
    if extremeRatio: fmax(feature * BoolFeatureRatio, scale0 / BoolMaxNormExtent)
    else: scale0
  let needsNorm = not (scale >= 0.25 and scale <= 8.0) or center.len() > 1e3 or
    extremeRatio
  let invScale = 1.0 / scale
  let nfFrame =
    if needsNorm: NormFrame(center: center, scale: scale, invScale: invScale, active: true)
    else: identityNormFrame()
  var bRef = b
  if needsNorm:
    for v in mitems(bRef.verts):
      v = (v - center) * invScale
  let tagStr = if bName.isSome: some("bool:" & bName.get) else: none(string)
  let unnormalize = proc(m0: PolyMesh): PolyMesh =
    result = m0
    if needsNorm:
      for v in mitems(result.verts):
        v = v * scale + center

  let aRef = new(PolyMesh)
  aRef[] = a

  # Output-sensitive fast path: rebuild only the faces of A near B and splice
  # them onto the untouched rest. Order of attempts: localized exact, wider
  # patch, then plane-split fallbacks.
  type
    LocalFailKind = enum
      lfOk, lfCannotLocalize, lfBoundaryIssue, lfInteriorGrazing
    LocalStepOutcome = object
      kind: LocalFailKind
      lp: LocalPatch
      ps: PreparedSplice

  let toWorld = proc(p: Vec3): Vec3 = nfFrame.toWorld(p)

  proc localStep(tool: PolyMesh, wide: bool, arr: bool): LocalStepOutcome =
    let lpOpt = selectLocalPatch(aRef[], tool, nfFrame, wide)
    if lpOpt.isNone:
      return LocalStepOutcome(kind: lfCannotLocalize)
    let lp = lpOpt.get
    var prep = withFaces(aRef, tool, nfFrame, some(lp))
    prep.arrangement = arr
    let (mm, bad) = prep.run(tool, op, tagStr, opId)
    if prep.bvhA.neededFallback:
      return LocalStepOutcome(kind: lfBoundaryIssue)
    if bad != 0:
      if badEdgesNearFrozen(mm, prep.frozen):
        return LocalStepOutcome(kind: lfBoundaryIssue)
      return LocalStepOutcome(kind: lfInteriorGrazing)
    let ps = prepareSplice(lp, aRef[], mm, toWorld)
    if ps.isNone:
      return LocalStepOutcome(kind: lfBoundaryIssue)
    LocalStepOutcome(kind: lfOk, lp: lp, ps: ps.get)

  proc localAttempt(tool: PolyMesh): LocalStepOutcome =
    let first = localStep(tool, false, arrangement)
    case first.kind
    of lfOk, lfCannotLocalize:
      first
    of lfBoundaryIssue:
      let second = localStep(tool, true, arrangement)
      if second.kind == lfOk:
        second
      elif second.kind == lfInteriorGrazing and arrangement:
        localStep(tool, true, false)
      else:
        second
    of lfInteriorGrazing:
      if not arrangement:
        first
      else:
        let third = localStep(tool, false, false)
        if third.kind == lfOk:
          third
        elif third.kind == lfBoundaryIssue:
          localStep(tool, true, false)
        else:
          third

  var skipGlobalExact = false
  if op != boIntersect:
    let la = localAttempt(bRef)
    if la.kind == lfOk:
      return (
        finishSpliceBorrowed(la.lp, aRef[], la.ps, opId),
        Provenance(
          keptPrefix: la.lp.keep.len,
          rebuiltFrom: la.lp.patch,
          oldSigs: none(seq[Fingerprint]),
          proof: prGivenA,
        ),
      )
    if la.kind == lfInteriorGrazing:
      # Both arrangement modes failed strictly inside the patch far from any
      # frozen seam vertex: the global exact pass would hit the same seam.
      skipGlobalExact = true

  proc exactRun(arrangement: bool): (PolyMesh, int) =
    var prep = withFaces(aRef, bRef, nfFrame, none(LocalPatch))
    prep.arrangement = arrangement
    var (r, bad) = prep.run(bRef, op, tagStr, opId)
    if bad == 0 and r.faces.len > 0:
      # Edge counts miss pinched (bow-tie) vertices; those deserve retries too.
      bad = pinchedVertexCount(r, none(seq[bool]))
    (r, bad)

  var res: PolyMesh
  var bad0: int
  if skipGlobalExact:
    (res, bad0) = (newPolyMesh(), high(int))
  else:
    (res, bad0) = exactRun(arrangement)
    if bad0 != 0 and arrangement:
      # The exact split hands what it cannot prove to the plane splitter; where
      # the two meet badly, plane-split everything.
      (res, bad0) = exactRun(false)
  if bad0 == 0 and res.faces.len > 0:
    return (unnormalize(res), Provenance(proof: prWhole))
  # A clean empty result is a real answer for cut/intersect.
  if bad0 == 0 and res.faces.len == 0 and op != boUnion:
    return (res, defaultProvenance())

  # Deterministic perturbation retry on grazing seams. On a touching union,
  # prefer a nudge that merges shells; keep a detached clean result as fallback.
  let unionLimit =
    if op == boUnion: connectedFaceGroups(a).len + connectedFaceGroups(b).len
    else: -1
  var detachedFallback: Option[(PolyMesh, Provenance)] = none((PolyMesh, Provenance))
  var bp = bRef
  # Localized retries first: a nudge can make the exact split succeed where the
  # unperturbed arrangement grazed a seam.
  if op != boIntersect:
    for k in 0..<ToolPerturbations.len:
      perturbTool(
        bRef, k, bp,
        if needsNorm: some((scale, center)) else: none((float, Vec3)))
      let la = localAttempt(bp)
      if la.kind == lfOk:
        let r = finishSpliceBorrowed(la.lp, aRef[], la.ps, opId)
        let sol = (r, Provenance(
          keptPrefix: la.lp.keep.len,
          rebuiltFrom: la.lp.patch,
          oldSigs: none(seq[Fingerprint]),
          proof: prGivenA))
        if unionLimit >= 0 and connectedFaceGroups(sol[0]).len >= unionLimit:
          if detachedFallback.isNone:
            detachedFallback = some(sol)
          continue
        return sol
  var best = res
  var bestBad = bad0
  for k in 0..<ToolPerturbations.len:
    perturbTool(
      bRef, k, bp,
      if needsNorm: some((scale, center)) else: none((float, Vec3)))
    var prepK = withFaces(aRef, bp, nfFrame, none(LocalPatch))
    # The reference reuses the global prep here, which by this point always
    # has the arrangement splitter disabled (plane splitter only).
    prepK.arrangement = false
    var (candK, badK) = prepK.run(bp, op, tagStr, opId)
    if badK == 0 and candK.faces.len > 0:
      badK = pinchedVertexCount(candK, none(seq[bool]))
    if badK == 0 and candK.faces.len > 0:
      # A cut/intersect sliver no thicker than the nudge is the nudge itself.
      if op != boUnion:
        var area = 0.0
        for fi in 0..<candK.faces.len:
          area += candK.faceArea(fi)
        let bs = bp.aabb().size()
        let bExt = fmax(fmax(bs.x, bs.y), bs.z)
        let thickness = 2.0 * abs(candK.signedVolume()) / fmax(area, 1e-300)
        if thickness < 5e-4 * bExt + 1e-4:
          return (newPolyMesh(), defaultProvenance())
      let outMesh = unnormalize(candK)
      if unionLimit >= 0 and connectedFaceGroups(outMesh).len >= unionLimit:
        if detachedFallback.isNone:
          detachedFallback = some((outMesh, Provenance(proof: prWhole)))
        continue
      return (outMesh, Provenance(proof: prWhole))
    if badK < bestBad:
      bestBad = badK
      best = candK
  if detachedFallback.isSome:
    return detachedFallback.get
  (unnormalize(best), defaultProvenance())

proc certifyFromOperand*(
    prev: PolyMesh, prevCertified: bool, res: PolyMesh, prov: Provenance,
): SiVerdict

proc silentNoopReason(a, b: PolyMesh, op: BoolOp, res: PolyMesh): Option[string]

## Shared certified implementation, mirroring the reference
## `boolean_op_with_certs` / `boolean_op_owned_step`: reject a result that
## silently left operand A untouched (or empty) although the geometry
## contradicts it, and redo the boolean with the plane splitter alone when
## the incremental prover finds crossing faces in the arrangement result.
## `stamp` writes the proven certificates back onto the result
## (`boolean_op` does; `boolean_op_certified` does not).
proc booleanOpCertifiedImpl(
    a: PolyMesh,
    knownACerts: Option[(bool, bool)],
    b: PolyMesh,
    op: BoolOp,
    bName: Option[string],
    opId: uint32,
    stamp: bool,
): (PolyMesh, (bool, bool)) =
  var (res, prov) = booleanOpWithProvenance(a, b, op, bName, opId, true)
  let noopMsg = silentNoopReason(a, b, op, res)
  if noopMsg.isSome:
    raise newException(DrawingbadgerError, noopMsg.get)
  let aCerts = if knownACerts.isSome: knownACerts.get else: a.certificates()
  let (aSi, aManifold) = aCerts
  var si = certifyFromOperand(a, aSi, res, prov)
  if si == svOverlap:
    # The exact split left faces passing through each other: redo the boolean
    # with the plane splitter alone, and keep that unless it is proven bad
    # as well.
    try:
      let (alt, altProv) = booleanOpWithProvenance(a, b, op, bName, opId, false)
      if silentNoopReason(a, b, op, alt).isNone:
        let altSi = certifyFromOperand(a, aSi, alt, altProv)
        if altSi != svOverlap:
          (res, prov, si) = (alt, altProv, altSi)
    except DrawingbadgerError:
      discard
  let siOk = si == svClear
  let proofOk =
    case prov.proof
    of prWhole: true
    of prGivenA: aManifold
    of prNone: false
  let manifold = proofOk and res.faces.len > 0 and
    res.facesHaveDistinctVerts(prov.keptPrefix)
  if stamp:
    res.addCertificates(siOk, manifold)
  (res, (siOk, manifold))

## Perform a boolean between two closed solids, normalizing to a unit-ish frame
## and retrying grazing seams with deterministic tool perturbations.
proc booleanOp*(
    a, b: PolyMesh,
    op: BoolOp,
    bName: Option[string] = none(string),
    opId: uint32 = 0'u32,
): PolyMesh =
  booleanOpCertifiedImpl(a, none((bool, bool)), b, op, bName, opId, true)[0]

proc booleanOpCertified*(
    a: PolyMesh,
    knownACerts: Option[(bool, bool)],
    b: PolyMesh,
    op: BoolOp,
    bName: Option[string] = none(string),
    opId: uint32 = 0'u32,
): (PolyMesh, (bool, bool))

## Apply a pairwise-disjoint group of tools in one batch. Merging the tools
## into one operand yields the reference topology (one boolean pass instead of
## N sequential ones), with a binary-split fallback on any bad seam.
proc applyDisjointGroupOwned(
    aIn: PolyMesh,
    aCerts: (bool, bool),
    group: seq[PolyMesh],
    op: BoolOp,
    bName: Option[string],
    opId: uint32,
): (PolyMesh, (bool, bool)) =
  if group.len == 0:
    return (aIn, aCerts)
  if group.len == 1:
    return booleanOpCertified(aIn, some(aCerts), group[0], op, bName, opId)
  var merged = group[0]
  for i in 1..<group.len:
    merged.appendMesh(group[i])
  try:
    let (res, certs) = booleanOpCertified(aIn, some(aCerts), merged, op, bName, opId)
    # Reference `boolean_op_owned_step(..., require_clean_edges=true)`: an
    # empty result, or a result not proven manifold that still has bad
    # edges, fails the merged attempt so the caller binary-splits instead.
    if res.faces.len == 0 or
        (not certs[1] and countBadOrUnorientedEdges(res, noFrozen()) != 0):
      raise newException(DrawingbadgerError, "")
    return (res, certs)
  except DrawingbadgerError:
    let mid = group.len div 2
    let (left, leftCerts) =
      applyDisjointGroupOwned(aIn, aCerts, group[0..<mid], op, bName, opId)
    return applyDisjointGroupOwned(left, leftCerts, group[mid..^1], op, bName, opId)

## Batch boolean with spatial clustering of pairwise-disjoint tools (up to 4
## tools / 256 faces per pass); overlapping tools run sequentially.
proc booleanBatchCertifiedImpl(
    aIn: PolyMesh,
    knownACerts: Option[(bool, bool)],
    tools: seq[PolyMesh],
    op: BoolOp,
    bName: Option[string],
    opId: uint32,
): (PolyMesh, (bool, bool)) =
  var acc = aIn
  var accCerts = if knownACerts.isSome: knownACerts.get else: acc.certificates()
  if tools.len == 0:
    return (acc, accCerts)
  if tools.len == 1:
    return booleanOpCertified(acc, some(accCerts), tools[0], op, bName, opId)
  if op == boIntersect:
    for t in tools:
      (acc, accCerts) = booleanOpCertified(acc, some(accCerts), t, op, bName, opId)
    return (acc, accCerts)
  const
    MaxBatchTools = 4
    MaxBatchFaces = 256
  let targetScale = fmax(acc.aabb().size.len, 1e-6)
  let disjEps = fmin(1e-4, 1e-4 * targetScale)
  var bbs: seq[Aabb] = @[]
  var dims: seq[float] = @[]
  for t in tools:
    let bb = t.aabb()
    bbs.add(bb)
    dims.add(bb.size.len)
  var used = newSeq[bool](tools.len)
  for i in 0..<tools.len:
    if used[i]:
      continue
    used[i] = true
    var group: seq[PolyMesh] = @[tools[i]]
    var groupFaces = tools[i].faces.len
    var batchBbs: seq[Aabb] = @[bbs[i]]
    var groupBb = bbs[i]
    var minToolDim = dims[i]
    while group.len < MaxBatchTools:
      var bestJ = -1
      var bestBb = groupBb
      var bestMin = minToolDim
      var bestSpanSq = Inf
      for j in (i + 1)..<tools.len:
        if used[j] or groupFaces + tools[j].faces.len > MaxBatchFaces:
          continue
        var overlapsBatch = false
        for bb in batchBbs:
          if bb.overlaps(bbs[j], disjEps):
            overlapsBatch = true
            break
        if overlapsBatch:
          continue
        var nextBb = groupBb
        nextBb.includePoint(bbs[j].min)
        nextBb.includePoint(bbs[j].max)
        let spanSq = nextBb.size.lenSq
        let nextMin = fmin(minToolDim, dims[j])
        # Avoid merging tiny tools across a huge span.
        if nextMin * nextMin < (0.04 * 0.04) * spanSq:
          continue
        if bestJ == -1 or spanSq < bestSpanSq:
          bestJ = j
          bestBb = nextBb
          bestMin = nextMin
          bestSpanSq = spanSq
      if bestJ == -1:
        break
      group.add(tools[bestJ])
      groupFaces += tools[bestJ].faces.len
      batchBbs.add(bbs[bestJ])
      groupBb = bestBb
      minToolDim = bestMin
      used[bestJ] = true
    (acc, accCerts) = applyDisjointGroupOwned(acc, accCerts, group, op, bName, opId)
  (acc, accCerts)

## Batch boolean of `a` with multiple tool meshes.
proc booleanBatch*(
    a: PolyMesh,
    tools: seq[PolyMesh],
    op: BoolOp,
    bName: Option[string] = none(string),
    opId: uint32 = 0'u32,
): PolyMesh =
  var (res, certs) = booleanBatchCertifiedImpl(a, none((bool, bool)), tools, op, bName, opId)
  res.addCertificates(certs[0], certs[1])
  res

# ---------------------------------------------------------------------------
# Self-intersection detection
# ---------------------------------------------------------------------------

type
  ## Verdict of the self-intersection check.
  OverlapCheck* = enum
    ocClear    ## No two shells cross, overlap or contain each other.
    ocOverlap  ## Two shells cross, overlap coplanar, or one sits inside another.
    ocUnverified ## The work budget ran out before the mesh could be cleared.

const
  ## Candidate triangle-pair / BVH-node visits allowed for the world-axis pass.
  OverlapWorldBudget = 6_000_000'u64
  ## Candidate visits allowed for the retry in the dominant-direction frame.
  OverlapFrameBudget = 40_000_000'u64
  ## AABB padding (in the unit-extent frame) of the self-intersection search.
  SiAabbEps = 1e-6

func clipPoly2dHalfplane(
    poly: seq[(float, float)], a, b: (float, float)): seq[(float, float)] =
  let n = poly.len
  if n == 0:
    return @[]
  let dx = b[0] - a[0]
  let dy = b[1] - a[1]
  let side = proc(p: (float, float)): float = dx * (p[1] - a[1]) - dy * (p[0] - a[0])
  var prev = poly[n - 1]
  var prevS = side(prev)
  for curr in poly:
    let currS = side(curr)
    let prevIn = prevS >= 0.0
    let currIn = currS >= 0.0
    if currIn:
      if not prevIn:
        let denom = prevS - currS
        if abs(denom) > 1e-18:
          let t = prevS / denom
          result.add((prev[0] + (curr[0] - prev[0]) * t, prev[1] + (curr[1] - prev[1]) * t))
      result.add(curr)
    elif prevIn:
      let denom = prevS - currS
      if abs(denom) > 1e-18:
        let t = prevS / denom
        result.add((prev[0] + (curr[0] - prev[0]) * t, prev[1] + (curr[1] - prev[1]) * t))
    prev = curr
    prevS = currS

func coplanarTrisOverlapArea(a, b: array[3, Vec3], n: Vec3): float =
  let dropAxis =
    if abs(n.x) >= abs(n.y) and abs(n.x) >= abs(n.z): 0
    elif abs(n.y) >= abs(n.z): 1
    else: 2
  let proj = proc(p: Vec3): (float, float) =
    case dropAxis
    of 0: (p.y, p.z)
    of 1: (p.z, p.x)
    else: (p.x, p.y)
  var pa = [proj(a[0]), proj(a[1]), proj(a[2])]
  var pb = [proj(b[0]), proj(b[1]), proj(b[2])]
  let cross2 = proc(p0, p1, p2: (float, float)): float =
    (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p1[1] - p0[1]) * (p2[0] - p0[0])
  if cross2(pa[0], pa[1], pa[2]) < 0.0:
    swap(pa[1], pa[2])
  if cross2(pb[0], pb[1], pb[2]) < 0.0:
    swap(pb[1], pb[2])
  # Separating-edge reject: zero-area overlap.
  let outside = proc(t: array[3, (float, float)], o: array[3, (float, float)]): bool =
    for i in 0..<3:
      let (e0, e1) = (t[i], t[(i + 1) mod 3])
      var allOutside = true
      for q in o:
        if cross2(e0, e1, q) > 0.0:
          allOutside = false
          break
      if allOutside:
        return true
    false
  if outside(pa, pb) or outside(pb, pa):
    return 0.0
  var poly: seq[(float, float)] = @pa
  for i in 0..<3:
    poly = clipPoly2dHalfplane(poly, pb[i], pb[(i + 1) mod 3])
    if poly.len < 3:
      return 0.0
  var area2 = 0.0
  for i in 0..<poly.len:
    let p0 = poly[i]
    let p1 = poly[(i + 1) mod poly.len]
    area2 += p0[0] * p1[1] - p1[0] * p0[1]
  0.5 * abs(area2)

func triPlaneOverlapInterval(
    tri: array[3, Vec3], dists: array[3, float], lineDir: Vec3, eps: float,
): Option[(float, float)] =
  var tmin = Inf
  var tmax = NegInf
  var count = 0
  for k in 0..2:
    if abs(dists[k]) <= eps:
      let t = tri[k].dot(lineDir)
      tmin = fmin(tmin, t)
      tmax = fmax(tmax, t)
      inc count
    let kn = (k + 1) mod 3
    if (dists[k] > eps and dists[kn] < -eps) or (dists[k] < -eps and dists[kn] > eps):
      let frac = dists[k] / (dists[k] - dists[kn])
      let p = tri[k] + (tri[kn] - tri[k]) * frac
      let t = p.dot(lineDir)
      tmin = fmin(tmin, t)
      tmax = fmax(tmax, t)
      inc count
  if count > 0: some((tmin, tmax)) else: none((float, float))

## Exact triangle-triangle 3D overlap test.
func trisOverlap3d(a, b: Tri, scale: float): bool =
  let s = fmax(scale, 1e-9)
  let planeEps = 1e-7 * s
  let da = [
    b.normal.dot(a.v[0]) - b.w,
    b.normal.dot(a.v[1]) - b.w,
    b.normal.dot(a.v[2]) - b.w,
  ]
  if (da[0] > planeEps and da[1] > planeEps and da[2] > planeEps) or
      (da[0] < -planeEps and da[1] < -planeEps and da[2] < -planeEps):
    return false
  let db = [
    a.normal.dot(b.v[0]) - a.w,
    a.normal.dot(b.v[1]) - a.w,
    a.normal.dot(b.v[2]) - a.w,
  ]
  if (db[0] > planeEps and db[1] > planeEps and db[2] > planeEps) or
      (db[0] < -planeEps and db[1] < -planeEps and db[2] < -planeEps):
    return false
  let lineDir = a.normal.cross(b.normal)
  if lineDir.lenSq < 1e-6:
    # Parallel or nearly parallel planes: overlap only if genuinely coplanar
    # and their 2D projections share positive area.
    var far = false
    for d in da:
      if abs(d) > planeEps: far = true
    for d in db:
      if abs(d) > planeEps: far = true
    if far:
      return false
    let area = coplanarTrisOverlapArea(a.v, b.v, a.normal)
    let areaEps = 1e-10 * s * s
    return area > areaEps
  # Non-parallel planes: a triangle strictly on one side cannot intersect.
  if (da[0] > 0.0 and da[1] > 0.0 and da[2] > 0.0) or
      (da[0] < 0.0 and da[1] < 0.0 and da[2] < 0.0) or
      (db[0] > 0.0 and db[1] > 0.0 and db[2] > 0.0) or
      (db[0] < 0.0 and db[1] < 0.0 and db[2] < 0.0):
    return false
  let d = lineDir.normalized
  let exactEps = 1e-12 * s
  let ia = triPlaneOverlapInterval(a.v, da, d, exactEps)
  if ia.isNone:
    return false
  let ib = triPlaneOverlapInterval(b.v, db, d, exactEps)
  if ib.isNone:
    return false
  fmax(ia.get[0], ib.get[0]) < fmin(ia.get[1], ib.get[1]) - planeEps

## Pair predicate of the self-intersection check: triangles sharing a vertex
## index or a coincident (unwelded) vertex position are adjacent, not
## intersecting.
func siPairOverlaps(vi: array[3, int], ti: Tri, vj: array[3, int], tj: Tri): bool =
  if vi[0] == vj[0] or vi[0] == vj[1] or vi[0] == vj[2] or
      vi[1] == vj[0] or vi[1] == vj[1] or vi[1] == vj[2] or
      vi[2] == vj[0] or vi[2] == vj[1] or vi[2] == vj[2]:
    return false
  # First test of trisOverlap3d: tj strictly on one side of ti's plane.
  let planeEps = 1e-7
  let d = [
    ti.normal.dot(tj.v[0]) - ti.w,
    ti.normal.dot(tj.v[1]) - ti.w,
    ti.normal.dot(tj.v[2]) - ti.w,
  ]
  if (d[0] > planeEps and d[1] > planeEps and d[2] > planeEps) or
      (d[0] < -planeEps and d[1] < -planeEps and d[2] < -planeEps):
    return false
  let weldSq = 1e-5 * 1e-5
  for p in ti.v:
    for q in tj.v:
      if (p - q).lenSq <= weldSq:
        return false
  trisOverlap3d(ti, tj, 1.0)

func satAdd(work: var uint64, x: uint64) =
  if work > high(uint64) - x:
    work = high(uint64)
  else:
    work += x

## One pass of the self-intersection check in an optional orthonormal frame.
proc selfIntersectionPass(
    mesh: PolyMesh, frame: Option[array[3, Vec3]], budget: uint64,
): (OverlapCheck, Option[Vec3]) =
  var work: uint64 = 0
  if mesh.faces.len < 2:
    return (ocClear, none(Vec3))
  let bb = mesh.aabb()
  if not bb.isValid:
    return (ocClear, none(Vec3))
  let extent = fmax(fmax(bb.size.x, bb.size.y), bb.size.z)
  if not extent.isFinite or extent <= 0.0:
    return (ocClear, none(Vec3))
  let center = (bb.min + bb.max) * 0.5
  let shift =
    if fmax(fmax(abs(center.x), abs(center.y)), abs(center.z)) > 2.0 * extent: center
    else: Vec3Zero
  let invScale = 1.0 / extent
  let xf = proc(p: Vec3): Vec3 =
    let q = (p - shift) * invScale
    if frame.isSome:
      let f = frame.get
      vec3(q.dot(f[0]), q.dot(f[1]), q.dot(f[2]))
    else:
      q
  let aabbEps = SiAabbEps

  var tris: seq[Tri] = @[]
  var triV: seq[array[3, int]] = @[]
  for fi in 0..<mesh.faces.len:
    for t in mesh.triangulateFace(fi):
      let (a, b, c) = (t[0], t[1], t[2])
      if a == b or b == c or c == a:
        continue
      let tri = fromVertsRel(xf(mesh.verts[a]), xf(mesh.verts[b]), xf(mesh.verts[c]))
      if tri.isSome:
        tris.add(tri.get)
        triV.add([a, b, c])
  let nt = tris.len
  if nt < 2:
    return (ocClear, none(Vec3))
  let bvh = build(tris)
  var hits: seq[uint32] = @[]

  for i in 0..<nt:
    let vi = triV[i]
    let ti = tris[i]
    bvh.queryAabb(ti.aabb, aabbEps, hits)
    satAdd(work, uint64(hits.len + 1))
    if work > budget:
      return (ocUnverified, none(Vec3))
    for jU32 in hits:
      let j = int(jU32)
      if j <= i:
        continue
      let vj = triV[j]
      if siPairOverlaps(vi, ti, vj, tris[j]):
        let witness = (
          mesh.verts[vi[0]] + mesh.verts[vi[1]] + mesh.verts[vi[2]] +
          mesh.verts[vj[0]] + mesh.verts[vj[1]] + mesh.verts[vj[2]]
        ) * (1.0 / 6.0)
        return (ocOverlap, some(witness))
  (ocClear, none(Vec3))

## Orthonormal frame whose first axis is the dominant direction of the mesh's
## longest triangle edges (power iteration on their length-weighted
## covariance). Deterministic.
func dominantEdgeFrame(mesh: PolyMesh): array[3, Vec3] =
  var c: array[3, array[3, float]]
  for fi in 0..<mesh.faces.len:
    for tri in mesh.triangulateFace(fi):
      let p = [mesh.verts[tri[0]], mesh.verts[tri[1]], mesh.verts[tri[2]]]
      var best = Vec3Zero
      for k in 0..2:
        let e = p[(k + 1) mod 3] - p[k]
        if e.lenSq > best.lenSq:
          best = e
      let l = best.len
      if not l.isFinite or l < 1e-300:
        continue
      let d = [best.x, best.y, best.z]
      for r in 0..2:
        let dr = d[r] / l
        for s in 0..2:
          c[r][s] += dr * d[s]
  var v = vec3(0.6123, 0.5231, 0.5929).normalized
  for _ in 0..<64:
    let w = vec3(
      c[0][0] * v.x + c[0][1] * v.y + c[0][2] * v.z,
      c[1][0] * v.x + c[1][1] * v.y + c[1][2] * v.z,
      c[2][0] * v.x + c[2][1] * v.y + c[2][2] * v.z,
    )
    let l = w.len
    if not l.isFinite or l < 1e-300:
      break
    v = w / l
  let helper = if abs(v.x) < 0.9: vec3(1.0, 0.0, 0.0) else: vec3(0.0, 1.0, 0.0)
  let u = v.cross(helper).normalized
  let w = v.cross(u).normalized
  [v, u, w]

## Deterministic fallback orthonormal frames for isotropic edge covariance.
func fallbackOverlapFrames(): array[4, array[3, Vec3]] =
  let s = 1.0 / sqrt(2.0)
  let phi = 0.5 * (1.0 + sqrt(5.0))
  let g0 = vec3(1.0, phi, 1.0 / phi).normalized
  let g1 = g0.cross(vec3(-phi, 1.0, 0.0)).normalized
  let g2 = g0.cross(g1).normalized
  [
    [vec3(s, s, 0.0), vec3(-s, s, 0.0), vec3(0.0, 0.0, 1.0)],
    [vec3(s, 0.0, s), vec3(0.0, 1.0, 0.0), vec3(-s, 0.0, s)],
    [vec3(1.0, 0.0, 0.0), vec3(0.0, s, s), vec3(0.0, -s, s)],
    [g0, g1, g2],
  ]

proc checkSelfIntersections*(mesh: PolyMesh, budget: uint64): OverlapCheck
proc checkSelfIntersectionsWithWitness*(
    mesh: PolyMesh, budget: uint64,
): (OverlapCheck, Option[Vec3])

## Fast BVH-accelerated geometric self-intersection detector for a single mesh.
proc hasSelfIntersections*(mesh: PolyMesh): bool =
  checkSelfIntersections(mesh, high(uint64)) == ocOverlap

## Candidate triangle-pair visits the strict/observe self-intersection check
## may spend.
const SelfIntersectionBudget* = 40_000_000'u64

## `hasSelfIntersections` with a work budget (candidate triangle pairs
## visited). Returns `ocUnverified` when the budget runs out.
proc checkSelfIntersections*(mesh: PolyMesh, budget: uint64): OverlapCheck =
  checkSelfIntersectionsWithWitness(mesh, budget)[0]

## Same as `checkSelfIntersections`, also returning the world-space midpoint
## of the first self-intersecting triangle pair when overlap is found.
proc checkSelfIntersectionsWithWitness*(
    mesh: PolyMesh, budget: uint64,
): (OverlapCheck, Option[Vec3]) =
  if mesh.selfIntersectionCertified:
    return (ocClear, none(Vec3))
  # World axes first; thin diagonal geometry that defeats axis-aligned boxes
  # gets fast probes in the dominant edge frame and deterministic fallback
  # frames before spending the full budget.
  let probe = min(budget, OverlapWorldBudget)
  let first = selfIntersectionPass(mesh, none(array[3, Vec3]), probe)
  if first[0] != ocUnverified or budget <= OverlapWorldBudget:
    return first
  let dom = dominantEdgeFrame(mesh)
  let second = selfIntersectionPass(mesh, some(dom), probe)
  if second[0] != ocUnverified:
    return second
  for fb in fallbackOverlapFrames():
    let r = selfIntersectionPass(mesh, some(fb), probe)
    if r[0] != ocUnverified:
      return r
  selfIntersectionPass(mesh, some(dom), budget)

# ---------------------------------------------------------------------------
# Multi-shell overlap
# ---------------------------------------------------------------------------

proc checkOverlappingComponents*(mesh: PolyMesh): OverlapCheck

## Fast per-component AABB + BVH inter-shell overlap check.
proc hasOverlappingComponents*(mesh: PolyMesh): bool =
  checkOverlappingComponents(mesh) == ocOverlap

## One pass of the multi-shell overlap check. `none` means the work budget ran
## out before a verdict.
proc overlapPass(
    mesh: PolyMesh,
    compFaces: seq[seq[int]],
    compVols: seq[float],
    globalBb: Aabb,
    frame: Option[array[3, Vec3]],
    budget: uint64,
): Option[OverlapCheck] =
  let nc = compFaces.len
  let extent = fmax(fmax(globalBb.size.x, globalBb.size.y), globalBb.size.z)
  if not extent.isFinite or extent <= 0.0:
    return some(ocClear)
  let center = (globalBb.min + globalBb.max) * 0.5
  let shift =
    if fmax(fmax(abs(center.x), abs(center.y)), abs(center.z)) > 2.0 * extent: center
    else: Vec3Zero
  let invScale = 1.0 / extent
  let aabbEps = 1e-6
  let xf = proc(p: Vec3): Vec3 =
    let q = (p - shift) * invScale
    if frame.isSome:
      let f = frame.get
      vec3(q.dot(f[0]), q.dot(f[1]), q.dot(f[2]))
    else:
      q

  # Parallel `triComp` sidecar holds shell id; `firstTri[c]` is shell c's first tri.
  var tris: seq[Tri] = @[]
  var triComp: seq[uint32] = @[]
  var firstTri = newSeq[uint32](nc)
  for i in 0..<nc:
    firstTri[i] = high(uint32)
  for cid, cFaces in compFaces:
    for fi in cFaces:
      for t in mesh.triangulateFace(fi):
        let tri = fromVertsRel(xf(mesh.verts[t[0]]), xf(mesh.verts[t[1]]), xf(mesh.verts[t[2]]))
        if tri.isSome:
          if firstTri[cid] == high(uint32):
            firstTri[cid] = uint32(tris.len)
          tris.add(tri.get)
          triComp.add(uint32(cid))
  let bvh = build(tris)
  var work: uint64 = 0

  # Triangle-triangle crossing or coplanar face overlap between different shells.
  var hits: seq[uint32] = @[]
  for i, ta in tris:
    bvh.queryAabb(ta.aabb, aabbEps, hits)
    satAdd(work, uint64(hits.len + 1))
    let ca = triComp[i]
    for jU32 in hits:
      let j = int(jU32)
      if j <= i:
        continue
      if triComp[j] != ca and trisOverlap3d(ta, tris[j], 1.0):
        return some(ocOverlap)
    if work > budget:
      return none(OverlapCheck)

  # Solid-inside-solid full containment (valid negative-volume inner cavities
  # are skipped): one ray per positive shell through the shared BVH.
  const Rays: array[3, Vec3] = [
    Vec3(x: 0.7310552815, y: 0.5178911243, z: 0.4442371891),
    Vec3(x: 0.3917284512, y: 0.8129471638, z: 0.4309184726),
    Vec3(x: 0.5521938476, y: 0.2917463851, z: 0.7809815432),
  ]
  var nPos = 0
  for v in compVols:
    if v > 1e-12:
      inc nPos
  if nPos < 2:
    return some(ocClear)
  var crossings = newSeq[uint32](nc)
  var touched: seq[uint32] = @[]
  let maxRayPad =
    if bvh.rootAabb.isValid: fmax(1e-4, 1e-5 * bvh.rootAabb.size.len)
    else: 1e-4
  for ci in 0..<nc:
    if compVols[ci] <= 1e-12 or firstTri[ci] == high(uint32):
      continue
    let p = tris[int(firstTri[ci])].centroid
    let pLo = p + splat(maxRayPad)
    let pHi = p - splat(maxRayPad)
    var resolved = false
    for rayIdx in 0..<Rays.len:
      let rayDir = Rays[rayIdx]
      let invDir = vec3(1.0 / rayDir.x, 1.0 / rayDir.y, 1.0 / rayDir.z)
      for t in touched:
        crossings[int(t)] = 0
      touched.setLen(0)
      var budgetExceeded = false
      let completed = bvh.bvh.traversePosRay(pLo, pHi, invDir,
        proc(leaf: openArray[uint32]): bool =
          for ti in leaf:
            inc work
            if work > budget:
              budgetExceeded = true
              return false
            let tiU = int(ti)
            let cj = int(triComp[tiU])
            if cj == ci or compVols[cj] <= 1e-12:
              continue
            let t = tris[tiU]
            let triPad = aabbRayPad(t.aabb)
            if not rayHitsAabbPadded(p, invDir, t.aabb, triPad):
              continue
            case rayTriIntersect(p, rayDir, t.v[0], t.v[1], t.v[2])
            of rhHit:
              if crossings[cj] == 0:
                touched.add(uint32(cj))
              crossings[cj] += 1
            of rhGraze:
              return false
            of rhMiss:
              discard
          true)
      if budgetExceeded or work > budget:
        return none(OverlapCheck)
      if completed:
        resolved = true
        break
    if resolved:
      var anyOdd = false
      for t in touched:
        if (crossings[int(t)] and 1) == 1:
          anyOdd = true
          break
      if anyOdd:
        return some(ocOverlap)
    else:
      # Every ray grazed an edge or vertex: exact generalized winding number.
      satAdd(work, uint64(tris.len))
      if work > budget:
        return none(OverlapCheck)
      var wn = newSeq[float](nc)
      for ti, t in tris:
        let cj = int(triComp[ti])
        if cj == ci or compVols[cj] <= 1e-12:
          continue
        wn[cj] += triHalfSolidAngle(t, p)
      let inv2pi = 1.0 / (2.0 * PI)
      for w in wn:
        if abs(w * inv2pi) > 0.5:
          return some(ocOverlap)

  some(ocClear)

## Multi-shell overlap check: shells are labelled by union-find, then a single
## triangle BVH finds candidate pairs across shells.
proc checkOverlappingComponents*(mesh: PolyMesh): OverlapCheck =
  let nFaces = mesh.faces.len
  if nFaces < 2:
    return ocClear
  let compFaces = connectedFaceGroups(mesh)
  let nc = compFaces.len
  if nc <= 1:
    return ocClear

  # Per-component scale-invariant signed compactness and global bounds.
  var compVols: seq[float] = @[]
  var globalBb = emptyAabb()
  for cFaces in compFaces:
    var compBb = emptyAabb()
    for fi in cFaces:
      for vi in mesh.faces[fi].verts:
        compBb.includePoint(mesh.verts[vi])
        globalBb.includePoint(mesh.verts[vi])
    if not compBb.isValid:
      compVols.add(0.0)
      continue
    let cExt = fmax(fmax(compBb.size.x, compBb.size.y), compBb.size.z)
    if not cExt.isFinite or cExt <= 0.0:
      compVols.add(0.0)
      continue
    let cOrig = compBb.min
    let cInv = 1.0 / cExt
    var vol6 = 0.0
    var area2 = 0.0
    for fi in cFaces:
      for t in mesh.triangulateFace(fi):
        let va = (mesh.verts[t[0]] - cOrig) * cInv
        let vb = (mesh.verts[t[1]] - cOrig) * cInv
        let vc = (mesh.verts[t[2]] - cOrig) * cInv
        vol6 += va.dot(vb.cross(vc))
        area2 += (vb - va).cross(vc - va).len
    let area = 0.5 * area2
    let compactness =
      if area > 0.0 and area.isFinite and vol6.isFinite:
        (vol6 / 6.0) / pow(area, 1.5)
      else:
        0.0
    compVols.add(compactness)
  if not globalBb.isValid:
    return ocClear

  # One BVH over every triangle tagged with its shell id. World axes first,
  # then the dominant edge frame, then deterministic fallback frames.
  let first = overlapPass(mesh, compFaces, compVols, globalBb, none(array[3, Vec3]), OverlapWorldBudget)
  if first.isSome:
    return first.get
  let frame = dominantEdgeFrame(mesh)
  let second = overlapPass(mesh, compFaces, compVols, globalBb, some(frame), OverlapWorldBudget)
  if second.isSome:
    return second.get
  for fb in fallbackOverlapFrames():
    let r = overlapPass(mesh, compFaces, compVols, globalBb, some(fb), OverlapWorldBudget)
    if r.isSome:
      return r.get
  let last = overlapPass(mesh, compFaces, compVols, globalBb, some(frame), OverlapFrameBudget)
  if last.isSome: last.get else: ocUnverified

## Human-readable location of bad (non-manifold) edges, for strict-mode
## diagnostics. `none` when the mesh has no bad edges.
proc diagnoseBadEdges*(mesh: PolyMesh): Option[string] =
  if mesh.faces.len == 0 or mesh.verts.len == 0:
    return none(string)
  var halfEdges: seq[(uint32, uint32, int8)] = @[]
  for f in mesh.faces:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u == v or u >= mesh.verts.len or v >= mesh.verts.len:
        continue
      if u < v:
        halfEdges.add((uint32(u), uint32(v), 1'i8))
      else:
        halfEdges.add((uint32(v), uint32(u), -1'i8))
  if halfEdges.len == 0:
    return none(string)
  halfEdges.sort(proc(a, b: (uint32, uint32, int8)): int =
    result = cmp(a[0], b[0])
    if result == 0:
      result = cmp(a[1], b[1])
  )

  var sum = Vec3Zero
  var badBb = emptyAabb()
  var badCount = 0
  var i = 0
  let total = halfEdges.len
  while i < total:
    let (u, v, _) = halfEdges[i]
    var j = i + 1
    var dirSum = int(halfEdges[i][2])
    while j < total and halfEdges[j][0] == u and halfEdges[j][1] == v:
      dirSum += int(halfEdges[j][2])
      inc j
    let count = j - i
    if count != 2 or dirSum != 0:
      let pu = mesh.verts[int(u)]
      let pv = mesh.verts[int(v)]
      if pu.isFinite and pv.isFinite:
        sum = sum + (pu + pv) * 0.5
        badBb.includePoint(pu)
        badBb.includePoint(pv)
        inc badCount
    i = j
  if badCount == 0 or not badBb.isValid:
    return none(string)
  let centroid = sum * (1.0 / float(badCount))
  let span = badBb.size
  let meshExt = mesh.aabb().size
  let scale = fmax(fmax(fmax(meshExt.x, meshExt.y), meshExt.z), 1e-9)
  let planeTol = 1e-4 * scale
  let delta = clamp(0.02 * scale, 1e-3, 1.0)
  var planeHint = none(string)
  if span.z <= planeTol and (span.x > planeTol or span.y > planeTol):
    planeHint = some(
      "coplanar at z=" & formatFloat(centroid.z, ffDecimal, 3) &
        "; extend cutter/overlap past z=" & formatFloat(centroid.z, ffDecimal, 3) &
        " by +" & formatFloat(delta, ffDecimal, 3))
  elif span.x <= planeTol and (span.y > planeTol or span.z > planeTol):
    planeHint = some(
      "coplanar at x=" & formatFloat(centroid.x, ffDecimal, 3) &
        "; extend cutter/overlap past x=" & formatFloat(centroid.x, ffDecimal, 3) &
        " by +" & formatFloat(delta, ffDecimal, 3))
  elif span.y <= planeTol and (span.x > planeTol or span.z > planeTol):
    planeHint = some(
      "coplanar at y=" & formatFloat(centroid.y, ffDecimal, 3) &
        "; extend cutter/overlap past y=" & formatFloat(centroid.y, ffDecimal, 3) &
        " by +" & formatFloat(delta, ffDecimal, 3))
  if planeHint.isSome:
    some("at (" & formatFloat(centroid.x, ffDecimal, 3) & ", " &
      formatFloat(centroid.y, ffDecimal, 3) & ", " &
      formatFloat(centroid.z, ffDecimal, 3) & ") [" & $badCount & " bad edges, " &
      planeHint.get & "]")
  else:
    some("at (" & formatFloat(centroid.x, ffDecimal, 3) & ", " &
      formatFloat(centroid.y, ffDecimal, 3) & ", " &
      formatFloat(centroid.z, ffDecimal, 3) & ") [" & $badCount & " bad edges, span=[" &
      formatFloat(span.x, ffDecimal, 3) & "," & formatFloat(span.y, ffDecimal, 3) & "," &
      formatFloat(span.z, ffDecimal, 3) & "]]; extend cutter/overlap by +" &
      formatFloat(delta, ffDecimal, 3) & " or nudge seam slightly")

## Detect coplanar/grazing axis-aligned bounding planes between two boolean
## operands and return a concrete edit hint.
proc diagnoseBooleanPair*(a, b: PolyMesh, op: BoolOp): Option[string] =
  let bbA = a.aabb()
  let bbB = b.aabb()
  if not bbA.isValid or not bbB.isValid:
    return none(string)
  let ext = bbA.max.max(bbB.max) - bbA.min.min(bbB.min)
  let scale = fmax(fmax(fmax(ext.x, ext.y), ext.z), 1e-9)
  let tol = 1e-4 * scale
  let delta = clamp(0.02 * scale, 1e-3, 1.0)
  let axes = ['x', 'y', 'z']
  let aMin = [bbA.min.x, bbA.min.y, bbA.min.z]
  let aMax = [bbA.max.x, bbA.max.y, bbA.max.z]
  let bMin = [bbB.min.x, bbB.min.y, bbB.min.z]
  let bMax = [bbB.max.x, bbB.max.y, bbB.max.z]
  var hits: seq[string] = @[]
  for k in 0..2:
    let ax = axes[k]
    if abs(aMin[k] - bMin[k]) <= tol:
      hits.add($ax & "=" & formatFloat(aMin[k], ffDecimal, 3) & " (min)")
    if abs(aMax[k] - bMax[k]) <= tol:
      hits.add($ax & "=" & formatFloat(aMax[k], ffDecimal, 3) & " (max)")
    if abs(aMax[k] - bMin[k]) <= tol:
      hits.add($ax & "=" & formatFloat(aMax[k], ffDecimal, 3) & " (tangent)")
    if abs(aMin[k] - bMax[k]) <= tol:
      hits.add($ax & "=" & formatFloat(aMin[k], ffDecimal, 3) & " (tangent)")
  if hits.len == 0:
    return none(string)
  let action =
    case op
    of boDifference: "extend cutter past coplanar face by +" & formatFloat(delta, ffDecimal, 3)
    of boUnion: "increase overlap past tangent/coplanar face by +" & formatFloat(delta, ffDecimal, 3)
    of boIntersect: "widen overlap past coplanar face by +" & formatFloat(delta, ffDecimal, 3)
  some("coplanar/grazing face at " & hits.join(", ") & "; " & action)

## Looks for a surface sample of `probe` (vertices and face centroids) that
## is decisively inside (`wantInside`) or outside `container`: on the wanted
## side and at least 0.1% of the probe's thinnest dimension away from the
## container's surface. Returns the container/probe size ratio then.
proc surfaceSampleDecisive(container, probe: PolyMesh, wantInside: bool): Option[float] =
  let bbC = container.aabb()
  let bbP = probe.aabb()
  if not bbC.isValid or not bbP.isValid or
      abs(probe.signedVolume()) <= 0.0 or abs(container.signedVolume()) <= 0.0:
    return none(float)
  let sp = bbP.size()
  let pMax = fmax(fmax(sp.x, sp.y), sp.z)
  if not pMax.isFinite or pMax <= 0.0:
    return none(float)
  var pMin = pMax
  for d in [sp.x, sp.y, sp.z]:
    if d > pMax * 1e-12 and d < pMin:
      pMin = d
  # Work in probe-sized coordinates so the ray tolerances are small
  # against the probe.
  let c = bbP.center()
  let inv = 1.0 / pMin
  let toLocal = proc(p: Vec3): Vec3 = (p - c) * inv
  var tris: seq[Tri] = @[]
  for fi in 0..<container.faces.len:
    for t in container.triangulateFace(fi):
      let tri = fromVerts(
        toLocal(container.verts[t[0]]),
        toLocal(container.verts[t[1]]),
        toLocal(container.verts[t[2]]))
      if tri.isSome:
        tris.add(tri.get)
  var bvh = build(tris)
  let delta = 1e-3
  let vStride = max(probe.verts.len div 48, 1)
  let fStride = max(probe.faces.len div 48, 1)
  var near: seq[uint32] = @[]
  proc probeSample(wantInside: bool,
      bbC: Aabb, pMin: float, tris: seq[Tri], bvh: var TriBvh,
      delta: float, near: var seq[uint32], p: Vec3, c: Vec3,
      inv: float): Option[float] =
    if not p.isFinite:
      return none(float)
    let q = (p - c) * inv
    if bvh.pointInside(tris, q) != wantInside:
      return none(float)
    bvh.queryAabb(Aabb(min: q, max: q), delta, near)
    for ti in near:
      let t = tris[int(ti)]
      if (spatial.closestPtOnTri(q, t.v[0], t.v[1], t.v[2]) - q).lenSq() <=
          delta * delta:
        return none(float)
    let sc = bbC.size()
    some(fmax(fmax(sc.x, sc.y), sc.z) / pMin)
  var vi = 0
  while vi < probe.verts.len:
    let r = probeSample(wantInside, bbC, pMin, tris, bvh,
      delta, near, probe.verts[vi], c, inv)
    if r.isSome:
      return r
    vi += vStride
  var fi = 0
  while fi < probe.faces.len:
    let r = probeSample(wantInside, bbC, pMin, tris, bvh,
      delta, near, probe.faceCentroid(fi), c, inv)
    if r.isSome:
      return r
    fi += fStride
  none(float)

## Safety net against a boolean that silently returns operand A untouched
## (or nothing) although the geometry contradicts it. Only decisive when
## the result looks unchanged or empty, so it is free otherwise.
proc silentNoopReason(a, b: PolyMesh, op: BoolOp, res: PolyMesh): Option[string] =
  if a.faces.len == 0 or b.faces.len == 0:
    return none(string)
  if res.faces.len == 0:
    case op
    of boDifference:
      if surfaceSampleDecisive(b, a, false).isSome:
        return some("cut: removed the whole part although it extends " &
          "outside the cutter (boolean failed; rescale or split the operation)")
    of boIntersect:
      let ratio = surfaceSampleDecisive(a, b, true)
      if ratio.isSome:
        return some("intersect: returned nothing although the operands " &
          "overlap (size ratio " & rustExp(ratio.get, 1) &
          " is beyond what the boolean tolerance resolves; " &
          "rescale or split the operation)")
    of boUnion:
      discard
    return none(string)
  # Cheap shape guards first: on a localized splice the vertex count almost
  # always changes, and the two full-mesh signed volumes below (each walks
  # every face through `triangulateFace`) only matter when they do not.
  if op == boIntersect or res.verts.len != a.verts.len or
      res.faces.len > max(a.faces.len, 1) * 2:
    return none(string)
  let va = a.signedVolume()
  let vr = res.signedVolume()
  if abs(va - vr) > 1e-12 * abs(va):
    return none(string)
  # For cut the evidence is a point of B well inside A; for union, well
  # outside A.
  let wantInside = op == boDifference
  let ratio = surfaceSampleDecisive(a, b, wantInside)
  if ratio.isNone:
    return none(string)
  let (name, what) =
    if wantInside:
      ("cut", "removed no material although the cutter penetrates the part")
    else:
      ("add", "added nothing although the tool extends outside the part")
  let pairHint = diagnoseBooleanPair(a, b, op)
  let hint = if pairHint.isSome: "; " & pairHint.get else: ""
  some(name & ": " & what & " (part/tool size ratio " &
    rustExp(ratio.get, 1) &
    " is beyond what the boolean tolerance resolves; " &
    "rescale or split the operation)" & hint)

## Boolean taking optional pre-verified certificates on `a` and returning
## `(result, (siCertified, manifoldCertified))`. The self-intersection proof is
## incremental: only pairs involving faces rebuilt by the boolean are tested.
## Like the reference, this does not stamp the certificates onto the result.
proc booleanOpCertified*(
    a: PolyMesh,
    knownACerts: Option[(bool, bool)],
    b: PolyMesh,
    op: BoolOp,
    bName: Option[string] = none(string),
    opId: uint32 = 0'u32,
): (PolyMesh, (bool, bool)) =
  booleanOpCertifiedImpl(a, knownACerts, b, op, bName, opId, false)

## Like `booleanOpCertified`, consuming the left operand.
proc booleanOpOwnedCertified*(
    a: PolyMesh,
    knownACerts: Option[(bool, bool)],
    b: PolyMesh,
    op: BoolOp,
    bName: Option[string] = none(string),
    opId: uint32 = 0'u32,
): (PolyMesh, (bool, bool)) =
  booleanOpCertified(a, knownACerts, b, op, bName, opId)

## Batch boolean returning `(result, certificates)` with spatial clustering.
proc booleanBatchCertified*(
    a: PolyMesh,
    knownACerts: Option[(bool, bool)],
    tools: seq[PolyMesh],
    op: BoolOp,
    bName: Option[string] = none(string),
    opId: uint32 = 0'u32,
): (PolyMesh, (bool, bool)) =
  booleanBatchCertifiedImpl(a, knownACerts, tools, op, bName, opId)

## Like `booleanBatchCertified`, consuming the accumulator.
proc booleanBatchOwnedCertified*(
    accIn: PolyMesh,
    knownACerts: Option[(bool, bool)],
    tools: seq[PolyMesh],
    op: BoolOp,
    bName: Option[string] = none(string),
    opId: uint32 = 0'u32,
): (PolyMesh, (bool, bool)) =
  booleanBatchCertified(accIn, knownACerts, tools, op, bName, opId)

# ---------------------------------------------------------------------------
# Incremental self-intersection certification
# ---------------------------------------------------------------------------

func cmpSig(a, b: Fingerprint): int =
  # Rust compares the packed u128: high word first, then low word.
  result = cmp(a.a, b.a)
  if result == 0:
    result = cmp(a.b, b.b)

func binarySearchSig(sorted: seq[Fingerprint], key: Fingerprint): int =
  var lo = 0
  var hi = sorted.len
  while lo < hi:
    let mid = (lo + hi) div 2
    let c = cmpSig(sorted[mid], key)
    if c == 0:
      return mid
    elif c < 0:
      lo = mid + 1
    else:
      hi = mid
  -1

## Prove `res` free of self-intersections incrementally from operand `prev`.
##
## Sound because every face of `res` whose exact geometry also occurs in
## certified `prev` was already checked against every other such face; only
## pairs involving a new face can intersect, and those are all tested here with
## the same frame, tolerances and pair predicate as `checkSelfIntersections`.
proc certifyFromOperand*(
    prev: PolyMesh, prevCertified: bool, res: PolyMesh, prov: Provenance,
): SiVerdict =
  if res.faces.len < 2:
    return svUnknown
  # A small result is cheaper to prove from scratch.
  let proveSmall = proc(m: PolyMesh): SiVerdict =
    if m.faces.len > SiCertifySmallFaces:
      return svUnknown
    case selfIntersectionPass(m, none(array[3, Vec3]), OverlapWorldBudget)[0]
    of ocClear: svClear
    of ocOverlap: svOverlap
    of ocUnverified: svUnknown
  let prevOk = prevCertified or
    (prev.faces.len <= SiCertifySmallFaces and
      selfIntersectionPass(prev, none(array[3, Vec3]), OverlapWorldBudget)[0] == ocClear)
  if not prevOk:
    return proveSmall(res)

  # Faces of `res` past the verbatim prefix are old iff their exact geometry is
  # one of the candidate faces of `prev`.
  let prefix = min(prov.keptPrefix, res.faces.len)
  var old: seq[Fingerprint] = @[]
  if prov.oldSigs.isSome:
    old = prov.oldSigs.get
  elif prefix > 0:
    for fi in prov.rebuiltFrom:
      old.add(faceGeomSignature(prev, fi))
  else:
    for fi in 0..<prev.faces.len:
      old.add(faceGeomSignature(prev, fi))
  old.sort(cmpSig)
  var isNewTail = newSeq[bool](res.faces.len - prefix)
  var nNew = 0
  for off in 0..<isNewTail.len:
    let fi = prefix + off
    let sig = faceGeomSignature(res, fi)
    if binarySearchSig(old, sig) == -1:
      isNewTail[off] = true
      inc nNew
  if nNew == 0:
    return svClear

  # Same unit-extent frame as selfIntersectionPass(res, None, ..).
  let bb = res.aabb()
  if not bb.isValid:
    return svUnknown
  let extent = fmax(fmax(bb.size.x, bb.size.y), bb.size.z)
  if not extent.isFinite or extent <= 0.0:
    return svUnknown
  let center = (bb.min + bb.max) * 0.5
  let shift =
    if fmax(fmax(abs(center.x), abs(center.y)), abs(center.z)) > 2.0 * extent: center
    else: Vec3Zero
  let invScale = 1.0 / extent
  let xf = proc(p: Vec3): Vec3 = (p - shift) * invScale

  # BVH over the new triangles only; old faces are pre-filtered in world space
  # against the new-triangle root box before any transform or BVH descent.
  var tris: seq[Tri] = @[]
  var triV: seq[array[3, int]] = @[]
  for off, newFlag in isNewTail:
    if not newFlag:
      continue
    let fi = prefix + off
    let fv = res.faces[fi].verts
    if fv.len == 3:
      let (a, b, c) = (fv[0], fv[1], fv[2])
      if a != b and b != c and c != a:
        let t = fromVertsRel(xf(res.verts[a]), xf(res.verts[b]), xf(res.verts[c]))
        if t.isSome:
          tris.add(t.get)
          triV.add([a, b, c])
    else:
      for t in res.triangulateFace(fi):
        let (a, b, c) = (t[0], t[1], t[2])
        if a == b or b == c or c == a:
          continue
        let tri = fromVertsRel(xf(res.verts[a]), xf(res.verts[b]), xf(res.verts[c]))
        if tri.isSome:
          tris.add(tri.get)
          triV.add([a, b, c])
  if tris.len == 0:
    return svClear
  let bvh = build(tris)
  var hits: seq[uint32] = @[]
  var work: uint64 = 0
  for i in 0..<tris.len:
    bvh.queryAabb(tris[i].aabb, SiAabbEps, hits)
    satAdd(work, uint64(hits.len + 1))
    if work > SelfIntersectionBudget:
      return svUnknown
    for jU32 in hits:
      let j = int(jU32)
      if j > i and siPairOverlaps(triV[i], tris[i], triV[j], tris[j]):
        return svOverlap

  # World-space prefilter box of the BVH root padded by SiAabbEps.
  let wPad = splat((SiAabbEps + 1e-12) * extent)
  let wRoot = Aabb(
    min: bvh.rootAabb.min * extent + shift - wPad,
    max: bvh.rootAabb.max * extent + shift + wPad,
  )

  for fi in 0..<res.faces.len:
    if fi >= prefix and isNewTail[fi - prefix]:
      continue
    let fv = res.faces[fi].verts
    if fv.len == 3:
      let (a, b, c) = (fv[0], fv[1], fv[2])
      let (pa, pb, pc) = (res.verts[a], res.verts[b], res.verts[c])
      let fminX = fmin(fmin(pa.x, pb.x), pc.x)
      let fmaxX = fmax(fmax(pa.x, pb.x), pc.x)
      if fmaxX < wRoot.min.x or fminX > wRoot.max.x:
        continue
      let fminY = fmin(fmin(pa.y, pb.y), pc.y)
      let fmaxY = fmax(fmax(pa.y, pb.y), pc.y)
      if fmaxY < wRoot.min.y or fminY > wRoot.max.y:
        continue
      let fminZ = fmin(fmin(pa.z, pb.z), pc.z)
      let fmaxZ = fmax(fmax(pa.z, pb.z), pc.z)
      if fmaxZ < wRoot.min.z or fminZ > wRoot.max.z or a == b or b == c or c == a:
        continue
      let (xa, xb, xc) = (xf(pa), xf(pb), xf(pc))
      let fbb = Aabb(min: xa.min(xb).min(xc), max: xa.max(xb).max(xc))
      bvh.queryAabb(fbb, SiAabbEps, hits)
      if hits.len == 0:
        continue
      satAdd(work, uint64(hits.len + 1))
      if work > SelfIntersectionBudget:
        return svUnknown
      let t = fromVertsRel(xa, xb, xc)
      if t.isNone:
        continue
      for jU32 in hits:
        let j = int(jU32)
        if siPairOverlaps([a, b, c], t.get, triV[j], tris[j]):
          return svOverlap
      continue
    var fbW = emptyAabb()
    for vi in fv:
      fbW.includePoint(res.verts[vi])
    if not fbW.overlaps(wRoot, 0.0):
      continue
    let fbb = Aabb(min: xf(fbW.min), max: xf(fbW.max))
    bvh.queryAabb(fbb, SiAabbEps, hits)
    if hits.len == 0:
      continue
    for t in res.triangulateFace(fi):
      let (a, b, c) = (t[0], t[1], t[2])
      if a == b or b == c or c == a:
        continue
      let tri = fromVertsRel(xf(res.verts[a]), xf(res.verts[b]), xf(res.verts[c]))
      if tri.isNone:
        continue
      bvh.queryAabb(tri.get.aabb, SiAabbEps, hits)
      satAdd(work, uint64(hits.len + 1))
      if work > SelfIntersectionBudget:
        return svUnknown
      for jU32 in hits:
        let j = int(jU32)
        if siPairOverlaps([a, b, c], tri.get, triV[j], tris[j]):
          return svOverlap
  svClear
