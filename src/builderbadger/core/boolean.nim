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
