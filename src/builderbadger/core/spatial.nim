## Spatial queries and assembly contact reports.
##
## Port of `drawingbadger-core/src/spatial.rs`: clearance, contact classification,
## horizontal sections, and relational placement.

import std/[algorithm, math, options, strutils]
import ./[bvh4, errors, mesh, vecmath]

type
  ContactKind* = enum
    ckIntersecting
    ckFlushContact
    ckNearGap
    ckDisjoint

  PartContact* = object
    a*: string
    b*: string
    kind*: ContactKind
    minDistance*: float

func asStr*(k: ContactKind): string =
  case k
  of ckIntersecting: "INTERSECTING"
  of ckFlushContact: "CONTACT"
  of ckNearGap: "NEAR_GAP"
  of ckDisjoint: "DISJOINT"


## Closest point on triangle `(a, b, c)` to point `p` (Ericson, Real-Time
## Collision Detection).
func closestPtOnTri*(p, a, b, c: Vec3): Vec3 =
  let ab = b - a
  let ac = c - a
  let ap = p - a
  let d1 = ab.dot(ap)
  let d2 = ac.dot(ap)
  if d1 <= 0.0 and d2 <= 0.0:
    return a
  let bp = p - b
  let d3 = ab.dot(bp)
  let d4 = ac.dot(bp)
  if d3 >= 0.0 and d4 <= d3:
    return b
  let vc = d1 * d4 - d3 * d2
  if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
    let v = d1 / (d1 - d3)
    return a + ab * v
  let cp = p - c
  let d5 = ab.dot(cp)
  let d6 = ac.dot(cp)
  if d6 >= 0.0 and d5 <= d6:
    return c
  let vb = d5 * d2 - d1 * d6
  if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
    let w = d2 / (d2 - d6)
    return a + ac * w
  let va = d3 * d6 - d5 * d4
  if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
    let w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
    return b + (c - b) * w
  let denom = 1.0 / (va + vb + vc)
  let v = vb * denom
  let w = vc * denom
  a + ab * v + ac * w

# ---------------------------------------------------------------------------
# Clearance / contact / section / placement
# ---------------------------------------------------------------------------


type
  ClearanceReport* = object
    minDistance*: float
    intersecting*: bool
    flushContact*: bool
    closestA*: array[3, float]
    closestB*: array[3, float]
    aabbGap*: array[3, float]

const Pi = 3.141592653589793

func summary*(r: ClearanceReport, aName, bName: string): string =
  if r.intersecting:
    "clearance(" & aName & ", " & bName & "): INTERSECTING (min_dist=0.0000, aabb_gap=[" &
      formatFloat(r.aabbGap[0], ffDecimal, 3) & "," &
      formatFloat(r.aabbGap[1], ffDecimal, 3) & "," &
      formatFloat(r.aabbGap[2], ffDecimal, 3) & "])"
  elif r.flushContact:
    "clearance(" & aName & ", " & bName & "): CONTACT (min_dist=0.0000, aabb_gap=[" &
      formatFloat(r.aabbGap[0], ffDecimal, 3) & "," &
      formatFloat(r.aabbGap[1], ffDecimal, 3) & "," &
      formatFloat(r.aabbGap[2], ffDecimal, 3) & "])"
  else:
    "clearance(" & aName & ", " & bName & "): CLEAR min_dist=" &
      formatFloat(r.minDistance, ffDecimal, 4) &
      " closest_a=[" & formatFloat(r.closestA[0], ffDecimal, 3) & "," &
      formatFloat(r.closestA[1], ffDecimal, 3) & "," &
      formatFloat(r.closestA[2], ffDecimal, 3) & "] closest_b=[" &
      formatFloat(r.closestB[0], ffDecimal, 3) & "," &
      formatFloat(r.closestB[1], ffDecimal, 3) & "," &
      formatFloat(r.closestB[2], ffDecimal, 3) & "]"

type
  SectionReport* = object
    z*: float
    area*: float
    perimeter*: float
    loops*: int
    bboxMin*: array[2, float]
    bboxMax*: array[2, float]
    size*: array[2, float]

func summary*(r: SectionReport, name: string): string =
  "section(" & name & ", z=" & formatFloat(r.z, ffDecimal, 3) & "): loops=" & $r.loops &
    " area=" & formatFloat(r.area, ffDecimal, 4) & " perim=" &
    formatFloat(r.perimeter, ffDecimal, 4) & " xy=[" &
    formatFloat(r.bboxMin[0], ffDecimal, 3) & "," &
    formatFloat(r.bboxMin[1], ffDecimal, 3) & "]..[" &
    formatFloat(r.bboxMax[0], ffDecimal, 3) & "," &
    formatFloat(r.bboxMax[1], ffDecimal, 3) & "] size=[" &
    formatFloat(r.size[0], ffDecimal, 3) & "," &
    formatFloat(r.size[1], ffDecimal, 3) & "]"

type FastTri = object
  v: array[3, Vec3]
  aabb: Aabb
  ## Unnormalized face normal `(v[1] - v[0]) x (v[2] - v[0])` and its squared
  ## length. Left zero by `meshTris`; filled once by `prepareSurfacesImpl`
  ## for reuse across the many triangle pairs `surfacesCross` tests.
  nrm: Vec3
  nrmSq: float

func meshTris(m: PolyMesh): seq[FastTri] =
  var cap = 0
  for f in m.faces:
    cap += f.verts.len
  result = newSeqOfCap[FastTri](cap)
  template addTri(a, b, c: int) =
    let va = m.verts[a]
    let vb = m.verts[b]
    let vc = m.verts[c]
    result.add(FastTri(
      v: [va, vb, vc],
      aabb: Aabb(min: va.min(vb).min(vc), max: va.max(vb).max(vc)),
    ))
  for fi in 0..<m.faces.len:
    let fv = m.faces[fi].verts
    if fv.len == 3:
      # Same single triangle `triangulateFace` returns, minus its seq.
      addTri(fv[0], fv[1], fv[2])
    elif fv.len == 4:
      # Quad diagonal choice mirrored from `triangulateFace` (identical
      # arithmetic and emitted order), written straight into `result`
      # instead of an intermediate seq allocation per face.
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
        addTri(fv[0], fv[1], fv[2])
        addTri(fv[0], fv[2], fv[3])
      else:
        addTri(fv[1], fv[2], fv[3])
        addTri(fv[1], fv[3], fv[0])
    else:
      for tri in m.triangulateFace(fi):
        addTri(tri[0], tri[1], tri[2])

func aabbDistSq(a, b: Aabb): float =
  let dx = fmax(fmax(a.min.x - b.max.x, b.min.x - a.max.x), 0.0)
  let dy = fmax(fmax(a.min.y - b.max.y, b.min.y - a.max.y), 0.0)
  let dz = fmax(fmax(a.min.z - b.max.z, b.min.z - a.max.z), 0.0)
  dx * dx + dy * dy + dz * dz

## Closest pair of points between segments `(p1, q1)` and `(p2, q2)`.
func closestPtsSegSeg(p1, q1, p2, q2: Vec3): (Vec3, Vec3) =
  let d1 = q1 - p1
  let d2 = q2 - p2
  let r = p1 - p2
  let a = d1.lenSq
  let e = d2.lenSq
  let f = d2.dot(r)
  var s, t: float
  if a <= 1e-14 and e <= 1e-14:
    (s, t) = (0.0, 0.0)
  elif a <= 1e-14:
    s = 0.0
    t = clamp(f / e, 0.0, 1.0)
  else:
    let c = d1.dot(r)
    if e <= 1e-14:
      s = clamp(-c / a, 0.0, 1.0)
      t = 0.0
    else:
      let b = d1.dot(d2)
      let denom = a * e - b * b
      s = if abs(denom) > 1e-14: clamp((b * f - c * e) / denom, 0.0, 1.0) else: 0.0
      t = (b * s + f) / e
      if t < 0.0:
        t = 0.0
        s = clamp(-c / a, 0.0, 1.0)
      elif t > 1.0:
        t = 1.0
        s = clamp((b - c) / a, 0.0, 1.0)
  (p1 + d1 * s, p2 + d2 * t)

## A transverse segment can pierce the interior of a face with every vertex
## and edge pair still a positive distance apart.
func piercingPoint(edges, face: array[3, Vec3]): Option[Vec3] =
  let normal = (face[1] - face[0]).cross(face[2] - face[0])
  var heights: array[3, float]
  for i in 0..2:
    heights[i] = (edges[i] - face[0]).dot(normal)
  for i in 0..2:
    let j = (i + 1) mod 3
    let (a, b) = (heights[i], heights[j])
    if a == b or fmin(a, b) > 0.0 or fmax(a, b) < 0.0:
      continue
    let p = lerp(edges[i], edges[j], a / (a - b))
    var inside = true
    for k in 0..2:
      let edge = face[(k + 1) mod 3] - face[k]
      if edge.cross(p - face[k]).dot(normal) < 0.0:
        inside = false
        break
    if inside:
      return some(p)
  none(Vec3)

## Like `piercingPoint`, but only a *proper* crossing counts: the edge
## must straddle the face plane with both endpoints strictly off it and
## the puncture must lie strictly inside the triangle. Merely touching
## (flush faces, shared vertices or edges) returns `none`, which is what
## lets the assembly MTV predicate treat exact contact as separated.
func strictPiercingPoint(edges, face: array[3, Vec3]): Option[Vec3] =
  let normal = (face[1] - face[0]).cross(face[2] - face[0])
  var heights: array[3, float]
  for i in 0..2:
    heights[i] = (edges[i] - face[0]).dot(normal)
  for i in 0..2:
    let j = (i + 1) mod 3
    let (a, b) = (heights[i], heights[j])
    if a == b or fmin(a, b) >= 0.0 or fmax(a, b) <= 0.0:
      continue
    let p = lerp(edges[i], edges[j], a / (a - b))
    var inside = true
    for k in 0..2:
      let edge = face[(k + 1) mod 3] - face[k]
      if edge.cross(p - face[k]).dot(normal) <= 0.0:
        inside = false
        break
    if inside:
      return some(p)
  none(Vec3)

func triTriClosest(t1, t2: array[3, Vec3]): (float, Vec3, Vec3) =
  var bestD2 = Inf
  var bestA = t1[0]
  var bestB = t2[0]

  # Vertex-to-triangle checks (6).
  for p in t1:
    let q = closestPtOnTri(p, t2[0], t2[1], t2[2])
    let d2 = (p - q).lenSq
    if d2 < bestD2:
      bestD2 = d2
      bestA = p
      bestB = q
  for q in t2:
    let p = closestPtOnTri(q, t1[0], t1[1], t1[2])
    let d2 = (p - q).lenSq
    if d2 < bestD2:
      bestD2 = d2
      bestA = p
      bestB = q
  # Edge-to-edge checks (9).
  for i in 0..2:
    let a0 = t1[i]
    let a1 = t1[(i + 1) mod 3]
    for j in 0..2:
      let b0 = t2[j]
      let b1 = t2[(j + 1) mod 3]
      let (p, q) = closestPtsSegSeg(a0, a1, b0, b1)
      let d2 = (p - q).lenSq
      if d2 < bestD2:
        bestD2 = d2
        bestA = p
        bestB = q
  (bestD2, bestA, bestB)

func pointInsideTriangles*(tris: seq[array[3, Vec3]], p: Vec3): bool =
  var sum = 0.0
  for tri in tris:
    let a = tri[0] - p
    let b = tri[1] - p
    let c = tri[2] - p
    let la = a.len
    let lb = b.len
    let lc = c.len
    let det = a.dot(b.cross(c))
    let denom = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb
    sum += 2.0 * arctan2(det, denom)
  abs(sum / (4.0 * Pi)) > 0.5

# 4-wide SIMD AABB-BVH for O(log N) closest-surface and overlap queries.
type SpatialBvh = object
  bvh: Bvh4

proc buildSpatial(tris: seq[FastTri]): SpatialBvh =
  SpatialBvh(bvh: bvh4.build(
    tris.len,
    proc(i: int): Aabb = tris[i].aabb,
    proc(i: int): Vec3 = tris[i].aabb.min + tris[i].aabb.max,
  ))

## Branch-and-bound closest triangle search against `ta`, updating `best`.
## Returns true if exact contact (d2 == 0) is found.
proc closestToTri(
    self: SpatialBvh, trisB: seq[FastTri], ta: FastTri,
    best: var (float, Vec3, Vec3)): bool =
  var bestD2 = best[0]
  var bestVal = best
  let found = self.bvh.traverseClosest(ta.aabb, bestD2, false,
    proc(leaf: openArray[uint32], curBestD2: var float): bool =
      for bi in leaf:
        let tb = trisB[int(bi)]
        let lb = aabbDistSq(ta.aabb, tb.aabb)
        if lb >= curBestD2:
          continue
        if lb == 0.0:
          var pp = piercingPoint(ta.v, tb.v)
          if pp.isNone:
            pp = piercingPoint(tb.v, ta.v)
          if pp.isSome:
            bestVal = (0.0, pp.get, pp.get)
            curBestD2 = 0.0
            return true
        let cand = triTriClosest(ta.v, tb.v)
        if cand[0] < curBestD2:
          bestVal = cand
          curBestD2 = cand[0]
          if curBestD2 == 0.0:
            return true
      false)
  best = bestVal
  found

proc queryOverlap(self: SpatialBvh, q: Aabb): seq[uint32] =
  self.bvh.queryAabb(q, 0.0, result)

## True if point `p` is within `maxD2` squared distance of any triangle.
proc pointWithinDistSq(
    self: SpatialBvh, tris: seq[FastTri], p: Vec3, maxD2: float): bool =
  let pbb = Aabb(min: p, max: p)
  var limit = maxD2
  self.bvh.traverseClosest(pbb, limit, true,
    proc(leaf: openArray[uint32], curBestD2: var float): bool =
      for ti in leaf:
        let t = tris[int(ti)]
        if aabbDistSq(pbb, t.aabb) > maxD2:
          continue
        let q = closestPtOnTri(p, t.v[0], t.v[1], t.v[2])
        if (p - q).lenSq <= maxD2:
          return true
      false)

proc closestSurfacesWithBvh(
    a, b: seq[FastTri], bvhB: Option[SpatialBvh], boundsB: Aabb,
): (float, Vec3, Vec3) =
  if a.len == 0 or b.len == 0:
    return (Inf, Vec3Zero, Vec3Zero)
  if bvhB.isSome:
    let bvh = bvhB.get
    # Order triangles of `a` by lower-bound distance to `boundsB`.
    var order: seq[(float, uint32)] = @[]
    for i, ta in a:
      order.add((aabbDistSq(ta.aabb, boundsB), uint32(i)))
    sortByU64Key(order, proc(x: (float, uint32)): uint64 = totalKey(x[0]))
    var best = (Inf, Vec3Zero, Vec3Zero)
    for (lb, ai) in order:
      if lb >= best[0]:
        break
      if bvh.closestToTri(b, a[int(ai)], best):
        return best
    return best
  var best = (Inf, Vec3Zero, Vec3Zero)
  for ta in a:
    if aabbDistSq(ta.aabb, boundsB) >= best[0]:
      continue
    for tb in b:
      let lowerBound = aabbDistSq(ta.aabb, tb.aabb)
      if lowerBound >= best[0]:
        continue
      if lowerBound == 0.0:
        var pp = piercingPoint(ta.v, tb.v)
        if pp.isNone:
          pp = piercingPoint(tb.v, ta.v)
        if pp.isSome:
          return (0.0, pp.get, pp.get)
      let candidate = triTriClosest(ta.v, tb.v)
      if candidate[0] < best[0]:
        best = candidate
        if best[0] == 0.0:
          return best
  best

func localDsuFind(parent: var seq[uint32], x0: uint32): uint32 =
  var x = x0
  while parent[int(x)] != x:
    let gp = parent[int(parent[int(x)])]
    parent[int(x)] = gp
    x = gp
  x

func localDsuUnion(parent: var seq[uint32], a, b: uint32) =
  let ra = localDsuFind(parent, a)
  let rb = localDsuFind(parent, b)
  if ra != rb:
    parent[int(rb)] = ra

## With disjoint surfaces, containment is constant on each connected
## component. Sample each used component once.
func hasContainedComponent(m: PolyMesh, other: seq[FastTri], bounds: Aabb): bool =
  var parents: seq[uint32] = @[]
  for i in 0..<m.verts.len:
    parents.add(uint32(i))
  for face in m.faces:
    for i in 0..<face.verts.len - 1:
      localDsuUnion(parents, uint32(face.verts[i]), uint32(face.verts[i + 1]))
  var checked = newSeq[bool](parents.len)
  for face in m.faces:
    if face.verts.len == 0:
      continue
    let vertex = face.verts[0]
    let id = int(localDsuFind(parents, uint32(vertex)))
    if not checked[id]:
      checked[id] = true
      let p = m.verts[vertex]
      if bounds.overlaps(Aabb(min: p, max: p), 0.0):
        var triList: seq[array[3, Vec3]] = @[]
        for t in other:
          triList.add(t.v)
        if pointInsideTriangles(triList, p):
          return true
  false

proc hasDeepPenetration(
    trisA, trisB: seq[FastTri],
    bvhA, bvhB: SpatialBvh,
    bba, bbb: Aabb,
    scale: float,
): bool

## Minimum surface distance with flush-contact vs. volumetric-intersection
## detection.
proc clearance*(a, b: PolyMesh): ClearanceReport =
  let bba = a.aabb()
  let bbb = b.aabb()
  let gap = [
    fmax(bba.min.x - bbb.max.x, bbb.min.x - bba.max.x),
    fmax(bba.min.y - bbb.max.y, bbb.min.y - bba.max.y),
    fmax(bba.min.z - bbb.max.z, bbb.min.z - bba.max.z),
  ]
  let trisA = meshTris(a)
  let trisB = meshTris(b)
  let bvhB = if trisB.len > 24 and trisA.len > 8: some(buildSpatial(trisB)) else: none(SpatialBvh)
  let (d2, pa, pb) = closestSurfacesWithBvh(trisA, trisB, bvhB, bbb)
  let scale = fmax(fmax(bba.size.len, bbb.size.len), 1e-12)
  let contactEps = 1e-12 * scale
  let contactEps2 = contactEps * contactEps
  let ovX = fmin(bba.max.x, bbb.max.x) - fmax(bba.min.x, bbb.min.x)
  let ovY = fmin(bba.max.y, bbb.max.y) - fmax(bba.min.y, bbb.min.y)
  let ovZ = fmin(bba.max.z, bbb.max.z) - fmax(bba.min.z, bbb.min.z)
  let flushEps = 1e-4 * scale
  let aabbStrictlyOverlaps = ovX > flushEps and ovY > flushEps and ovZ > flushEps
  let contained = d2.isFinite and aabbStrictlyOverlaps and
    (hasContainedComponent(a, trisB, bbb) or hasContainedComponent(b, trisA, bba))
  let touching = d2 < contactEps2

  var intersecting = false
  var flushContact = false
  if contained:
    intersecting = true
  elif not touching:
    discard
  elif not aabbStrictlyOverlaps:
    # AABBs overlap by <= 1e-4*scale on at least one axis: flush mating contact.
    flushContact = true
  else:
    var bvhBRef: SpatialBvh
    if bvhB.isSome: bvhBRef = bvhB.get
    else: bvhBRef = buildSpatial(trisB)
    let bvhA = buildSpatial(trisA)
    if hasDeepPenetration(trisA, trisB, bvhA, bvhBRef, bba, bbb, scale):
      intersecting = true
    else:
      flushContact = true

  ClearanceReport(
    minDistance: if intersecting or flushContact: 0.0 else: sqrt(d2),
    intersecting: intersecting,
    flushContact: flushContact,
    closestA: toArray(pa),
    closestB: toArray(pb),
    aabbGap: gap,
  )

## Inward-side witness point along an edge of `edges` if that edge strictly
## pierces the interior of `face`.
func strictPiercingWitness(
    edges, face: array[3, Vec3], eps, nudge: float): Option[Vec3] =
  let normal = (face[1] - face[0]).cross(face[2] - face[0])
  let nlen = normal.len
  if nlen < 1e-14:
    return none(Vec3)
  let nHat = normal * (1.0 / nlen)
  var heights: array[3, float]
  for i in 0..2:
    heights[i] = (edges[i] - face[0]).dot(nHat)
  for i in 0..2:
    let j = (i + 1) mod 3
    let (a, b) = (heights[i], heights[j])
    if fmin(a, b) > -eps or fmax(a, b) < eps:
      continue
    let p = lerp(edges[i], edges[j], a / (a - b))
    var strictlyInside = true
    for k in 0..2:
      let e = face[(k + 1) mod 3] - face[k]
      let elen = e.len
      if not (elen > 1e-14 and e.cross(p - face[k]).dot(nHat) > eps * elen):
        strictlyInside = false
        break
    if strictlyInside:
      # Step from `p` along the piercing segment into the inward half-space.
      let inwardEnd = if a < 0.0: edges[i] else: edges[j]
      let dv = inwardEnd - p
      let dlen = dv.len
      if dlen > 1e-12:
        let step = fmin(nudge, 0.5 * dlen)
        return some(p + dv * (step / dlen))
  none(Vec3)

proc hasDeepPenetration(
    trisA, trisB: seq[FastTri],
    bvhA, bvhB: SpatialBvh,
    bba, bbb: Aabb,
    scale: float,
): bool =
  let eps = fmax(1e-4 * scale, 1e-9)
  let nudge = fmax(2e-4 * scale, 1e-7)
  let minClearSq = (eps * 0.25) * (eps * 0.25)
  let isStrictlyInside = proc(
      p: Vec3, dst: seq[FastTri], dstBvh: SpatialBvh, dstBb: Aabb): bool =
    if not dstBb.overlaps(Aabb(min: p, max: p), 0.0):
      return false
    var triList: seq[array[3, Vec3]] = @[]
    for t in dst:
      triList.add(t.v)
    if not pointInsideTriangles(triList, p):
      return false
    not dstBvh.pointWithinDistSq(dst, p, minClearSq)

  # 1. BVH-accelerated overlap: only test triangle pairs whose AABBs touch.
  for ta in trisA:
    if aabbDistSq(ta.aabb, bbb) > 0.0:
      continue
    let cands = bvhB.queryOverlap(ta.aabb)
    for bi in cands:
      let tb = trisB[int(bi)]
      if aabbDistSq(ta.aabb, tb.aabb) > 0.0:
        continue
      let q1 = strictPiercingWitness(ta.v, tb.v, eps, nudge)
      if q1.isSome and isStrictlyInside(q1.get, trisB, bvhB, bbb):
        return true
      let q2 = strictPiercingWitness(tb.v, ta.v, eps, nudge)
      if q2.isSome and isStrictlyInside(q2.get, trisA, bvhA, bba):
        return true
  # 2. Any inward-nudged face centroid of A strictly inside B (full containment).
  let checkCentroids = proc(
      src: seq[FastTri], dst: seq[FastTri], dstBvh: SpatialBvh, dstBb: Aabb): bool =
    for t in src:
      if aabbDistSq(t.aabb, dstBb) > 0.0:
        continue
      let c = (t.v[0] + t.v[1] + t.v[2]) * (1.0 / 3.0)
      let n = (t.v[1] - t.v[0]).cross(t.v[2] - t.v[0])
      let nl = n.len
      if nl < 1e-14:
        continue
      let pIn = c - n * (nudge / nl)
      if isStrictlyInside(pIn, dst, dstBvh, dstBb):
        return true
    false
  checkCentroids(trisA, trisB, bvhB, bbb) or checkCentroids(trisB, trisA, bvhA, bba)

# --- Coplanar triangle overlap (same-orientation shared surfaces) ----------

type Pt2d = array[2, float]

func project2d(p: Vec3, axis: int): Pt2d =
  ## Drop the dominant coordinate so the projection keeps the largest
  ## possible area.
  case axis
  of 0: [p.y, p.z]
  of 1: [p.x, p.z]
  else: [p.x, p.y]

func clipHalfPlane(poly: seq[Pt2d], p0, p1: Pt2d): seq[Pt2d] =
  let ex = p1[0] - p0[0]
  let ey = p1[1] - p0[1]
  let inside = proc(pt: Pt2d): bool =
    ex * (pt[1] - p0[1]) - ey * (pt[0] - p0[0]) >= 0.0
  if poly.len == 0:
    return poly
  var prev = poly[^1]
  var prevIn = inside(prev)
  for cur in poly:
    let curIn = inside(cur)
    if curIn != prevIn:
      let cPrev = ex * (prev[1] - p0[1]) - ey * (prev[0] - p0[0])
      let cCur = ex * (cur[1] - p0[1]) - ey * (cur[0] - p0[0])
      let t = cPrev / (cPrev - cCur)
      result.add [prev[0] + (cur[0] - prev[0]) * t,
        prev[1] + (cur[1] - prev[1]) * t]
    if curIn:
      result.add cur
    prev = cur
    prevIn = curIn

func signedArea2d(poly: seq[Pt2d]): float =
  for i in 0 ..< poly.len:
    let p = poly[i]
    let q = poly[(i + 1) mod poly.len]
    result += p[0] * q[1] - q[0] * p[1]

## Positive-area overlap of two coplanar triangles (in a shared plane
## projected along `axis`). Used to detect a solid face lying inside
## another solid with the same outward orientation, a degenerate overlap
## that produces no proper edge/face crossing.
func coplanarOverlap(t1, t2: array[3, Vec3], axis: int): bool =
  var poly: seq[Pt2d] = @[]
  for v in t1:
    poly.add project2d(v, axis)
  if signedArea2d(poly) < 0.0:
    poly.reverse()
  var clip: seq[Pt2d] = @[]
  for v in t2:
    clip.add project2d(v, axis)
  if signedArea2d(clip) < 0.0:
    clip.reverse()
  for i in 0 .. 2:
    poly = clipHalfPlane(poly, clip[i], clip[(i + 1) mod 3])
    if poly.len < 3:
      return false
  # Reject the zero-area polygon a touching (collinear) pair produces;
  # `1e-15` is the double-precision noise floor, so any real sliver
  # overlap down to a few ulps still counts.
  let area = abs(signedArea2d(poly)) * 0.5
  let scale = abs(signedArea2d(clip)) * 0.5
  area > 1e-15 * scale

## Whether two triangles are coplanar (within a tiny relative epsilon),
## face the same way, and overlap with positive area.
func sameOrientedCoplanarOverlap(t1, t2: array[3, Vec3]): bool =
  let n1 = (t1[1] - t1[0]).cross(t1[2] - t1[0])
  let n2 = (t2[1] - t2[0]).cross(t2[2] - t2[0])
  let l1 = n1.len
  let l2 = n2.len
  if l1 <= 1e-30 or l2 <= 1e-30:
    return false
  let n1Hat = n1 / l1
  let n2Hat = n2 / l2
  if n1Hat.dot(n2Hat) <= 0.0 or abs(n1Hat.dot(n2Hat)) < 1.0 - 1e-9:
    return false
  let edgeScale = max((t1[1] - t1[0]).len,
    max((t1[2] - t1[0]).len, (t2[1] - t2[0]).len))
  if abs((t2[0] - t1[0]).dot(n1Hat)) > 1e-9 * max(edgeScale, 1e-12):
    return false
  let ax = abs(n1Hat.x)
  let ay = abs(n1Hat.y)
  let az = abs(n1Hat.z)
  let drop = if ax >= ay and ax >= az: 0 elif ay >= az: 1 else: 2
  coplanarOverlap(t1, t2, drop)

## Tolerance-free test whether the surfaces of two closed meshes cross
## properly: some edge of one passes through the interior of a triangle
## of the other, or a face of one lies inside the other with the same
## outward orientation (a degenerate slab overlap with no edge crossing).
## Flush contact, shared vertices/edges and same-plane opposite-facing
## faces do not count. This is the exact predicate the assembly MTV
## search uses instead of the scale-tolerance contact classifier.
##
## The pair tests below keep that predicate bit-for-bit on finite meshes:
## every early-out is a necessary condition for a proper crossing (whole-
## mesh or per-triangle AABB disjointness, face-plane straddle, puncture
## inside the face AABB, near-parallel/coplanar normals for the slab
## test), and inputs those cuts cannot decide (NaN heights, degenerate
## normals) fall through to the original `strictPiercingPoint` /
## `sameOrientedCoplanarOverlap` arithmetic.

func aabbDisjoint(a, b: Aabb): bool =
  a.isValid and b.isValid and
    (a.max.x < b.min.x or b.max.x < a.min.x or
     a.max.y < b.min.y or b.max.y < a.min.y or
     a.max.z < b.min.z or b.max.z < a.min.z)

func aabbOverlap(a, b: Aabb): bool =
  a.min.x <= b.max.x and b.min.x <= a.max.x and
    a.min.y <= b.max.y and b.min.y <= a.max.y and
    a.min.z <= b.max.z and b.min.z <= a.max.z

func vertsAllFinite(m: PolyMesh): bool =
  for v in m.verts:
    if not v.isFinite:
      return false
  true

func strictPiercesFast(
    edges, face: array[3, Vec3], faceNrm: Vec3, faceAabb: Aabb): bool =
  ## Bool form of `strictPiercingPoint` reusing the precomputed face
  ## normal: no crossing exists unless the edge triangle straddles the
  ## face plane, and the puncture cannot be inside the face unless it
  ## lies in the face AABB. Same lerp and inside-test arithmetic.
  var heights: array[3, float]
  for i in 0..2:
    heights[i] = (edges[i] - face[0]).dot(faceNrm)
  if heights[0] != heights[0] or heights[1] != heights[1] or
      heights[2] != heights[2]:
    return strictPiercingPoint(edges, face).isSome
  var hasNeg = false
  var hasPos = false
  for h in heights:
    if h < 0.0:
      hasNeg = true
    elif h > 0.0:
      hasPos = true
  if not (hasNeg and hasPos):
    return false
  for i in 0..2:
    let j = (i + 1) mod 3
    let (a, b) = (heights[i], heights[j])
    if a == b or fmin(a, b) >= 0.0 or fmax(a, b) <= 0.0:
      continue
    let p = lerp(edges[i], edges[j], a / (a - b))
    if p.x < faceAabb.min.x or p.x > faceAabb.max.x or
        p.y < faceAabb.min.y or p.y > faceAabb.max.y or
        p.z < faceAabb.min.z or p.z > faceAabb.max.z:
      continue
    var inside = true
    for k in 0..2:
      let edge = face[(k + 1) mod 3] - face[k]
      if edge.cross(p - face[k]).dot(faceNrm) <= 0.0:
        inside = false
        break
    if inside:
      return true
  false

func manhattan3(v: Vec3): float =
  ## Upper bound on `v.len` without a square root.
  abs(v.x) + abs(v.y) + abs(v.z)

func coplanarPossible(ta, tb: FastTri): bool =
  ## Necessary condition for `sameOrientedCoplanarOverlap(ta.v, tb.v)`:
  ## the normals must be same-direction near-parallel and `tb[0]` must lie
  ## in `ta`'s plane within the original tolerance. Checked with the
  ## precomputed unnormalized normals (no square-root normalization or
  ## edge lengths on the common non-parallel path); the thresholds carry
  ## orders of magnitude of margin over the rounding difference between
  ## the two formulations, and undecidable (NaN/degenerate) cases fall
  ## through to the original test. The Manhattan edge bound covers all
  ## four origin edges, so it dominates the original `edgeScale` in
  ## either argument order.
  let d = ta.nrm.dot(tb.nrm)
  if d != d:
    return true
  if d <= 0.0:
    return false
  let denom = ta.nrmSq * tb.nrmSq
  if denom <= 0.0:
    return true
  let cosSq = (d * d) / denom
  if cosSq != cosSq:
    return true
  if cosSq < 1.0 - 4e-9:
    return false
  let ub = max(manhattan3(ta.v[1] - ta.v[0]),
    max(manhattan3(ta.v[2] - ta.v[0]),
      max(manhattan3(tb.v[1] - tb.v[0]), manhattan3(tb.v[2] - tb.v[0]))))
  let distN = abs((tb.v[0] - ta.v[0]).dot(ta.nrm))
  if ub != ub or distN != distN:
    return true
  distN <= 1e-9 * max(ub, 1e-12) * sqrt(ta.nrmSq) * (1.0 + 1e-3)

func triPairCrosses(ta, tb: FastTri): bool =
  if ta.aabb.isValid and tb.aabb.isValid and not aabbOverlap(ta.aabb, tb.aabb):
    return false
  if strictPiercesFast(ta.v, tb.v, tb.nrm, tb.aabb) or
      strictPiercesFast(tb.v, ta.v, ta.nrm, ta.aabb):
    return true
  coplanarPossible(ta, tb) and sameOrientedCoplanarOverlap(ta.v, tb.v)

proc surfacesCrossBrute(a, b: seq[FastTri]): bool =
  for ta in a:
    for tb in b:
      if triPairCrosses(ta, tb):
        return true
  false

proc surfacesCrossViaBvh(
    outer, inner: seq[FastTri], bvh: SpatialBvh, swapped: bool): bool =
  ## Query `outer` triangles against `inner`'s BVH. `swapped` keeps the
  ## `(aTri, bTri)` argument order of `triPairCrosses` when the outer
  ## loop runs over `b`'s triangles.
  for t in outer:
    for ii in bvh.queryOverlap(t.aabb):
      let other = inner[int(ii)]
      if (if swapped: triPairCrosses(other, t) else: triPairCrosses(t, other)):
        return true
  false

## Triangle-pair count at or below which the brute-force pair loop beats
## BVH queries (which allocate a candidate buffer per outer triangle).
## Above it the prepared BVH path is used when one is available.
const surfacesCrossBrutePairLimit = 2048

type
  ## Reusable triangulated form of a mesh for repeated surface-crossing
  ## queries: triangles with precomputed normals, their union bounds,
  ## and a BVH for larger meshes (above 24 triangles, the threshold the
  ## clearance queries already use; smaller meshes take the brute-force
  ## pair loop, which beats BVH queries there). Prepare once, query many
  ## times.
  PreparedMesh* = object
    tris: seq[FastTri]
    bvh: SpatialBvh
    bounds: Aabb
    hasBvh: bool
    finiteVerts: bool

proc prepareSurfacesImpl(m: PolyMesh, buildBvh: bool): PreparedMesh =
  result.tris = meshTris(m)
  result.bounds = emptyAabb()
  result.finiteVerts = true
  for t in mitems(result.tris):
    t.nrm = (t.v[1] - t.v[0]).cross(t.v[2] - t.v[0])
    t.nrmSq = t.nrm.lenSq
    result.bounds.min = result.bounds.min.min(t.aabb.min)
    result.bounds.max = result.bounds.max.max(t.aabb.max)
    for v in t.v:
      if not v.isFinite:
        result.finiteVerts = false
  if buildBvh and result.tris.len > 24:
    result.bvh = buildSpatial(result.tris)
    result.hasBvh = true

proc prepareSurfaces*(m: PolyMesh): PreparedMesh =
  ## Triangulate `m` once (triangles, face normals, union bounds, BVH)
  ## for repeated `surfacesCrossPrepared` queries. Do not mutate `m`
  ## afterwards; prepare a fresh value after moving it.
  prepareSurfacesImpl(m, true)

proc surfacesCrossPrepared*(a, b: PreparedMesh): bool =
  ## `surfacesCross` on prepared meshes: reuses their triangulations,
  ## normals, bounds reject, and BVHs instead of rebuilding them on
  ## every call. Small pair counts take the brute-force loop; larger
  ## ones query the smaller side against the other side's BVH.
  if a.tris.len == 0 or b.tris.len == 0:
    return false
  if a.finiteVerts and b.finiteVerts and aabbDisjoint(a.bounds, b.bounds):
    return false
  if float(a.tris.len) * float(b.tris.len) <=
      float(surfacesCrossBrutePairLimit):
    return surfacesCrossBrute(a.tris, b.tris)
  if a.tris.len <= b.tris.len:
    if b.hasBvh:
      return surfacesCrossViaBvh(a.tris, b.tris, b.bvh, false)
    if a.hasBvh:
      return surfacesCrossViaBvh(b.tris, a.tris, a.bvh, true)
  else:
    if a.hasBvh:
      return surfacesCrossViaBvh(b.tris, a.tris, a.bvh, true)
    if b.hasBvh:
      return surfacesCrossViaBvh(a.tris, b.tris, b.bvh, false)
  surfacesCrossBrute(a.tris, b.tris)

func approxTriCount(m: PolyMesh): int =
  ## Upper-bound triangulation size (`n - 2` per face); only used to
  ## decide whether a one-shot query needs a BVH at all.
  for f in m.faces:
    if f.verts.len > 2:
      result += f.verts.len - 2

proc surfacesCross*(a, b: PolyMesh): bool =
  ## One-shot form of `surfacesCrossPrepared`: disjoint whole-mesh
  ## AABBs (the common separated case in MTV bisection) return before
  ## any triangulation, and small meshes skip the BVH build entirely.
  let bba = a.aabb()
  let bbb = b.aabb()
  if aabbDisjoint(bba, bbb) and vertsAllFinite(a) and vertsAllFinite(b):
    return false
  let buildBvh = float(approxTriCount(a)) * float(approxTriCount(b)) >
    float(surfacesCrossBrutePairLimit)
  surfacesCrossPrepared(
    prepareSurfacesImpl(a, buildBvh), prepareSurfacesImpl(b, buildBvh))

## Classify pairwise contact using a scale-invariant grazing ratio and
## deep-penetration vs flush-contact disambiguation.
proc classifyContact*(
    a, b: PolyMesh, grazingRatio: float, absTolerance: Option[float],
): (ContactKind, float) =
  let bba = a.aabb()
  let bbb = b.aabb()
  if not bba.isValid or not bbb.isValid:
    return (ckDisjoint, Inf)
  var unionBb = bba
  unionBb.includePoint(bbb.min)
  unionBb.includePoint(bbb.max)
  let scale = fmax(unionBb.size.len, 1e-9)
  let grazingMax =
    if absTolerance.isSome: fmax(absTolerance.get, 1e-12)
    else: grazingRatio * scale

  # Fast AABB lower bound reject.
  let bbD2 = aabbDistSq(bba, bbb)
  if bbD2 > grazingMax * grazingMax:
    return (ckDisjoint, sqrt(bbD2))

  let trisA = meshTris(a)
  let trisB = meshTris(b)
  let bvhB = if trisB.len > 24 and trisA.len > 8: some(buildSpatial(trisB)) else: none(SpatialBvh)
  let (d2, _, _) = closestSurfacesWithBvh(trisA, trisB, bvhB, bbb)
  let cscale = fmax(fmax(bba.size.len, bbb.size.len), 1e-12)
  let contactEps = fmin(1e-5 * cscale, 1e-5)
  let intersecting = d2 < contactEps * contactEps or
    (d2.isFinite and bba.overlaps(bbb, 0.0) and
      (hasContainedComponent(a, trisB, bbb) or hasContainedComponent(b, trisA, bba)))

  if not intersecting:
    let minDist = sqrt(d2)
    if minDist > 0.0 and minDist < grazingMax:
      return (ckNearGap, minDist)
    return (ckDisjoint, minDist)

  # Disambiguate flush mating contact vs volumetric interpenetration.
  let ovX = fmin(bba.max.x, bbb.max.x) - fmax(bba.min.x, bbb.min.x)
  let ovY = fmin(bba.max.y, bbb.max.y) - fmax(bba.min.y, bbb.min.y)
  let ovZ = fmin(bba.max.z, bbb.max.z) - fmax(bba.min.z, bbb.min.z)
  let flushEps = 1e-4 * scale
  if ovX <= flushEps or ovY <= flushEps or ovZ <= flushEps:
    return (ckFlushContact, 0.0)

  var bvhBRef: SpatialBvh
  if bvhB.isSome: bvhBRef = bvhB.get
  else: bvhBRef = buildSpatial(trisB)
  let bvhA = buildSpatial(trisA)
  if hasDeepPenetration(trisA, trisB, bvhA, bvhBRef, bba, bbb, scale):
    (ckIntersecting, 0.0)
  else:
    (ckFlushContact, 0.0)

## Exact 2D horizontal cross-section query at elevation `z`.
proc sectionZ*(m: PolyMesh, z: float): SectionReport =
  # Exact half-open [z, +inf) vertex classification so horizontal faces at
  # exact z do not double-count cross-section edges.
  let meshBb = m.aabb()
  let meshScale =
    if meshBb.isValid: fmax(hypot(meshBb.max.x - meshBb.min.x, meshBb.max.y - meshBb.min.y), 1e-12)
    else: 1.0
  let minSegLen = fmax(meshScale * 1e-9, 2.220446049250313e-16 * 1e3)
  var segs: seq[((float, float), (float, float))] = @[]
  var minX = Inf
  var minY = Inf
  var maxX = NegInf
  var maxY = NegInf

  for fi in 0..<m.faces.len:
    for tri in m.triangulateFace(fi):
      let v = [m.verts[tri[0]], m.verts[tri[1]], m.verts[tri[2]]]
      let d = [v[0].z - z, v[1].z - z, v[2].z - z]
      let above = [d[0] >= 0.0, d[1] >= 0.0, d[2] >= 0.0]
      var cnt = 0
      for ab in above:
        if ab: inc cnt
      if cnt == 0 or cnt == 3:
        continue
      var pts: array[2, (float, float)]
      var k = 0
      for i in 0..2:
        let j = (i + 1) mod 3
        if above[i] != above[j]:
          let t = d[i] / (d[i] - d[j])
          let p = lerp(v[i], v[j], t)
          if k < 2:
            pts[k] = (p.x, p.y)
            inc k
      if k == 2:
        let segLen = hypot(pts[1][0] - pts[0][0], pts[1][1] - pts[0][1])
        if segLen > minSegLen:
          # Orient so interior of solid is to the LEFT (CCW outer, CW hole).
          let n = (v[1] - v[0]).cross(v[2] - v[0])
          let segDx = pts[1][0] - pts[0][0]
          let segDy = pts[1][1] - pts[0][1]
          # Outward 2D normal of CCW segment (dx, dy) is (dy, -dx).
          let oriented =
            if segDy * n.x - segDx * n.y >= 0.0: (pts[0], pts[1])
            else: (pts[1], pts[0])
          for p in [oriented[0], oriented[1]]:
            minX = fmin(minX, p[0])
            minY = fmin(minY, p[1])
            maxX = fmax(maxX, p[0])
            maxY = fmax(maxY, p[1])
          segs.add(oriented)

  if segs.len == 0:
    return SectionReport(
      z: z, area: 0.0, perimeter: 0.0, loops: 0,
      bboxMin: [0.0, 0.0], bboxMax: [0.0, 0.0], size: [0.0, 0.0])

  var area2 = 0.0
  var perimeter = 0.0
  for (a, b) in segs:
    area2 += a[0] * b[1] - b[0] * a[1]
    perimeter += hypot(b[0] - a[0], b[1] - a[1])

  # Count connected closed loops via endpoint adjacency.
  let diag = fmax(hypot(maxX - minX, maxY - minY), meshScale)
  var minLen = Inf
  for (a, b) in segs:
    minLen = fmin(minLen, hypot(b[0] - a[0], b[1] - a[1]))
  let closeTol = fmax(fmin(diag * 1e-5, minLen * 0.25), diag * 1e-9)
  let tol2 = closeTol * closeTol
  let matchTol = fmax(diag * 1e-4, closeTol * 4.0)
  let matchTol2 = matchTol * matchTol

  var used = newSeq[bool](segs.len)
  var loops = 0
  for start in 0..<segs.len:
    if used[start]:
      continue
    inc loops
    used[start] = true
    var cur = segs[start][1]
    let origin = segs[start][0]
    var steps = 1
    for _ in 0..<segs.len:
      if steps >= 2 and
          (cur[0] - origin[0]) * (cur[0] - origin[0]) +
            (cur[1] - origin[1]) * (cur[1] - origin[1]) < tol2:
        break
      var nextIdx = -1
      var bestD2 = matchTol2
      for j in 0..<segs.len:
        if used[j]:
          continue
        let d2 = (segs[j][0][0] - cur[0]) * (segs[j][0][0] - cur[0]) +
          (segs[j][0][1] - cur[1]) * (segs[j][0][1] - cur[1])
        if d2 < bestD2:
          bestD2 = d2
          nextIdx = j
      if nextIdx != -1:
        used[nextIdx] = true
        cur = segs[nextIdx][1]
        inc steps
      else:
        break

  SectionReport(
    z: z,
    area: 0.5 * abs(area2),
    perimeter: perimeter,
    loops: loops,
    bboxMin: [minX, minY],
    bboxMax: [maxX, maxY],
    size: [maxX - minX, maxY - minY],
  )

## Align `m`'s `min`, `center`, or `max` coordinate along `axis` to `target`.
proc alignMesh*(m: var PolyMesh, axis: char, mode: string, target: float) =
  let bb = m.aabb()
  if not bb.isValid:
    return
  var mn, mx: float
  case axis.toLowerAscii
  of 'x': (mn, mx) = (bb.min.x, bb.max.x)
  of 'y': (mn, mx) = (bb.min.y, bb.max.y)
  of 'z': (mn, mx) = (bb.min.z, bb.max.z)
  else:
    raise newException(DrawingbadgerError, "invalid align axis '" & $axis & "' (use x, y, z)")
  let cur =
    case mode.toLowerAscii
    of "min", "bottom", "left", "front", "lo": mn
    of "max", "top", "right", "back", "hi": mx
    of "center", "mid", "middle": 0.5 * (mn + mx)
    else:
      raise newException(
        DrawingbadgerError, "invalid align mode '" & mode & "' (use min, center, max)")
  let delta = target - cur
  case axis.toLowerAscii
  of 'x': m.translate(vec3(delta, 0.0, 0.0))
  of 'y': m.translate(vec3(0.0, delta, 0.0))
  else: m.translate(vec3(0.0, 0.0, delta))

## Place `m` directly on top of `base` (`m.min.z = base.max.z + gap`).
proc placeOnMesh*(m: var PolyMesh, base: PolyMesh, gap: float) =
  let bbBase = base.aabb()
  let bbM = m.aabb()
  if bbBase.isValid and bbM.isValid:
    m.translate(vec3(0.0, 0.0, (bbBase.max.z + gap) - bbM.min.z))
