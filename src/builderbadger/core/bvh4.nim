## 4-wide SoA AABB bounding volume hierarchy.
##
## Port of `drawingbadger-core/src/bvh4.rs`. The original packs four child AABBs in
## `[f32; 4]` SoA lanes and tests them with 128-bit SIMD. This port keeps the
## same 4-lane layout and per-lane IEEE-754 f32 arithmetic, evaluated scalar
## lane by lane: identical values, no fast-math, and the same outward rounding.

import std/[algorithm, math, options]
import ./vecmath

## Sentinel child index marking an unused lane.
const EmptyChild* = high(uint32)

## Maximum leaf size stored inline in a parent lane.
const MaxLeafSize = 4

## Safe coordinate magnitude for f32 squared-distance and slab arithmetic.
const F32DistSafeLimit = 1.0e18

const
  F32Max = 3.4028234663852886e38'f32
  F32Epsilon = 1.19209290e-7'f32 # 2^-23
  F32Min = -3.4028234663852886e38'f32

type
  BvhNode4* = object
    minX*: array[4, float32]
    maxX*: array[4, float32]
    minY*: array[4, float32]
    maxY*: array[4, float32]
    minZ*: array[4, float32]
    maxZ*: array[4, float32]
    ## Lane `k`: leaf slice `indices[child[k] ..< child[k] + count[k]]` when
    ## `count[k] > 0`; internal child node when `count[k] == 0` and
    ## `child[k] != EmptyChild`; empty lane otherwise.
    child*: array[4, uint32]
    count*: array[4, uint32]

  AabbOf* = proc(i: int): Aabb {.closure.}
  CenterKeyOf* = proc(i: int): Vec3 {.closure.}
  LeafVisitor* = proc(leaf: openArray[uint32]) {.closure.}
  LeafBestVisitor* = proc(leaf: openArray[uint32], best: var float): bool {.closure.}
  LeafRayVisitor* = proc(leaf: openArray[uint32], best: var float) {.closure.}

  Bvh4* = object
    nodes*: seq[BvhNode4]
    indices*: seq[uint32]
    rootAabb*: Aabb
    f32DistSafe: bool

  RayAxisPrepKind = enum
    rapPlanar, rapPos, rapNeg

  RayAxisPrep = object
    case kind: RayAxisPrepKind
    of rapPlanar:
      oLo: float32
      oHi: float32
    of rapPos, rapNeg:
      oNear: float32
      oFar: float32
      invLo: float32
      invHi: float32

func emptyNode(): BvhNode4 =
  BvhNode4(
    minX: [Inf.float32, Inf.float32, Inf.float32, Inf.float32],
    maxX: [NegInf.float32, NegInf.float32, NegInf.float32, NegInf.float32],
    minY: [Inf.float32, Inf.float32, Inf.float32, Inf.float32],
    maxY: [NegInf.float32, NegInf.float32, NegInf.float32, NegInf.float32],
    minZ: [Inf.float32, Inf.float32, Inf.float32, Inf.float32],
    maxZ: [NegInf.float32, NegInf.float32, NegInf.float32, NegInf.float32],
    child: [EmptyChild, EmptyChild, EmptyChild, EmptyChild],
    count: [0'u32, 0'u32, 0'u32, 0'u32],
  )

func f64ToF32Down*(v: float): float32
func f64ToF32Up*(v: float): float32

func setBounds(n: var BvhNode4, lane: int, bb: Aabb) =
  n.minX[lane] = f64ToF32Down(bb.min.x)
  n.maxX[lane] = f64ToF32Up(bb.max.x)
  n.minY[lane] = f64ToF32Down(bb.min.y)
  n.maxY[lane] = f64ToF32Up(bb.max.y)
  n.minZ[lane] = f64ToF32Down(bb.min.z)
  n.maxZ[lane] = f64ToF32Up(bb.max.z)

func nextUpF32(f: float32): float32 =
  if f.isNaN or f == Inf.float32:
    return f
  if f == NegInf.float32:
    return F32Min
  if f == 0.0'f32:
    return cast[float32](1'u32)
  let bits = cast[uint32](f)
  if f > 0.0'f32:
    cast[float32](bits + 1)
  else:
    cast[float32](bits - 1)

func nextDownF32(f: float32): float32 =
  -nextUpF32(-f)

## Outward-round `v` toward -infinity in f32.
func f64ToF32Down*(v: float): float32 =
  let f = float32(v)
  if float(f) > v: nextDownF32(f) else: f

## Outward-round `v` toward +infinity in f32.
func f64ToF32Up*(v: float): float32 =
  let f = float32(v)
  if float(f) < v: nextUpF32(f) else: f

func coordsFitF32(v: Vec3): bool =
  abs(v.x) <= F32DistSafeLimit and abs(v.y) <= F32DistSafeLimit and
    abs(v.z) <= F32DistSafeLimit

func aabbFitsF32(bb: Aabb): bool =
  bb.isValid and coordsFitF32(bb.min) and coordsFitF32(bb.max)

func aabbDistSqF64(a, b: Aabb): float =
  let dx = fmax(fmax(a.min.x - b.max.x, b.min.x - a.max.x), 0.0)
  let dy = fmax(fmax(a.min.y - b.max.y, b.min.y - a.max.y), 0.0)
  let dz = fmax(fmax(a.min.z - b.max.z, b.min.z - a.max.z), 0.0)
  dx * dx + dy * dy + dz * dz

func rayAabbTminF64(origin, dir: Vec3, bb: Aabb, bestT, pad: float): Option[float] =
  var tmin = 0.0
  var tmax = bestT
  for (o, d, bmin, bmax) in [
    (origin.x, dir.x, bb.min.x, bb.max.x),
    (origin.y, dir.y, bb.min.y, bb.max.y),
    (origin.z, dir.z, bb.min.z, bb.max.z),
  ]:
    if abs(d) < 1e-15:
      if o < bmin - pad or o > bmax + pad:
        return none(float)
    else:
      let inv = 1.0 / d
      var t0 = (bmin - pad - o) * inv
      var t1 = (bmax + pad - o) * inv
      if t0 > t1:
        swap(t0, t1)
      tmin = fmax(tmin, t0)
      tmax = fmin(tmax, t1)
      if tmin > tmax:
        return none(float)
  if tmin <= bestT: some(tmin) else: none(float)

# ---------------------------------------------------------------------------
# Build
# ---------------------------------------------------------------------------

proc partition2way(
    indices: var seq[uint32],
    start, stop: int,
    centerKeyOf: CenterKeyOf,
): int =
  var cmin = vec3(Inf, Inf, Inf)
  var cmax = vec3(NegInf, NegInf, NegInf)
  for i in start..<stop:
    let c = centerKeyOf(int(indices[i]))
    cmin = cmin.min(c)
    cmax = cmax.max(c)
  let ext = cmax - cmin
  let axis =
    if ext.x >= ext.y and ext.x >= ext.z: 0
    elif ext.y >= ext.z: 1
    else: 2
  let mid = start + (stop - start) div 2
  # Rust uses select_nth_unstable_by (an unspecified partition order). A full
  # sort of the slice is deterministic and produces the same two-way split by
  # key; only the layout among equal keys may differ, which no query depends on.
  sort(indices.toOpenArray(start, stop - 1), proc(a, b: uint32): int =
    let ca = centerKeyOf(int(a))
    let cb = centerKeyOf(int(b))
    let (va, vb) =
      case axis
      of 0: (ca.x, cb.x)
      of 1: (ca.y, cb.y)
      else: (ca.z, cb.z)
    result = totalCmp(va, vb)
    if result == 0:
      result = cmp(a, b)
  )
  mid

proc rangeAabb(indices: seq[uint32], start, stop: int, aabbOf: AabbOf): Aabb =
  result = emptyAabb()
  for i in start..<stop:
    let tbb = aabbOf(int(indices[i]))
    result.min = result.min.min(tbb.min)
    result.max = result.max.max(tbb.max)

proc buildRec(
    nodes: var seq[BvhNode4],
    indices: var seq[uint32],
    start, stop: int,
    aabbOf: AabbOf,
    centerKeyOf: CenterKeyOf,
): (uint32, Aabb) =
  let nodeIdx = uint32(nodes.len)
  nodes.add emptyNode()

  let count = stop - start
  var ranges: seq[(int, int)] = @[]
  if count <= 4:
    for k in 0..<count:
      ranges.add((start + k, start + k + 1))
  else:
    let mid = partition2way(indices, start, stop, centerKeyOf)
    if mid - start >= 2:
      let lm = partition2way(indices, start, mid, centerKeyOf)
      ranges.add((start, lm))
      ranges.add((lm, mid))
    else:
      ranges.add((start, mid))
    if stop - mid >= 2:
      let rm = partition2way(indices, mid, stop, centerKeyOf)
      ranges.add((mid, rm))
      ranges.add((rm, stop))
    else:
      ranges.add((mid, stop))

  var node = emptyNode()
  var unionBb = emptyAabb()
  for lane, r in ranges:
    let (lo, hi) = r
    let length = hi - lo
    var childBb: Aabb
    if length <= MaxLeafSize:
      node.child[lane] = uint32(lo)
      node.count[lane] = uint32(length)
      childBb = rangeAabb(indices, lo, hi, aabbOf)
    else:
      let (cIdx, cBb) = buildRec(nodes, indices, lo, hi, aabbOf, centerKeyOf)
      node.child[lane] = cIdx
      node.count[lane] = 0
      childBb = cBb
    node.setBounds(lane, childBb)
    unionBb.min = unionBb.min.min(childBb.min)
    unionBb.max = unionBb.max.max(childBb.max)

  nodes[int(nodeIdx)] = node
  (nodeIdx, unionBb)

## Build a 4-wide BVH over `length` primitives.
proc build*(length: int, aabbOf: AabbOf, centerKeyOf: CenterKeyOf): Bvh4 =
  if length == 0:
    return Bvh4(nodes: @[], indices: @[], rootAabb: emptyAabb(), f32DistSafe: true)
  var indices: seq[uint32] = newSeq[uint32](length)
  for i in 0..<length:
    indices[i] = uint32(i)
  var nodes = newSeqOfCap[BvhNode4](length div 8 + 2)
  let (_, rootAabb) = buildRec(nodes, indices, 0, length, aabbOf, centerKeyOf)
  Bvh4(
    nodes: nodes,
    indices: indices,
    rootAabb: rootAabb,
    f32DistSafe: aabbFitsF32(rootAabb),
  )

func isEmpty*(b: Bvh4): bool =
  b.nodes.len == 0

## Override `rootAabb` (used by partial classification BVHs).
proc withRootAabb*(b: Bvh4, fullBounds: Aabb): Bvh4 =
  result = b
  if result.nodes.len > 0:
    result.f32DistSafe = result.f32DistSafe and aabbFitsF32(fullBounds)
    result.rootAabb = fullBounds

# ---------------------------------------------------------------------------
# Queries
# ---------------------------------------------------------------------------

## Visit every leaf slice whose parent lane AABB overlaps `query` padded by `eps`.
proc forEachAabbOverlap*(b: Bvh4, query: Aabb, eps: float, visitLeaf: LeafVisitor) =
  if b.nodes.len == 0 or not query.isValid or eps.isNaN:
    return
  let qmin = query.min - splat(eps)
  let qmax = query.max + splat(eps)
  if qmin.x > qmax.x or qmin.y > qmax.y or qmin.z > qmax.z:
    return
  let rb = b.rootAabb
  if rb.max.x < qmin.x or rb.min.x > qmax.x or
      rb.max.y < qmin.y or rb.min.y > qmax.y or
      rb.max.z < qmin.z or rb.min.z > qmax.z:
    return

  let qminX = f64ToF32Down(qmin.x)
  let qmaxX = f64ToF32Up(qmax.x)
  let qminY = f64ToF32Down(qmin.y)
  let qmaxY = f64ToF32Up(qmax.y)
  let qminZ = f64ToF32Down(qmin.z)
  let qmaxZ = f64ToF32Up(qmax.z)

  var stack: seq[uint32] = @[0'u32]
  while stack.len > 0:
    let ni = stack.pop()
    let node = b.nodes[int(ni)]
    for lane in 0..<4:
      let hit = node.maxX[lane] >= qminX and qmaxX >= node.minX[lane] and
        node.maxY[lane] >= qminY and qmaxY >= node.minY[lane] and
        node.maxZ[lane] >= qminZ and qmaxZ >= node.minZ[lane]
      if not hit:
        continue
      let c = node.child[lane]
      if c == EmptyChild:
        continue
      let cnt = node.count[lane]
      if cnt > 0:
        let s = int(c)
        visitLeaf(b.indices.toOpenArray(s, s + int(cnt) - 1))
      else:
        stack.add c

## Collect candidate primitive indices overlapping `query` padded by `eps`.
proc queryAabb*(b: Bvh4, query: Aabb, eps: float, outp: var seq[uint32]) =
  var acc: seq[uint32] = @[]
  b.forEachAabbOverlap(query, eps, proc(leaf: openArray[uint32]) =
    for x in leaf:
      acc.add x
  )
  outp = move(acc)

## Traverse all leaf slices hit by a positive-octant ray.
## `visitLeaf` returns true to continue or false to abort early.
proc traversePosRay*(
    b: Bvh4,
    pLo, pHi, invDir: Vec3,
    visitLeaf: proc(leaf: openArray[uint32]): bool {.closure.},
): bool =
  if b.nodes.len == 0:
    return true
  var stack: seq[uint32] = @[0'u32]
  if not b.f32DistSafe or not coordsFitF32(pLo) or not coordsFitF32(pHi):
    while stack.len > 0:
      let ni = stack.pop()
      let node = b.nodes[int(ni)]
      for lane in 0..<4:
        let c = node.child[lane]
        if c == EmptyChild:
          continue
        let cnt = node.count[lane]
        if cnt > 0:
          let s = int(c)
          if not visitLeaf(b.indices.toOpenArray(s, s + int(cnt) - 1)):
            return false
        else:
          stack.add c
    return true

  let pLoX = f64ToF32Up(pLo.x)
  let pLoY = f64ToF32Up(pLo.y)
  let pLoZ = f64ToF32Up(pLo.z)
  let pHiX = f64ToF32Down(pHi.x)
  let pHiY = f64ToF32Down(pHi.y)
  let pHiZ = f64ToF32Down(pHi.z)
  let invDxLo = f64ToF32Down(invDir.x * (1.0 - 2.0e-6))
  let invDyLo = f64ToF32Down(invDir.y * (1.0 - 2.0e-6))
  let invDzLo = f64ToF32Down(invDir.z * (1.0 - 2.0e-6))
  let invDxHi = f64ToF32Up(invDir.x * (1.0 + 2.0e-6))
  let invDyHi = f64ToF32Up(invDir.y * (1.0 + 2.0e-6))
  let invDzHi = f64ToF32Up(invDir.z * (1.0 + 2.0e-6))

  while stack.len > 0:
    let ni = stack.pop()
    let node = b.nodes[int(ni)]
    for lane in 0..<4:
      let tx0 = max(node.minX[lane] - pLoX, 0.0'f32) * invDxLo
      let ty0 = max(node.minY[lane] - pLoY, 0.0'f32) * invDyLo
      let tz0 = max(node.minZ[lane] - pLoZ, 0.0'f32) * invDzLo
      let tx1 = (node.maxX[lane] - pHiX) * invDxHi
      let ty1 = (node.maxY[lane] - pHiY) * invDyHi
      let tz1 = (node.maxZ[lane] - pHiZ) * invDzHi
      let tmin = max(max(tx0, ty0), tz0)
      let tmax = min(min(tx1, ty1), tz1)
      if not (tmax >= tmin):
        continue
      let c = node.child[lane]
      if c == EmptyChild:
        continue
      let cnt = node.count[lane]
      if cnt > 0:
        let s = int(c)
        if not visitLeaf(b.indices.toOpenArray(s, s + int(cnt) - 1)):
          return false
      else:
        stack.add c
  true

## Branch-and-bound closest-distance traversal, nearest child first.
proc traverseClosest*(
    b: Bvh4,
    query: Aabb,
    bestD2: var float,
    allowEqual: bool,
    visitLeaf: LeafBestVisitor,
): bool =
  if b.nodes.len == 0 or not query.isValid:
    return false
  let rootD2 = aabbDistSqF64(query, b.rootAabb)
  if (if allowEqual: rootD2 > bestD2 else: rootD2 >= bestD2):
    return false

  let useSimd = b.f32DistSafe and aabbFitsF32(query)
  let lbScale = 1.0'f32 - 8.0'f32 * F32Epsilon
  let qminX = f64ToF32Down(query.min.x)
  let qmaxX = f64ToF32Up(query.max.x)
  let qminY = f64ToF32Down(query.min.y)
  let qmaxY = f64ToF32Up(query.max.y)
  let qminZ = f64ToF32Down(query.min.z)
  let qmaxZ = f64ToF32Up(query.max.z)

  var stack: seq[(uint32, float)] = @[(0'u32, rootD2)]
  while stack.len > 0:
    let (ni, nodeD2) = stack.pop()
    if (if allowEqual: nodeD2 > bestD2 else: nodeD2 >= bestD2):
      continue
    let node = b.nodes[int(ni)]
    var d2Lanes: array[4, float]
    if useSimd:
      for lane in 0..<4:
        let dx = max(max(node.minX[lane] - qmaxX, qminX - node.maxX[lane]), 0.0'f32)
        let dy = max(max(node.minY[lane] - qmaxY, qminY - node.maxY[lane]), 0.0'f32)
        let dz = max(max(node.minZ[lane] - qmaxZ, qminZ - node.maxZ[lane]), 0.0'f32)
        let d2 = (dx * dx + dy * dy + dz * dz) * lbScale
        d2Lanes[lane] = float(d2)

    var internal: seq[(uint32, float)] = @[]
    for lane in 0..<4:
      let lb = d2Lanes[lane]
      let c = node.child[lane]
      if c == EmptyChild:
        continue
      if (if allowEqual: lb > bestD2 else: lb >= bestD2):
        continue
      let cnt = node.count[lane]
      if cnt > 0:
        let s = int(c)
        if visitLeaf(b.indices.toOpenArray(s, s + int(cnt) - 1), bestD2):
          return true
      else:
        internal.add((c, lb))

    # Push farthest internal children first so the closest child pops next.
    internal.sort(proc(a, b: (uint32, float)): int = totalCmp(b[1], a[1]))
    for (c, lb) in internal:
      if (if allowEqual: lb <= bestD2 else: lb < bestD2):
        stack.add((c, lb))
  false

func newRayAxisPrep(o, d, pad: float): RayAxisPrep =
  if abs(d) < 1e-15:
    RayAxisPrep(kind: rapPlanar, oLo: f64ToF32Down(o - pad), oHi: f64ToF32Up(o + pad))
  elif d > 0.0:
    let inv = 1.0 / d
    RayAxisPrep(
      kind: rapPos,
      oNear: f64ToF32Up(o + pad),
      oFar: f64ToF32Down(o - pad),
      invLo: f64ToF32Down(inv * (1.0 - 2.0e-6)),
      invHi: f64ToF32Up(inv * (1.0 + 2.0e-6)),
    )
  else:
    let negInv = 1.0 / (-d)
    RayAxisPrep(
      kind: rapNeg,
      oNear: f64ToF32Down(o - pad),
      oFar: f64ToF32Up(o + pad),
      invLo: f64ToF32Down(negInv * (1.0 - 2.0e-6)),
      invHi: f64ToF32Up(negInv * (1.0 + 2.0e-6)),
    )

## Nearest-hit ordered ray traversal for arbitrary normalized `dir`.
proc traverseRayOrdered*(
    b: Bvh4,
    origin, dir: Vec3,
    pad: float,
    bestT: var float,
    visitLeaf: LeafRayVisitor,
) =
  if b.nodes.len == 0:
    return
  let rootTmin = rayAabbTminF64(origin, dir, b.rootAabb, bestT, pad)
  if rootTmin.isNone:
    return

  let useSimd = b.f32DistSafe and coordsFitF32(origin) and pad.isFinite and
    abs(pad) <= F32DistSafeLimit
  let axes = [
    newRayAxisPrep(origin.x, dir.x, pad),
    newRayAxisPrep(origin.y, dir.y, pad),
    newRayAxisPrep(origin.z, dir.z, pad),
  ]

  var stack: seq[(uint32, float)] = @[(0'u32, rootTmin.get)]
  while stack.len > 0:
    let (ni, nodeTmin) = stack.pop()
    if nodeTmin > bestT:
      continue
    let node = b.nodes[int(ni)]
    if not useSimd:
      for lane in 0..<4:
        let c = node.child[lane]
        if c == EmptyChild:
          continue
        let cnt = node.count[lane]
        if cnt > 0:
          let s = int(c)
          visitLeaf(b.indices.toOpenArray(s, s + int(cnt) - 1), bestT)
        else:
          stack.add((c, 0.0))
      continue

    let bestF32 = if bestT >= float(F32Max): Inf.float32 else: f64ToF32Up(bestT)
    var tminLanes: array[4, float32] = [0.0'f32, 0.0'f32, 0.0'f32, 0.0'f32]
    var tmaxLanes: array[4, float32] = [bestF32, bestF32, bestF32, bestF32]
    var okLanes: array[4, bool] = [true, true, true, true]

    for ai in 0..<3:
      let prep = axes[ai]
      let minArr = [node.minX, node.minY, node.minZ][ai]
      let maxArr = [node.maxX, node.maxY, node.maxZ][ai]
      for lane in 0..<4:
        let bmin = minArr[lane]
        let bmax = maxArr[lane]
        case prep.kind
        of rapPlanar:
          okLanes[lane] = okLanes[lane] and bmax >= prep.oLo and prep.oHi >= bmin
        of rapPos:
          let t0 = max(bmin - prep.oNear, 0.0'f32) * prep.invLo
          let t1 = (bmax - prep.oFar) * prep.invHi
          tminLanes[lane] = max(tminLanes[lane], t0)
          tmaxLanes[lane] = min(tmaxLanes[lane], t1)
        of rapNeg:
          let t0 = max(prep.oNear - bmax, 0.0'f32) * prep.invLo
          let t1 = (prep.oFar - bmin) * prep.invHi
          tminLanes[lane] = max(tminLanes[lane], t0)
          tmaxLanes[lane] = min(tmaxLanes[lane], t1)

    var internal: seq[(uint32, float)] = @[]
    for lane in 0..<4:
      if not (okLanes[lane] and tmaxLanes[lane] >= tminLanes[lane] and bestF32 >= tminLanes[lane]):
        continue
      let c = node.child[lane]
      if c == EmptyChild:
        continue
      let lb = float(tminLanes[lane])
      if lb > bestT:
        continue
      let cnt = node.count[lane]
      if cnt > 0:
        let s = int(c)
        visitLeaf(b.indices.toOpenArray(s, s + int(cnt) - 1), bestT)
      else:
        internal.add((c, lb))
    internal.sort(proc(a, b: (uint32, float)): int = totalCmp(b[1], a[1]))
    for (c, lb) in internal:
      if lb <= bestT:
        stack.add((c, lb))
