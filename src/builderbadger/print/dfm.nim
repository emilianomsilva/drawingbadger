## Pure-Nim Design for Manufacturing (DFM) audit covering 9 physical
## printability checks with per-face severity classification (`FaceSeverity`).
##
## Port of `drawingbadger-print/src/dfm.rs`. Message text, thresholds and ordering
## match the Rust reference; float rendering in messages uses fixed-precision
## formatting identical to Rust's `{:.2}` / `{:.3}` forms.

import std/[algorithm, deques, json, math, options, sets, strutils, tables]

import ../core/[invariants, mesh, spatial, vecmath]
import ./[bvh, profiles, units]

type
  FaceSeverity* = enum
    fsOk = 0, fsBedContact = 1, fsBridge = 2, fsWarning = 3, fsCritical = 4

  DfmCheckStatus* = enum
    dcsPass, dcsWarn, dcsFail, dcsSkipped

  DfmOptions* = object
    layerHeightMm*: Option[float]
    nozzleMm*: Option[float]
    overhangDeg*: Option[float]
    minWallMm*: Option[float]
    minClearanceMm*: Option[float]
    maxBridgeMm*: Option[float]
    infillRatio*: float
    wallLoops*: int
    skipWallThickness*: bool
    plateCenterXy*: bool
    sliceStepMm*: Option[float]

  DfmIssue* = object
    check*: string
    severity*: FaceSeverity
    message*: string
    count*: int
    affectedFaces*: seq[int]
    locationMm*: Option[array[3, float]]
    measuredValue*: Option[float]
    thresholdValue*: Option[float]

  PrintStats* = object
    volumeMm3*: float
    volumeCm3*: float
    surfaceAreaMm2*: float
    bboxMinMm*: array[3, float]
    bboxMaxMm*: array[3, float]
    sizeMm*: array[3, float]
    comMm*: array[3, float]
    bedContactAreaMm2*: float
    heightToWidthRatio*: float
    overhangFaceCount*: int
    overhangAreaMm2*: float
    bridgeFaceCount*: int
    unsupportedCeilingCount*: int
    thinWallFaceCount*: int
    minWallMeasuredMm*: Option[float]
    floatingIslandCount*: int
    amsSwapCount*: int
    uniqueMaterials*: int
    partMassG*: float
    purgeMassG*: float
    totalMassG*: float
    printTimeMin*: float
    swapTimeMin*: float
    totalTimeMin*: float
    minPartClearanceMm*: Option[float]

  DfmReport* = object
    printable*: bool
    printerId*: string
    materialId*: string
    checks*: Table[string, DfmCheckStatus]
    issues*: seq[DfmIssue]
    stats*: PrintStats
    faceSeverities*: seq[FaceSeverity]

  CompactDfmIssue* = object
    check*: string
    severity*: FaceSeverity
    message*: string
    count*: int
    locationMm*: Option[array[3, float]]
    measuredValue*: Option[float]
    thresholdValue*: Option[float]

  CompactDfmReport* = object
    printable*: bool
    printerId*: string
    materialId*: string
    checks*: Table[string, DfmCheckStatus]
    issues*: seq[CompactDfmIssue]
    stats*: PrintStats

  SummaryDfmReport* = object
    printable*: bool
    printerId*: string
    materialId*: string
    checks*: Table[string, DfmCheckStatus]
    issueCount*: int
    failCount*: int
    warnCount*: int
    sizeMm*: array[3, float]
    volumeCm3*: float
    totalMassG*: float
    totalTimeMin*: float

func defaultDfmOptions*(): DfmOptions =
  DfmOptions(
    layerHeightMm: none(float), nozzleMm: none(float),
    overhangDeg: none(float), minWallMm: none(float),
    minClearanceMm: none(float), maxBridgeMm: none(float),
    infillRatio: 0.15, wallLoops: 2, skipWallThickness: false,
    plateCenterXy: true, sliceStepMm: none(float))

func defaultPrintStats*(): PrintStats =
  PrintStats()

func severityName*(s: FaceSeverity): string =
  ## serde variant name (no rename) and Rust `{:?}` debug name.
  case s
  of fsOk: "Ok"
  of fsBedContact: "BedContact"
  of fsBridge: "Bridge"
  of fsWarning: "Warning"
  of fsCritical: "Critical"

func checkStatusName*(s: DfmCheckStatus): string =
  ## serde snake_case rename.
  case s
  of dcsPass: "pass"
  of dcsWarn: "warn"
  of dcsFail: "fail"
  of dcsSkipped: "skipped"

proc bump(sevs: var seq[FaceSeverity], fi: int, cand: FaceSeverity) =
  if fi >= 0 and fi < sevs.len and cand.ord > sevs[fi].ord:
    sevs[fi] = cand

func finiteOrZero(v: float): float =
  if v.isFinite: v else: 0.0

func fmt2(v: float): string = formatFloat(v, ffDecimal, 2)
func fmt3(v: float): string = formatFloat(v, ffDecimal, 3)
func fmt1(v: float): string = formatFloat(v, ffDecimal, 1)
func fmt4(v: float): string = formatFloat(v, ffDecimal, 4)

func jsonNum(x: float): JsonNode =
  if x != x or x == Inf or x == NegInf: newJNull() else: %x

func optFloatJson(v: Option[float]): JsonNode =
  if v.isSome: jsonNum(v.get) else: newJNull()

func optArr3Json(v: Option[array[3, float]]): JsonNode =
  if v.isSome:
    %*[jsonNum(v.get[0]), jsonNum(v.get[1]), jsonNum(v.get[2])]
  else:
    newJNull()

func arr3Json(a: array[3, float]): JsonNode =
  %*[jsonNum(a[0]), jsonNum(a[1]), jsonNum(a[2])]

func checksJson(checks: Table[string, DfmCheckStatus]): JsonNode =
  result = newJObject()
  var keys: seq[string] = @[]
  for k in checks.keys:
    keys.add(k)
  keys.sort()
  for k in keys:
    result[k] = %checks[k].checkStatusName

proc toJson*(s: PrintStats): JsonNode =
  %*{
    "volume_mm3": jsonNum(s.volumeMm3),
    "volume_cm3": jsonNum(s.volumeCm3),
    "surface_area_mm2": jsonNum(s.surfaceAreaMm2),
    "bbox_min_mm": arr3Json(s.bboxMinMm),
    "bbox_max_mm": arr3Json(s.bboxMaxMm),
    "size_mm": arr3Json(s.sizeMm),
    "com_mm": arr3Json(s.comMm),
    "bed_contact_area_mm2": jsonNum(s.bedContactAreaMm2),
    "height_to_width_ratio": jsonNum(s.heightToWidthRatio),
    "overhang_face_count": s.overhangFaceCount,
    "overhang_area_mm2": jsonNum(s.overhangAreaMm2),
    "bridge_face_count": s.bridgeFaceCount,
    "unsupported_ceiling_count": s.unsupportedCeilingCount,
    "thin_wall_face_count": s.thinWallFaceCount,
    "min_wall_measured_mm": optFloatJson(s.minWallMeasuredMm),
    "floating_island_count": s.floatingIslandCount,
    "ams_swap_count": s.amsSwapCount,
    "unique_materials": s.uniqueMaterials,
    "part_mass_g": jsonNum(s.partMassG),
    "purge_mass_g": jsonNum(s.purgeMassG),
    "total_mass_g": jsonNum(s.totalMassG),
    "print_time_min": jsonNum(s.printTimeMin),
    "swap_time_min": jsonNum(s.swapTimeMin),
    "total_time_min": jsonNum(s.totalTimeMin),
    "min_part_clearance_mm": optFloatJson(s.minPartClearanceMm),
  }

proc toJson*(iss: DfmIssue): JsonNode =
  var affected = newJArray()
  for fi in iss.affectedFaces:
    affected.add(%fi)
  %*{
    "check": iss.check,
    "severity": iss.severity.severityName,
    "message": iss.message,
    "count": iss.count,
    "affected_faces": affected,
    "location_mm": optArr3Json(iss.locationMm),
    "measured_value": optFloatJson(iss.measuredValue),
    "threshold_value": optFloatJson(iss.thresholdValue),
  }

proc toJson*(iss: CompactDfmIssue): JsonNode =
  %*{
    "check": iss.check,
    "severity": iss.severity.severityName,
    "message": iss.message,
    "count": iss.count,
    "location_mm": optArr3Json(iss.locationMm),
    "measured_value": optFloatJson(iss.measuredValue),
    "threshold_value": optFloatJson(iss.thresholdValue),
  }

proc compactIssue*(iss: DfmIssue): CompactDfmIssue =
  CompactDfmIssue(
    check: iss.check, severity: iss.severity, message: iss.message,
    count: iss.count, locationMm: iss.locationMm,
    measuredValue: iss.measuredValue, thresholdValue: iss.thresholdValue)

proc toJson*(r: DfmReport): JsonNode =
  var issues = newJArray()
  for iss in r.issues:
    issues.add(toJson(iss))
  var sevs = newJArray()
  for s in r.faceSeverities:
    sevs.add(%s.severityName)
  %*{
    "printable": r.printable,
    "printer_id": r.printerId,
    "material_id": r.materialId,
    "checks": checksJson(r.checks),
    "issues": issues,
    "stats": toJson(r.stats),
    "face_severities": sevs,
  }

proc compactReport*(rep: DfmReport): CompactDfmReport =
  var issues: seq[CompactDfmIssue] = @[]
  for iss in rep.issues:
    issues.add(compactIssue(iss))
  CompactDfmReport(
    printable: rep.printable, printerId: rep.printerId,
    materialId: rep.materialId, checks: rep.checks,
    issues: issues, stats: rep.stats)

proc toJson*(r: CompactDfmReport): JsonNode =
  var issues = newJArray()
  for iss in r.issues:
    issues.add(toJson(iss))
  %*{
    "printable": r.printable,
    "printer_id": r.printerId,
    "material_id": r.materialId,
    "checks": checksJson(r.checks),
    "issues": issues,
    "stats": toJson(r.stats),
  }

proc summaryReport*(rep: DfmReport): SummaryDfmReport =
  var failCount = 0
  var warnCount = 0
  for iss in rep.issues:
    if iss.severity == fsCritical:
      inc failCount
    elif iss.severity == fsWarning:
      inc warnCount
  SummaryDfmReport(
    printable: rep.printable, printerId: rep.printerId,
    materialId: rep.materialId, checks: rep.checks,
    issueCount: rep.issues.len, failCount: failCount, warnCount: warnCount,
    sizeMm: rep.stats.sizeMm, volumeCm3: rep.stats.volumeCm3,
    totalMassG: rep.stats.totalMassG, totalTimeMin: rep.stats.totalTimeMin)

proc toJson*(r: SummaryDfmReport): JsonNode =
  %*{
    "printable": r.printable,
    "printer_id": r.printerId,
    "material_id": r.materialId,
    "checks": checksJson(r.checks),
    "issue_count": r.issueCount,
    "fail_count": r.failCount,
    "warn_count": r.warnCount,
    "size_mm": arr3Json(r.sizeMm),
    "volume_cm3": jsonNum(r.volumeCm3),
    "total_mass_g": jsonNum(r.totalMassG),
    "total_time_min": jsonNum(r.totalTimeMin),
  }

# ---------------------------------------------------------------------------
# 2D helpers (convex hull, caliper width, distances)
# ---------------------------------------------------------------------------

type
  Pt2 = tuple[x, y: float]

func cross2(o: Pt2, a: Pt2, b: Pt2): float =
  (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)

proc convexHull2d(ptsIn: seq[Pt2]): seq[Pt2] =
  if ptsIn.len == 0:
    return @[]
  var sorted: seq[Pt2] = @[]
  for p in ptsIn:
    if p.x.isFinite and p.y.isFinite:
      sorted.add(p)
  sorted.sort(proc(a, b: Pt2): int =
    result = totalCmp(a.x, b.x)
    if result == 0:
      result = totalCmp(a.y, b.y))
  var deduped: seq[Pt2] = @[]
  for p in sorted:
    if deduped.len == 0 or
        abs(p.x - deduped[^1].x) >= 1e-9 or abs(p.y - deduped[^1].y) >= 1e-9:
      deduped.add(p)
  if deduped.len <= 2:
    return deduped
  var lower: seq[Pt2] = @[]
  for p in deduped:
    while lower.len >= 2 and
        cross2(lower[lower.len - 2], lower[lower.len - 1], p) <= 0.0:
      discard lower.pop()
    lower.add(p)
  var upper: seq[Pt2] = @[]
  for i in countdown(deduped.len - 1, 0):
    let p = deduped[i]
    while upper.len >= 2 and
        cross2(upper[upper.len - 2], upper[upper.len - 1], p) <= 0.0:
      discard upper.pop()
    upper.add(p)
  discard lower.pop()
  discard upper.pop()
  lower.add(upper)
  lower

func hullArea2d(hull: seq[Pt2]): float =
  if hull.len < 3:
    return 0.0
  var a = 0.0
  for i in 0..<hull.len:
    let p = hull[i]
    let q = hull[(i + 1) mod hull.len]
    a += p.x * q.y - q.x * p.y
  0.5 * abs(a)

func minHullCaliperWidth(hull: seq[Pt2]): float =
  if hull.len < 3:
    return 0.0
  var minW = Inf
  for i in 0..<hull.len:
    let a = hull[i]
    let b = hull[(i + 1) mod hull.len]
    let ex = b.x - a.x
    let ey = b.y - a.y
    let elen = sqrt(ex * ex + ey * ey)
    if elen < 1e-12:
      continue
    let nx = -ey / elen
    let ny = ex / elen
    var maxProj = 0.0
    for p in hull:
      let proj = abs((p.x - a.x) * nx + (p.y - a.y) * ny)
      if proj > maxProj:
        maxProj = proj
    if maxProj < minW:
      minW = maxProj
  if minW.isFinite: minW else: 0.0

func pointInConvexHull2d(q: Pt2, hull: seq[Pt2], tol: float): bool =
  if hull.len < 3:
    return false
  for i in 0..<hull.len:
    let a = hull[i]
    let b = hull[(i + 1) mod hull.len]
    let ex = b.x - a.x
    let ey = b.y - a.y
    let elen = sqrt(ex * ex + ey * ey)
    if elen < 1e-12:
      continue
    let dist = ((b.x - a.x) * (q.y - a.y) - (b.y - a.y) * (q.x - a.x)) / elen
    if dist < -tol:
      return false
  true

func distPtSeg2d(p: Pt2, a: Pt2, b: Pt2): float =
  let vx = b.x - a.x
  let vy = b.y - a.y
  let l2 = vx * vx + vy * vy
  if l2 < 1e-12:
    return sqrt((p.x - a.x) * (p.x - a.x) + (p.y - a.y) * (p.y - a.y))
  let t = clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / l2, 0.0, 1.0)
  let qx = a.x + t * vx
  let qy = a.y + t * vy
  sqrt((p.x - qx) * (p.x - qx) + (p.y - qy) * (p.y - qy))

func isNearlyCollinear2d(pts: seq[Pt2], tol: float): bool =
  if pts.len <= 2:
    return true
  let a = pts[0]
  var b = pts[pts.len - 1]
  var maxD2 = (b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y)
  for p in pts:
    let d2 = (p.x - a.x) * (p.x - a.x) + (p.y - a.y) * (p.y - a.y)
    if d2 > maxD2:
      maxD2 = d2
      b = p
  let len = sqrt(maxD2)
  if len < 1e-6:
    return true
  for p in pts:
    let dist = abs((b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x)) / len
    if dist > tol:
      return false
  true

func minDistToPoints2d(p: Pt2, pts: seq[Pt2]): float =
  var best = Inf
  for q in pts:
    let d = sqrt((p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y))
    if d < best:
      best = d
  if best.isFinite: best else: 0.0

func minPtToPolyline2d(p: Pt2, poly: seq[Pt2]): float =
  if poly.len == 0:
    return Inf
  if poly.len == 1:
    return sqrt((p.x - poly[0].x) * (p.x - poly[0].x) +
      (p.y - poly[0].y) * (p.y - poly[0].y))
  var best = Inf
  for i in 0..<(poly.len - 1):
    let d = distPtSeg2d(p, poly[i], poly[i + 1])
    if d < best:
      best = d
  best

func chainGap2d(a: seq[Pt2], b: seq[Pt2]): float =
  if a.len == 0 or b.len == 0:
    return Inf
  var minD = Inf
  for p in a:
    minD = fmin(minD, minPtToPolyline2d(p, b))
  for p in b:
    minD = fmin(minD, minPtToPolyline2d(p, a))
  minD

# Exact nearest-distance index over support-chain segments. Queries
# return the same value as scanning every segment with distPtSeg2d
# (sqrt of the minimum squared distance, same arithmetic); BVH subtree
# pruning uses bbox lower bounds with a margin far above rounding
# error, so a pruned segment can never hold the true minimum.
type
  SupportSeg = object
    ax, ay, bx, by: float
    minX, minY, maxX, maxY: float
    cx, cy: float

  SegBvhNode = object
    lo, hi: int
    minX, minY, maxX, maxY: float
    left, right: int

func makeSupportSeg(a: Pt2, b: Pt2): SupportSeg =
  SupportSeg(
    ax: a.x, ay: a.y, bx: b.x, by: b.y,
    minX: fmin(a.x, b.x), minY: fmin(a.y, b.y),
    maxX: fmax(a.x, b.x), maxY: fmax(a.y, b.y),
    cx: 0.5 * (a.x + b.x), cy: 0.5 * (a.y + b.y))

func supportSegDistSq(qx: float, qy: float, s: SupportSeg): float =
  let vx = s.bx - s.ax
  let vy = s.by - s.ay
  let l2 = vx * vx + vy * vy
  if l2 < 1e-12:
    let dx = qx - s.ax
    let dy = qy - s.ay
    return dx * dx + dy * dy
  let t = clamp(((qx - s.ax) * vx + (qy - s.ay) * vy) / l2, 0.0, 1.0)
  let ex = qx - (s.ax + t * vx)
  let ey = qy - (s.ay + t * vy)
  ex * ex + ey * ey

proc buildSegBvhRange(
    segs: seq[SupportSeg], order: var seq[int],
    nodes: var seq[SegBvhNode], lo: int, hi: int,
): int =
  let idx = nodes.len
  nodes.add(SegBvhNode(lo: lo, hi: hi, left: -1, right: -1))
  var minX = Inf
  var minY = Inf
  var maxX = NegInf
  var maxY = NegInf
  var cMinX = Inf
  var cMinY = Inf
  var cMaxX = NegInf
  var cMaxY = NegInf
  for oi in lo..<hi:
    let s = segs[order[oi]]
    minX = fmin(minX, s.minX)
    minY = fmin(minY, s.minY)
    maxX = fmax(maxX, s.maxX)
    maxY = fmax(maxY, s.maxY)
    cMinX = fmin(cMinX, s.cx)
    cMinY = fmin(cMinY, s.cy)
    cMaxX = fmax(cMaxX, s.cx)
    cMaxY = fmax(cMaxY, s.cy)
  nodes[idx].minX = minX
  nodes[idx].minY = minY
  nodes[idx].maxX = maxX
  nodes[idx].maxY = maxY
  if hi - lo <= 4:
    return idx
  var tmp: seq[int] = @[]
  for oi in lo..<hi:
    tmp.add(order[oi])
  if cMaxX - cMinX >= cMaxY - cMinY:
    tmp.sort(proc(a: int, b: int): int = totalCmp(segs[a].cx, segs[b].cx))
  else:
    tmp.sort(proc(a: int, b: int): int = totalCmp(segs[a].cy, segs[b].cy))
  for k, v in tmp:
    order[lo + k] = v
  let mid = lo + (hi - lo) div 2
  let leftChild = buildSegBvhRange(segs, order, nodes, lo, mid)
  let rightChild = buildSegBvhRange(segs, order, nodes, mid, hi)
  nodes[idx].left = leftChild
  nodes[idx].right = rightChild
  idx

proc buildSegBvh(
    segs: seq[SupportSeg]
): (seq[int], seq[SegBvhNode]) =
  var order = newSeq[int](segs.len)
  for i in 0..<segs.len:
    order[i] = i
  var nodes: seq[SegBvhNode] = @[]
  if segs.len > 0:
    discard buildSegBvhRange(segs, order, nodes, 0, segs.len)
  (order, nodes)

proc segBvhNearestDist(
    q: Pt2, segs: seq[SupportSeg], order: seq[int],
    nodes: seq[SegBvhNode],
): float =
  if nodes.len == 0:
    return Inf
  # Best-first traversal: pop the node with the smallest bbox lower
  # bound; stop when it exceeds the incumbent (every queued node then
  # exceeds it too, so no pruned segment can hold the true minimum).
  var best2 = Inf
  var heap: seq[(float, int)] = @[(0.0, 0)]
  proc heapPush(lb2: float, idx: int) =
    heap.add((lb2, idx))
    var i = heap.len - 1
    while i > 0:
      let parent = (i - 1) div 2
      if heap[parent][0] <= heap[i][0]:
        break
      swap(heap[parent], heap[i])
      i = parent
  proc heapPop(): (float, int) =
    result = heap[0]
    let last = heap.pop()
    if heap.len > 0:
      heap[0] = last
      var i = 0
      while true:
        let leftChild = 2 * i + 1
        let rightChild = leftChild + 1
        var smallest = i
        if leftChild < heap.len and heap[leftChild][0] < heap[smallest][0]:
          smallest = leftChild
        if rightChild < heap.len and
            heap[rightChild][0] < heap[smallest][0]:
          smallest = rightChild
        if smallest == i:
          break
        swap(heap[i], heap[smallest])
        i = smallest
  proc nodeLb2(node: SegBvhNode): float =
    let dx = fmax(fmax(node.minX - q.x, q.x - node.maxX), 0.0)
    let dy = fmax(fmax(node.minY - q.y, q.y - node.maxY), 0.0)
    dx * dx + dy * dy
  while heap.len > 0:
    let (lb2, ni) = heapPop()
    if lb2 > best2 + 1e-9 * (best2 + 1.0):
      break
    let node = nodes[ni]
    if node.left < 0:
      for oi in node.lo..<node.hi:
        let d2 = supportSegDistSq(q.x, q.y, segs[order[oi]])
        if d2 < best2:
          best2 = d2
    else:
      heapPush(nodeLb2(nodes[node.left]), node.left)
      heapPush(nodeLb2(nodes[node.right]), node.right)
  sqrt(best2)

func distPtSeg3d(p: Vec3, a: Vec3, b: Vec3): float =
  let ab = b - a
  let l2 = ab.lenSq
  if l2 < 1e-12:
    return (p - a).len
  let t = clamp((p - a).dot(ab) / l2, 0.0, 1.0)
  (p - (a + ab * t)).len

func triOverlapsAabb(v0: Vec3, v1: Vec3, v2: Vec3, bb: Aabb): bool =
  let c = (bb.min + bb.max) * 0.5
  let h = (bb.max - bb.min) * 0.5
  let p0 = v0 - c
  let p1 = v1 - c
  let p2 = v2 - c
  if fmin(fmin(p0.x, p1.x), p2.x) > h.x or
      fmax(fmax(p0.x, p1.x), p2.x) < -h.x:
    return false
  if fmin(fmin(p0.y, p1.y), p2.y) > h.y or
      fmax(fmax(p0.y, p1.y), p2.y) < -h.y:
    return false
  if fmin(fmin(p0.z, p1.z), p2.z) > h.z or
      fmax(fmax(p0.z, p1.z), p2.z) < -h.z:
    return false
  let edges = [p1 - p0, p2 - p1, p0 - p2]
  for e in edges:
    let a0 = -p0.y * e.z + p0.z * e.y
    let a1 = -p1.y * e.z + p1.z * e.y
    let a2 = -p2.y * e.z + p2.z * e.y
    let rx = h.y * abs(e.z) + h.z * abs(e.y)
    if fmin(fmin(a0, a1), a2) > rx or fmax(fmax(a0, a1), a2) < -rx:
      return false
    let b0 = p0.x * e.z - p0.z * e.x
    let b1 = p1.x * e.z - p1.z * e.x
    let b2 = p2.x * e.z - p2.z * e.x
    let ry = h.x * abs(e.z) + h.z * abs(e.x)
    if fmin(fmin(b0, b1), b2) > ry or fmax(fmax(b0, b1), b2) < -ry:
      return false
    let c0 = -p0.x * e.y + p0.y * e.x
    let c1 = -p1.x * e.y + p1.y * e.x
    let c2 = -p2.x * e.y + p2.y * e.x
    let rz = h.x * abs(e.y) + h.y * abs(e.x)
    if fmin(fmin(c0, c1), c2) > rz or fmax(fmax(c0, c1), c2) < -rz:
      return false
  let n = edges[0].cross(edges[1])
  let rn = h.x * abs(n.x) + h.y * abs(n.y) + h.z * abs(n.z)
  abs(n.dot(p0)) <= rn

proc computeVolumetricCom(mesh: PolyMesh, inv: MeshInvariants): Vec3 =
  let pRef = vec3(0.5 * (inv.bboxMin[0] + inv.bboxMax[0]),
    0.5 * (inv.bboxMin[1] + inv.bboxMax[1]),
    0.5 * (inv.bboxMin[2] + inv.bboxMax[2]))
  var vol6Sum = 0.0
  var comAcc = Vec3Zero
  for fi in 0..<mesh.faces.len:
    for tri in mesh.triangulateFace(fi):
      let ia = tri[0]
      let ib = tri[1]
      let ic = tri[2]
      if ia >= mesh.verts.len or ib >= mesh.verts.len or
          ic >= mesh.verts.len:
        continue
      let a = mesh.verts[ia] - pRef
      let b = mesh.verts[ib] - pRef
      let c = mesh.verts[ic] - pRef
      let v6 = a.dot(b.cross(c))
      if v6.isFinite:
        vol6Sum += v6
        comAcc = comAcc + (a + b + c) * v6
  if abs(vol6Sum) > 1e-12 and comAcc.isFinite:
    pRef + comAcc / (4.0 * vol6Sum)
  else:
    pRef

type
  PartBedEval = object
    isBedFace: seq[bool]
    bedArea: float
    com: Vec3
    hToW: float
    comInside: bool
    zMin: float
    bedTol: float

proc evaluatePartBedAdhesion(
    mesh: PolyMesh, inv: MeshInvariants, layerH: float,
    faceNormals: seq[Vec3], faceAreas: seq[float],
    faceZBounds: seq[(float, float)],
): PartBedEval =
  let nFaces = mesh.faces.len
  let zMin = inv.bboxMin[2]
  let sz = inv.size[2]
  let bedTol = fmax(layerH * 0.5, 0.05)
  var isBedFace = newSeq[bool](nFaces)
  var bedArea = 0.0
  var bedPts2d: seq[Pt2] = @[]
  for fi in 0..<nFaces:
    if faceNormals[fi].z < -0.95 and faceZBounds[fi][1] <= zMin + bedTol:
      isBedFace[fi] = true
      bedArea += faceAreas[fi]
      for vi in mesh.faces[fi].verts:
        if vi < mesh.verts.len:
          let p = mesh.verts[vi]
          bedPts2d.add((p.x, p.y))
  if bedPts2d.len == 0:
    for v in mesh.verts:
      if v.z <= zMin + bedTol:
        bedPts2d.add((v.x, v.y))
  let com = computeVolumetricCom(mesh, inv)
  let hull = convexHull2d(bedPts2d)
  let minHullWidth =
    if hull.len >= 3:
      minHullCaliperWidth(hull)
    elif hull.len == 2:
      sqrt((hull[1].x - hull[0].x) * (hull[1].x - hull[0].x) +
        (hull[1].y - hull[0].y) * (hull[1].y - hull[0].y))
    else:
      0.0
  let hToW =
    if minHullWidth > 1e-6:
      sz / minHullWidth
    elif sz > 1e-6:
      9999.0
    else:
      0.0
  let comInside = hull.len >= 3 and hullArea2d(hull) > 1e-6 and
    pointInConvexHull2d((com.x, com.y), hull, 1e-3)
  PartBedEval(
    isBedFace: isBedFace, bedArea: bedArea, com: com, hToW: hToW,
    comInside: comInside, zMin: zMin, bedTol: bedTol)

func localDsuFind(parent: var seq[int], x0: int): int =
  var x = x0
  while parent[x] != x:
    let gp = parent[parent[x]]
    parent[x] = gp
    x = gp
  x

proc localDsuUnion(parent: var seq[int], a: int, b: int) =
  let ra = localDsuFind(parent, a)
  let rb = localDsuFind(parent, b)
  if ra != rb:
    parent[rb] = ra

proc buildEdgeChains(
    edges: seq[(int, int)]
): seq[(seq[int], bool)] =
  if edges.len == 0:
    return @[]
  var adj: Table[int, seq[(int, int)]]
  for ei, e in edges:
    adj.mgetOrPut(e[0], @[]).add((e[1], ei))
    adj.mgetOrPut(e[1], @[]).add((e[0], ei))
  var used = newSeq[bool](edges.len)
  var chains: seq[(seq[int], bool)] = @[]
  var starts: seq[int] = @[]
  for v, nbrs in adj.pairs:
    if nbrs.len == 1:
      starts.add(v)
  starts.sort()
  for s in starts:
    var chainVerts: seq[int] = @[s]
    var cur = s
    while true:
      var nxt: Option[int] = none(int)
      if adj.hasKey(cur):
        for (nb, ei) in adj[cur]:
          if not used[ei]:
            used[ei] = true
            nxt = some(nb)
            break
      if nxt.isSome:
        chainVerts.add(nxt.get)
        cur = nxt.get
      else:
        break
    if chainVerts.len >= 2:
      let isClosed = chainVerts[0] == chainVerts[^1] and
        chainVerts.len >= 4
      chains.add((chainVerts, isClosed))
  var allVerts: seq[int] = @[]
  for v in adj.keys:
    allVerts.add(v)
  allVerts.sort()
  for s in allVerts:
    var hasUnused = false
    if adj.hasKey(s):
      for (_, ei) in adj[s]:
        if not used[ei]:
          hasUnused = true
          break
    if not hasUnused:
      continue
    var chainVerts: seq[int] = @[s]
    var cur = s
    while true:
      var nxt: Option[int] = none(int)
      if adj.hasKey(cur):
        for (nb, ei) in adj[cur]:
          if not used[ei]:
            used[ei] = true
            nxt = some(nb)
            break
      if nxt.isSome:
        chainVerts.add(nxt.get)
        cur = nxt.get
        if cur == s:
          break
      else:
        break
    if chainVerts.len >= 2:
      let isClosed = chainVerts[0] == chainVerts[^1] and
        chainVerts.len >= 4
      chains.add((chainVerts, isClosed))
  chains

proc edgeIsDownwardSupportedByFace(
    mesh: PolyMesh, adjF: int, adjNormal: Vec3, u: int, v: int,
    zC: float, layerH: float,
): bool =
  let fv = mesh.faces[adjF].verts
  var hasBelow = false
  for vi in fv:
    if vi < mesh.verts.len and mesh.verts[vi].z < zC - 0.5 * layerH:
      hasBelow = true
      break
  if not hasBelow:
    return false
  if not adjNormal.isFinite or adjNormal.lenSq < 0.5 or fv.len < 3:
    return false
  var edgeAB: Option[(int, int)] = none((int, int))
  for i in 0..<fv.len:
    let a = fv[i]
    let b = fv[(i + 1) mod fv.len]
    if (a == u and b == v) or (a == v and b == u):
      edgeAB = some((a, b))
      break
  if edgeAB.isNone:
    return false
  let (a, b) = edgeAB.get
  if a >= mesh.verts.len or b >= mesh.verts.len:
    return false
  let eAdj = mesh.verts[b] - mesh.verts[a]
  if eAdj.lenSq < 1e-12:
    return false
  let inwardAdj = adjNormal.cross(eAdj).normalized
  if not inwardAdj.isFinite or inwardAdj.z >= -0.1:
    return false
  let m = (mesh.verts[a] + mesh.verts[b]) * 0.5
  let step = fmin(0.5 * layerH / (-inwardAdj.z), 2.0 * layerH)
  let q = m + inwardAdj * step
  let tol = 0.05 * step + 1e-3
  let tolSq = tol * tol
  for tri in mesh.triangulateFace(adjF):
    let ia = tri[0]
    let ib = tri[1]
    let ic = tri[2]
    if ia < mesh.verts.len and ib < mesh.verts.len and
        ic < mesh.verts.len and
        (closestPtOnTri(q, mesh.verts[ia], mesh.verts[ib],
          mesh.verts[ic]) - q).lenSq <= tolSq:
      return true
  false

# ---------------------------------------------------------------------------
# 2D slice contour extraction and winding-number support check
# ---------------------------------------------------------------------------

type
  SliceSeg = object
    p0: Pt2
    p1: Pt2
    faceIdx: int

  SliceLoop = object
    pts: seq[Pt2]
    minX: float
    minY: float
    maxX: float
    maxY: float
    isHole: bool
    faceIndices: seq[int]

func qkey(p: Pt2): (int64, int64) =
  (int64(round(p.x * 1e4)), int64(round(p.y * 1e4)))

proc extractSliceLoops(mesh: PolyMesh, z: float): seq[SliceLoop] =
  var segs: seq[SliceSeg] = @[]
  for fi in 0..<mesh.faces.len:
    for tri in mesh.triangulateFace(fi):
      let ia = tri[0]
      let ib = tri[1]
      let ic = tri[2]
      if ia >= mesh.verts.len or ib >= mesh.verts.len or
          ic >= mesh.verts.len:
        continue
      let v = [mesh.verts[ia], mesh.verts[ib], mesh.verts[ic]]
      let d = [v[0].z - z, v[1].z - z, v[2].z - z]
      let above = [d[0] >= 0.0, d[1] >= 0.0, d[2] >= 0.0]
      var cnt = 0
      for b in above:
        if b:
          inc cnt
      if cnt == 0 or cnt == 3:
        continue
      var pts: array[2, Pt2]
      var k = 0
      for i in 0..<3:
        let j = (i + 1) mod 3
        if above[i] != above[j]:
          let t = d[i] / (d[i] - d[j])
          let p = lerp(v[i], v[j], t)
          if k < 2:
            pts[k] = (p.x, p.y)
            inc k
      if k == 2:
        let len = sqrt((pts[1].x - pts[0].x) * (pts[1].x - pts[0].x) +
          (pts[1].y - pts[0].y) * (pts[1].y - pts[0].y))
        if len > 1e-8:
          let n = (v[1] - v[0]).cross(v[2] - v[0])
          let dx = pts[1].x - pts[0].x
          let dy = pts[1].y - pts[0].y
          let (p0, p1) =
            if dy * n.x - dx * n.y >= 0.0:
              (pts[0], pts[1])
            else:
              (pts[1], pts[0])
          segs.add(SliceSeg(p0: p0, p1: p1, faceIdx: fi))
  if segs.len == 0:
    return @[]
  var startMap: Table[(int64, int64), seq[int]]
  for idx, s in segs:
    startMap.mgetOrPut(qkey(s.p0), @[]).add(idx)
  var used = newSeq[bool](segs.len)
  var loops: seq[SliceLoop] = @[]
  for start in 0..<segs.len:
    if used[start]:
      continue
    used[start] = true
    let origin = segs[start].p0
    var cur = segs[start].p1
    var ptsList: seq[Pt2] = @[origin, cur]
    var faceSet: HashSet[int]
    faceSet.incl(segs[start].faceIdx)
    for _ in 0..<segs.len:
      if (cur.x - origin.x) * (cur.x - origin.x) +
          (cur.y - origin.y) * (cur.y - origin.y) < 1e-8:
        break
      var nextIdx: Option[int] = none(int)
      var bestD2 = 1e-6
      let (qx, qy) = qkey(cur)
      for ox in -1..1:
        for oy in -1..1:
          let key = (qx + int64(ox), qy + int64(oy))
          if startMap.hasKey(key):
            for j in startMap[key]:
              if used[j]:
                continue
              let d2 = (segs[j].p0.x - cur.x) * (segs[j].p0.x - cur.x) +
                (segs[j].p0.y - cur.y) * (segs[j].p0.y - cur.y)
              if d2 < bestD2:
                bestD2 = d2
                nextIdx = some(j)
      if nextIdx.isNone:
        var fbD2 = 1e-4
        for j, seg in segs:
          if used[j]:
            continue
          let d2 = (seg.p0.x - cur.x) * (seg.p0.x - cur.x) +
            (seg.p0.y - cur.y) * (seg.p0.y - cur.y)
          if d2 < fbD2:
            fbD2 = d2
            nextIdx = some(j)
      if nextIdx.isSome:
        let ni = nextIdx.get
        used[ni] = true
        cur = segs[ni].p1
        ptsList.add(cur)
        faceSet.incl(segs[ni].faceIdx)
      else:
        break
    if ptsList.len >= 3:
      let last = ptsList[^1]
      if (last.x - ptsList[0].x) * (last.x - ptsList[0].x) +
          (last.y - ptsList[0].y) * (last.y - ptsList[0].y) < 1e-6:
        discard ptsList.pop()
    if ptsList.len < 3:
      continue
    var area2 = 0.0
    var minX = Inf
    var minY = Inf
    var maxX = NegInf
    var maxY = NegInf
    for i in 0..<ptsList.len:
      let a = ptsList[i]
      let b = ptsList[(i + 1) mod ptsList.len]
      area2 += a.x * b.y - b.x * a.y
      minX = fmin(minX, a.x)
      minY = fmin(minY, a.y)
      maxX = fmax(maxX, a.x)
      maxY = fmax(maxY, a.y)
    let area = 0.5 * area2
    if abs(area) <= 1e-5:
      continue
    var faceIndices: seq[int] = @[]
    for f in faceSet:
      faceIndices.add(f)
    faceIndices.sort()
    loops.add(SliceLoop(
      pts: ptsList, minX: minX, minY: minY, maxX: maxX, maxY: maxY,
      isHole: area < 0.0, faceIndices: faceIndices))
  loops

func isLeft(a: Pt2, b: Pt2, q: Pt2): float =
  (b.x - a.x) * (q.y - a.y) - (q.x - a.x) * (b.y - a.y)

func windingNumberLoop(q: Pt2, lp: SliceLoop): int =
  if q.x < lp.minX - 1e-6 or q.x > lp.maxX + 1e-6 or
      q.y < lp.minY - 1e-6 or q.y > lp.maxY + 1e-6:
    return 0
  var wn = 0
  let n = lp.pts.len
  for i in 0..<n:
    let a = lp.pts[i]
    let b = lp.pts[(i + 1) mod n]
    if a.y <= q.y:
      if b.y > q.y and isLeft(a, b, q) > 0.0:
        inc wn
    elif b.y <= q.y and isLeft(a, b, q) < 0.0:
      dec wn
  wn

func pointInSliceSolid(q: Pt2, prevLoops: seq[SliceLoop]): bool =
  var wSum = 0
  for lp in prevLoops:
    wSum += windingNumberLoop(q, lp)
  wSum > 0

proc interiorPointOfLoop(lp: SliceLoop): Option[Pt2] =
  let yMid = 0.5 * (lp.minY + lp.maxY)
  var xs: seq[float] = @[]
  let n = lp.pts.len
  for i in 0..<n:
    let a = lp.pts[i]
    let b = lp.pts[(i + 1) mod n]
    if (a.y <= yMid and b.y > yMid) or (b.y <= yMid and a.y > yMid):
      let t = (yMid - a.y) / (b.y - a.y)
      xs.add(a.x + t * (b.x - a.x))
  xs.sort(proc(a, b: float): int = totalCmp(a, b))
  if xs.len >= 2:
    some((0.5 * (xs[0] + xs[1]), yMid))
  else:
    var cx = 0.0
    var cy = 0.0
    for p in lp.pts:
      cx += p.x
      cy += p.y
    some((cx / float(n), cy / float(n)))

func segsIntersect2d(a: Pt2, b: Pt2, c: Pt2, d: Pt2): bool =
  let abMaxX = fmax(a.x, b.x)
  let abMinX = fmin(a.x, b.x)
  let cdMaxX = fmax(c.x, d.x)
  let cdMinX = fmin(c.x, d.x)
  if abMaxX < cdMinX - 1e-6 or cdMaxX < abMinX - 1e-6:
    return false
  let abMaxY = fmax(a.y, b.y)
  let abMinY = fmin(a.y, b.y)
  let cdMaxY = fmax(c.y, d.y)
  let cdMinY = fmin(c.y, d.y)
  if abMaxY < cdMinY - 1e-6 or cdMaxY < abMinY - 1e-6:
    return false
  let d1 = isLeft(c, d, a)
  let d2 = isLeft(c, d, b)
  let d3 = isLeft(a, b, c)
  let d4 = isLeft(a, b, d)
  ((d1 > 0.0 and d2 < 0.0) or (d1 < 0.0 and d2 > 0.0)) and
    ((d3 > 0.0 and d4 < 0.0) or (d3 < 0.0 and d4 > 0.0))

proc isLoopSupportedByPrev(
    lp: SliceLoop, curLoops: seq[SliceLoop],
    prevLoops: seq[SliceLoop], supportTol: float,
): bool =
  var aabbOverlapPrev: seq[int] = @[]
  for idx, prev in prevLoops:
    if not prev.isHole and lp.maxX >= prev.minX - supportTol and
        lp.minX <= prev.maxX + supportTol and
        lp.maxY >= prev.minY - supportTol and
        lp.minY <= prev.maxY + supportTol:
      aabbOverlapPrev.add(idx)
  if aabbOverlapPrev.len == 0:
    return false
  let step = max(lp.pts.len div 32, 1)
  var samples: seq[Pt2] = @[]
  var si = 0
  while si < lp.pts.len:
    samples.add(lp.pts[si])
    si += step
  let ip = interiorPointOfLoop(lp)
  if ip.isSome:
    samples.add(ip.get)
  for q in samples:
    if pointInSliceSolid(q, prevLoops):
      return true
    for pi in aabbOverlapPrev:
      let prev = prevLoops[pi]
      for i in 0..<prev.pts.len:
        let a = prev.pts[i]
        let b = prev.pts[(i + 1) mod prev.pts.len]
        if distPtSeg2d(q, a, b) <= supportTol:
          return true
  for pi in aabbOverlapPrev:
    let prev = prevLoops[pi]
    let pStep = max(prev.pts.len div 32, 1)
    var pSamples: seq[Pt2] = @[]
    var psi = 0
    while psi < prev.pts.len:
      pSamples.add(prev.pts[psi])
      psi += pStep
    let pip = interiorPointOfLoop(prev)
    if pip.isSome and pointInSliceSolid(pip.get, prevLoops):
      pSamples.add(pip.get)
    for q in pSamples:
      if windingNumberLoop(q, lp) > 0 and
          pointInSliceSolid(q, curLoops):
        return true
  for pi in aabbOverlapPrev:
    let prev = prevLoops[pi]
    for i in 0..<lp.pts.len:
      let a = lp.pts[i]
      let b = lp.pts[(i + 1) mod lp.pts.len]
      for j in 0..<prev.pts.len:
        let c = prev.pts[j]
        let d = prev.pts[(j + 1) mod prev.pts.len]
        if segsIntersect2d(a, b, c, d):
          return true
  false

# ---------------------------------------------------------------------------
# Planar patches (wall-thickness sampling)
# ---------------------------------------------------------------------------

type
  PatchBoundaryEdge = object
    u: int
    v: int
    a2: Pt2
    b2: Pt2
    adjFace: Option[int]
    adjPatch: Option[int]

  PlanarPatch = object
    faces: seq[int]
    normal: Vec3
    uAxis: Vec3
    vAxis: Vec3
    origin: Vec3
    area: float
    uMin: float
    uMax: float
    vMin: float
    vMax: float
    boundaryEdges: seq[PatchBoundaryEdge]

  PatchTri = object
    faceIdx: int
    va: Vec3
    vb: Vec3
    vc: Vec3
    a2: Pt2
    b2: Pt2
    c2: Pt2
    area2: float

func orthoBasis(n: Vec3): (Vec3, Vec3) =
  let refV = if abs(n.x) < 0.9: Vec3X else: Vec3Y
  let u = n.cross(refV).normalized
  let v = n.cross(u).normalized
  (u, v)

func isCleanManifoldEdge(adj: EdgeAdjacency, u: int, v: int): bool =
  let ek = edgeKey(u, v)
  if not adj.edgeFaces.hasKey(ek) or adj.edgeFaces[ek].len != 2:
    return false
  adj.directedCounts.getOrDefault((u, v), 0) == 1 and
    adj.directedCounts.getOrDefault((v, u), 0) == 1

proc pushUniqueSample(outSamples: var seq[(Vec3, int)],
    pt: Vec3, ownerFi: int) =
  for (p, _) in outSamples:
    if (p - pt).lenSq <= 1e-12:
      return
  outSamples.add((pt, ownerFi))

proc buildPlanarPatches(
    mesh: PolyMesh, adj: EdgeAdjacency,
    faceNormals: seq[Vec3], faceAreas: seq[float],
): (seq[PlanarPatch], seq[int]) =
  let nFaces = mesh.faces.len
  var faceToPatch = newSeq[int](nFaces)
  for i in 0..<nFaces:
    faceToPatch[i] = -1
  var patches: seq[PlanarPatch] = @[]
  var stack: seq[int] = @[]
  for seed in 0..<nFaces:
    if faceToPatch[seed] != -1:
      continue
    let n0 = faceNormals[seed]
    let fv0 = mesh.faces[seed].verts
    if faceAreas[seed] < 1e-6 or not n0.isFinite or
        n0.lenSq < 0.5 or fv0.len < 3:
      continue
    var seedOob = false
    for vi in fv0:
      if vi >= mesh.verts.len:
        seedOob = true
        break
    if seedOob:
      continue
    let p0 = mesh.verts[fv0[0]]
    let pid = patches.len
    faceToPatch[seed] = pid
    stack.setLen(0)
    stack.add(seed)
    var patchFaces: seq[int] = @[]
    while stack.len > 0:
      let fi = stack.pop()
      patchFaces.add(fi)
      let fv = mesh.faces[fi].verts
      for i in 0..<fv.len:
        let u = fv[i]
        let v = fv[(i + 1) mod fv.len]
        if not isCleanManifoldEdge(adj, u, v):
          continue
        let inc = adj.edgeFaces[edgeKey(u, v)]
        var nbOpt: Option[int] = none(int)
        for f in inc:
          if f != fi:
            nbOpt = some(f)
            break
        if nbOpt.isNone:
          continue
        let nb = nbOpt.get
        if faceToPatch[nb] != -1:
          continue
        let nf = faceNormals[nb]
        if faceAreas[nb] < 1e-6 or not nf.isFinite or nf.lenSq < 0.5:
          continue
        if n0.dot(nf) < 0.999:
          continue
        let nbVerts = mesh.faces[nb].verts
        if nbVerts.len < 3:
          continue
        var bad = false
        for vi in nbVerts:
          if vi >= mesh.verts.len or
              abs((mesh.verts[vi] - p0).dot(n0)) > 1e-3:
            bad = true
            break
        if bad:
          continue
        faceToPatch[nb] = pid
        stack.add(nb)
    patchFaces.sort()
    let (uAxis, vAxis) = orthoBasis(n0)
    let proj2 = proc(p: Vec3): Pt2 =
      let d = p - p0
      (d.dot(uAxis), d.dot(vAxis))
    var area = 0.0
    var uMin = Inf
    var uMax = NegInf
    var vMin = Inf
    var vMax = NegInf
    var boundaryEdges: seq[PatchBoundaryEdge] = @[]
    for fi in patchFaces:
      area += faceAreas[fi]
      let fv = mesh.faces[fi].verts
      for i in 0..<fv.len:
        let u = fv[i]
        let v = fv[(i + 1) mod fv.len]
        let q = proj2(mesh.verts[u])
        uMin = fmin(uMin, q.x)
        uMax = fmax(uMax, q.x)
        vMin = fmin(vMin, q.y)
        vMax = fmax(vMax, q.y)
        if isCleanManifoldEdge(adj, u, v):
          let inc = adj.edgeFaces[edgeKey(u, v)]
          var nbOpt: Option[int] = none(int)
          for f in inc:
            if f != fi:
              nbOpt = some(f)
              break
          if nbOpt.isSome and faceToPatch[nbOpt.get] == pid:
            continue
          boundaryEdges.add(PatchBoundaryEdge(
            u: u, v: v, a2: q, b2: proj2(mesh.verts[v]),
            adjFace: nbOpt, adjPatch: none(int)))
        else:
          boundaryEdges.add(PatchBoundaryEdge(
            u: u, v: v, a2: q, b2: proj2(mesh.verts[v]),
            adjFace: none(int), adjPatch: none(int)))
    patches.add(PlanarPatch(
      faces: patchFaces, normal: n0, uAxis: uAxis, vAxis: vAxis,
      origin: p0, area: area, uMin: uMin, uMax: uMax, vMin: vMin,
      vMax: vMax, boundaryEdges: boundaryEdges))
  for patch in mitems(patches):
    for be in mitems(patch.boundaryEdges):
      if be.adjFace.isSome:
        let ap = faceToPatch[be.adjFace.get]
        if ap != -1:
          be.adjPatch = some(ap)
  (patches, faceToPatch)

proc collectPatchTriangles(
    mesh: PolyMesh, patch: PlanarPatch
): seq[PatchTri] =
  var tris: seq[PatchTri] = @[]
  for fi in patch.faces:
    for tri in mesh.triangulateFace(fi):
      let ia = tri[0]
      let ib = tri[1]
      let ic = tri[2]
      if ia >= mesh.verts.len or ib >= mesh.verts.len or
          ic >= mesh.verts.len:
        continue
      let va = mesh.verts[ia]
      let vb = mesh.verts[ib]
      let vc = mesh.verts[ic]
      let da = va - patch.origin
      let db = vb - patch.origin
      let dc = vc - patch.origin
      let a2: Pt2 = (da.dot(patch.uAxis), da.dot(patch.vAxis))
      let b2: Pt2 = (db.dot(patch.uAxis), db.dot(patch.vAxis))
      let c2: Pt2 = (dc.dot(patch.uAxis), dc.dot(patch.vAxis))
      let area2 = abs((b2.x - a2.x) * (c2.y - a2.y) -
        (b2.y - a2.y) * (c2.x - a2.x))
      if area2 < 1e-12:
        continue
      tris.add(PatchTri(
        faceIdx: fi, va: va, vb: vb, vc: vc, a2: a2, b2: b2, c2: c2,
        area2: area2))
  tris

proc findPtInPatchTris(q: Pt2, tris: seq[PatchTri]): Option[(Vec3, int)] =
  for tri in tris:
    let denom = (tri.b2.y - tri.c2.y) * (tri.a2.x - tri.c2.x) +
      (tri.c2.x - tri.b2.x) * (tri.a2.y - tri.c2.y)
    if abs(denom) < 1e-12:
      continue
    let l0 = ((tri.b2.y - tri.c2.y) * (q.x - tri.c2.x) +
      (tri.c2.x - tri.b2.x) * (q.y - tri.c2.y)) / denom
    let l1 = ((tri.c2.y - tri.a2.y) * (q.x - tri.c2.x) +
      (tri.a2.x - tri.c2.x) * (q.y - tri.c2.y)) / denom
    let l2 = 1.0 - l0 - l1
    if l0 >= -1e-9 and l1 >= -1e-9 and l2 >= -1e-9:
      return some((tri.va * l0 + tri.vb * l1 + tri.vc * l2, tri.faceIdx))
  none((Vec3, int))

func minDistToPatchBoundary2d(
    q: Pt2, boundaryEdges: seq[PatchBoundaryEdge]
): float =
  var best = Inf
  for be in boundaryEdges:
    best = fmin(best, distPtSeg2d(q, be.a2, be.b2))
  best

proc nearestPatchBoundaryEdge2d(
    q: Pt2, boundaryEdges: seq[PatchBoundaryEdge]
): Option[(PatchBoundaryEdge, float)] =
  var bestD = Inf
  var bestBe: Option[PatchBoundaryEdge] = none(PatchBoundaryEdge)
  for be in boundaryEdges:
    let d = distPtSeg2d(q, be.a2, be.b2)
    if d < bestD:
      bestD = d
      bestBe = some(be)
  if bestBe.isSome:
    some((bestBe.get, bestD))
  else:
    none((PatchBoundaryEdge, float))

proc collectPatchInteriorSamples(
    patch: PlanarPatch, patchTris: seq[PatchTri], minWall: float,
    maxAdded: int, outSamples: var seq[(Vec3, int)],
): int =
  if maxAdded == 0:
    return 0
  let su = patch.uMax - patch.uMin
  let sv = patch.vMax - patch.vMin
  if su < 1e-4 or sv < 1e-4:
    return 0
  let ku =
    if su < 3.0 * minWall: 1
    else: clamp(int(ceil(su / (4.0 * minWall))), 2, 5)
  let kv =
    if sv < 3.0 * minWall: 1
    else: clamp(int(ceil(sv / (4.0 * minWall))), 2, 5)
  let edgeMargin = 1.05 * minWall
  var added = 0
  for iu in 1..ku:
    let qu = patch.uMin + su * (float(iu) / float(ku + 1))
    for iv in 1..kv:
      if added >= maxAdded:
        return added
      let qv = patch.vMin + sv * (float(iv) / float(kv + 1))
      let q: Pt2 = (qu, qv)
      var nearBoundary = false
      for be in patch.boundaryEdges:
        if distPtSeg2d(q, be.a2, be.b2) < edgeMargin:
          nearBoundary = true
          break
      if nearBoundary:
        continue
      let found = findPtInPatchTris(q, patchTris)
      if found.isSome:
        let before = outSamples.len
        pushUniqueSample(outSamples, found.get[0], found.get[1])
        if outSamples.len > before:
          inc added
  added

func isConvexBoundaryEdge(
    mesh: PolyMesh, nOut: Vec3, be: PatchBoundaryEdge,
    adjNormal: Vec3,
): bool =
  if be.u >= mesh.verts.len or be.v >= mesh.verts.len:
    return false
  let eVec = mesh.verts[be.v] - mesh.verts[be.u]
  let elen = eVec.len
  if elen < 1e-9:
    return false
  let eDir = eVec / elen
  eDir.cross(nOut).dot(adjNormal) > 1e-6

func raySeg2d(o: Pt2, d: Pt2, a: Pt2, b: Pt2): Option[float] =
  let sx = b.x - a.x
  let sy = b.y - a.y
  let denom = d.x * sy - d.y * sx
  if abs(denom) < 1e-12:
    return none(float)
  let qx = a.x - o.x
  let qy = a.y - o.y
  let t = (qx * sy - qy * sx) / denom
  let s = (qx * d.y - qy * d.x) / denom
  if t > 1e-6 and s >= -1e-7 and s <= 1.0 + 1e-7:
    some(t)
  else:
    none(float)

proc localPatchWidth2d(
    patch: PlanarPatch, c2: Pt2, nearestBe: PatchBoundaryEdge,
    dBnd: float,
): float =
  let ex = nearestBe.b2.x - nearestBe.a2.x
  let ey = nearestBe.b2.y - nearestBe.a2.y
  let elen = sqrt(ex * ex + ey * ey)
  if elen < 1e-9:
    return 0.0
  let tx = ex / elen
  let ty = ey / elen
  let inward: Pt2 = (-ty, tx)
  let tangPos: Pt2 = (tx, ty)
  let tangNeg: Pt2 = (-tx, -ty)
  var tIn = Inf
  var tPos = Inf
  var tNeg = Inf
  for be in patch.boundaryEdges:
    let ti = raySeg2d(c2, inward, be.a2, be.b2)
    if ti.isSome:
      tIn = fmin(tIn, ti.get)
    let tp = raySeg2d(c2, tangPos, be.a2, be.b2)
    if tp.isSome:
      tPos = fmin(tPos, tp.get)
    let tn = raySeg2d(c2, tangNeg, be.a2, be.b2)
    if tn.isSome:
      tNeg = fmin(tNeg, tn.get)
  let wNormal = if tIn.isFinite: dBnd + tIn else: Inf
  let wAlong =
    if tPos.isFinite and tNeg.isFinite: tPos + tNeg else: Inf
  fmin(wNormal, wAlong)

func patchInwardSpan2d(
    patch: PlanarPatch, p2: Pt2, be: PatchBoundaryEdge
): float =
  let ex = be.b2.x - be.a2.x
  let ey = be.b2.y - be.a2.y
  let elen = sqrt(ex * ex + ey * ey)
  if elen < 1e-9:
    return 0.0
  let inward2: Pt2 = (-ey / elen, ex / elen)
  let startEk = edgeKey(be.u, be.v)
  var best = Inf
  for other in patch.boundaryEdges:
    if edgeKey(other.u, other.v) == startEk:
      continue
    let t = raySeg2d(p2, inward2, other.a2, other.b2)
    if t.isSome:
      best = fmin(best, t.get)
  if best.isFinite: best else: 0.0

proc hitPatchInwardSpan(
    mesh: PolyMesh, patches: seq[PlanarPatch], hitPatchIdx: int,
    be: PatchBoundaryEdge, pEdge: Vec3, eDir: Vec3, minWall: float,
): float =
  let hitPatch = patches[hitPatchIdx]
  let inward3dRaw = hitPatch.normal.cross(-eDir)
  let inLen = inward3dRaw.len
  if inLen < 1e-9:
    return 0.0
  let inward3d = inward3dRaw / inLen
  let d2x = inward3d.dot(hitPatch.uAxis)
  let d2y = inward3d.dot(hitPatch.vAxis)
  let d2Len = sqrt(d2x * d2x + d2y * d2y)
  if d2Len < 1e-9:
    return 0.0
  let inward2: Pt2 = (d2x / d2Len, d2y / d2Len)
  let dp = pEdge - hitPatch.origin
  let p2: Pt2 = (dp.dot(hitPatch.uAxis), dp.dot(hitPatch.vAxis))
  let bfsRadius = 4.0 * minWall
  var visited: HashSet[int]
  var queue: Deque[int]
  visited.incl(hitPatchIdx)
  queue.addLast(hitPatchIdx)
  var best = Inf
  let startEk = edgeKey(be.u, be.v)
  while queue.len > 0:
    let curPid = queue.popFirst()
    let cur = patches[curPid]
    for hbe in cur.boundaryEdges:
      let ek = edgeKey(hbe.u, hbe.v)
      if ek == startEk:
        continue
      if hbe.adjPatch.isSome:
        let ap = hbe.adjPatch.get
        if hitPatch.normal.dot(patches[ap].normal) >= 0.866:
          if ap notin visited and hbe.u < mesh.verts.len and
              hbe.v < mesh.verts.len and
              distPtSeg3d(pEdge, mesh.verts[hbe.u], mesh.verts[hbe.v]) <=
                bfsRadius:
            visited.incl(ap)
            queue.addLast(ap)
          continue
      if hbe.u >= mesh.verts.len or hbe.v >= mesh.verts.len:
        continue
      let va = mesh.verts[hbe.u] - hitPatch.origin
      let vb = mesh.verts[hbe.v] - hitPatch.origin
      let a2: Pt2 = (va.dot(hitPatch.uAxis), va.dot(hitPatch.vAxis))
      let b2: Pt2 = (vb.dot(hitPatch.uAxis), vb.dot(hitPatch.vAxis))
      let t = raySeg2d(p2, inward2, a2, b2)
      if t.isSome:
        best = fmin(best, t.get)
  if best.isFinite: best else: bfsRadius

proc isConvexCornerSelfHit(
    mesh: PolyMesh, patches: seq[PlanarPatch],
    faceToPatch: seq[int], patchIdx: int, origin: Vec3,
    hit: RayHit, minWall: float,
): bool =
  if hit.faceIdx < 0 or hit.faceIdx >= faceToPatch.len:
    return false
  let hitPatchIdx = faceToPatch[hit.faceIdx]
  if hitPatchIdx == -1 or hitPatchIdx == patchIdx:
    return false
  let patch = patches[patchIdx]
  let hitPatch = patches[hitPatchIdx]
  let maxEdgeDist = 3.0 * minWall
  let minSpan = 2.0 * minWall
  for be in patch.boundaryEdges:
    if be.adjPatch != some(hitPatchIdx) or be.adjFace.isNone:
      continue
    if be.u >= mesh.verts.len or be.v >= mesh.verts.len:
      continue
    let va = mesh.verts[be.u]
    let vb = mesh.verts[be.v]
    let eVec = vb - va
    let eLenSq = eVec.lenSq
    if eLenSq < 1e-12:
      continue
    let eDir = eVec / sqrt(eLenSq)
    if eDir.cross(patch.normal).dot(hitPatch.normal) <= 1e-6:
      continue
    if distPtSeg3d(origin, va, vb) > maxEdgeDist or
        distPtSeg3d(hit.point, va, vb) > maxEdgeDist:
      continue
    let tSeg = clamp((origin - va).dot(eVec) / eLenSq, 0.05, 0.95)
    let pEdge = va + eVec * tSeg
    let dpPatch = pEdge - patch.origin
    let p2Patch: Pt2 = (dpPatch.dot(patch.uAxis), dpPatch.dot(patch.vAxis))
    let spanPatch = patchInwardSpan2d(patch, p2Patch, be)
    if spanPatch < minSpan:
      continue
    let spanHit = hitPatchInwardSpan(
      mesh, patches, hitPatchIdx, be, pEdge, eDir, minWall)
    if spanHit >= minSpan:
      return true
  false

func closestPtOnSeg3d(p: Vec3, a: Vec3, b: Vec3): Vec3 =
  let ab = b - a
  let l2 = ab.lenSq
  if l2 < 1e-12:
    return a
  let t = clamp((p - a).dot(ab) / l2, 0.0, 1.0)
  a + ab * t

proc isAcute3SidedNeedle(normals: seq[Vec3], sinHalfLimit: float): bool =
  if normals.len < 3:
    return false
  for i in 0..<normals.len:
    let n0 = normals[i]
    if not n0.isFinite or n0.lenSq < 0.5:
      continue
    for j in (i + 1)..<normals.len:
      let n1 = normals[j]
      if not n1.isFinite or n1.lenSq < 0.5 or n0.dot(n1) > 0.99:
        continue
      for k in (j + 1)..<normals.len:
        let n2 = normals[k]
        if not n2.isFinite or n2.lenSq < 0.5:
          continue
        let cr = (n1 - n0).cross(n2 - n0)
        let cLen = cr.len
        if not cLen.isFinite or cLen < 1e-6:
          continue
        let axis = cr / cLen
        if abs(n0.dot(axis)) > sinHalfLimit:
          continue
        let (u, v) = orthoBasis(axis)
        let p0: Pt2 = (n0.dot(u), n0.dot(v))
        let p1: Pt2 = (n1.dot(u), n1.dot(v))
        let p2: Pt2 = (n2.dot(u), n2.dot(v))
        let c0 = p0.x * p1.y - p0.y * p1.x
        let c1 = p1.x * p2.y - p1.y * p2.x
        let c2 = p2.x * p0.y - p2.y * p0.x
        if (c0 > 1e-6 and c1 > 1e-6 and c2 > 1e-6) or
            (c0 < -1e-6 and c1 < -1e-6 and c2 < -1e-6):
          return true
  false

proc isBluntRazorBoundaryEdge(
    mesh: PolyMesh, patches: seq[PlanarPatch], patchIdx: int,
    be: PatchBoundaryEdge, nOut: Vec3, minWall: float, cos20: float,
): bool =
  if be.adjPatch.isNone:
    return false
  let ap = be.adjPatch.get
  if ap == patchIdx:
    return false
  if be.u >= mesh.verts.len or be.v >= mesh.verts.len:
    return false
  let cap = patches[ap]
  let mid3 = (mesh.verts[be.u] + mesh.verts[be.v]) * 0.5
  let ekStart = edgeKey(be.u, be.v)
  var capBe: Option[PatchBoundaryEdge] = none(PatchBoundaryEdge)
  for cbe in cap.boundaryEdges:
    if edgeKey(cbe.u, cbe.v) == ekStart:
      capBe = some(cbe)
      break
  if capBe.isNone:
    return false
  let dp = mid3 - cap.origin
  let p2Cap: Pt2 = (dp.dot(cap.uAxis), dp.dot(cap.vAxis))
  let capSpan = patchInwardSpan2d(cap, p2Cap, capBe.get)
  let maxCapSpan = 1.5 * minWall
  if capSpan >= maxCapSpan:
    return false
  let edgeLen = (mesh.verts[be.v] - mesh.verts[be.u]).len
  var nearbyNormals: seq[Vec3] = @[nOut]
  var visited: HashSet[int]
  var queue: Deque[int]
  visited.incl(patchIdx)
  visited.incl(ap)
  queue.addLast(ap)
  while queue.len > 0:
    let curPid = queue.popFirst()
    let cur = patches[curPid]
    for cbe in cur.boundaryEdges:
      if cbe.adjPatch.isNone:
        continue
      let oppP = cbe.adjPatch.get
      if oppP == patchIdx or oppP in visited:
        continue
      if cbe.u >= mesh.verts.len or cbe.v >= mesh.verts.len:
        continue
      let va = mesh.verts[cbe.u]
      let vb = mesh.verts[cbe.v]
      let closest = closestPtOnSeg3d(mid3, va, vb)
      if (closest - mid3).len > maxCapSpan:
        continue
      let oppN = patches[oppP].normal
      if (closest - mid3).dot(-nOut) > 0.0:
        if nOut.dot(oppN) <= -cos20:
          return true
        if nOut.dot(oppN) < -0.25:
          var dup = false
          for existing in nearbyNormals:
            if existing.dot(oppN) > 0.995:
              dup = true
              break
          if not dup:
            nearbyNormals.add(oppN)
      if visited.len < 16:
        visited.incl(oppP)
        queue.addLast(oppP)
  edgeLen < 2.0 * minWall and
    isAcute3SidedNeedle(nearbyNormals, sin(toRadians(10.0)))

proc hasOpposingVertOrRidgeFace(
    mesh: PolyMesh, patchIdx: int, patchNormal: Vec3, vIdx: int,
    vertFaces: seq[seq[int]], vertNeighbors: seq[seq[(int, float)]],
    faceToPatch: seq[int], faceNormals: seq[Vec3],
    cos20: float, minWall: float,
): bool =
  let isOppFace = proc(fOpp: int): bool =
    if fOpp < 0 or fOpp >= faceToPatch.len:
      return false
    let oppP = faceToPatch[fOpp]
    oppP != -1 and oppP != patchIdx and
      patchNormal.dot(faceNormals[fOpp]) <= -cos20
  if vIdx >= 0 and vIdx < vertFaces.len:
    for fOpp in vertFaces[vIdx]:
      if isOppFace(fOpp):
        return true
  let sin10 = sin(toRadians(10.0))
  var apexNormals: seq[Vec3] = @[patchNormal]
  if vIdx >= 0 and vIdx < vertFaces.len:
    for fOpp in vertFaces[vIdx]:
      if fOpp < 0 or fOpp >= faceToPatch.len:
        continue
      let oppP = faceToPatch[fOpp]
      if oppP != -1 and oppP != patchIdx:
        let fnrm = faceNormals[fOpp]
        if fnrm.isFinite and fnrm.lenSq >= 0.5 and
            patchNormal.dot(fnrm) < -0.25:
          var dup = false
          for n in apexNormals:
            if n.dot(fnrm) > 0.995:
              dup = true
              break
          if not dup:
            apexNormals.add(fnrm)
  if isAcute3SidedNeedle(apexNormals, sin10):
    return true
  let maxDist = 1.5 * minWall
  if maxDist <= 0.0 or not maxDist.isFinite or
      vIdx < 0 or vIdx >= mesh.verts.len:
    return false
  let vStart = mesh.verts[vIdx]
  let inward = -patchNormal
  const maxVisited = 64
  var best: seq[(int, float)] = @[(vIdx, 0.0)]
  var expanded = newSeq[bool](maxVisited)
  while true:
    var pickIdx: Option[int] = none(int)
    var pickDist = Inf
    for idx, entry in best:
      if not expanded[idx] and entry[1] < pickDist:
        pickDist = entry[1]
        pickIdx = some(idx)
    if pickIdx.isNone:
      break
    let curSlot = pickIdx.get
    expanded[curSlot] = true
    let curV = best[curSlot][0]
    if curV != vIdx and curV >= 0 and curV < mesh.verts.len and
        (mesh.verts[curV] - vStart).dot(inward) > 0.0 and
        curV < vertFaces.len:
      var opp = false
      for fOpp in vertFaces[curV]:
        if isOppFace(fOpp):
          opp = true
          break
      if opp:
        return true
    if curV >= 0 and curV < vertNeighbors.len:
      for (nb, edgeLen) in vertNeighbors[curV]:
        let nd = pickDist + edgeLen
        if nd > maxDist + 1e-9:
          continue
        var foundExisting = false
        for entry in mitems(best):
          if entry[0] == nb:
            if nd < entry[1]:
              entry[1] = nd
            foundExisting = true
            break
        if not foundExisting and best.len < maxVisited:
          best.add((nb, nd))
  false

type
  BoundaryVertexStub = object
    vert: int
    isOut: bool
    dir: Pt2
    pos2: Pt2

proc collectPatchVertexTipSamples(
    mesh: PolyMesh, patchIdx: int, patch: PlanarPatch,
    patchTris: seq[PatchTri], vertFaces: seq[seq[int]],
    vertNeighbors: seq[seq[(int, float)]], faceToPatch: seq[int],
    faceNormals: seq[Vec3], cos20: float, minWall: float,
    maxAdded: int, outSamples: var seq[(Vec3, int)],
) =
  if patch.boundaryEdges.len == 0 or maxAdded == 0:
    return
  var stubs: seq[BoundaryVertexStub] = @[]
  for be in patch.boundaryEdges:
    let ex = be.b2.x - be.a2.x
    let ey = be.b2.y - be.a2.y
    let elen = sqrt(ex * ex + ey * ey)
    if elen < 1e-9:
      continue
    let dir: Pt2 = (ex / elen, ey / elen)
    stubs.add(BoundaryVertexStub(
      vert: be.u, isOut: true, dir: dir, pos2: be.a2))
    stubs.add(BoundaryVertexStub(
      vert: be.v, isOut: false, dir: (-dir.x, -dir.y), pos2: be.b2))
  stubs.sort(proc(a, b: BoundaryVertexStub): int = cmp(a.vert, b.vert))
  var added = 0
  var i = 0
  while i < stubs.len and added < maxAdded:
    let vIdx = stubs[i].vert
    var j = i + 1
    while j < stubs.len and stubs[j].vert == vIdx:
      inc j
    if j - i == 2 and stubs[i].isOut != stubs[i + 1].isOut:
      let dOut: Pt2 =
        if stubs[i].isOut: stubs[i].dir else: stubs[i + 1].dir
      let v2: Pt2 =
        if stubs[i].isOut: stubs[i].pos2 else: stubs[i + 1].pos2
      let dIn: Pt2 =
        if stubs[i].isOut: stubs[i + 1].dir else: stubs[i].dir
      let cr = dOut.x * dIn.y - dOut.y * dIn.x
      let dt = dOut.x * dIn.x + dOut.y * dIn.y
      if cr > 1e-6:
        let hasOpp = dt <= 0.5 and hasOpposingVertOrRidgeFace(
          mesh, patchIdx, patch.normal, vIdx, vertFaces, vertNeighbors,
          faceToPatch, faceNormals, cos20, minWall)
        if dt > 0.5 or hasOpp:
          let bx = dOut.x + dIn.x
          let by = dOut.y + dIn.y
          let blen = sqrt(bx * bx + by * by)
          if blen > 1e-6:
            let bisector: Pt2 = (bx / blen, by / blen)
            for probeD in [0.15 * minWall, 0.5 * minWall]:
              let q: Pt2 = (v2.x + bisector.x * probeD,
                v2.y + bisector.y * probeD)
              let found = findPtInPatchTris(q, patchTris)
              if found.isSome:
                let before = outSamples.len
                pushUniqueSample(outSamples, found.get[0], found.get[1])
                if outSamples.len > before:
                  inc added
                break
    i = j

proc patchExtentFromPoint(
    mesh: PolyMesh, patches: seq[PlanarPatch], startPatchIdx: int,
    apex: Vec3, minWall: float,
): float =
  let startN = patches[startPatchIdx].normal
  let bfsRadius = 4.0 * minWall
  var visited: HashSet[int]
  var queue: Deque[int]
  visited.incl(startPatchIdx)
  queue.addLast(startPatchIdx)
  var maxD = 0.0
  while queue.len > 0:
    let pid = queue.popFirst()
    let p = patches[pid]
    for be in p.boundaryEdges:
      if be.u >= mesh.verts.len or be.v >= mesh.verts.len:
        continue
      let va = mesh.verts[be.u]
      let vb = mesh.verts[be.v]
      maxD = fmax(maxD, fmax((va - apex).len, (vb - apex).len))
      if maxD >= 2.0 * minWall:
        return maxD
      if be.adjPatch.isSome:
        let ap = be.adjPatch.get
        if ap notin visited and
            startN.dot(patches[ap].normal) >= 0.866 and
            distPtSeg3d(apex, va, vb) <= bfsRadius and
            visited.len < 64:
          visited.incl(ap)
          queue.addLast(ap)
  maxD

proc isConvexApexSelfHit(
    mesh: PolyMesh, patches: seq[PlanarPatch],
    faceToPatch: seq[int], patchIdx: int, origin: Vec3,
    hit: RayHit, minWall: float,
): bool =
  if hit.faceIdx < 0 or hit.faceIdx >= faceToPatch.len:
    return false
  let hitPatchIdx = faceToPatch[hit.faceIdx]
  if hitPatchIdx == -1 or hitPatchIdx == patchIdx:
    return false
  let patch = patches[patchIdx]
  let hitPatch = patches[hitPatchIdx]
  let delta = hit.point - origin
  if delta.dot(patch.normal) >= -1e-6 or delta.dot(hit.normal) <= 1e-6:
    return false
  let maxApexDist = 3.0 * minWall
  let minSpan = 2.0 * minWall
  for be in patch.boundaryEdges:
    if be.adjPatch == some(hitPatchIdx) and
        be.u < mesh.verts.len and be.v < mesh.verts.len and
        distPtSeg3d(origin, mesh.verts[be.u], mesh.verts[be.v]) <=
          maxApexDist and
        distPtSeg3d(hit.point, mesh.verts[be.u], mesh.verts[be.v]) <=
          maxApexDist:
      return false
  for be in patch.boundaryEdges:
    let vIdx = be.u
    if vIdx < 0 or vIdx >= mesh.verts.len:
      continue
    let vPos = mesh.verts[vIdx]
    if (origin - vPos).len > maxApexDist or
        (hit.point - vPos).len > maxApexDist:
      continue
    var shared = false
    for hbe in hitPatch.boundaryEdges:
      if hbe.u == vIdx:
        shared = true
        break
      if hbe.u >= 0 and hbe.u < mesh.verts.len and
          (mesh.verts[hbe.u] - vPos).lenSq < 1e-8:
        shared = true
        break
    if not shared:
      continue
    if patchExtentFromPoint(mesh, patches, patchIdx, vPos, minWall) >=
        minSpan and
        patchExtentFromPoint(mesh, patches, hitPatchIdx, vPos, minWall) >=
          minSpan:
      return true
  false

# ---------------------------------------------------------------------------
# audit_mesh
# ---------------------------------------------------------------------------

proc collectOverlappingFaces(
    part: PolyMesh, offset: int, otherBb: Aabb, eps: float,
    outFaces: var seq[int],
) =
  for localFi, f in part.faces:
    var fBb = emptyAabb()
    for vi in f.verts:
      if vi < part.verts.len:
        fBb.includePoint(part.verts[vi])
    if fBb.isValid and fBb.overlaps(otherBb, eps):
      outFaces.add(offset + localFi)

proc auditMesh*(
    mesh: PolyMesh, printer: PrinterProfile,
    material: MaterialProfile, options: DfmOptions,
): DfmReport =
  var checks = initTable[string, DfmCheckStatus]()
  var issues: seq[DfmIssue] = @[]
  var stats = defaultPrintStats()
  var faceSeverities = newSeq[FaceSeverity](mesh.faces.len)
  for s in mitems(faceSeverities):
    s = fsOk

  var hasOobIndex = false
  for f in mesh.faces:
    for vi in f.verts:
      if vi >= mesh.verts.len:
        hasOobIndex = true
        break
    if hasOobIndex:
      break
  var hasNonFinite = false
  for v in mesh.verts:
    if not v.isFinite:
      hasNonFinite = true
      break
  if mesh.verts.len == 0 or mesh.faces.len == 0 or hasNonFinite or
      hasOobIndex:
    for s in mitems(faceSeverities):
      s = fsCritical
    checks["watertight"] = dcsFail
    for key in ["build_volume", "overhangs", "floating_islands",
        "bridges", "wall_thickness", "bed_adhesion", "clearance",
        "material_and_swaps"]:
      checks[key] = dcsSkipped
    issues.add(DfmIssue(
      check: "watertight", severity: fsCritical,
      message: "mesh is empty, contains non-finite vertex coordinates, or has out-of-bounds vertex indices",
      count: max(mesh.faces.len, 1), affectedFaces: @[],
      locationMm: none(array[3, float]), measuredValue: none(float),
      thresholdValue: none(float)))
    return DfmReport(
      printable: false, printerId: printer.id, materialId: material.id,
      checks: checks, issues: issues, stats: stats,
      faceSeverities: faceSeverities)

  let layerH = fmax(
    if options.layerHeightMm.isSome: options.layerHeightMm.get
    else: printer.defaultLayerHeightMm, 0.01)
  let nozzleMm = fmax(
    if options.nozzleMm.isSome: options.nozzleMm.get
    else: printer.defaultNozzleMm, 0.01)

  let inv = compute(mesh)
  let adj = mesh.buildAdjacency()
  let nFaces = mesh.faces.len

  var faceNormals: seq[Vec3] = @[]
  var faceAreas: seq[float] = @[]
  var faceZBounds: seq[(float, float)] = @[]
  var faceAabbs: seq[Aabb] = @[]
  for fi in 0..<nFaces:
    faceNormals.add(mesh.faceNormal(fi))
    faceAreas.add(mesh.faceArea(fi))
    var fBb = emptyAabb()
    for vi in mesh.faces[fi].verts:
      if vi < mesh.verts.len:
        fBb.includePoint(mesh.verts[vi])
    let zPair: (float, float) =
      if fBb.isValid: (fBb.min.z, fBb.max.z) else: (0.0, 0.0)
    faceZBounds.add(zPair)
    faceAabbs.add(fBb)

  stats.volumeMm3 = finiteOrZero(inv.volume)
  stats.volumeCm3 = stats.volumeMm3 * 1e-3
  stats.surfaceAreaMm2 = finiteOrZero(inv.surfaceArea)
  stats.bboxMinMm = inv.bboxMin
  stats.bboxMaxMm = inv.bboxMax
  stats.sizeMm = inv.size

  # Check 1: Watertight & Manifold
  let isWatertightOk = inv.watertight and inv.consistentWinding and
    inv.nonManifoldEdges == 0 and inv.boundaryEdges == 0 and
    inv.nanVerts == 0 and not inv.hasNegligibleVolume
  if isWatertightOk:
    checks["watertight"] = dcsPass
  else:
    var badFaces: HashSet[int]
    for inc in adj.edgeFaces.values:
      if inc.len != 2:
        for fi in inc:
          badFaces.incl(fi)
    for (uv, cnt) in adj.directedCounts.pairs:
      let u = uv[0]
      let v = uv[1]
      if cnt > 1 or not adj.directedCounts.hasKey((v, u)):
        let ek = if u < v: (u, v) else: (v, u)
        if adj.edgeFaces.hasKey(ek):
          for fi in adj.edgeFaces[ek]:
            badFaces.incl(fi)
    for fi, f in mesh.faces:
      var bad = false
      for vi in f.verts:
        if vi >= mesh.verts.len or not mesh.verts[vi].isFinite:
          bad = true
          break
      if bad:
        badFaces.incl(fi)
    if badFaces.len == 0 and inv.hasNegligibleVolume:
      for fi in 0..<nFaces:
        badFaces.incl(fi)
    for fi in badFaces:
      bump(faceSeverities, fi, fsCritical)
    var affected: seq[int] = @[]
    for fi in badFaces:
      affected.add(fi)
    affected.sort()
    checks["watertight"] = dcsFail
    let cwText = if inv.consistentWinding: "true" else: "false"
    issues.add(DfmIssue(
      check: "watertight", severity: fsCritical,
      message: "mesh is not a valid watertight solid (B=" &
        $inv.boundaryEdges & ", NM=" & $inv.nonManifoldEdges &
        ", consistent_winding=" & cwText & ", nan_verts=" &
        $inv.nanVerts & ", signed_vol=" & fmt3(inv.signedVolume) &
        " mm^3)",
      count: max(affected.len, 1), affectedFaces: affected,
      locationMm: none(array[3, float]),
      measuredValue: some(inv.signedVolume),
      thresholdValue: none(float)))

  # Check 2: Build Volume & Exclusion Zones
  let usableOx = printer.usableOriginOffsetMm[0]
  let usableOy = printer.usableOriginOffsetMm[1]
  let usableCx = usableOx + 0.5 * printer.buildVolumeMm[0]
  let usableCy = usableOy + 0.5 * printer.buildVolumeMm[1]
  let (dx, dy) =
    if options.plateCenterXy:
      (usableCx - 0.5 * (inv.bboxMin[0] + inv.bboxMax[0]),
       usableCy - 0.5 * (inv.bboxMin[1] + inv.bboxMax[1]))
    else:
      let ddx = if inv.bboxMin[0] >= 0.0: 0.0
        else: usableCx - 0.5 * (inv.bboxMin[0] + inv.bboxMax[0])
      let ddy = if inv.bboxMin[1] >= 0.0: 0.0
        else: usableCy - 0.5 * (inv.bboxMin[1] + inv.bboxMax[1])
      (ddx, ddy)
  let dz = -inv.bboxMin[2]
  let sx = inv.size[0]
  let sy = inv.size[1]
  let sz = inv.size[2]
  let bx = printer.buildVolumeMm[0]
  let by = printer.buildVolumeMm[1]
  let bz = printer.buildVolumeMm[2]
  let epsFit = 1e-4
  let dimsFit = sx <= bx + epsFit and sy <= by + epsFit and
    sz <= bz + epsFit
  var oobFaces: HashSet[int]
  for fi, f in mesh.faces:
    for vi in f.verts:
      if vi >= mesh.verts.len:
        continue
      let p = mesh.verts[vi]
      let px = p.x + dx
      let py = p.y + dy
      let pz = p.z + dz
      if px < usableOx - epsFit or px > usableOx + bx + epsFit or
          py < usableOy - epsFit or py > usableOy + by + epsFit or
          pz < -epsFit or pz > bz + epsFit:
        oobFaces.incl(fi)
        break
  var buildVolFailed = false
  if not dimsFit or oobFaces.len > 0:
    buildVolFailed = true
    for fi in oobFaces:
      bump(faceSeverities, fi, fsCritical)
    let rotHint =
      if (sx > bx or sy > by) and sy <= bx + epsFit and
          sx <= by + epsFit and sz <= bz + epsFit:
        " (fits if rotated 90 deg around Z)"
      else:
        ""
    var affected: seq[int] = @[]
    for fi in oobFaces:
      affected.add(fi)
    affected.sort()
    issues.add(DfmIssue(
      check: "build_volume", severity: fsCritical,
      message: "part dimensions [" & fmt2(sx) & " x " & fmt2(sy) &
        " x " & fmt2(sz) & "] mm exceed usable build volume [" &
        fmt2(bx) & " x " & fmt2(by) & " x " & fmt2(bz) & "] mm on " &
        printer.id & rotHint,
      count: max(affected.len, 1), affectedFaces: affected,
      locationMm: none(array[3, float]),
      measuredValue: some(fmax(fmax(sx, sy), sz)),
      thresholdValue: some(fmin(fmin(bx, by), bz))))
  let shift = vec3(dx, dy, dz)
  for ez in printer.exclusionZones:
    var hitFaces: seq[int] = @[]
    let pad = 1e-4
    let ezZmaxRaw =
      if ez.zMaxMm.isSome: ez.zMaxMm.get
      else: fmax(inv.bboxMax[2] + dz + 1.0, bz + 1.0)
    let ezZmax = ezZmaxRaw - pad
    let ezBox = Aabb(
      min: vec3(ez.xMinMm + pad, ez.yMinMm + pad, ez.zMinMm + pad),
      max: vec3(ez.xMaxMm - pad, ez.yMaxMm - pad, ezZmax))
    if not ezBox.isValid:
      continue
    for fi in 0..<nFaces:
      let fBb = faceAabbs[fi]
      if not fBb.isValid:
        continue
      let fx0 = fBb.min.x + dx
      let fx1 = fBb.max.x + dx
      let fy0 = fBb.min.y + dy
      let fy1 = fBb.max.y + dy
      let fz0 = fBb.min.z + dz
      let fz1 = fBb.max.z + dz
      if fx1 <= ezBox.min.x or fx0 >= ezBox.max.x or
          fy1 <= ezBox.min.y or fy0 >= ezBox.max.y or
          fz1 <= ezBox.min.z or fz0 >= ezBox.max.z:
        continue
      var overlaps = false
      for tri in mesh.triangulateFace(fi):
        let ia = tri[0]
        let ib = tri[1]
        let ic = tri[2]
        if ia < mesh.verts.len and ib < mesh.verts.len and
            ic < mesh.verts.len and
            triOverlapsAabb(mesh.verts[ia] + shift,
              mesh.verts[ib] + shift, mesh.verts[ic] + shift, ezBox):
          overlaps = true
          break
      if overlaps:
        bump(faceSeverities, fi, fsCritical)
        hitFaces.add(fi)
    if hitFaces.len > 0:
      buildVolFailed = true
      issues.add(DfmIssue(
        check: "build_volume", severity: fsCritical,
        message: "part overlaps printer exclusion zone '" & ez.name &
          "' (" & ez.reason & ")",
        count: hitFaces.len, affectedFaces: hitFaces,
        locationMm: some([0.5 * (ez.xMinMm + ez.xMaxMm),
          0.5 * (ez.yMinMm + ez.yMaxMm), ez.zMinMm]),
        measuredValue: none(float), thresholdValue: none(float)))
  checks["build_volume"] = if buildVolFailed: dcsFail else: dcsPass

  # Check 7 (early): Bed Adhesion & Tipping Stability
  let bedEval = evaluatePartBedAdhesion(
    mesh, inv, layerH, faceNormals, faceAreas, faceZBounds)
  let zMin = bedEval.zMin
  let bedTol = bedEval.bedTol
  let isBedFace = bedEval.isBedFace
  let bedAreaVal = bedEval.bedArea
  let com = bedEval.com
  let hToW = bedEval.hToW
  let comInside = bedEval.comInside
  for fi, isBed in isBedFace:
    if isBed:
      bump(faceSeverities, fi, fsBedContact)
  stats.comMm = com.toArray
  stats.bedContactAreaMm2 = finiteOrZero(bedAreaVal)
  stats.heightToWidthRatio = finiteOrZero(hToW)
  var bedStatus = dcsPass
  if printer.tech == techFdm and not comInside:
    bedStatus = dcsFail
    var bedFaces: seq[int] = @[]
    for fi in 0..<nFaces:
      if isBedFace[fi]:
        bedFaces.add(fi)
    issues.add(DfmIssue(
      check: "bed_adhesion", severity: fsCritical,
      message: "center of mass (" & fmt2(com.x) & ", " & fmt2(com.y) &
        ", " & fmt2(com.z) &
        ") mm projects outside bed contact footprint — part will tip",
      count: 1, affectedFaces: bedFaces,
      locationMm: some(com.toArray), measuredValue: some(bedAreaVal),
      thresholdValue: none(float)))
  if printer.tech == techFdm:
    if bedAreaVal < 4.0:
      bedStatus = dcsFail
      var bedFaces: seq[int] = @[]
      for fi in 0..<nFaces:
        if isBedFace[fi]:
          bedFaces.add(fi)
      for fi in bedFaces:
        bump(faceSeverities, fi, fsCritical)
      issues.add(DfmIssue(
        check: "bed_adhesion", severity: fsCritical,
        message: "bed contact area is " & fmt2(bedAreaVal) &
          " mm^2 (< 4.0 mm^2; point/edge contact requires re-orientation or raft)",
        count: max(bedFaces.len, 1), affectedFaces: bedFaces,
        locationMm: some([com.x, com.y, zMin]),
        measuredValue: some(bedAreaVal), thresholdValue: some(4.0)))
    elif bedAreaVal < 100.0:
      if bedStatus == dcsPass:
        bedStatus = dcsWarn
      var bedFaces: seq[int] = @[]
      for fi in 0..<nFaces:
        if isBedFace[fi]:
          bedFaces.add(fi)
      issues.add(DfmIssue(
        check: "bed_adhesion", severity: fsWarning,
        message: "low bed contact area (" & fmt2(bedAreaVal) &
          " mm^2 < 100.0 mm^2); consider brim or re-orientation",
        count: 1, affectedFaces: bedFaces,
        locationMm: some([com.x, com.y, zMin]),
        measuredValue: some(bedAreaVal), thresholdValue: some(100.0)))
    let maxAspect =
      if printer.kinematics == kinBedslinger: 3.0 else: 4.0
    if hToW > maxAspect:
      if bedStatus == dcsPass:
        bedStatus = dcsWarn
      issues.add(DfmIssue(
        check: "bed_adhesion", severity: fsWarning,
        message: "tall/slender height-to-width ratio " & fmt2(hToW) &
          " exceeds " & fmt1(maxAspect) & " (" &
          printer.kinematics.kinematicsDebugName &
          "); risk of wobble or bed detachment",
        count: 1, affectedFaces: @[],
        locationMm: some(com.toArray), measuredValue: some(hToW),
        thresholdValue: some(maxAspect)))
  checks["bed_adhesion"] = bedStatus

  # Check 5: Bridge Spans vs Unsupported Ceilings
  let maxBridgeMm =
    if options.maxBridgeMm.isSome: options.maxBridgeMm.get
    else: fmin(printer.maxBridgeMm, material.maxBridgeMm)
  var isCeilingFace = newSeq[bool](nFaces)
  var isBridgeFace = newSeq[bool](nFaces)
  for fi in 0..<nFaces:
    if not isBedFace[fi] and faceNormals[fi].z < -0.98 and
        faceZBounds[fi][0] > zMin + bedTol:
      isCeilingFace[fi] = true
  var visitedCeiling = newSeq[bool](nFaces)
  var bridgeCount = 0
  var unsupportedCeilingCount = 0
  var bridgeStatus = dcsPass
  for startFi in 0..<nFaces:
    if not isCeilingFace[startFi] or visitedCeiling[startFi]:
      continue
    var cluster: seq[int] = @[]
    var queue: seq[int] = @[startFi]
    visitedCeiling[startFi] = true
    let zRef = mesh.faceCentroid(startFi).z
    while queue.len > 0:
      let cur = queue.pop()
      cluster.add(cur)
      let verts = mesh.faces[cur].verts
      for i in 0..<verts.len:
        let u = verts[i]
        let v = verts[(i + 1) mod verts.len]
        let ek = edgeKey(u, v)
        if adj.edgeFaces.hasKey(ek):
          for nf in adj.edgeFaces[ek]:
            if nf != cur and isCeilingFace[nf] and
                not visitedCeiling[nf] and
                abs(mesh.faceCentroid(nf).z - zRef) <= 0.1:
              visitedCeiling[nf] = true
              queue.add(nf)
    var clusterSet: HashSet[int]
    for fi in cluster:
      clusterSet.incl(fi)
    var clusterArea = 0.0
    for fi in cluster:
      clusterArea += faceAreas[fi]
    if clusterArea < 1e-4:
      continue
    var zSum = 0.0
    for fi in cluster:
      zSum += mesh.faceCentroid(fi).z
    let zC = zSum / float(cluster.len)
    var supportEdges: seq[(int, int)] = @[]
    var unsupportedEdges: seq[(int, int)] = @[]
    var allBoundaryVerts: HashSet[int]
    var unsupportedVerts: HashSet[int]
    for fi in cluster:
      let verts = mesh.faces[fi].verts
      for i in 0..<verts.len:
        let u = verts[i]
        let v = verts[(i + 1) mod verts.len]
        let ek = edgeKey(u, v)
        if not adj.edgeFaces.hasKey(ek):
          continue
        let inc = adj.edgeFaces[ek]
        var inCluster = 0
        for f in inc:
          if f in clusterSet:
            inc inCluster
        if inCluster != 1:
          continue
        allBoundaryVerts.incl(u)
        allBoundaryVerts.incl(v)
        var downwardSupported = false
        for adjF in inc:
          if adjF notin clusterSet and
              edgeIsDownwardSupportedByFace(mesh, adjF,
                faceNormals[adjF], u, v, zC, layerH):
            downwardSupported = true
            break
        if downwardSupported:
          supportEdges.add((u, v))
        else:
          unsupportedEdges.add((u, v))
          unsupportedVerts.incl(u)
          unsupportedVerts.incl(v)
    if printer.tech == techSls:
      for fi in cluster:
        isBridgeFace[fi] = true
        bump(faceSeverities, fi, fsBridge)
      bridgeCount += cluster.len
      continue
    let chains = buildEdgeChains(supportEdges)
    var isUnsupported = false
    var spanMm = 0.0
    if chains.len == 0:
      isUnsupported = true
    elif chains.len == 1:
      let chainVerts = chains[0][0]
      let isClosed = chains[0][1]
      if isClosed and unsupportedVerts.len == 0:
        var pts2d: seq[Pt2] = @[]
        for vi in allBoundaryVerts:
          if vi < mesh.verts.len:
            let p = mesh.verts[vi]
            pts2d.add((p.x, p.y))
        let hullC = convexHull2d(pts2d)
        spanMm =
          if hullC.len >= 3: minHullCaliperWidth(hullC) else: 0.0
      elif isClosed:
        isUnsupported = true
      else:
        var cPts: seq[Pt2] = @[]
        for vi in chainVerts:
          if vi < mesh.verts.len:
            let p = mesh.verts[vi]
            cPts.add((p.x, p.y))
        let supportHull = convexHull2d(cPts)
        var freeCornerOutside = supportHull.len < 3 or
          hullArea2d(supportHull) < 1e-6
        if not freeCornerOutside:
          for vi in unsupportedVerts:
            if vi < mesh.verts.len:
              let p = mesh.verts[vi]
              if not pointInConvexHull2d((p.x, p.y), supportHull,
                  0.5 * nozzleMm):
                freeCornerOutside = true
                break
        if isNearlyCollinear2d(cPts, 0.5) or freeCornerOutside:
          isUnsupported = true
        else:
          var maxD = 0.0
          for vi in unsupportedVerts:
            if vi < mesh.verts.len:
              let p = mesh.verts[vi]
              maxD = fmax(maxD, minDistToPoints2d((p.x, p.y), cPts))
          let chordGap =
            if cPts.len > 0:
              sqrt((cPts[^1].x - cPts[0].x) * (cPts[^1].x - cPts[0].x) +
                (cPts[^1].y - cPts[0].y) * (cPts[^1].y - cPts[0].y))
            else:
              0.0
          spanMm = fmax(2.0 * maxD, chordGap)
    else:
      var chainPts: seq[seq[Pt2]] = @[]
      for chain in chains:
        var pts: seq[Pt2] = @[]
        for vi in chain[0]:
          if vi < mesh.verts.len:
            let p = mesh.verts[vi]
            pts.add((p.x, p.y))
        chainPts.add(pts)
      var allSupportPts: seq[Pt2] = @[]
      for pts in chainPts:
        for p in pts:
          allSupportPts.add(p)
      let combinedHull = convexHull2d(allSupportPts)
      var freeCornerOutside = false
      if unsupportedVerts.len > 0:
        if combinedHull.len < 3 or hullArea2d(combinedHull) < 1e-6:
          freeCornerOutside = true
        else:
          for vi in unsupportedVerts:
            if vi < mesh.verts.len:
              let p = mesh.verts[vi]
              if not pointInConvexHull2d((p.x, p.y), combinedHull,
                  0.5 * nozzleMm):
                freeCornerOutside = true
                break
      if freeCornerOutside:
        isUnsupported = true
      var maxChainGap = 0.0
      for i in 0..<chainPts.len:
        var nearestFromI = Inf
        for j in 0..<chainPts.len:
          if i == j:
            continue
          let d = chainGap2d(chainPts[i], chainPts[j])
          if d < nearestFromI:
            nearestFromI = d
        if nearestFromI.isFinite and nearestFromI > maxChainGap:
          maxChainGap = nearestFromI
      var maxCeilingDist = 0.0
      var supportSegs: seq[SupportSeg] = @[]
      for pts in chainPts:
        if pts.len == 1:
          supportSegs.add(makeSupportSeg(pts[0], pts[0]))
        else:
          for i in 0..<(pts.len - 1):
            supportSegs.add(makeSupportSeg(pts[i], pts[i + 1]))
      let (segOrder, segNodes) = buildSegBvh(supportSegs)
      let distToChains = proc(q: Pt2): float =
        segBvhNearestDist(q, supportSegs, segOrder, segNodes)
      for (u, v) in unsupportedEdges:
        if u >= mesh.verts.len or v >= mesh.verts.len:
          continue
        let pa: Pt2 = (mesh.verts[u].x, mesh.verts[u].y)
        let pb: Pt2 = (mesh.verts[v].x, mesh.verts[v].y)
        let elen = sqrt((pb.x - pa.x) * (pb.x - pa.x) +
          (pb.y - pa.y) * (pb.y - pa.y))
        let segs =
          if elen > 2.0:
            clamp(int(ceil(elen / 2.0)), 2, 16)
          else:
            2
        for s in 0..segs:
          let t = float(s) / float(segs)
          let q: Pt2 = (pa.x + t * (pb.x - pa.x), pa.y + t * (pb.y - pa.y))
          let d = distToChains(q)
          if d.isFinite and d > maxCeilingDist:
            maxCeilingDist = d
      for fi in cluster:
        for tri in mesh.triangulateFace(fi):
          let ia = tri[0]
          let ib = tri[1]
          let ic = tri[2]
          if ia >= mesh.verts.len or ib >= mesh.verts.len or
              ic >= mesh.verts.len:
            continue
          let c3 = (mesh.verts[ia] + mesh.verts[ib] + mesh.verts[ic]) *
            (1.0 / 3.0)
          let d = distToChains((c3.x, c3.y))
          if d.isFinite and d > maxCeilingDist:
            maxCeilingDist = d
      spanMm = fmax(maxChainGap, 2.0 * maxCeilingDist)
    if isUnsupported:
      let sev =
        if clusterArea > 4.0 * nozzleMm * nozzleMm:
          fsCritical
        else:
          fsWarning
      for fi in cluster:
        bump(faceSeverities, fi, sev)
      unsupportedCeilingCount += cluster.len
      if sev == fsCritical:
        bridgeStatus = dcsFail
      elif bridgeStatus == dcsPass:
        bridgeStatus = dcsWarn
      let cPt = mesh.faceCentroid(cluster[0])
      issues.add(DfmIssue(
        check: "bridges", severity: sev,
        message: "unsupported downward ceiling / cantilever at z=" &
          fmt2(zC) & " mm (area " & fmt2(clusterArea) &
          " mm^2) requires supports",
        count: cluster.len, affectedFaces: cluster,
        locationMm: some(cPt.toArray),
        measuredValue: some(clusterArea), thresholdValue: some(0.0)))
    elif spanMm <= maxBridgeMm + 1e-4:
      for fi in cluster:
        isBridgeFace[fi] = true
        bump(faceSeverities, fi, fsBridge)
      bridgeCount += cluster.len
    else:
      let sev =
        if spanMm > 1.5 * maxBridgeMm or printer.tech == techMsla:
          fsCritical
        else:
          fsWarning
      for fi in cluster:
        bump(faceSeverities, fi, sev)
      if sev == fsCritical:
        bridgeStatus = dcsFail
      elif bridgeStatus == dcsPass:
        bridgeStatus = dcsWarn
      let cPt = mesh.faceCentroid(cluster[0])
      issues.add(DfmIssue(
        check: "bridges", severity: sev,
        message: "bridge span " & fmt2(spanMm) &
          " mm exceeds safe limit " & fmt2(maxBridgeMm) &
          " mm at z=" & fmt2(zC) & " mm",
        count: cluster.len, affectedFaces: cluster,
        locationMm: some(cPt.toArray), measuredValue: some(spanMm),
        thresholdValue: some(maxBridgeMm)))
  stats.bridgeFaceCount = bridgeCount
  stats.unsupportedCeilingCount = unsupportedCeilingCount
  checks["bridges"] = bridgeStatus

  # Check 3: Overhang Angles
  let limitDeg =
    if options.overhangDeg.isSome: options.overhangDeg.get
    else: fmin(printer.defaultOverhangDeg, material.maxOverhangDeg)
  if printer.tech == techSls or limitDeg >= 89.9:
    checks["overhangs"] = dcsPass
  else:
    let nzWarn = -sin(toRadians(limitDeg))
    let nzCrit = -sin(toRadians(fmin(limitDeg + 15.0, 85.0)))
    var ohFaces: seq[int] = @[]
    var ohArea = 0.0
    var ohCritArea = 0.0
    var worstNz = 0.0
    for fi in 0..<nFaces:
      if isBedFace[fi] or isBridgeFace[fi] or isCeilingFace[fi]:
        continue
      let nz = faceNormals[fi].z
      if nz < nzWarn:
        let area = faceAreas[fi]
        ohFaces.add(fi)
        ohArea += area
        if nz < worstNz:
          worstNz = nz
        if nz < nzCrit:
          ohCritArea += area
          bump(faceSeverities, fi, fsCritical)
        else:
          bump(faceSeverities, fi, fsWarning)
    stats.overhangFaceCount = ohFaces.len
    stats.overhangAreaMm2 = finiteOrZero(ohArea)
    let minSigArea = fmin(layerH * nozzleMm, 1.0)
    if ohFaces.len == 0 or (ohArea < 1.0 and ohArea < minSigArea):
      checks["overhangs"] = dcsPass
    else:
      let worstDeg = arcsin(clamp(-worstNz, -1.0, 1.0)) * 180.0 / PI
      if ohCritArea >= 4.0:
        checks["overhangs"] = dcsFail
        issues.add(DfmIssue(
          check: "overhangs", severity: fsCritical,
          message: "severe overhangs up to " & fmt1(worstDeg) &
            " deg from vertical (limit " & fmt1(limitDeg) & " deg, " &
            fmt2(ohArea) & " mm^2 across " & $ohFaces.len & " faces)",
          count: ohFaces.len, affectedFaces: ohFaces,
          locationMm: none(array[3, float]),
          measuredValue: some(worstDeg), thresholdValue: some(limitDeg)))
      else:
        checks["overhangs"] = dcsWarn
        issues.add(DfmIssue(
          check: "overhangs", severity: fsWarning,
          message: "moderate overhangs up to " & fmt1(worstDeg) &
            " deg from vertical (limit " & fmt1(limitDeg) & " deg, " &
            fmt2(ohArea) & " mm^2)",
          count: ohFaces.len, affectedFaces: ohFaces,
          locationMm: none(array[3, float]),
          measuredValue: some(worstDeg), thresholdValue: some(limitDeg)))

  # Check 4: Floating Islands
  if printer.tech == techSls:
    checks["floating_islands"] = dcsPass
  else:
    var islandFaces: HashSet[int]
    var islandLocations: seq[array[3, float]] = @[]
    var plateauZLevels: seq[float] = @[]
    # Prong A: Vertex-Plateau Local Z-Minima
    let nVerts = mesh.verts.len
    var dsu = newSeq[int](nVerts)
    for i in 0..<nVerts:
      dsu[i] = i
    for (uv, _) in adj.edgeFaces.pairs:
      let u = uv[0]
      let v = uv[1]
      if u < nVerts and v < nVerts and
          abs(mesh.verts[u].z - mesh.verts[v].z) <= 1e-4:
        localDsuUnion(dsu, u, v)
    var plateauVerts: Table[int, seq[int]]
    for vi in 0..<nVerts:
      let root = localDsuFind(dsu, vi)
      plateauVerts.mgetOrPut(root, @[]).add(vi)
    var vertNeighborsA: seq[seq[int]] = newSeq[seq[int]](nVerts)
    for (uv, _) in adj.edgeFaces.pairs:
      let u = uv[0]
      let v = uv[1]
      if u < nVerts and v < nVerts:
        vertNeighborsA[u].add(v)
        vertNeighborsA[v].add(u)
    var vertFacesA: seq[seq[int]] = newSeq[seq[int]](nVerts)
    for fi, f in mesh.faces:
      for vi in f.verts:
        if vi < nVerts:
          vertFacesA[vi].add(fi)
    for pVerts in plateauVerts.values:
      var zP = Inf
      for vi in pVerts:
        zP = fmin(zP, mesh.verts[vi].z)
      if zP <= zMin + bedTol:
        continue
      let rootP = localDsuFind(dsu, pVerts[0])
      var hasLowerNeighbor = false
      for vi in pVerts:
        for nb in vertNeighborsA[vi]:
          if localDsuFind(dsu, nb) != rootP and
              mesh.verts[nb].z < zP - 1e-4:
            hasLowerNeighbor = true
            break
        if hasLowerNeighbor:
          break
      var hasDownwardFace = false
      for vi in pVerts:
        for fi in vertFacesA[vi]:
          if faceNormals[fi].z < -1e-3:
            hasDownwardFace = true
            break
        if hasDownwardFace:
          break
      if not hasLowerNeighbor and hasDownwardFace:
        plateauZLevels.add(zP)
        var sumX = 0.0
        var sumY = 0.0
        for vi in pVerts:
          sumX += mesh.verts[vi].x
          sumY += mesh.verts[vi].y
          for fi in vertFacesA[vi]:
            islandFaces.incl(fi)
        let invLen = 1.0 / float(pVerts.len)
        islandLocations.add([sumX * invLen, sumY * invLen, zP])
    # Prong B: 2D Slice Contours
    let zMax = inv.bboxMax[2]
    if sz > layerH * 0.5:
      var zSched: seq[float] = @[]
      let dzStepRaw =
        if options.sliceStepMm.isSome: options.sliceStepMm.get
        else: clamp(sz / 48.0, layerH * 2.0, 2.5)
      let dzStep = fmax(dzStepRaw, 0.05)
      zSched.add(zMin + 0.25 * layerH)
      var zCur = zMin + dzStep
      while zCur < zMax - 1e-4 and zSched.len < 96:
        zSched.add(zCur)
        zCur += dzStep
      for zp in plateauZLevels:
        let zAbove = zp + 0.25 * layerH
        if zAbove > zMin + 1e-4 and zAbove < zMax - 1e-4:
          zSched.add(zAbove)
      for fi in 0..<nFaces:
        if abs(faceNormals[fi].z) > 0.98:
          let zAbove = faceZBounds[fi][0] + 0.25 * layerH
          if zAbove > zMin + 1e-4 and zAbove < zMax - 1e-4:
            zSched.add(zAbove)
      zSched.sort(proc(a, b: float): int = totalCmp(a, b))
      var dedupZ: seq[float] = @[]
      for z in zSched:
        if dedupZ.len == 0 or abs(z - dedupZ[^1]) > 1e-3:
          dedupZ.add(z)
        if dedupZ.len >= 128:
          break
      let supportTol = fmax(0.5 * nozzleMm, 0.15)
      var prevZ = if dedupZ.len > 0: dedupZ[0] else: zMin
      var prevLoops: seq[SliceLoop] =
        if dedupZ.len > 0: extractSliceLoops(mesh, dedupZ[0]) else: @[]
      for zi in 1..<dedupZ.len:
        let zk = dedupZ[zi]
        let curLoops = extractSliceLoops(mesh, zk)
        var refineLoopsCache: Option[seq[SliceLoop]] = none(seq[SliceLoop])
        for lp in curLoops:
          if lp.isHole or lp.pts.len < 3:
            continue
          if not isLoopSupportedByPrev(lp, curLoops, prevLoops, supportTol):
            var supportedAtLayer = false
            if zk - prevZ > layerH + 1e-6:
              let zRef = fmax(zk - layerH, zMin + 0.25 * layerH)
              if refineLoopsCache.isNone:
                refineLoopsCache = some(extractSliceLoops(mesh, zRef))
              supportedAtLayer = isLoopSupportedByPrev(
                lp, curLoops, refineLoopsCache.get, supportTol)
            if not supportedAtLayer:
              for fi in lp.faceIndices:
                islandFaces.incl(fi)
              if lp.pts.len > 0:
                islandLocations.add([lp.pts[0].x, lp.pts[0].y, zk])
        prevLoops = curLoops
        prevZ = zk
    if islandFaces.len == 0:
      checks["floating_islands"] = dcsPass
    else:
      for fi in islandFaces:
        bump(faceSeverities, fi, fsCritical)
      let islandCount = max(islandLocations.len, 1)
      stats.floatingIslandCount = islandCount
      var affected: seq[int] = @[]
      for fi in islandFaces:
        affected.add(fi)
      affected.sort()
      checks["floating_islands"] = dcsFail
      issues.add(DfmIssue(
        check: "floating_islands", severity: fsCritical,
        message: "detected " & $islandCount &
          " floating island region(s) disconnected from underlying layers/bed",
        count: islandCount, affectedFaces: affected,
        locationMm:
          if islandLocations.len > 0: some(islandLocations[0])
          else: none(array[3, float]),
        measuredValue: some(float(islandCount)),
        thresholdValue: some(0.0)))

  # Check 6: Minimum Wall Thickness (5-Ray Cone BVH)
  let minWall =
    if options.minWallMm.isSome: options.minWallMm.get
    else: fmax(printer.minWallMm, material.minWallMm)
  if options.skipWallThickness:
    checks["wall_thickness"] = dcsSkipped
  else:
    let triBvh = buildTriBvh(mesh)
    let coneAngle = toRadians(12.0)
    let cosA = cos(coneAngle)
    let sinA = sin(coneAngle)
    let cos20 = cos(toRadians(20.0))
    let edgeMargin = 1.05 * minWall
    let largeFaceAreaThresh = (4.0 * minWall) * (4.0 * minWall)
    var extraSampleBudget = 4096
    let (patches, faceToPatch) =
      buildPlanarPatches(mesh, adj, faceNormals, faceAreas)
    var vertFacesW: seq[seq[int]] = newSeq[seq[int]](mesh.verts.len)
    for fi, f in mesh.faces:
      for vi in f.verts:
        if vi < mesh.verts.len:
          vertFacesW[vi].add(fi)
    var vertNeighborsW: seq[seq[(int, float)]] =
      newSeq[seq[(int, float)]](mesh.verts.len)
    for (uv, _) in adj.edgeFaces.pairs:
      let u = uv[0]
      let v = uv[1]
      if u < mesh.verts.len and v < mesh.verts.len and u != v:
        let len = (mesh.verts[v] - mesh.verts[u]).len
        if len.isFinite:
          vertNeighborsW[u].add((v, len))
          vertNeighborsW[v].add((u, len))
    var tFaceMin = newSeq[float](nFaces)
    for t in mitems(tFaceMin):
      t = Inf
    var samplePts: seq[(Vec3, int)] = @[]
    for patchIdx, patch in patches:
      let nOut = patch.normal
      if not nOut.isFinite or nOut.lenSq < 0.5 or patch.area < 1e-6:
        continue
      let inward = -nOut
      let (uAxisB, vAxisB) = orthoBasis(inward)
      let dirs: array[5, Vec3] = [
        inward,
        (inward * cosA + uAxisB * sinA).normalized,
        (inward * cosA - uAxisB * sinA).normalized,
        (inward * cosA + vAxisB * sinA).normalized,
        (inward * cosA - vAxisB * sinA).normalized,
      ]
      let patchTris = collectPatchTriangles(mesh, patch)
      if patchTris.len == 0:
        continue
      samplePts.setLen(0)
      # Tier A: primary + grid samples
      var primarySample: (Vec3, int)
      if patch.faces.len == 1 and
          mesh.faces[patch.faces[0]].verts.len <= 4:
        let fi = patch.faces[0]
        primarySample = (mesh.faceCentroid(fi), fi)
      else:
        var bestD = -1.0
        var bestArea2 = -1.0
        var bestOpt: Option[(Vec3, int)] = none((Vec3, int))
        for tri in patchTris:
          let c3 = (tri.va + tri.vb + tri.vc) * (1.0 / 3.0)
          let c2: Pt2 = ((tri.a2.x + tri.b2.x + tri.c2.x) / 3.0,
            (tri.a2.y + tri.b2.y + tri.c2.y) / 3.0)
          let dBnd = minDistToPatchBoundary2d(c2, patch.boundaryEdges)
          let keyD = fmin(dBnd, edgeMargin)
          if keyD > bestD + 1e-9 or
              (abs(keyD - bestD) <= 1e-9 and tri.area2 > bestArea2):
            bestD = keyD
            bestArea2 = tri.area2
            bestOpt = some((c3, tri.faceIdx))
        if bestOpt.isSome:
          primarySample = bestOpt.get
        else:
          let fi = patch.faces[0]
          primarySample = (mesh.faceCentroid(fi), fi)
      pushUniqueSample(samplePts, primarySample[0], primarySample[1])
      if patch.area > largeFaceAreaThresh and extraSampleBudget > 0:
        let added = collectPatchInteriorSamples(
          patch, patchTris, minWall, min(extraSampleBudget, 25), samplePts)
        extraSampleBudget = max(extraSampleBudget - added, 0)
      # Tier B: narrow-region / razor fallback per-face centroids
      for fi in patch.faces:
        if faceAreas[fi] < 1e-6:
          continue
        let c3 = mesh.faceCentroid(fi)
        let dVec = c3 - patch.origin
        let c2: Pt2 = (dVec.dot(patch.uAxis), dVec.dot(patch.vAxis))
        let nearest =
          nearestPatchBoundaryEdge2d(c2, patch.boundaryEdges)
        if nearest.isNone:
          continue
        let (nearestBe, dBnd) = nearest.get
        if dBnd < edgeMargin:
          var isRazorConvex = false
          if nearestBe.adjFace.isSome:
            let af = nearestBe.adjFace.get
            isRazorConvex =
              isConvexBoundaryEdge(mesh, nOut, nearestBe,
                faceNormals[af]) and
              nOut.dot(faceNormals[af]) <= -cos20
          if isRazorConvex or
              localPatchWidth2d(patch, c2, nearestBe, dBnd) <
                2.0 * minWall:
            pushUniqueSample(samplePts, c3, fi)
      # Tier C: razor-edge probes
      for be in patch.boundaryEdges:
        if be.adjFace.isNone:
          continue
        let af = be.adjFace.get
        if not isConvexBoundaryEdge(mesh, nOut, be, faceNormals[af]):
          continue
        let directRazor = nOut.dot(faceNormals[af]) <= -cos20
        let bluntRazor = (not directRazor) and
          isBluntRazorBoundaryEdge(mesh, patches, patchIdx, be, nOut,
            minWall, cos20)
        if not directRazor and not bluntRazor:
          continue
        let ex = be.b2.x - be.a2.x
        let ey = be.b2.y - be.a2.y
        let elen = sqrt(ex * ex + ey * ey)
        if elen < 1e-9:
          continue
        let mid2: Pt2 = (0.5 * (be.a2.x + be.b2.x),
          0.5 * (be.a2.y + be.b2.y))
        let inward2: Pt2 = (-ey / elen, ex / elen)
        let probeDs: array[2, float] =
          if bluntRazor: [0.15 * minWall, 0.5 * minWall]
          else: [0.5 * minWall, 0.15 * minWall]
        for probeD in probeDs:
          let q: Pt2 = (mid2.x + inward2.x * probeD,
            mid2.y + inward2.y * probeD)
          let found = findPtInPatchTris(q, patchTris)
          if found.isSome:
            pushUniqueSample(samplePts, found.get[0], found.get[1])
            break
      # Tier D: vertex tip probes
      collectPatchVertexTipSamples(
        mesh, patchIdx, patch, patchTris, vertFacesW, vertNeighborsW,
        faceToPatch, faceNormals, cos20, minWall, 32, samplePts)
      for (origin, ownerFi) in samplePts:
        for dir in dirs:
          let hitOpt = raycastMinT(triBvh, origin, dir, 1e-7,
            some(ownerFi))
          if hitOpt.isSome:
            let hit = hitOpt.get
            if hit.faceIdx < nFaces and
                faceToPatch[hit.faceIdx] == patchIdx:
              continue
            if dir.dot(hit.normal) <= 0.25 or
                nOut.dot(hit.normal) >= -0.25:
              continue
            if hit.t < minWall and isWatertightOk and
                inv.signedVolume > 0.0 and
                nOut.dot(hit.normal) > -cos20 and
                (isConvexCornerSelfHit(mesh, patches, faceToPatch,
                    patchIdx, origin, hit, minWall) or
                  isConvexApexSelfHit(mesh, patches, faceToPatch,
                    patchIdx, origin, hit, minWall)):
              continue
            if hit.t < tFaceMin[ownerFi]:
              tFaceMin[ownerFi] = hit.t
    var thinCritFaces: seq[int] = @[]
    var thinWarnFaces: seq[int] = @[]
    var minWallMeasured = Inf
    for fi, tMin in tFaceMin:
      if tMin.isFinite:
        if tMin < minWallMeasured:
          minWallMeasured = tMin
        if tMin < minWall:
          if tMin < 0.5 * minWall:
            bump(faceSeverities, fi, fsCritical)
            thinCritFaces.add(fi)
          else:
            bump(faceSeverities, fi, fsWarning)
            thinWarnFaces.add(fi)
    stats.minWallMeasuredMm =
      if minWallMeasured.isFinite: some(minWallMeasured)
      else: none(float)
    let totalThin = thinCritFaces.len + thinWarnFaces.len
    stats.thinWallFaceCount = totalThin
    if totalThin == 0:
      checks["wall_thickness"] = dcsPass
    elif thinCritFaces.len > 0:
      checks["wall_thickness"] = dcsFail
      var allThin = thinCritFaces
      for fi in thinWarnFaces:
        allThin.add(fi)
      issues.add(DfmIssue(
        check: "wall_thickness", severity: fsCritical,
        message: "critically thin walls detected: min " &
          fmt3(if stats.minWallMeasuredMm.isSome:
            stats.minWallMeasuredMm.get else: 0.0) &
          " mm < " & fmt2(minWall) & " mm limit (" &
          $allThin.len & " faces)",
        count: allThin.len, affectedFaces: allThin,
        locationMm: none(array[3, float]),
        measuredValue: stats.minWallMeasuredMm,
        thresholdValue: some(minWall)))
    else:
      checks["wall_thickness"] = dcsWarn
      issues.add(DfmIssue(
        check: "wall_thickness", severity: fsWarning,
        message: "thin walls detected: min " &
          fmt3(if stats.minWallMeasuredMm.isSome:
            stats.minWallMeasuredMm.get else: 0.0) &
          " mm < " & fmt2(minWall) & " mm recommended (" &
          $thinWarnFaces.len & " faces)",
        count: thinWarnFaces.len, affectedFaces: thinWarnFaces,
        locationMm: none(array[3, float]),
        measuredValue: stats.minWallMeasuredMm,
        thresholdValue: some(minWall)))

  # Check 8: Clearance (single mesh -> Pass)
  checks["clearance"] = dcsPass

  # Check 9: Material Compatibility & AMS/MMU Swaps / Purge / Mass / Time
  var matStatus = dcsPass
  var usedMats: HashSet[int]
  for f in mesh.faces:
    usedMats.incl(int(f.matId))
  let uniqueMats = max(usedMats.len, 1)
  stats.uniqueMaterials = uniqueMats
  if material.tech != printer.tech:
    matStatus = dcsFail
    issues.add(DfmIssue(
      check: "material_and_swaps", severity: fsCritical,
      message: "material '" & material.id & "' (" &
        material.tech.techDebugName &
        ") is incompatible with printer '" & printer.id & "' (" &
        printer.tech.techDebugName & ")",
      count: 1, affectedFaces: @[],
      locationMm: none(array[3, float]), measuredValue: none(float),
      thresholdValue: none(float)))
  if material.requiresEnclosure and not printer.enclosed:
    if matStatus == dcsPass:
      matStatus = dcsWarn
    issues.add(DfmIssue(
      check: "material_and_swaps", severity: fsWarning,
      message: "material '" & material.id &
        "' requires an enclosed chamber to prevent warping ('" &
        printer.id & "' is open-frame)",
      count: 1, affectedFaces: @[],
      locationMm: none(array[3, float]), measuredValue: none(float),
      thresholdValue: none(float)))
  if material.requiresHardenedNozzle and not printer.hardenedNozzle:
    if matStatus == dcsPass:
      matStatus = dcsWarn
    issues.add(DfmIssue(
      check: "material_and_swaps", severity: fsWarning,
      message: "abrasive material '" & material.id &
        "' requires a hardened nozzle ('" & printer.id &
        "' ships with stock brass/stainless)",
      count: 1, affectedFaces: @[],
      locationMm: none(array[3, float]), measuredValue: none(float),
      thresholdValue: none(float)))
  if uniqueMats > printer.multiMaterialSlots:
    var sev: FaceSeverity
    if printer.tech == techFdm:
      if matStatus == dcsPass:
        matStatus = dcsWarn
      sev = fsWarning
    else:
      matStatus = dcsFail
      sev = fsCritical
    issues.add(DfmIssue(
      check: "material_and_swaps", severity: sev,
      message: "mesh uses " & $uniqueMats &
        " materials, exceeding " & $printer.multiMaterialSlots &
        " multi-material slot(s) on '" & printer.id & "'",
      count: uniqueMats, affectedFaces: @[],
      locationMm: none(array[3, float]),
      measuredValue: some(float(uniqueMats)),
      thresholdValue: some(float(printer.multiMaterialSlots))))
  var numLayers = int(ceil(sz / layerH))
  numLayers = clamp(numLayers, 1, 50_000)
  let effLayerH =
    if numLayers == 50_000 and sz > 0.0: sz / 50_000.0 else: layerH
  var layerMats: seq[seq[int]] = newSeq[seq[int]](numLayers)
  for fi, f in mesh.faces:
    let fz0 = faceZBounds[fi][0]
    let fz1 = faceZBounds[fi][1]
    let l0 = clamp(int(floor((fz0 - zMin) / effLayerH)), 0, numLayers - 1)
    let l1 = clamp(int(floor((fz1 - zMin) / effLayerH)), 0, numLayers - 1)
    for lmIdx in l0..l1:
      if int(f.matId) notin layerMats[lmIdx]:
        layerMats[lmIdx].add(int(f.matId))
  var swaps = 0
  var activeMat: Option[int] = none(int)
  for lm in mitems(layerMats):
    if lm.len == 0:
      continue
    lm.sort()
    let k = lm.len
    if activeMat.isNone:
      swaps += k - 1
      activeMat = some(lm[^1])
    else:
      let cur = activeMat.get
      if cur in lm:
        if k > 1:
          swaps += k - 1
          var nxt = cur
          for m in lm:
            if m != cur:
              nxt = m
              break
          activeMat = some(nxt)
      else:
        swaps += k
        activeMat = some(lm[^1])
  stats.amsSwapCount = swaps
  let (purgeVolPerSwap, swapTimeS) =
    if uniqueMats <= 1 or not printer.purge.supported:
      (0.0, 0.0)
    elif printer.toolheads >= uniqueMats:
      (printer.purge.purgeVolumeMm3PerSwap, printer.purge.swapTimeS)
    elif printer.toolheads > 1:
      (450.0, 55.0)
    else:
      (printer.purge.purgeVolumeMm3PerSwap, printer.purge.swapTimeS)
  let purgeMassG = float(swaps) * purgeVolPerSwap * 1e-3 *
    material.densityGCm3
  let shellVol = fmin(inv.surfaceArea *
    (float(max(options.wallLoops, 1)) * nozzleMm), inv.volume)
  let extrudedVol =
    if printer.tech == techFdm:
      shellVol + fmax(inv.volume - shellVol, 0.0) *
        clamp(options.infillRatio, 0.05, 1.0)
    else:
      inv.volume
  let partMassG = extrudedVol * 1e-3 * material.densityGCm3
  let printTimeMin =
    case printer.tech
    of techFdm:
      extrudedVol / (fmax(material.maxVolumetricFlowMm3S, 1.0) * 0.65) /
        60.0 + float(numLayers) * 1.2 / 60.0
    of techMsla:
      float(numLayers) * 3.5 / 60.0
    of techSls:
      float(numLayers) * 8.0 / 60.0
  let swapTimeMin = float(swaps) * swapTimeS / 60.0
  stats.partMassG = finiteOrZero(partMassG)
  stats.purgeMassG = finiteOrZero(purgeMassG)
  stats.totalMassG = finiteOrZero(partMassG + purgeMassG)
  stats.printTimeMin = finiteOrZero(printTimeMin)
  stats.swapTimeMin = finiteOrZero(swapTimeMin)
  stats.totalTimeMin = finiteOrZero(printTimeMin + swapTimeMin)
  if purgeMassG > 0.5 * partMassG and swaps > 10:
    if matStatus == dcsPass:
      matStatus = dcsWarn
    issues.add(DfmIssue(
      check: "material_and_swaps", severity: fsWarning,
      message: "high AMS/MMU purge waste: " & fmt1(purgeMassG) &
        " g purge for " & fmt1(partMassG) & " g part across " &
        $swaps & " swaps",
      count: swaps, affectedFaces: @[],
      locationMm: none(array[3, float]),
      measuredValue: some(purgeMassG),
      thresholdValue: some(0.5 * partMassG)))
  checks["material_and_swaps"] = matStatus
  var printable = true
  for iss in issues:
    if iss.severity == fsCritical:
      printable = false
      break
  DfmReport(
    printable: printable, printerId: printer.id,
    materialId: material.id, checks: checks, issues: issues,
    stats: stats, faceSeverities: faceSeverities)

proc auditScene*(
    parts: seq[PrintPart], printer: PrinterProfile,
    material: MaterialProfile, options: DfmOptions,
): DfmReport =
  ## Port of `audit_scene` on the placed-parts view.
  if parts.len == 0:
    return auditMesh(newPolyMesh(), printer, material, options)
  var hasInvalidPart = false
  for part in parts:
    for v in part.mesh.verts:
      if not v.isFinite:
        hasInvalidPart = true
        break
    if hasInvalidPart:
      break
    for f in part.mesh.faces:
      for vi in f.verts:
        if vi >= part.mesh.verts.len:
          hasInvalidPart = true
          break
      if hasInvalidPart:
        break
  if hasInvalidPart:
    var totalFaces = 0
    for part in parts:
      totalFaces += part.mesh.faces.len
    var checks = initTable[string, DfmCheckStatus]()
    checks["watertight"] = dcsFail
    for key in ["build_volume", "overhangs", "floating_islands",
        "bridges", "wall_thickness", "bed_adhesion", "clearance",
        "material_and_swaps"]:
      checks[key] = dcsSkipped
    var sevs = newSeq[FaceSeverity](totalFaces)
    for s in mitems(sevs):
      s = fsCritical
    return DfmReport(
      printable: false, printerId: printer.id, materialId: material.id,
      checks: checks,
      issues: @[DfmIssue(
        check: "watertight", severity: fsCritical,
        message: "scene contains non-finite vertex coordinates or out-of-bounds vertex indices",
        count: max(totalFaces, 1), affectedFaces: @[],
        locationMm: none(array[3, float]), measuredValue: none(float),
        thresholdValue: none(float))],
      stats: defaultPrintStats(), faceSeverities: sevs)
  var emptyPartNames: seq[string] = @[]
  var merged = newPolyMesh()
  type PartRange = object
    name: string
    mesh: PolyMesh
    start: int
    finish: int
    bb: Aabb
  var partRanges: seq[PartRange] = @[]
  for part in parts:
    if part.mesh.verts.len == 0 or part.mesh.faces.len == 0:
      emptyPartNames.add(part.name)
      continue
    let start = merged.faces.len
    merged.appendMesh(part.mesh)
    let finish = merged.faces.len
    partRanges.add(PartRange(
      name: part.name, mesh: part.mesh, start: start, finish: finish,
      bb: part.mesh.aabb))
  var report = auditMesh(merged, printer, material, options)
  if emptyPartNames.len > 0:
    report.checks["watertight"] = dcsFail
    report.issues.add(DfmIssue(
      check: "watertight", severity: fsCritical,
      message: "scene contains empty part(s) with no vertices or faces: " &
        emptyPartNames.join(", "),
      count: emptyPartNames.len, affectedFaces: @[],
      locationMm: none(array[3, float]), measuredValue: none(float),
      thresholdValue: none(float)))
    if partRanges.len < 2:
      report.checks["clearance"] = dcsSkipped
    report.printable = false
  if partRanges.len < 2:
    return report
  let minClearance =
    if options.minClearanceMm.isSome: options.minClearanceMm.get
    else: fmax(printer.minClearanceMm, material.minClearanceMm)
  var minDistSeen = Inf
  var clearanceStatus = dcsPass
  for i in 0..<partRanges.len:
    for j in (i + 1)..<partRanges.len:
      let pa = partRanges[i]
      let pb = partRanges[j]
      if not pa.bb.isValid or not pb.bb.isValid:
        continue
      let gx = fmax(fmax(pa.bb.min.x - pb.bb.max.x,
        pb.bb.min.x - pa.bb.max.x), 0.0)
      let gy = fmax(fmax(pa.bb.min.y - pb.bb.max.y,
        pb.bb.min.y - pa.bb.max.y), 0.0)
      let gz = fmax(fmax(pa.bb.min.z - pb.bb.max.z,
        pb.bb.min.z - pa.bb.max.z), 0.0)
      let aabbDist = sqrt(gx * gx + gy * gy + gz * gz)
      if aabbDist > minClearance + 1.0 and aabbDist > minDistSeen:
        continue
      let rep = clearance(pa.mesh, pb.mesh)
      if rep.minDistance < minDistSeen:
        minDistSeen = rep.minDistance
      if rep.intersecting:
        clearanceStatus = dcsFail
        var affected: seq[int] = @[]
        collectOverlappingFaces(pa.mesh, pa.start, pb.bb, 0.5, affected)
        collectOverlappingFaces(pb.mesh, pb.start, pa.bb, 0.5, affected)
        for fi in affected:
          bump(report.faceSeverities, fi, fsCritical)
        report.issues.add(DfmIssue(
          check: "clearance", severity: fsCritical,
          message: "parts '" & pa.name & "' and '" & pb.name &
            "' intersect (collision)",
          count: max(affected.len, 1), affectedFaces: affected,
          locationMm: some(rep.closestA),
          measuredValue: some(0.0), thresholdValue: some(minClearance)))
      elif rep.minDistance < minClearance:
        var sev: FaceSeverity
        if rep.minDistance < 0.5 * minClearance:
          clearanceStatus = dcsFail
          sev = fsCritical
        else:
          if clearanceStatus == dcsPass:
            clearanceStatus = dcsWarn
          sev = fsWarning
        let pad = minClearance + 0.5
        var affected: seq[int] = @[]
        collectOverlappingFaces(pa.mesh, pa.start, pb.bb, pad, affected)
        collectOverlappingFaces(pb.mesh, pb.start, pa.bb, pad, affected)
        for fi in affected:
          bump(report.faceSeverities, fi, sev)
        report.issues.add(DfmIssue(
          check: "clearance", severity: sev,
          message: "clearance between '" & pa.name & "' and '" &
            pb.name & "' is " & fmt3(rep.minDistance) &
            " mm (< " & fmt2(minClearance) & " mm limit)",
          count: max(affected.len, 1), affectedFaces: affected,
          locationMm: some(rep.closestA),
          measuredValue: some(rep.minDistance),
          thresholdValue: some(minClearance)))
  report.stats.minPartClearanceMm =
    if minDistSeen.isFinite: some(minDistSeen) else: none(float)
  report.checks["clearance"] = clearanceStatus
  if printer.tech == techFdm:
    let layerH = fmax(
      if options.layerHeightMm.isSome: options.layerHeightMm.get
      else: printer.defaultLayerHeightMm, 0.01)
    let maxAspect =
      if printer.kinematics == kinBedslinger: 3.0 else: 4.0
    var sceneBedStatus = report.checks.getOrDefault(
      "bed_adhesion", dcsPass)
    for pr in partRanges:
      let partMesh = pr.mesh
      if partMesh.verts.len == 0 or partMesh.faces.len == 0:
        continue
      var invalid = false
      for v in partMesh.verts:
        if not v.isFinite:
          invalid = true
          break
      if invalid:
        continue
      for f in partMesh.faces:
        for vi in f.verts:
          if vi >= partMesh.verts.len:
            invalid = true
            break
      if invalid:
        continue
      let partInv = compute(partMesh)
      let pnFaces = partMesh.faces.len
      var pNormals: seq[Vec3] = @[]
      var pAreas: seq[float] = @[]
      var pZBounds: seq[(float, float)] = @[]
      for fi in 0..<pnFaces:
        pNormals.add(partMesh.faceNormal(fi))
        pAreas.add(partMesh.faceArea(fi))
        var fBb = emptyAabb()
        for vi in partMesh.faces[fi].verts:
          if vi < partMesh.verts.len:
            fBb.includePoint(partMesh.verts[vi])
        let zp: (float, float) =
          if fBb.isValid: (fBb.min.z, fBb.max.z) else: (0.0, 0.0)
        pZBounds.add(zp)
      let peval = evaluatePartBedAdhesion(
        partMesh, partInv, layerH, pNormals, pAreas, pZBounds)
      var partBedFaces: seq[int] = @[]
      for fi in 0..<pnFaces:
        if peval.isBedFace[fi]:
          partBedFaces.add(pr.start + fi)
      if not peval.comInside:
        sceneBedStatus = dcsFail
        for fi in partBedFaces:
          bump(report.faceSeverities, fi, fsCritical)
        report.issues.add(DfmIssue(
          check: "bed_adhesion", severity: fsCritical,
          message: "part '" & pr.name & "' center of mass (" &
            fmt2(peval.com.x) & ", " & fmt2(peval.com.y) & ", " &
            fmt2(peval.com.z) &
            ") mm projects outside its own bed contact footprint — part will tip",
          count: 1, affectedFaces: partBedFaces,
          locationMm: some(peval.com.toArray),
          measuredValue: some(peval.bedArea),
          thresholdValue: none(float)))
      if peval.bedArea < 4.0:
        sceneBedStatus = dcsFail
        for fi in partBedFaces:
          bump(report.faceSeverities, fi, fsCritical)
        report.issues.add(DfmIssue(
          check: "bed_adhesion", severity: fsCritical,
          message: "part '" & pr.name & "' bed contact area is " &
            fmt2(peval.bedArea) &
            " mm^2 (< 4.0 mm^2; requires re-orientation or raft)",
          count: max(partBedFaces.len, 1),
          affectedFaces: partBedFaces,
          locationMm: some([peval.com.x, peval.com.y, peval.zMin]),
          measuredValue: some(peval.bedArea),
          thresholdValue: some(4.0)))
      elif peval.bedArea < 100.0:
        if sceneBedStatus == dcsPass:
          sceneBedStatus = dcsWarn
        report.issues.add(DfmIssue(
          check: "bed_adhesion", severity: fsWarning,
          message: "part '" & pr.name &
            "' has low bed contact area (" & fmt2(peval.bedArea) &
            " mm^2 < 100.0 mm^2); consider brim or re-orientation",
          count: 1, affectedFaces: partBedFaces,
          locationMm: some([peval.com.x, peval.com.y, peval.zMin]),
          measuredValue: some(peval.bedArea),
          thresholdValue: some(100.0)))
      if peval.hToW > maxAspect:
        if sceneBedStatus == dcsPass:
          sceneBedStatus = dcsWarn
        report.issues.add(DfmIssue(
          check: "bed_adhesion", severity: fsWarning,
          message: "part '" & pr.name &
            "' tall/slender height-to-width ratio " & fmt2(peval.hToW) &
            " exceeds " & fmt1(maxAspect) & " (" &
            printer.kinematics.kinematicsDebugName & ")",
          count: 1, affectedFaces: @[],
          locationMm: some(peval.com.toArray),
          measuredValue: some(peval.hToW),
          thresholdValue: some(maxAspect)))
    report.checks["bed_adhesion"] = sceneBedStatus
  var printable = true
  for iss in report.issues:
    if iss.severity == fsCritical:
      printable = false
      break
  report.printable = printable
  report







