## Watertight topological & geometric modeling operations operating via
## semantic selectors: extrude, inset, bevel, Catmull-Clark subdivision,
## shell/hollow, mirror, linear/radial arrays, and vertex colors.
##
## Port of `drawingbadger-core/src/ops.rs`.

import std/[algorithm, math, options, sequtils, sets, strutils, tables]
import ./[analytic, boolean, curves, deform, errors, invariants, mesh, primitives, selector, vecmath]

const Pi = 3.141592653589793

func toSet(s: openArray[int]): HashSet[int] =
  for x in s:
    result.incl(x)

func sortedItems[T](s: HashSet[T]): seq[T] =
  for x in s:
    result.add(x)
  result.sort()

# ---------------------------------------------------------------------------
# Polygon helpers shared by shell / bevel
# ---------------------------------------------------------------------------

func simplifyCollinear2d(pts: seq[(float, float)], relEps: float): seq[(float, float)] =
  var cur: seq[(float, float)] = @[]
  for p in pts:
    if cur.len == 0 or hypot(p[0] - cur[^1][0], p[1] - cur[^1][1]) > 1e-12:
      cur.add(p)
  if cur.len > 1 and
      hypot(cur[0][0] - cur[^1][0], cur[0][1] - cur[^1][1]) <= 1e-12:
    discard cur.pop()
  var changed = true
  while changed and cur.len >= 3:
    changed = false
    let n = cur.len
    var nextPts: seq[(float, float)] = @[]
    for i in 0..<n:
      let a = cur[(i + n - 1) mod n]
      let b = cur[i]
      let c = cur[(i + 1) mod n]
      let dx1 = b[0] - a[0]
      let dy1 = b[1] - a[1]
      let dx2 = c[0] - b[0]
      let dy2 = c[1] - b[1]
      let l1 = hypot(dx1, dy1)
      let l2 = hypot(dx2, dy2)
      if l1 < 1e-12 or l2 < 1e-12:
        changed = true
        continue
      let cross = abs(dx1 * dy2 - dy1 * dx2)
      let dot = dx1 * dx2 + dy1 * dy2
      if cross <= relEps * l1 * l2 and dot > 0.0:
        changed = true
        continue
      nextPts.add(b)
    cur = nextPts
  cur

func pointInPoly2d(p: (float, float), poly: seq[(float, float)]): bool =
  let n = poly.len
  var inside = false
  var j = max(n, 1) - 1
  for i in 0..<n:
    let (xi, yi) = poly[i]
    let (xj, yj) = poly[j]
    if ((yi > p[1]) != (yj > p[1])) and
        (p[0] < (xj - xi) * (p[1] - yi) / (yj - yi) + xi):
      inside = not inside
    j = i
  inside

func polyHasSelfIntersection2d(poly: seq[(float, float)]): bool =
  let n = poly.len
  for i in 0..<n:
    let a = poly[i]
    let b = poly[(i + 1) mod n]
    for j in (i + 2)..<n:
      if i == 0 and j == n - 1:
        continue
      if segsProperlyIntersect(a, b, poly[j], poly[(j + 1) mod n]):
        return true
  false

func loopsDisjointAndContained(outer, hole: seq[(float, float)]): bool =
  if hole.len == 0 or outer.len < 3:
    return false
  for p in hole:
    if not pointInPoly2d(p, outer):
      return false
  let no = outer.len
  let nh = hole.len
  for i in 0..<no:
    let a = outer[i]
    let b = outer[(i + 1) mod no]
    for j in 0..<nh:
      if segsProperlyIntersect(a, b, hole[j], hole[(j + 1) mod nh]):
        return false
  true

type
  ZPrismFootprint = object
    z0: float
    z1: float
    outer: seq[(float, float)]
    holes: seq[seq[(float, float)]]

## Extract the 2D footprint if `m` is a watertight axis-aligned Z-prism
## (possibly with triangulated caps and up to 32 inner through-holes).
func extractZPrismFootprint(m: PolyMesh): Option[ZPrismFootprint] =
  let bb = m.aabb()
  if not bb.isValid:
    return none(ZPrismFootprint)
  let z0 = bb.min.z
  let z1 = bb.max.z
  let h = z1 - z0
  if h < 1e-9:
    return none(ZPrismFootprint)
  let zTol = fmax(1e-4 * h, 1e-9)

  var topFaces: seq[int] = @[]
  var botCount = 0
  for fi, f in m.faces:
    if f.verts.len < 3:
      return none(ZPrismFootprint)
    var allTop = true
    var allBot = true
    for vi in f.verts:
      if abs(m.verts[vi].z - z1) >= zTol: allTop = false
      if abs(m.verts[vi].z - z0) >= zTol: allBot = false
    let fnrm = m.faceNormal(fi)
    if allTop and (fnrm.z > 0.99 or fnrm.lenSq < 1e-12):
      topFaces.add(fi)
    elif allBot and (fnrm.z < -0.99 or fnrm.lenSq < 1e-12):
      inc botCount
    else:
      let verticalFace = abs(fnrm.z) < 0.02 or fnrm.lenSq < 1e-12
      var vertsOnCaps = true
      for vi in f.verts:
        if not (abs(m.verts[vi].z - z0) < zTol or abs(m.verts[vi].z - z1) < zTol):
          vertsOnCaps = false
          break
      if not verticalFace or not vertsOnCaps:
        return none(ZPrismFootprint)
  if topFaces.len == 0 or botCount == 0:
    return none(ZPrismFootprint)

  var topDir: HashSet[(int, int)]
  for fi in topFaces:
    let fv = m.faces[fi].verts
    let k = fv.len
    for i in 0..<k:
      let u = fv[i]
      let v = fv[(i + 1) mod k]
      if u != v:
        topDir.incl((u, v))

  var nextV: Table[int, int]
  for uv in topDir:
    let (u, v) = uv
    if not topDir.contains((v, u)):
      if nextV.hasKey(u):
        return none(ZPrismFootprint) # non-manifold boundary pinch on top cap
      nextV[u] = v
  if nextV.len == 0:
    return none(ZPrismFootprint)

  var starts: seq[int] = @[]
  for k in nextV.keys:
    starts.add(k)
  starts.sort()
  var visited: HashSet[int]
  var outerCcw = none(seq[(float, float)])
  var holesCw: seq[seq[(float, float)]] = @[]
  let relEps = 1e-7

  for s in starts:
    if visited.contains(s):
      continue
    var loopV: seq[(float, float)] = @[]
    var cur = s
    while not visited.contains(cur):
      visited.incl(cur)
      loopV.add((m.verts[cur].x, m.verts[cur].y))
      if not nextV.hasKey(cur):
        return none(ZPrismFootprint)
      cur = nextV[cur]
    if cur != s:
      return none(ZPrismFootprint)
    let simp = simplifyCollinear2d(loopV, relEps)
    if simp.len < 3:
      return none(ZPrismFootprint)
    let area = polyArea2d(simp)
    if area > 1e-12:
      if outerCcw.isSome:
        return none(ZPrismFootprint) # multiple disconnected islands
      outerCcw = some(simp)
    elif area < -1e-12:
      holesCw.add(simp)
    else:
      return none(ZPrismFootprint)

  if holesCw.len > 32:
    return none(ZPrismFootprint)
  if outerCcw.isNone:
    return none(ZPrismFootprint)
  some(ZPrismFootprint(z0: z0, z1: z1, outer: outerCcw.get, holes: holesCw))

## Left-hand 2D polygon offset by `dist` (inward for CCW outer polygons,
## outward-into-solid for CW holes). Trims locally inverted short edges.
proc offsetPolygon2d(pts: seq[(float, float)], dist: float): Option[seq[(float, float)]] =
  let n = pts.len
  if n < 3:
    return none(seq[(float, float)])
  var lines: seq[((float, float), (float, float))] = @[]
  for i in 0..<n:
    let a = pts[i]
    let b = pts[(i + 1) mod n]
    let dx = b[0] - a[0]
    let dy = b[1] - a[1]
    let len = hypot(dx, dy)
    if len < 1e-12:
      continue
    let dir = (dx / len, dy / len)
    let leftN = (-dir[1], dir[0])
    lines.add(((a[0] + leftN[0] * dist, a[1] + leftN[1] * dist), dir))
  let origArea = polyArea2d(pts)

  for iterIdx in 0..n:
    let m = lines.len
    if m < 3:
      return none(seq[(float, float)])
    var mergedParallel = false
    var q: seq[(float, float)] = @[]
    for i in 0..<m:
      let j = (i + 1) mod m
      let (o1, d1) = lines[i]
      let (o2, d2) = lines[j]
      let det = d1[0] * d2[1] - d1[1] * d2[0]
      if abs(det) < 1e-9:
        if d1[0] * d2[0] + d1[1] * d2[1] > 0.0:
          lines.delete(j)
          mergedParallel = true
          break
        else:
          return none(seq[(float, float)])
      let diff = (o2[0] - o1[0], o2[1] - o1[1])
      let t = (diff[0] * d2[1] - diff[1] * d2[0]) / det
      q.add((o1[0] + t * d1[0], o1[1] + t * d1[1]))
    if mergedParallel:
      continue

    var dropIdx = -1
    for i in 0..<m:
      let pStart = q[(i + m - 1) mod m]
      let pEnd = q[i]
      let dir = lines[i][1]
      let proj = (pEnd[0] - pStart[0]) * dir[0] + (pEnd[1] - pStart[1]) * dir[1]
      if proj <= 1e-9:
        dropIdx = i
        break
    if dropIdx != -1:
      lines.delete(dropIdx)
      continue

    var ordered: seq[(float, float)] = @[]
    for i in 0..<m:
      ordered.add(q[(i + m - 1) mod m])
    let simp = simplifyCollinear2d(ordered, 1e-7)
    if simp.len < 3:
      return none(seq[(float, float)])
    let newArea = polyArea2d(simp)
    if (origArea > 0.0 and newArea <= 1e-12) or (origArea < 0.0 and newArea >= -1e-12):
      return none(seq[(float, float)])
    if polyHasSelfIntersection2d(simp):
      return none(seq[(float, float)])
    return some(simp)
  none(seq[(float, float)])

## Match faces of `dst` against candidate curved analytic surfaces and assign
## one deduplicated `SurfaceRef` per matching candidate.
proc tagMatchingCurvedSurfaces(
    dst: var PolyMesh, candidates: seq[(AnalyticSurface, bool)]) =
  if candidates.len == 0 or dst.faces.len == 0:
    return
  let bb = dst.aabb()
  if not bb.isValid:
    return
  let tol = 1e-4 * fmax(bb.size.len, 1.0)
  var assignedIds = newSeq[Option[uint32]](candidates.len)
  for fi in 0..<dst.faces.len:
    let fnrm = dst.faceNormal(fi)
    if fnrm.lenSq < 0.5:
      continue
    let c = dst.faceCentroid(fi)
    for ci, cand in candidates:
      let (surf, sameSense) = cand
      if not surf.isValid:
        continue
      let nSurf = surf.orientedNormal(c, sameSense)
      if fnrm.dot(nSurf) < 0.85:
        continue
      var allOn = true
      for vi in dst.faces[fi].verts:
        if abs(surf.signedDistance(dst.verts[vi])) > tol:
          allOn = false
          break
      if allOn:
        var sid: uint32
        if assignedIds[ci].isSome:
          sid = assignedIds[ci].get
        else:
          sid = dst.addSurface(surf)
          assignedIds[ci] = some(sid)
        dst.faces[fi].surface = some(newSurfaceRef(sid, sameSense))
        break

## Tag all remaining untagged planar faces of `dst` with exact Plane entries.
proc tagUntaggedPlanarFaces(dst: var PolyMesh) =
  for fi in 0..<dst.faces.len:
    if dst.faces[fi].surface.isSome:
      continue
    let n = dst.faceNormal(fi)
    if n.lenSq < 0.5 or dst.faces[fi].verts.len < 3:
      continue
    let p0 = dst.verts[dst.faces[fi].verts[0]]
    var maxDev = 0.0
    for vi in dst.faces[fi].verts:
      maxDev = fmax(maxDev, abs((dst.verts[vi] - p0).dot(n)))
    if maxDev <= 1e-6:
      let sid = dst.addSurface(plane(p0, n))
      dst.faces[fi].surface = some(newSurfaceRef(sid, true))

## Collect unique `(Cylinder, sameSense)` pairs on `m`'s faces for Z-aligned
## cylinders.
func collectZCylinderSurfaces(m: PolyMesh): seq[(AnalyticSurface, bool)] =
  var seen: seq[(uint32, bool)] = @[]
  for f in m.faces:
    if f.surface.isSome:
      let sr = f.surface.get
      if (sr.id, sr.sameSense) in seen:
        continue
      if int(sr.id) < m.surfaces.len:
        let surf = m.surfaces[int(sr.id)]
        if surf.kind == skCylinder and abs(surf.cylAxis.z) > 1.0 - 1e-7:
          seen.add((sr.id, sr.sameSense))
          result.add((surf, sr.sameSense))

# ---------------------------------------------------------------------------
# Extrude / inset
# ---------------------------------------------------------------------------

## Inward `extrude`: removes the prism swept by the selected faces along `offset`.
proc extrudeInwardPocket(
    m: PolyMesh, selected: HashSet[int], offset: Vec3, dist: float, opId: uint32,
): PolyMesh =
  var selSorted = sortedItems(selected)
  var tool = newPolyMesh()
  var top: Table[int, int]
  var bot: Table[int, int]
  var dirEdges: HashSet[(int, int)]
  for fi in selSorted:
    let fv = m.faces[fi].verts
    let n = fv.len
    for i in 0..<n:
      let v = fv[i]
      if not top.hasKey(v):
        let t = tool.addVert(m.verts[v])
        let b = tool.addVert(m.verts[v] + offset)
        top[v] = t
        bot[v] = b
      dirEdges.incl((v, fv[(i + 1) mod n]))
  for fi in selSorted:
    let fv = m.faces[fi].verts
    var up: seq[int] = @[]
    var down: seq[int] = @[]
    for v in fv:
      up.add(top[v])
    for i in countdown(fv.len - 1, 0):
      down.add(bot[fv[i]])
    discard tool.addFace(up, opId, none(string))
    discard tool.addFace(down, opId, none(string))
  var walls: seq[(int, int)] = @[]
  for uv in dirEdges:
    if not dirEdges.contains((uv[1], uv[0])):
      walls.add(uv)
  walls.sort()
  for (u, v) in walls:
    discard tool.addFace(@[top[v], top[u], bot[u], bot[v]], opId, none(string))
  let toolVol = tool.signedVolume
  if not toolVol.isFinite or abs(toolVol) < 1e-300:
    raise newException(
      DrawingbadgerError,
      "extrude: distance " & rustFloat(dist) &
        " sweeps no volume (selected faces are parallel to the extrusion direction)")
  if toolVol < 0.0:
    tool.flipWinding()
  var outp = booleanOp(m, tool, boDifference, some("extrude"), opId)
  if outp.faces.len == 0:
    raise newException(
      DrawingbadgerError,
      "extrude: inward distance " & rustFloat(dist) &
        " pushes the selected faces through the whole part (nothing would remain)")
  let dir = offset.normalized
  for fi in 0..<outp.faces.len:
    if outp.faces[fi].hasTag("bool:extrude"):
      let tag = if outp.faceNormal(fi).dot(dir) < -0.5: "cap" else: "wall"
      outp.faces[fi].addTag(tag)
  outp

## Extrude selected faces along their average normal (or explicit offset),
## replacing the selected patch with side walls and an extruded cap.
proc extrudeFaces*(
    m: PolyMesh, sel: FaceSelector, dist: float, dir: Option[Vec3], opId: uint32,
): PolyMesh =
  var sortedSelected = sel.select(m)
  sortedSelected.sort()
  sortedSelected = sortedSelected.deduplicate(isSorted = true)
  if sortedSelected.len == 0:
    raise newException(DrawingbadgerError, "extrude: face selector matched 0 faces")
  let selected = toSet(sortedSelected)
  var avgNormal: Vec3
  if dir.isSome:
    avgNormal = dir.get.normalized
  else:
    var s = Vec3Zero
    for fi in sortedSelected:
      s = s + m.faceNormal(fi)
    avgNormal = s.normalized
  if avgNormal.lenSq < 1e-12:
    raise newException(DrawingbadgerError, "extrude: selected faces have zero average normal")
  let offset = avgNormal * dist
  if not offset.isFinite:
    raise newException(DrawingbadgerError, "extrude: distance must be finite (got " & rustFloat(dist) & ")")

  # Inward extrusion is a pocket: subtract the swept prism instead.
  var ownNormal = Vec3Zero
  for fi in sortedSelected:
    ownNormal = ownNormal + m.faceNormal(fi) * m.faceArea(fi)
  if offset.dot(ownNormal) < 0.0:
    return extrudeInwardPocket(m, selected, offset, dist, opId)

  var outp = m
  # Boundary directed edges of the selected region.
  var selDirEdges: HashSet[(int, int)]
  var selVerts: HashSet[int]
  for fi in selected:
    let fv = m.faces[fi].verts
    let n = fv.len
    for i in 0..<n:
      selVerts.incl(fv[i])
      selDirEdges.incl((fv[i], fv[(i + 1) mod n]))

  # Duplicate vertices belonging to the selected patch.
  var dupMap: Table[int, int]
  for v in sortedItems(selVerts):
    let nv = outp.addVert(m.verts[v] + offset)
    dupMap[v] = nv

  # Move selected faces onto duplicated vertices (preserving tags, adding "cap").
  var shiftedSurfs: Table[uint32, uint32]
  for fi in sortedSelected:
    for vi in mitems(outp.faces[fi].verts):
      vi = dupMap[vi]
    if outp.faces[fi].surface.isSome:
      let sr = outp.faces[fi].surface.get
      if int(sr.id) < outp.surfaces.len:
        let base = outp.surfaces[int(sr.id)]
        if not shiftedSurfs.hasKey(sr.id):
          shiftedSurfs[sr.id] = outp.addSurface(base.translated(offset))
        let newId = shiftedSurfs[sr.id]
        outp.faces[fi].surface = some(newSurfaceRef(newId, sr.sameSense))
      else:
        outp.faces[fi].surface = none(SurfaceRef)
    outp.faces[fi].addTag("cap")
    outp.faces[fi].opId = opId

  # Stitch boundary edges of the selected region with quad walls.
  var wallEdges: seq[(int, int)] = @[]
  for uv in selDirEdges:
    if not selDirEdges.contains((uv[1], uv[0])):
      wallEdges.add(uv)
  wallEdges.sort()
  for (u, v) in wallEdges:
    let nu = dupMap[u]
    let nv = dupMap[v]
    discard outp.addFace(@[u, v, nv, nu], opId, some("wall"))

  outp.compactUnusedVerts()
  discard outp.ensureOutwardWinding()
  outp

## Inset each selected face by a uniform border `amount` wide, optionally
## offsetting the inner face along its normal by `depth`.
proc insetFaces*(
    m: PolyMesh, sel: FaceSelector, amount, depth: float, opId: uint32,
): PolyMesh =
  let selected = sel.select(m)
  if selected.len == 0:
    raise newException(DrawingbadgerError, "inset: face selector matched 0 faces")
  if not amount.isFinite or amount <= 0.0:
    raise newException(
      DrawingbadgerError, "inset: amount must be a finite distance > 0 (got " & rustFloat(amount) & ")")
  if not depth.isFinite:
    raise newException(DrawingbadgerError, "inset: depth must be finite (got " & rustFloat(depth) & ")")
  let selSet = toSet(selected)
  var outp = newPolyMesh()
  outp.verts = m.verts
  outp.materials = m.materials
  outp.smoothAngleDeg = m.smoothAngleDeg
  outp.weightedNormals = m.weightedNormals
  outp.surfaces = m.surfaces

  for fi, f in m.faces:
    if fi notin selSet:
      outp.faces.add(f)
      continue
    let nrm = m.faceNormal(fi)
    let n = f.verts.len
    # True polygon offset: every edge moves inward by `amount` in the face plane.
    var edgeDir: seq[Vec3] = @[]
    var edgeLen: seq[float] = @[]
    for i in 0..<n:
      var e = m.verts[f.verts[(i + 1) mod n]] - m.verts[f.verts[i]]
      # Keep the direction in the face plane (faces may be slightly non-planar).
      e = e - nrm * e.dot(nrm)
      let l = e.len
      if n < 3 or not l.isFinite or l < 1e-12 or nrm.lenSq < 0.5:
        raise newException(
          DrawingbadgerError,
          "inset: face " & $fi & " is degenerate (zero-length edge or zero area)")
      edgeDir.add(e / l)
      edgeLen.add(l)
    # Per-unit-amount displacement of each corner (miter of its two edge offsets).
    var corner: seq[Vec3] = @[]
    for i in 0..<n:
      let nPrev = nrm.cross(edgeDir[(i + n - 1) mod n])
      let nNext = nrm.cross(edgeDir[i])
      let denom = 1.0 + nPrev.dot(nNext)
      if denom < 1e-6:
        raise newException(
          DrawingbadgerError,
          "inset: face " & $fi &
            " has a corner that folds back on itself; it cannot be offset")
      corner.add((nPrev + nNext) / denom)
    # Each edge shrinks linearly; the first edge to reach zero sets the limit.
    var maxAmount = Inf
    for i in 0..<n:
      let rate = (corner[(i + 1) mod n] - corner[i]).dot(edgeDir[i])
      if rate < -1e-12:
        maxAmount = fmin(maxAmount, edgeLen[i] / -rate)
    if amount >= maxAmount * (1.0 - 1e-9):
      raise newException(
        DrawingbadgerError,
        "inset: amount " & rustFloat(amount) & " does not fit face " & $fi &
          " (a uniform border on it must be narrower than " &
          formatFloat(maxAmount, ffDecimal, 6) & ")")

    var innerVerts: seq[int] = @[]
    for i, vi in f.verts:
      let p = m.verts[vi]
      let np = p + corner[i] * amount + nrm * depth
      innerVerts.add(outp.addVert(np))
    # Rim quads.
    for i in 0..<n:
      let j = (i + 1) mod n
      let rimFi = outp.addFace(
        @[f.verts[i], f.verts[j], innerVerts[j], innerVerts[i]], opId, some("rim"))
      outp.faces[rimFi].matId = f.matId
    # Inner face.
    var innerTags = f.tags
    if "inner" notin innerTags:
      innerTags.add("inner")
    let innerFi = outp.addFaceWithTags(innerVerts, opId, some(f.lineage), innerTags)
    outp.faces[innerFi].matId = f.matId
  outp.compactUnusedVerts()
  discard outp.ensureOutwardWinding()
  outp

# ---------------------------------------------------------------------------
# Catmull-Clark subdivision
# ---------------------------------------------------------------------------

proc subsurfCatmullClarkCreased*(
    m: PolyMesh, levels: int, creaseDeg: Option[float], opId: uint32): PolyMesh
proc catmullClarkStep(m: PolyMesh, creaseCos: Option[float], opId: uint32): PolyMesh

## Catmull-Clark subdivision (`levels` capped at 4).
proc subsurfCatmullClark*(m: PolyMesh, levels: int, opId: uint32): PolyMesh =
  subsurfCatmullClarkCreased(m, levels, none(float), opId)

## Crease-aware Catmull-Clark: edges with dihedral angle >= `creaseDeg` act as
## sharp semi-sharp creases.
proc subsurfCatmullClarkCreased*(
    m: PolyMesh, levels: int, creaseDeg: Option[float], opId: uint32): PolyMesh =
  let cosThresh =
    if creaseDeg.isSome: some(cos(toRadians(creaseDeg.get)))
    else: none(float)
  var curr = m
  for _ in 0..<min(levels, 4):
    curr = catmullClarkStep(curr, cosThresh, opId)
  curr

# ---------------------------------------------------------------------------
# The half-edge ipnsort replica lives in vecmath.nim
# (`sortUnstableByU64Key`); Catmull-Clark sorting must match Rust's
# `sort_unstable_by_key` permutation exactly (see vecmath).

## Zero-HashMap, sort-based Catmull-Clark step with optional sharp creases.
proc catmullClarkStep(m: PolyMesh, creaseCos: Option[float], opId: uint32): PolyMesh =
  let nVerts = m.verts.len
  let nFaces = m.faces.len

  var faceNormals: seq[Vec3] = @[]
  if creaseCos.isSome:
    for fi in 0..<nFaces:
      faceNormals.add(m.faceNormal(fi))

  # 1. Face points & vertex-face accumulation in a single pass.
  var facePts: seq[Vec3] = @[]
  var vFaceSum = newSeq[Vec3](nVerts)
  var vFaceCnt = newSeq[uint32](nVerts)
  var cornerOffsets: seq[int] = @[0]
  for f in m.faces:
    cornerOffsets.add(cornerOffsets[^1] + f.verts.len)
  let totalCorners = cornerOffsets[^1]
  var halfEdges: seq[(uint64, uint32, uint32)] = @[]

  for fi, f in m.faces:
    let k = f.verts.len
    let base = cornerOffsets[fi]
    var sum = Vec3Zero
    for vi in f.verts:
      sum = sum + m.verts[vi]
    let fp = if k > 0: sum / float(k) else: Vec3Zero
    facePts.add(fp)
    for i in 0..<k:
      let vi = f.verts[i]
      let vj = f.verts[(i + 1) mod k]
      vFaceSum[vi] = vFaceSum[vi] + fp
      vFaceCnt[vi] += 1
      if vi != vj:
        let (u, v) = if vi < vj: (vi, vj) else: (vj, vi)
        halfEdges.add(((uint64(u) shl 32) or uint64(v), uint32(fi), uint32(base + i)))

  # 2. Sort half-edges for unique edges, edge points, and corner->edge table.
  # Order within equal edge keys feeds the edge-point FP sum below, so
  # replicate Rust's `sort_unstable_by_key` (ipnsort) permutation exactly.
  sortUnstableByU64Key(halfEdges)

  var vEdgeSum = newSeq[Vec3](nVerts)
  var vEdgeCnt = newSeq[uint32](nVerts)
  var vBndSum = newSeq[Vec3](nVerts)
  var vBndCnt = newSeq[uint32](nVerts)

  var cornerEdge = newSeq[uint32](totalCorners)
  for i in 0..<cornerEdge.len:
    cornerEdge[i] = high(uint32)
  var edgePts: seq[Vec3] = @[]

  var i = 0
  let heLen = halfEdges.len
  while i < heLen:
    let key = halfEdges[i][0]
    let u = int(key shr 32)
    let v = int(key and 0xFFFF_FFFF'u64)
    var j = i + 1
    while j < heLen and halfEdges[j][0] == key:
      inc j
    let run = j - i
    let mid = (m.verts[u] + m.verts[v]) * 0.5
    var isSharpCrease: bool
    if run == 2:
      if creaseCos.isSome:
        let f0 = int(halfEdges[i][1])
        let f1 = int(halfEdges[i + 1][1])
        isSharpCrease = faceNormals[f0].dot(faceNormals[f1]) < creaseCos.get
      else:
        isSharpCrease = false
    else:
      isSharpCrease = true
    let ep =
      if run == 2 and not isSharpCrease:
        (m.verts[u] + m.verts[v] + facePts[int(halfEdges[i][1])] +
          facePts[int(halfEdges[i + 1][1])]) * 0.25
      else:
        mid
    let edgeId = uint32(edgePts.len)
    edgePts.add(ep)
    for k in i..<j:
      cornerEdge[int(halfEdges[k][2])] = edgeId

    vEdgeSum[u] = vEdgeSum[u] + mid
    vEdgeCnt[u] += 1
    vEdgeSum[v] = vEdgeSum[v] + mid
    vEdgeCnt[v] += 1
    if run == 1 or isSharpCrease:
      vBndSum[u] = vBndSum[u] + mid
      vBndCnt[u] += 1
      vBndSum[v] = vBndSum[v] + mid
      vBndCnt[v] += 1
    i = j

  let nEdges = edgePts.len
  var outp = newPolyMesh()
  outp.materials = m.materials
  outp.surfaces = m.surfaces
  outp.smoothAngleDeg = m.smoothAngleDeg
  outp.weightedNormals = m.weightedNormals
  outp.verts.setLen(0)
  outp.faces.setLen(0)

  # 3. Updated original vertices (DeRose crease/corner rules).
  for vi in 0..<nVerts:
    let p = m.verts[vi]
    let np =
      if vBndCnt[vi] >= 3:
        # Sharp corner (3+ crease edges meet): pin exact position.
        p
      elif vBndCnt[vi] == 2:
        # Smooth crease curve: (6*P + v_prev + v_next)/8.
        vBndSum[vi] * 0.25 + p * 0.5
      elif vBndCnt[vi] == 1:
        (vBndSum[vi] + p) * 0.5
      elif vFaceCnt[vi] > 0 and vEdgeCnt[vi] == vFaceCnt[vi]:
        let n = float(vFaceCnt[vi])
        let invN = 1.0 / n
        let invN2 = invN * invN
        (vFaceSum[vi] + vEdgeSum[vi] * 2.0) * invN2 + p * ((n - 3.0) * invN)
      else:
        p
    outp.verts.add(np)

  # 4. Face points.
  let facePtBase = outp.verts.len
  outp.verts.add(facePts)

  # 5. Edge points (already sorted by edge key).
  let edgePtBase = outp.verts.len
  outp.verts.add(edgePts)

  # 6. One quad per face corner via direct cornerEdge lookup.
  for fi, f in m.faces:
    let fpIdx = facePtBase + fi
    let base = cornerOffsets[fi]
    let k = f.verts.len
    for ci in 0..<k:
      let vCurr = f.verts[ci]
      let idxNext = cornerEdge[base + ci]
      let idxPrev = cornerEdge[base + (ci + k - 1) mod k]
      if idxNext == high(uint32) or idxPrev == high(uint32):
        continue
      let eNext = edgePtBase + int(idxNext)
      let ePrev = edgePtBase + int(idxPrev)
      var nf = newFace(@[vCurr, eNext, fpIdx, ePrev], f.lineage, opId)
      nf.tags = f.tags
      nf.matId = f.matId
      outp.faces.add(nf)
  outp

# ---------------------------------------------------------------------------
# Shell
# ---------------------------------------------------------------------------

## Hollow a closed solid with wall thickness `t`, optionally opening the top.
proc shellSolid*(m: PolyMesh, thickness: float, openTop: bool, opId: uint32): PolyMesh =
  if not thickness.isFinite or thickness <= 1e-9:
    raise newException(DrawingbadgerError, "shell thickness must be positive")
  let bb = m.aabb()
  let sz = bb.size
  let sx = (sz.x - 2.0 * thickness) / fmax(sz.x, 1e-9)
  let sy = (sz.y - 2.0 * thickness) / fmax(sz.y, 1e-9)
  if sx <= 0.01 or sy <= 0.01:
    raise newException(DrawingbadgerError, "shell thickness exceeds part dimensions")
  if openTop:
    if thickness >= sz.z * 0.99:
      raise newException(DrawingbadgerError, "shell thickness exceeds part height")
  else:
    let szS = (sz.z - 2.0 * thickness) / fmax(sz.z, 1e-9)
    if szS <= 0.01:
      raise newException(DrawingbadgerError, "shell thickness exceeds part height")

  let fp = extractZPrismFootprint(m)
  if fp.isSome:
    let foot = fp.get
    let z0 = foot.z0
    let z1 = foot.z1
    let outer = foot.outer
    let holes = foot.holes
    let innerOuterOpt = offsetPolygon2d(outer, thickness)
    if innerOuterOpt.isNone:
      raise newException(DrawingbadgerError, "shell thickness exceeds wall or notch width")
    let innerOuter = innerOuterOpt.get
    var innerHoles: seq[seq[(float, float)]] = @[]
    for hole in holes:
      let ihOpt = offsetPolygon2d(hole, thickness)
      if ihOpt.isNone:
        raise newException(DrawingbadgerError, "shell thickness exceeds hole offset clearance")
      let ih = ihOpt.get
      if not loopsDisjointAndContained(innerOuter, ih):
        raise newException(DrawingbadgerError, "shell thickness exceeds wall clearance around hole")
      for prev in innerHoles:
        var overlap = false
        for p in prev:
          if pointInPoly2d(p, ih):
            overlap = true
            break
        if not overlap:
          for p in ih:
            if pointInPoly2d(p, prev):
              overlap = true
              break
        if not overlap:
          for i in 0..<prev.len:
            let a = prev[i]
            let b = prev[(i + 1) mod prev.len]
            for j in 0..<ih.len:
              if segsProperlyIntersect(a, b, ih[j], ih[(j + 1) mod ih.len]):
                overlap = true
                break
            if overlap:
              break
        if overlap:
          raise newException(
            DrawingbadgerError, "shell thickness exceeds clearance between adjacent holes")
      innerHoles.add(ih)
    let zFloor = z0 + thickness
    let zTopExt =
      if openTop: z1 + fmax(thickness, 0.05 * fmax(sz.z, 1e-6))
      else: z1 - thickness
    var cavity: PolyMesh
    if innerHoles.len == 0:
      cavity = makeExtrude2d(innerOuter, zFloor, zTopExt, opId)
    else:
      cavity = makeExtrude2dWithHoles(innerOuter, innerHoles, zFloor, zTopExt, opId)
    # Offset vertical analytic cylinders inward by `thickness`, snapping
    # polygon-mitered arc vertices onto the exact analytic offset radius.
    var offsetCyls: seq[(AnalyticSurface, bool, float)] = @[]
    for (surf, ss) in collectZCylinderSurfaces(m):
      if surf.kind != skCylinder:
        continue
      let rOrig = surf.cylRadius
      let d = if ss: -thickness else: thickness
      let off = surf.offset(d)
      if off.isSome:
        offsetCyls.add((off.get, ss, rOrig))
    if offsetCyls.len > 0:
      let nv = cavity.verts.len
      var vSideNormals: seq[seq[Vec3]] = newSeq[seq[Vec3]](nv)
      for fi in 0..<cavity.faces.len:
        let n = cavity.faceNormal(fi)
        if n.lenSq > 0.5 and abs(n.z) < 0.25:
          for vi in cavity.faces[fi].verts:
            vSideNormals[vi].add(n)
      for vi in 0..<nv:
        let sideNormals = vSideNormals[vi]
        if sideNormals.len == 0:
          continue
        let p = cavity.verts[vi]
        for (surf, ss, rOrig) in offsetCyls:
          if surf.kind != skCylinder:
            continue
          let origin = surf.cylOrigin
          let rOff = surf.cylRadius
          let dx = p.x - origin.x
          let dy = p.y - origin.y
          let r = hypot(dx, dy)
          if r < 1e-9:
            continue
          let maxMiter = fmax(fmin(0.12 * thickness, 0.25 * rOrig), 1e-4)
          if abs(r - rOff) > maxMiter or abs(r - rOff) < 1e-12:
            continue
          let radial = vec3(dx / r, dy / r, 0.0)
          let expectedN = if ss: radial else: -radial
          let inwardSag = if ss: r < rOff else: r > rOff
          var snappedHere = false
          if inwardSag and sideNormals.allIt(it.dot(expectedN) > 0.85):
            cavity.verts[vi].x = origin.x + radial.x * rOff
            cavity.verts[vi].y = origin.y + radial.y * rOff
            break
          elif not inwardSag and sideNormals.len == 2:
            # Tangent transition between a flat wall and the first fillet chord.
            for nFlat in sideNormals:
              let dFlat = (p - origin).dot(nFlat)
              if abs(abs(dFlat) - rOff) < 1e-6:
                let sign = if dFlat >= 0.0: 1.0 else: -1.0
                cavity.verts[vi].x = origin.x + nFlat.x * (sign * rOff)
                cavity.verts[vi].y = origin.y + nFlat.y * (sign * rOff)
                snappedHere = true
                break
            if snappedHere:
              break
      var cands: seq[(AnalyticSurface, bool)] = @[]
      for (s, ss, _) in offsetCyls:
        cands.add((s, ss))
      tagMatchingCurvedSurfaces(cavity, cands)
    return booleanOp(m, cavity, boDifference, some("cavity"), opId)

  solidifyMesh(m, thickness, -1.0, openTop, opId)

# ---------------------------------------------------------------------------
# Mirror / arrays
# ---------------------------------------------------------------------------

## Mirror a mesh across X=0, Y=0, or Z=0, optionally unioning with the original.
proc mirrorMesh*(m: PolyMesh, axis: char, unionWithOrig: bool, opId: uint32): PolyMesh =
  var mm = m
  case axis.toLowerAscii
  of 'x': mm.scale(vec3(-1.0, 1.0, 1.0))
  of 'y': mm.scale(vec3(1.0, -1.0, 1.0))
  of 'z': mm.scale(vec3(1.0, 1.0, -1.0))
  else:
    raise newException(DrawingbadgerError, "invalid mirror axis '" & $axis & "' (use x, y, z)")
  if unionWithOrig:
    booleanOp(m, mm, boUnion, some("mirror"), opId)
  else:
    mm

proc arrayLinearBounded*(
    m: PolyMesh, count: int, step: Vec3, unionAll: bool, maxFaces: int, opId: uint32): PolyMesh

## Repeat a mesh linearly (union for overlapping instances; pairwise-disjoint
## instances use an O(1) AABB fast path).
proc arrayLinear*(
    m: PolyMesh, count: int, step: Vec3, unionAll: bool, opId: uint32): PolyMesh =
  arrayLinearBounded(m, count, step, unionAll, 0, opId)

proc arrayLinearBounded*(
    m: PolyMesh,
    count: int,
    step: Vec3,
    unionAll: bool,
    maxFaces: int,
    opId: uint32,
): PolyMesh =
  if count == 0:
    raise newException(DrawingbadgerError, "array count must be >= 1")
  const
    MaxTotal = 256
    MaxCsgUnions = 64
  if count > MaxTotal:
    raise newException(DrawingbadgerError, "array count " & $count & " exceeds limit (" & $MaxTotal & ")")
  var acc = m
  var instBbs: seq[Aabb] = @[m.aabb()]
  var csgUnions = 0
  for i in 1..<count:
    var inst = m
    inst.translate(step * float(i))
    let ibb = inst.aabb()
    var overlapsAny = false
    for b in instBbs:
      if b.overlaps(ibb, 1e-5):
        overlapsAny = true
        break
    if unionAll and overlapsAny:
      inc csgUnions
      if csgUnions > MaxCsgUnions:
        raise newException(
          DrawingbadgerError,
          "overlapping array CSG unions exceed limit (" & $MaxCsgUnions &
            "); separate instances or reduce count")
      acc = booleanOp(acc, inst, boUnion, none(string), opId)
      if maxFaces > 0 and acc.faces.len > maxFaces:
        raise newException(
          DrawingbadgerError,
          "array union exceeded face limit (" & $acc.faces.len & " > " & $maxFaces &
            "); reduce count or simplify input")
    else:
      acc.appendMesh(inst)
      if maxFaces > 0 and acc.faces.len > maxFaces:
        raise newException(
          DrawingbadgerError,
          "array exceeded face limit (" & $acc.faces.len & " > " & $maxFaces &
            "); reduce count or simplify input")
    instBbs.add(ibb)
  acc

proc arrayRadialExBounded*(
    m: PolyMesh, count: int, radius: float, axis: char, unionAll: bool,
    maxFaces: int, opId: uint32): PolyMesh

## Repeat a mesh radially around `axis` ('x', 'y', or 'z'), optionally offset
## radially by `radius` before rotating.
proc arrayRadialEx*(
    m: PolyMesh, count: int, radius: float, axis: char, unionAll: bool, opId: uint32,
): PolyMesh =
  arrayRadialExBounded(m, count, radius, axis, unionAll, 0, opId)

proc arrayRadialExBounded*(
    m: PolyMesh,
    count: int,
    radius: float,
    axis: char,
    unionAll: bool,
    maxFaces: int,
    opId: uint32,
): PolyMesh =
  if count == 0:
    raise newException(DrawingbadgerError, "radial array count must be >= 1")
  if not radius.isFinite:
    raise newException(DrawingbadgerError, "radial array radius must be finite")
  let ax = axis.toLowerAscii
  if ax notin {'x', 'y', 'z'}:
    raise newException(
      DrawingbadgerError, "invalid radial array axis '" & $axis & "' (use x, y, or z)")
  const
    MaxTotal = 256
    MaxCsgUnions = 64
  if count > MaxTotal:
    raise newException(
      DrawingbadgerError, "radial array count " & $count & " exceeds limit (" & $MaxTotal & ")")
  var base = m
  if abs(radius) > 1e-12:
    let offset =
      case ax
      of 'x': vec3(0.0, radius, 0.0)
      of 'y': vec3(radius, 0.0, 0.0)
      else: vec3(radius, 0.0, 0.0)
    base.translate(offset)
  var acc = base
  var instBbs: seq[Aabb] = @[base.aabb()]
  var csgUnions = 0
  for i in 1..<count:
    var inst = base
    let ang = 360.0 * float(i) / float(count)
    case ax
    of 'x': inst.rotateDeg(ang, 0.0, 0.0)
    of 'y': inst.rotateDeg(0.0, ang, 0.0)
    else: inst.rotateDeg(0.0, 0.0, ang)
    let ibb = inst.aabb()
    var overlapsAny = false
    for b in instBbs:
      if b.overlaps(ibb, 1e-5):
        overlapsAny = true
        break
    if unionAll and overlapsAny:
      inc csgUnions
      if csgUnions > MaxCsgUnions:
        raise newException(
          DrawingbadgerError,
          "overlapping radial array CSG unions exceed limit (" & $MaxCsgUnions &
            "); increase r or reduce count")
      acc = booleanOp(acc, inst, boUnion, none(string), opId)
      if maxFaces > 0 and acc.faces.len > maxFaces:
        raise newException(
          DrawingbadgerError,
          "radial array union exceeded face limit (" & $acc.faces.len & " > " & $maxFaces &
            "); reduce count or simplify input")
    else:
      acc.appendMesh(inst)
      if maxFaces > 0 and acc.faces.len > maxFaces:
        raise newException(
          DrawingbadgerError,
          "radial array exceeded face limit (" & $acc.faces.len & " > " & $maxFaces &
            "); reduce count or simplify input")
    instBbs.add(ibb)
  acc

## Repeat radially around Z with radial offset `radius`.
proc arrayRadialWithRadius*(
    m: PolyMesh, count: int, radius: float, unionAll: bool, opId: uint32): PolyMesh =
  arrayRadialEx(m, count, radius, 'z', unionAll, opId)

## Repeat radially around Z (zero radial offset).
proc arrayRadial*(m: PolyMesh, count: int, unionAll: bool, opId: uint32): PolyMesh =
  arrayRadialEx(m, count, 0.0, 'z', unionAll, opId)

# ---------------------------------------------------------------------------
# QEM decimation
# ---------------------------------------------------------------------------

type
  Quadric = object
    q: array[10, float]

func fromPlane(a, b, c, d: float): Quadric =
  Quadric(q: [
    a * a, a * b, a * c, a * d,
    b * b, b * c, b * d,
    c * c, c * d,
    d * d,
  ])

func addAssign(self: var Quadric, o: Quadric) =
  for i in 0..<10:
    self.q[i] += o.q[i]

func add(self, o: Quadric): Quadric =
  for i in 0..<10:
    result.q[i] = self.q[i] + o.q[i]

func eval(self: Quadric, p: Vec3): float =
  let (x, y, z) = (p.x, p.y, p.z)
  let q = self.q
  fmax(
    x * (q[0] * x + 2.0 * (q[1] * y + q[2] * z + q[3])) +
      y * (q[4] * y + 2.0 * (q[5] * z + q[6])) +
      z * (q[7] * z + 2.0 * q[8]) +
      q[9],
    0.0)

type
  DecTri = object
    t: array[3, int]
    matId: uint16
    tags: seq[Tag]

  EdgeItem = object
    cost: float
    u, v: int
    verU, verV: uint32
    bestPt: Vec3

## Rust `Ord for EdgeItem`: by ascending cost, then ascending u, then v.
func edgeCmp(a, b: EdgeItem): int =
  result = totalCmp(b.cost, a.cost)
  if result == 0:
    result = cmp(a.u, b.u)
  if result == 0:
    result = cmp(a.v, b.v)

## Binary max-heap replicating `std::collections::BinaryHeap<EdgeItem>` exactly
## (same sift-up/down and same tie-breaking), so decimation makes identical
## collapse choices to the Rust reference.
type EdgeHeap = object
  data: seq[EdgeItem]

func heapPush(heap: var EdgeHeap, x: EdgeItem) =
  heap.data.add(x)
  var pos = heap.data.len - 1
  while pos > 0:
    let parent = (pos - 1) div 2
    if edgeCmp(heap.data[pos], heap.data[parent]) <= 0:
      break
    swap(heap.data[pos], heap.data[parent])
    pos = parent

func heapPop(heap: var EdgeHeap): EdgeItem =
  result = heap.data[0]
  heap.data[0] = heap.data[^1]
  discard heap.data.pop()
  let endIdx = heap.data.len
  var pos = 0
  while true:
    let child = 2 * pos + 1
    if child >= endIdx:
      break
    var chosen = child
    if chosen + 1 < endIdx and edgeCmp(heap.data[chosen], heap.data[chosen + 1]) <= 0:
      chosen += 1
    if edgeCmp(heap.data[pos], heap.data[chosen]) >= 0:
      break
    swap(heap.data[pos], heap.data[chosen])
    pos = chosen

func heapEmpty(heap: EdgeHeap): bool =
  heap.data.len == 0

## Topology-preserving QEM mesh decimation with Edelsbrunner Link-Condition.
proc decimateMesh*(
    m: PolyMesh, targetRatio: float, targetFaces: Option[int], opId: uint32,
): PolyMesh =
  if m.faces.len == 0 or m.verts.len == 0:
    raise newException(DrawingbadgerError, "decimate: empty mesh")
  if not targetRatio.isFinite or targetRatio <= 0.0:
    raise newException(
      DrawingbadgerError, "decimate: ratio must be finite and > 0 (got " & rustFloat(targetRatio) & ")")
  let ratio = clamp(targetRatio, 0.05, 1.0)
  # Triangulate into working mesh.
  var verts = m.verts
  var tris: seq[DecTri] = @[]
  for fi, f in m.faces:
    for tri in m.triangulateFace(fi):
      if tri[0] != tri[1] and tri[1] != tri[2] and tri[2] != tri[0]:
        tris.add(DecTri(t: tri, matId: f.matId, tags: f.tags))
  let origTris = tris.len
  let goal =
    if targetFaces.isSome: max(targetFaces.get, 4)
    else: max(int(round(float(origTris) * ratio)), 4)
  if origTris <= goal:
    return m

  var quadrics = newSeq[Quadric](verts.len)
  var vTris = newSeq[seq[int]](verts.len)
  var aliveTri = newSeq[bool](tris.len)
  for i in 0..<aliveTri.len:
    aliveTri[i] = true
  var aliveVert = newSeq[bool](verts.len)
  for i in 0..<aliveVert.len:
    aliveVert[i] = true

  for ti, tri in tris:
    let p0 = verts[tri.t[0]]
    let p1 = verts[tri.t[1]]
    let p2 = verts[tri.t[2]]
    let cr = (p1 - p0).cross(p2 - p0)
    let area2 = cr.len
    if area2 > 1e-12:
      let scale = fmax(sqrt(area2 * 0.5), 1e-4) / area2
      let nw = cr * scale
      let dw = -nw.dot(p0)
      let pq = fromPlane(nw.x, nw.y, nw.z, dw)
      for vi in tri.t:
        quadrics[vi].addAssign(pq)
    for vi in tri.t:
      vTris[vi].add(ti)

  let qemAabbPad = 0.25
  let qemDetEps = 1e-8
  let evalEdge = proc(u, v: int, verts: seq[Vec3], quadrics: seq[Quadric]): (float, Vec3) =
    let q = quadrics[u].add(quadrics[v])
    let pu = verts[u]
    let pv = verts[v]
    let pm = (pu + pv) * 0.5
    var best = (q.eval(pm), pm)
    let eu = q.eval(pu)
    if eu < best[0]: best = (eu, pu)
    let ev = q.eval(pv)
    if ev < best[0]: best = (ev, pv)

    # Exact Garland-Heckbert 3x3 symmetric QEM optimal point: A * x = -b.
    let a00 = q.q[0]
    let a01 = q.q[1]
    let a02 = q.q[2]
    let b0 = -q.q[3]
    let a11 = q.q[4]
    let a12 = q.q[5]
    let b1 = -q.q[6]
    let a22 = q.q[7]
    let b2 = -q.q[8]
    let c00 = a11 * a22 - a12 * a12
    let c01 = a02 * a12 - a01 * a22
    let c02 = a01 * a12 - a02 * a11
    let det = a00 * c00 + a01 * c01 + a02 * c02
    if abs(det) > qemDetEps:
      let invD = 1.0 / det
      let c11 = a00 * a22 - a02 * a02
      let c12 = a01 * a02 - a00 * a12
      let c22 = a00 * a11 - a01 * a01
      let opt = vec3(
        (c00 * b0 + c01 * b1 + c02 * b2) * invD,
        (c01 * b0 + c11 * b1 + c12 * b2) * invD,
        (c02 * b0 + c12 * b1 + c22 * b2) * invD,
      )
      let elen = (pu - pv).len * qemAabbPad
      let mn = vec3(fmin(pu.x, pv.x) - elen, fmin(pu.y, pv.y) - elen, fmin(pu.z, pv.z) - elen)
      let mx = vec3(fmax(pu.x, pv.x) + elen, fmax(pu.y, pv.y) + elen, fmax(pu.z, pv.z) + elen)
      if opt.x.isFinite and opt.y.isFinite and opt.z.isFinite and
          opt.x >= mn.x and opt.x <= mx.x and
          opt.y >= mn.y and opt.y <= mx.y and
          opt.z >= mn.z and opt.z <= mx.z:
        let eo = q.eval(opt)
        if eo < best[0]:
          best = (eo, opt)
    let lenPen = (pu - pv).lenSq * 1e-10
    (best[0] + lenPen, best[1])

  var vertVer = newSeq[uint32](verts.len)
  var seenEdges: HashSet[(int, int)]
  var heap: EdgeHeap
  for tri in tris:
    for e in [(tri.t[0], tri.t[1]), (tri.t[1], tri.t[2]), (tri.t[2], tri.t[0])]:
      let ee = if e[0] < e[1]: e else: (e[1], e[0])
      if not seenEdges.containsOrIncl(ee):
        let (cost, bestPt) = evalEdge(ee[0], ee[1], verts, quadrics)
        heap.heapPush(EdgeItem(cost: cost, u: ee[0], v: ee[1], verU: 0, verV: 0, bestPt: bestPt))

  var liveCount = origTris
  while liveCount > goal:
    if heap.heapEmpty:
      break
    let item = heap.heapPop()
    let (u, v) = (item.u, item.v)
    if not aliveVert[u] or not aliveVert[v] or
        vertVer[u] != item.verU or vertVer[v] != item.verV:
      continue

    # Gather neighbors of u and v across live incident triangles.
    var nbrsU: seq[int] = @[]
    var nbrsV: seq[int] = @[]
    var sharedTris = 0
    for ti in vTris[u]:
      if not aliveTri[ti]:
        continue
      let t = tris[ti].t
      if t[0] == v or t[1] == v or t[2] == v:
        inc sharedTris
      for w in t:
        if w != u and w notin nbrsU:
          nbrsU.add(w)
    if sharedTris != 2:
      # Skip boundary or non-2-manifold edges to preserve closed manifolds.
      continue
    for ti in vTris[v]:
      if not aliveTri[ti]:
        continue
      for w in tris[ti].t:
        if w != v and w notin nbrsV:
          nbrsV.add(w)

    # Full Edelsbrunner Link-Condition.
    var commonVerts: array[2, int]
    var common = 0
    for w in nbrsU:
      if w != v and w in nbrsV:
        if common < 2:
          commonVerts[common] = w
        inc common
    if common != 2:
      continue
    let (c0, c1) = (commonVerts[0], commonVerts[1])
    var uHasC0c1 = false
    for ti in vTris[u]:
      if aliveTri[ti] and c0 in tris[ti].t and c1 in tris[ti].t:
        uHasC0c1 = true
        break
    var vHasC0c1 = false
    for ti in vTris[v]:
      if aliveTri[ti] and c0 in tris[ti].t and c1 in tris[ti].t:
        vHasC0c1 = true
        break
    if uHasC0c1 and vHasC0c1:
      continue

    # Normal-flip & degeneracy check on all surviving incident triangles.
    let newP = item.bestPt
    if not newP.isFinite:
      continue
    var bad = false
    for ti in vTris[u]:
      if not aliveTri[ti]:
        continue
      let t = tris[ti].t
      if (t[0] == u or t[1] == u or t[2] == u) and
          (t[0] == v or t[1] == v or t[2] == v):
        continue # collapsed triangle
      let oldN = (verts[t[1]] - verts[t[0]]).cross(verts[t[2]] - verts[t[0]])
      let oldL = oldN.len
      if oldL < 1e-12:
        continue
      let p0 = if t[0] == u or t[0] == v: newP else: verts[t[0]]
      let p1 = if t[1] == u or t[1] == v: newP else: verts[t[1]]
      let p2 = if t[2] == u or t[2] == v: newP else: verts[t[2]]
      let newN = (p1 - p0).cross(p2 - p0)
      let newL = newN.len
      if newL < 1e-12 or (oldN.dot(newN) / (oldL * newL)) < 0.25:
        bad = true
        break
    if bad:
      continue
    for ti in vTris[v]:
      if not aliveTri[ti]:
        continue
      let t = tris[ti].t
      if (t[0] == u or t[1] == u or t[2] == u) and
          (t[0] == v or t[1] == v or t[2] == v):
        continue
      let oldN = (verts[t[1]] - verts[t[0]]).cross(verts[t[2]] - verts[t[0]])
      let oldL = oldN.len
      if oldL < 1e-12:
        continue
      let p0 = if t[0] == u or t[0] == v: newP else: verts[t[0]]
      let p1 = if t[1] == u or t[1] == v: newP else: verts[t[1]]
      let p2 = if t[2] == u or t[2] == v: newP else: verts[t[2]]
      let newN = (p1 - p0).cross(p2 - p0)
      let newL = newN.len
      if newL < 1e-12 or (oldN.dot(newN) / (oldL * newL)) < 0.25:
        bad = true
        break
    if bad:
      continue

    # Perform collapse: merge v into u at newP.
    verts[u] = newP
    quadrics[u] = quadrics[u].add(quadrics[v])
    aliveVert[v] = false
    vertVer[u] = vertVer[u] + 1'u32

    let moved = vTris[v]
    vTris[v] = @[]
    for ti in moved:
      if not aliveTri[ti]:
        continue
      if u in tris[ti].t:
        aliveTri[ti] = false
        if liveCount > 0:
          dec liveCount
      else:
        for slot in mitems(tris[ti].t):
          if slot == v:
            slot = u
        vTris[u].add(ti)
    var kept: seq[int] = @[]
    for ti in vTris[u]:
      if aliveTri[ti]:
        kept.add(ti)
    vTris[u] = kept

    # Re-score incident edges of u.
    var uniqN: seq[int] = @[]
    for ti in vTris[u]:
      for w in tris[ti].t:
        if w != u and aliveVert[w] and w notin uniqN:
          uniqN.add(w)
    for w in uniqN:
      let (a, b) = if u < w: (u, w) else: (w, u)
      let (cost, bestPt) = evalEdge(a, b, verts, quadrics)
      heap.heapPush(EdgeItem(
        cost: cost, u: a, v: b, verU: vertVer[a], verV: vertVer[b], bestPt: bestPt))

  # Compact live vertices and triangles into the output mesh.
  var outp = newPolyMesh()
  outp.materials = m.materials
  outp.surfaces = m.surfaces
  outp.smoothAngleDeg = m.smoothAngleDeg
  outp.weightedNormals = m.weightedNormals
  var remap = newSeq[Option[int]](verts.len)
  for ti, tri in tris:
    if not aliveTri[ti]:
      continue
    var nv: seq[int] = @[]
    for vi in tri.t:
      var mapped: int
      if remap[vi].isSome:
        mapped = remap[vi].get
      else:
        mapped = outp.addVert(verts[vi])
        remap[vi] = some(mapped)
      nv.add(mapped)
    let fi = outp.addFace(nv, opId, none(string))
    outp.faces[fi].matId = tri.matId
    outp.faces[fi].tags = tri.tags
  discard outp.ensureOutwardWinding()
  outp

# ---------------------------------------------------------------------------
# Vertex colors
# ---------------------------------------------------------------------------

## Parameters for painting or baking per-face-corner vertex colors.
type
  VColorParams* = object
    ## Optional face selector (`None` = all faces).
    selector*: Option[FaceSelector]
    ## Solid base color in display sRGB + alpha.
    color*: Option[array[4, float32]]
    ## Gradient low-end color along `axis`.
    low*: Option[array[4, float32]]
    ## Gradient high-end color along `axis`.
    high*: Option[array[4, float32]]
    ## Gradient axis: 0 = X, 1 = Y, 2 = Z.
    axis*: int
    ## Directional light vector for baked shading (normalized internally).
    sun*: Option[Vec3]
    ## Shadow tint color; when `none`, blends toward `base * ambient`.
    shadow*: Option[array[4, float32]]
    ## Ambient floor in [0, 1] when baking shading without explicit shadow.
    ambient*: float32
    ## Stepped toon ramp count (0 = smooth half-Lambert, >= 2 = bands).
    steps*: uint32
    ## Underside / ground-base ambient occlusion strength in [0, 1].
    ao*: float32
    ## When true, multiplies into existing corner colors instead of replacing.
    multiply*: bool

func defaultVColorParams*(): VColorParams =
  VColorParams(
    selector: none(FaceSelector),
    color: none(array[4, float32]),
    low: none(array[4, float32]),
    high: none(array[4, float32]),
    axis: 2,
    sun: none(Vec3),
    shadow: none(array[4, float32]),
    ambient: 0.35'f32,
    steps: 0,
    ao: 0.0'f32,
    multiply: false,
  )

## Paint or bake per-face-corner vertex colors for glTF `COLOR_0` export.
proc opVcolor*(m: PolyMesh, params: VColorParams): PolyMesh =
  if params.axis > 2:
    raise newException(
      DrawingbadgerError, "vcolor: axis must be 0 (x), 1 (y), or 2 (z) (got " & $params.axis & ")")
  if not params.ambient.isFinite or not (params.ambient >= 0.0 and params.ambient <= 1.0):
    raise newException(
      DrawingbadgerError, "vcolor: ambient must be in [0, 1] (got " & $params.ambient & ")")
  if not params.ao.isFinite or not (params.ao >= 0.0 and params.ao <= 1.0):
    raise newException(
      DrawingbadgerError, "vcolor: ao must be in [0, 1] (got " & $params.ao & ")")
  if params.steps == 1:
    raise newException(
      DrawingbadgerError, "vcolor: steps must be 0 (smooth) or >= 2 (toon bands)")

  let doShade = params.sun.isSome or params.steps >= 2 or params.shadow.isSome
  var sunDir = Vec3Z
  if doShade:
    let raw =
      if params.sun.isSome: params.sun.get
      else: vec3(0.4, -0.4, 0.8)
    if raw.lenSq <= 1e-12 or not raw.x.isFinite or not raw.y.isFinite or not raw.z.isFinite:
      raise newException(
        DrawingbadgerError, "vcolor: sun direction must be a finite non-zero vector")
    sunDir = raw.normalized

  var outp = m
  let bb = outp.aabb()
  var axMin = 0.0
  var axSpan = 1.0
  if bb.isValid:
    let (lo, hi) =
      case params.axis
      of 0: (bb.min.x, bb.max.x)
      of 1: (bb.min.y, bb.max.y)
      else: (bb.min.z, bb.max.z)
    axMin = lo
    axSpan = fmax(hi - lo, 1e-9)
  var zMin = 0.0
  var zSpan = 1.0
  if bb.isValid:
    zMin = bb.min.z
    zSpan = fmax(bb.max.z - bb.min.z, 1e-9)

  var selected = newSeq[bool](outp.faces.len)
  if params.selector.isSome:
    for fi in params.selector.get.select(outp):
      if fi < selected.len:
        selected[fi] = true
  else:
    for i in 0..<selected.len:
      selected[i] = true

  var cornerNormals = none((seq[Vec3], seq[int]))
  if outp.smoothAngleDeg.isSome:
    cornerNormals = some(outp.computeCornerNormalsFlat())

  for fi, isSel in selected:
    if not isSel:
      continue
    let faceN = outp.faceNormal(fi)
    let nVerts = outp.faces[fi].verts.len
    let hasPrev = outp.faces[fi].colors.len == nVerts
    let prevColors = if hasPrev: outp.faces[fi].colors else: @[]

    var newColors: seq[array[4, float32]] = @[]
    for ci, vi in outp.faces[fi].verts:
      let p = outp.verts[vi]
      var n = faceN
      if cornerNormals.isSome:
        let (flat, offs) = cornerNormals.get
        if offs[fi] + ci < flat.len:
          n = flat[offs[fi] + ci]

      # 1. Base color: gradient > explicit > existing corner > white.
      var rgba: array[4, float32]
      if params.low.isSome and params.high.isSome:
        let loC = params.low.get
        let hiC = params.high.get
        let coord =
          case params.axis
          of 0: p.x
          of 1: p.y
          else: p.z
        let t = float32(clamp((coord - axMin) / axSpan, 0.0, 1.0))
        rgba = [
          loC[0] + (hiC[0] - loC[0]) * t,
          loC[1] + (hiC[1] - loC[1]) * t,
          loC[2] + (hiC[2] - loC[2]) * t,
          loC[3] + (hiC[3] - loC[3]) * t,
        ]
      elif params.color.isSome:
        rgba = params.color.get
      elif hasPrev and not params.multiply:
        rgba = prevColors[ci]
      else:
        rgba = [1.0'f32, 1.0'f32, 1.0'f32, 1.0'f32]

      # 2. Directional / stepped toon shading.
      if doShade:
        let ndl = float32(clamp(n.dot(sunDir), -1.0, 1.0))
        let halfLambert = clamp(0.5'f32 * ndl + 0.5'f32, 0.0'f32, 1.0'f32)
        let factor =
          if params.steps >= 2:
            let s = float32(params.steps)
            (floor(halfLambert * s).min(s - 1.0'f32)) / (s - 1.0'f32)
          else:
            halfLambert
        if params.shadow.isSome:
          let sh = params.shadow.get
          for i in 0..<min(3, min(rgba.len, sh.len)):
            rgba[i] = sh[i] + (rgba[i] - sh[i]) * factor
        else:
          let shade = params.ambient + (1.0'f32 - params.ambient) * factor
          for i in 0..<3:
            rgba[i] *= shade

      # 3. Underside & ground-base ambient occlusion darkening.
      if params.ao > 1e-6'f32:
        let underside = clamp(0.5'f32 * (1.0'f32 - float32(n.z)), 0.0'f32, 1.0'f32)
        let zNorm = float32(clamp((p.z - zMin) / zSpan, 0.0, 1.0))
        let baseOcc = 1.0 - pow(zNorm, 0.6'f32)
        let occ = clamp(0.55'f32 * underside + 0.45'f32 * baseOcc, 0.0'f32, 1.0'f32)
        let aoMul = clamp(1.0'f32 - params.ao * occ, 0.0'f32, 1.0'f32)
        for i in 0..<3:
          rgba[i] *= aoMul

      # 4. Optional multiply mode for layering passes.
      if params.multiply and hasPrev:
        let pc = prevColors[ci]
        for i in 0..<rgba.len:
          rgba[i] *= pc[i]

      for i in 0..<rgba.len:
        rgba[i] = clamp(rgba[i], 0.0'f32, 1.0'f32)
      newColors.add(rgba)
    outp.faces[fi].colors = newColors
  outp

# ---------------------------------------------------------------------------
# Bevel
# ---------------------------------------------------------------------------

proc bevelEdgesWithWarning*(
    m: PolyMesh, sel: EdgeSelector, width: float, segments: int, opId: uint32,
): (PolyMesh, Option[string])
proc bevelEdgesUnchecked(
    m: PolyMesh, sel: EdgeSelector, widthIn: float, segmentsIn: int, opId: uint32,
): (PolyMesh, Option[string])

## Exact polyhedral edge bevel supporting vertical edges on prisms, top /
## bottom / outer rim edges, and general sharp-edge bevels.
proc bevelEdges*(
    m: PolyMesh, sel: EdgeSelector, width: float, segments: int, opId: uint32,
): PolyMesh =
  bevelEdgesWithWarning(m, sel, width, segments, opId)[0]

proc tryBevelVerticalPrism(
    m: PolyMesh, radius: float, segments: int, opId: uint32,
): Option[(PolyMesh, Option[float])]
proc tryBevelZRims(
    m: PolyMesh, width: float, segments: int, doTop, doBot: bool, opId: uint32,
): Option[(PolyMesh, Option[float])]
proc tryBevelZRimsFootprint(
    m: PolyMesh, width: float, segments: int, doTop, doBot: bool, opId: uint32,
): Option[(PolyMesh, Option[float])]
proc bevelGeneralPolyhedron(
    m: PolyMesh, selectedEdges: seq[(int, int)], width: float, opId: uint32,
): (PolyMesh, Option[float])

## Bevel selected edges, optionally returning a non-fatal warning.
proc bevelEdgesWithWarning*(
    m: PolyMesh, sel: EdgeSelector, width: float, segments: int, opId: uint32,
): (PolyMesh, Option[string]) =
  let (outp, warning) = bevelEdgesUnchecked(m, sel, width, segments, opId)
  # Never trade a closed solid for an open or non-manifold one.
  let before = compute(m)
  if before.watertight and before.nonManifoldEdges == 0:
    let after = compute(outp)
    if not after.watertight or after.nonManifoldEdges > 0:
      var room = ""
      if warning.isSome and "clamped to" in warning.get:
        room = " (there is almost no room between these edges)"
      raise newException(
        DrawingbadgerError,
        "bevel: width=" & rustFloat(width) & " would leave an open surface (" &
          $after.boundaryEdges & " boundary, " & $after.nonManifoldEdges &
          " non-manifold edges)" & room &
          "; use a smaller width, select fewer edges, or bevel before adding fine detail")
    # A width squeezed by neighbouring edges can also fold faces through each
    # other. Only then is the self-intersection test run.
    if warning.isSome and "clamped to" in warning.get:
      let (check, at) = checkSelfIntersectionsWithWitness(outp, SelfIntersectionBudget)
      if check == ocOverlap:
        if checkSelfIntersectionsWithWitness(m, SelfIntersectionBudget)[0] == ocClear:
          var near = ""
          if at.isSome and at.get.isFinite:
            let p = at.get
            near = " near (" & formatFloat(p.x, ffDecimal, 3) & ", " &
              formatFloat(p.y, ffDecimal, 3) & ", " &
              formatFloat(p.z, ffDecimal, 3) & ")"
          raise newException(
            DrawingbadgerError,
            "bevel: width=" & rustFloat(width) & " folds faces through each other" & near &
              " (there is almost no room between these edges); use a smaller width, select fewer edges, or bevel before adding fine detail")
  (outp, warning)

proc bevelEdgesUnchecked(
    m: PolyMesh, sel: EdgeSelector, widthIn: float, segmentsIn: int, opId: uint32,
): (PolyMesh, Option[string]) =
  if widthIn <= 1e-7:
    return (m, none(string))
  var warnings: seq[string] = @[]
  let clampedSegs = clamp(segmentsIn, 1, 8)
  if segmentsIn != clampedSegs:
    warnings.add("bevel: segs=" & $segmentsIn & " clamped to " & $clampedSegs &
      " (supported range 1..=8)")
  let segments = clampedSegs
  let width = widthIn
  let edges = sel.select(m)
  if edges.len == 0:
    raise newException(DrawingbadgerError, "bevel: edge selector matched 0 edges")

  let joinWarnings = proc(ws: seq[string]): Option[string] =
    if ws.len == 0: none(string)
    else: some(ws.join("; "))

  # Specialized exact path 1: vertical edges of a Z-prism/box.
  if sel.kind == eskVertical:
    let filleted = tryBevelVerticalPrism(m, width, segments, opId)
    if filleted.isSome:
      if filleted.get[1].isSome:
        warnings.add("bevel: width=" & rustFloat(width) & " clamped to " &
          formatFloat(filleted.get[1].get, ffDecimal, 4) & " to fit edge geometry")
      return (filleted.get[0], joinWarnings(warnings))

  # Specialized exact path 2: top/bottom/outer rim on a Z-prism/box/cylinder.
  if sel.kind in {eskTopRim, eskBottomRim, eskOuterRim}:
    let doTop = sel.kind in {eskTopRim, eskOuterRim}
    let doBot = sel.kind in {eskBottomRim, eskOuterRim}
    let beveledOpt = tryBevelZRims(m, width, segments, doTop, doBot, opId)
    if beveledOpt.isSome:
      var beveled = beveledOpt.get[0]
      if beveledOpt.get[1].isSome:
        warnings.add("bevel: width=" & rustFloat(width) & " clamped to " &
          formatFloat(beveledOpt.get[1].get, ffDecimal, 4) & " to fit edge geometry")
      # Intersect with the original as the left operand to retain its faces
      # and material boundaries.
      let baseMaterial = m.faces[0].matId
      var anyOther = false
      for face in m.faces:
        if face.matId != baseMaterial:
          anyOther = true
          break
      if anyOther:
        beveled = booleanOp(m, beveled, boIntersect, none(string), opId)
      elif baseMaterial != 0:
        for face in mitems(beveled.faces):
          face.matId = baseMaterial
      return (beveled, joinWarnings(warnings))

  # General path: chamfer arbitrary selected edges via vertex split & bridging.
  if segments > 1:
    warnings.add("bevel: segs=" & $segments &
      " is only supported on prism/rim edges; fell back to 1-segment chamfer")
  let (outp, clampedW) = bevelGeneralPolyhedron(m, edges, width, opId)
  if clampedW.isSome:
    warnings.add("bevel: width=" & rustFloat(width) & " clamped to " &
      formatFloat(clampedW.get, ffDecimal, 4) & " to fit edge geometry")
  (outp, joinWarnings(warnings))

## Give every face of `dst` the material of the closest `src` face facing the
## same way.
proc transferFaceMaterials(src: PolyMesh, dst: var PolyMesh) =
  dst.materials = src.materials
  let info = proc(mm: PolyMesh, fi: int): (Vec3, Vec3) =
    let f = mm.faces[fi]
    var c = Vec3Zero
    for v in f.verts:
      c = c + mm.verts[v]
    (c / float(max(f.verts.len, 1)), mm.faceNormal(fi))
  var srcInfo: seq[(Vec3, Vec3, uint16)] = @[]
  for fi in 0..<src.faces.len:
    let (c, n) = info(src, fi)
    srcInfo.add((c, n, src.faces[fi].matId))
  for fi in 0..<dst.faces.len:
    let (c, n) = info(dst, fi)
    var bestSet = false
    var bestD = 0.0
    var bestMid: uint16 = 0
    for (sc, sn, mid) in srcInfo:
      let facing = n.dot(sn)
      if facing < 0.5:
        continue
      let d = (sc - c).lenSq * (2.0 - facing)
      if not bestSet or d < bestD:
        bestD = d
        bestMid = mid
        bestSet = true
    if bestSet:
      dst.faces[fi].matId = bestMid

type
  ZPrismRing = (seq[(float, float)], float)
  TaggedZPrismRing = (seq[(float, float)], float, string)

## Extract ordered horizontal rings `(polyXy, z)` from bottom face to top face
## on a Z-prism (including prisms that already have a top or bottom bevel).
proc extractZPrismRings(
    m: PolyMesh, botFi, topFi: int, zTol: float,
): Option[seq[ZPrismRing]] =
  let botRaw = m.faces[botFi].verts
  let topRaw = m.faces[topFi].verts
  let n = botRaw.len
  if n < 3 or topRaw.len != n:
    return none(seq[ZPrismRing])
  # Bottom face normal points -Z, so reversing gives CCW order from +Z.
  var curRing: seq[int] = @[]
  for i in countdown(botRaw.len - 1, 0):
    curRing.add(botRaw[i])
  var visitedFaces = newSeq[bool](m.faces.len)
  visitedFaces[botFi] = true
  visitedFaces[topFi] = true

  let adj = m.buildAdjacency()
  var rings: seq[ZPrismRing] = @[]
  let ringToXyZ = proc(ring: seq[int]): Option[ZPrismRing] =
    let z = m.verts[ring[0]].z
    var pts: seq[(float, float)] = @[]
    for vi in ring:
      let p = m.verts[vi]
      if abs(p.z - z) > zTol:
        return none(ZPrismRing)
      pts.add((p.x, p.y))
    some((pts, z))
  let firstRing = ringToXyZ(curRing)
  if firstRing.isNone:
    return none(seq[ZPrismRing])
  rings.add(firstRing.get)

  var topSet = initHashSet[int]()
  for v in topRaw:
    topSet.incl(v)
  for step in 0..<64:
    var allTop = true
    for v in curRing:
      if v notin topSet:
        allTop = false
        break
    if allTop:
      break
    var nextRing = newSeq[int](n)
    for i in 0..<n:
      nextRing[i] = -1
    for j in 0..<n:
      let u = curRing[j]
      let v = curRing[(j + 1) mod n]
      let key = edgeKey(u, v)
      if not adj.edgeFaces.hasKey(key):
        return none(seq[ZPrismRing])
      var quadFi = -1
      for fi in adj.edgeFaces[key]:
        if not visitedFaces[fi]:
          quadFi = fi
          break
      if quadFi == -1:
        return none(seq[ZPrismRing])
      let qv = m.faces[quadFi].verts
      if qv.len != 4:
        return none(seq[ZPrismRing])
      var posU = -1
      var posV = -1
      for k in 0..<4:
        if qv[k] == u: posU = k
        if qv[k] == v: posV = k
      if posU == -1 or posV == -1:
        return none(seq[ZPrismRing])
      var uUp, vUp: int
      if (posU + 1) mod 4 == posV:
        uUp = qv[(posU + 3) mod 4]
        vUp = qv[(posV + 1) mod 4]
      elif (posV + 1) mod 4 == posU:
        uUp = qv[(posU + 1) mod 4]
        vUp = qv[(posV + 3) mod 4]
      else:
        return none(seq[ZPrismRing])
      if nextRing[j] != -1 and nextRing[j] != uUp:
        return none(seq[ZPrismRing])
      nextRing[j] = uUp
      let nj = (j + 1) mod n
      if nextRing[nj] != -1 and nextRing[nj] != vUp:
        return none(seq[ZPrismRing])
      nextRing[nj] = vUp
    for v in nextRing:
      if v == -1:
        return none(seq[ZPrismRing])
    # Mark strip quads visited.
    for j in 0..<n:
      let u = curRing[j]
      let v = curRing[(j + 1) mod n]
      let key = edgeKey(u, v)
      if adj.edgeFaces.hasKey(key):
        for fi in adj.edgeFaces[key]:
          visitedFaces[fi] = true
    let nextXyZ = ringToXyZ(nextRing)
    if nextXyZ.isNone:
      return none(seq[ZPrismRing])
    rings.add(nextXyZ.get)
    curRing = nextRing
  var curAllTop = true
  for v in curRing:
    if v notin topSet:
      curAllTop = false
      break
  if rings.len < 2 or not curAllTop:
    return none(seq[ZPrismRing])
  some(rings)

func insetCcwPoly(poly: seq[(float, float)], insetD: float): seq[(float, float)] =
  if insetD <= 1e-9:
    return poly
  let n = poly.len
  var cx = 0.0
  var cy = 0.0
  for (x, y) in poly:
    cx += x
    cy += y
  cx /= float(n)
  cy /= float(n)
  for i in 0..<n:
    let prev = poly[(i + n - 1) mod n]
    let curr = poly[i]
    let next = poly[(i + 1) mod n]
    let e1 = (curr[0] - prev[0], curr[1] - prev[1])
    let e2 = (next[0] - curr[0], next[1] - curr[1])
    let l1 = fmax(hypot(e1[0], e1[1]), 1e-9)
    let l2 = fmax(hypot(e2[0], e2[1]), 1e-9)
    # Inward normals for CCW polygon: (-ey, ex).
    let n1 = (-e1[1] / l1, e1[0] / l1)
    let n2 = (-e2[1] / l2, e2[0] / l2)
    let denom = 1.0 + n1[0] * n2[0] + n1[1] * n2[1]
    if denom > 0.1:
      result.add((
        curr[0] + (n1[0] + n2[0]) / denom * insetD,
        curr[1] + (n1[1] + n2[1]) / denom * insetD,
      ))
    else:
      let dx = cx - curr[0]
      let dy = cy - curr[1]
      let dl = fmax(hypot(dx, dy), 1e-9)
      result.add((curr[0] + dx / dl * insetD, curr[1] + dy / dl * insetD))

func pointSegDist2d(p, a, b: (float, float)): float =
  let dx = b[0] - a[0]
  let dy = b[1] - a[1]
  let l2 = dx * dx + dy * dy
  if l2 < 1e-18:
    return hypot(p[0] - a[0], p[1] - a[1])
  let t = clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2, 0.0, 1.0)
  hypot(p[0] - (a[0] + dx * t), p[1] - (a[1] + dy * t))

## Conservative upper bound on inward 2D polygon inset distance so opposite
## edges cannot cross and no edge can invert.
func maxSafePolyInset(poly: seq[(float, float)]): float =
  let n = poly.len
  if n < 3:
    return 0.0
  var cx = 0.0
  var cy = 0.0
  for (x, y) in poly:
    cx += x
    cy += y
  cx /= float(n)
  cy /= float(n)

  var miters: seq[(float, float)] = @[]
  for i in 0..<n:
    let prev = poly[(i + n - 1) mod n]
    let curr = poly[i]
    let next = poly[(i + 1) mod n]
    let e1 = (curr[0] - prev[0], curr[1] - prev[1])
    let e2 = (next[0] - curr[0], next[1] - curr[1])
    let l1 = fmax(hypot(e1[0], e1[1]), 1e-9)
    let l2 = fmax(hypot(e2[0], e2[1]), 1e-9)
    let n1 = (-e1[1] / l1, e1[0] / l1)
    let n2 = (-e2[1] / l2, e2[0] / l2)
    let denom = 1.0 + n1[0] * n2[0] + n1[1] * n2[1]
    if denom > 0.1:
      miters.add(((n1[0] + n2[0]) / denom, (n1[1] + n2[1]) / denom))
    else:
      let dx = cx - curr[0]
      let dy = cy - curr[1]
      let dl = fmax(hypot(dx, dy), 1e-9)
      miters.add((dx / dl, dy / dl))

  var maxD = Inf
  # 1. Edge-collapse bound: keep every edge >= 10% of its original length.
  for i in 0..<n:
    let j = (i + 1) mod n
    let ex = poly[j][0] - poly[i][0]
    let ey = poly[j][1] - poly[i][1]
    let elen = hypot(ex, ey)
    if elen < 1e-12:
      continue
    let tx = ex / elen
    let ty = ey / elen
    let shrinkRate = (miters[i][0] * tx + miters[i][1] * ty) -
      (miters[j][0] * tx + miters[j][1] * ty)
    if shrinkRate > 1e-9:
      maxD = fmin(maxD, 0.9 * elen / shrinkRate)

  # 2. Opposite-edge clearance bound across thin walls & rods.
  if n <= 128:
    for i in 0..<n:
      let p = poly[i]
      let mi = miters[i]
      let prevEdge = (i + n - 1) mod n
      for e in 0..<n:
        if e == i or e == prevEdge:
          continue
        let a = poly[e]
        let b = poly[(e + 1) mod n]
        let ex = b[0] - a[0]
        let ey = b[1] - a[1]
        let el = hypot(ex, ey)
        if el < 1e-12:
          continue
        # Only opposing walls (inward normal faces opposite to the miter).
        let ne = (-ey / el, ex / el)
        if mi[0] * ne[0] + mi[1] * ne[1] >= -0.1:
          continue
        let dist = pointSegDist2d(p, a, b)
        maxD = fmin(maxD, 0.45 * dist)
  else:
    # O(n) fallback for very dense polygons: centroid distance to each edge.
    for e in 0..<n:
      let dist = pointSegDist2d((cx, cy), poly[e], poly[(e + 1) mod n])
      maxD = fmin(maxD, 0.9 * dist)

  if maxD.isFinite: fmax(maxD, 0.0) else: 0.0

## Exact top and/or bottom perimeter bevel on a Z-prism.
proc tryBevelZRims(
    m: PolyMesh, width: float, segments: int, doTop, doBot: bool, opId: uint32,
): Option[(PolyMesh, Option[float])] =
  let bb = m.aabb()
  let z0 = bb.min.z
  let z1 = bb.max.z
  let h = z1 - z0
  if h < 1e-9:
    return none((PolyMesh, Option[float]))
  let zTol = fmax(1e-4 * h, 1e-9)
  let xyTol = fmax(1e-5 * fmax(bb.size.x, bb.size.y), 1e-9)
  var topFaces: seq[int] = @[]
  var botFaces: seq[int] = @[]
  for fi in 0..<m.faces.len:
    let nrm = m.faceNormal(fi)
    let cz = m.faceCentroid(fi).z
    if nrm.z > 0.99 and abs(cz - z1) < zTol:
      topFaces.add(fi)
    if nrm.z < -0.99 and abs(cz - z0) < zTol:
      botFaces.add(fi)
  if topFaces.len != 1 or botFaces.len != 1:
    return tryBevelZRimsFootprint(m, width, segments, doTop, doBot, opId)
  let existingOpt = extractZPrismRings(m, botFaces[0], topFaces[0], zTol)
  if existingOpt.isNone:
    return tryBevelZRimsFootprint(m, width, segments, doTop, doBot, opId)
  let existing = existingOpt.get
  let n = existing[0][0].len
  let k = existing.len

  let isSameXy = proc(a, b: seq[(float, float)]): bool =
    for i in 0..<min(a.len, b.len):
      if hypot(a[i][0] - b[i][0], a[i][1] - b[i][1]) >= xyTol:
        return false
    true

  var finalRings: seq[TaggedZPrismRing] = @[]

  # Vertical span at bottom & top, clamped against 2D cap inradius.
  let botAvail = existing[1][1] - existing[0][1]
  let topAvail = existing[k - 1][1] - existing[k - 2][1]
  let botIsVert = isSameXy(existing[0][0], existing[1][0])
  let topIsVert = isSameXy(existing[k - 2][0], existing[k - 1][0])
  let botXyMax = maxSafePolyInset(existing[0][0])
  let topXyMax = maxSafePolyInset(existing[k - 1][0])

  var wBot, wTop: float
  if k == 2 and doTop and doBot:
    let w = min(min(width, h * 0.45), min(botXyMax, topXyMax))
    wBot = w
    wTop = w
  else:
    wBot = min(min(width, botAvail * 0.9), botXyMax)
    wTop = min(min(width, topAvail * 0.9), topXyMax)

  var clampedW = none(float)
  if doBot and botIsVert and wBot < width - 1e-9:
    clampedW = some(if clampedW.isSome: fmin(clampedW.get, wBot) else: wBot)
  if doTop and topIsVert and wTop < width - 1e-9:
    clampedW = some(if clampedW.isSome: fmin(clampedW.get, wTop) else: wTop)

  # Bottom end.
  if doBot and botIsVert and wBot > 1e-7:
    let basePoly = existing[0][0]
    for s in 0..segments:
      let t = float(s) / float(segments)
      var ins, dz: float
      if segments == 1:
        ins = wBot * (1.0 - t)
        dz = wBot * t
      else:
        let a = t * Pi * 0.5
        ins = wBot * (1.0 - sin(a))
        dz = wBot * (1.0 - cos(a))
      finalRings.add((insetCcwPoly(basePoly, ins), z0 + dz, "bevel"))
  else:
    finalRings.add((existing[0][0], existing[0][1], "side"))

  # Middle untouched rings (preserving any existing bevel).
  for idx in 1..<k - 1:
    let tag = if isSameXy(existing[idx - 1][0], existing[idx][0]): "side" else: "bevel"
    finalRings.add((existing[idx][0], existing[idx][1], tag))

  # Top end.
  if doTop and topIsVert and wTop > 1e-7:
    let topPoly = existing[k - 1][0]
    for s in 0..segments:
      let t = float(s) / float(segments)
      var ins, dz: float
      if segments == 1:
        ins = wTop * t
        dz = wTop * (1.0 - t)
      else:
        let a = t * Pi * 0.5
        ins = wTop * (1.0 - cos(a))
        dz = wTop * (1.0 - sin(a))
      let tag = if s == 0: "side" else: "bevel"
      finalRings.add((insetCcwPoly(topPoly, ins), z1 - dz, tag))
  else:
    let tag = if isSameXy(existing[k - 2][0], existing[k - 1][0]): "side" else: "bevel"
    finalRings.add((existing[k - 1][0], existing[k - 1][1], tag))

  # Deduplicate consecutive rings at virtually identical Z & XY.
  var cleanRings: seq[TaggedZPrismRing] = @[]
  for r in finalRings:
    if cleanRings.len > 0:
      let prev = cleanRings[^1]
      if abs(prev[1] - r[1]) < 1e-7 and isSameXy(prev[0], r[0]):
        continue
    cleanRings.add(r)

  var nm = newPolyMesh()
  nm.materials = m.materials
  nm.smoothAngleDeg = m.smoothAngleDeg
  nm.weightedNormals = m.weightedNormals
  var rings: seq[seq[int]] = @[]
  for (p2, z, _) in cleanRings:
    var ring: seq[int] = @[]
    for (x, y) in p2:
      ring.add(nm.addVert(vec3(x, y, z)))
    rings.add(ring)

  # Bottom cap.
  var botRev: seq[int] = @[]
  for i in countdown(rings[0].len - 1, 0):
    botRev.add(rings[0][i])
  discard nm.addFace(botRev, opId, some("bottom"))
  # Side & bevel quad strips.
  for i in 0..<rings.len - 1:
    let tag = cleanRings[i + 1][2]
    for j in 0..<n:
      let nj = (j + 1) mod n
      discard nm.addFace(
        @[rings[i][j], rings[i][nj], rings[i + 1][nj], rings[i + 1][j]], opId, some(tag))
  # Top cap.
  discard nm.addFace(rings[^1], opId, some("top"))
  discard nm.ensureOutwardWinding()
  var rimCands = collectZCylinderSurfaces(m)
  if segments == 1:
    var conesToSnap: seq[(Vec3, float, float)] = @[]
    let baseCands = rimCands
    for cand in baseCands:
      let (surf, ss) = cand
      if ss and surf.kind == skCylinder:
        let origin = surf.cylOrigin
        let radius = surf.cylRadius
        if doTop and topIsVert and wTop > 1e-7 and radius > wTop + 1e-7:
          conesToSnap.add((origin, z1, radius - wTop))
          rimCands.add((cone(vec3(origin.x, origin.y, z1), -Vec3Z, radius - wTop, Pi / 4.0), true))
        if doBot and botIsVert and wBot > 1e-7 and radius > wBot + 1e-7:
          conesToSnap.add((origin, z0, radius - wBot))
          rimCands.add((cone(vec3(origin.x, origin.y, z0), Vec3Z, radius - wBot, Pi / 4.0), true))
    # Snap miter-drifted circular chamfer rings to exact R - w.
    for (origin, zCap, rTarget) in conesToSnap:
      for v in mitems(nm.verts):
        if abs(v.z - zCap) < 1e-6:
          let dx = v.x - origin.x
          let dy = v.y - origin.y
          let r = hypot(dx, dy)
          if r > 1e-9 and abs(r - rTarget) < 0.05 * rTarget:
            v.x = origin.x + dx * (rTarget / r)
            v.y = origin.y + dy * (rTarget / r)
  tagMatchingCurvedSurfaces(nm, rimCands)
  tagUntaggedPlanarFaces(nm)
  some((nm, clampedW))

proc tryBevelVerticalPrism(
    m: PolyMesh, radius: float, segments: int, opId: uint32,
): Option[(PolyMesh, Option[float])] =
  let fpOpt = extractZPrismFootprint(m)
  if fpOpt.isNone:
    return none((PolyMesh, Option[float]))
  let foot = fpOpt.get
  let (z0, z1) = (foot.z0, foot.z1)
  let poly = foot.outer
  let holes = foot.holes
  let n = poly.len
  var rounded: seq[(float, float)] = @[]
  var filletCyls: seq[(AnalyticSurface, bool)] = @[]
  let zMid = 0.5 * (z0 + z1)
  let cosSharpThresh = cos(toRadians(20.0))
  var beveledAny = false
  var minClampedD = none(float)

  for i in 0..<n:
    let prev = poly[(i + n - 1) mod n]
    let curr = poly[i]
    let next = poly[(i + 1) mod n]
    let e1 = (prev[0] - curr[0], prev[1] - curr[1])
    let e2 = (next[0] - curr[0], next[1] - curr[1])
    let l1 = hypot(e1[0], e1[1])
    let l2 = hypot(e2[0], e2[1])
    if l1 < 1e-6 or l2 < 1e-6:
      return none((PolyMesh, Option[float]))
    let u1 = (e1[0] / l1, e1[1] / l1)
    let u2 = (e2[0] / l2, e2[1] / l2)
    # Skip nearly straight / smooth-curve vertices (turn < 20 deg).
    let cosTurn = -(u1[0] * u2[0] + u1[1] * u2[1])
    if cosTurn > cosSharpThresh:
      rounded.add(curr)
      continue
    beveledAny = true

    let d = min(min(radius, l1 * 0.45), l2 * 0.45)
    if d < radius - 1e-9:
      minClampedD = some(if minClampedD.isSome: fmin(minClampedD.get, d) else: d)
    let pStart = (curr[0] + u1[0] * d, curr[1] + u1[1] * d)
    let pEnd = (curr[0] + u2[0] * d, curr[1] + u2[1] * d)

    if segments == 1:
      rounded.add(pStart)
      rounded.add(pEnd)
    else:
      # Circular fillet tangent to both edges at pStart and pEnd.
      let dot = clamp(u1[0] * u2[0] + u1[1] * u2[1], -0.999, 0.999)
      let halfAngle = arccos(dot) * 0.5
      let tanHalf = tan(halfAngle)
      let arcR = d * tanHalf
      # Bisector direction pointing inward.
      let bis = (u1[0] + u2[0], u1[1] + u2[1])
      let bl = hypot(bis[0], bis[1])
      if bl < 1e-6:
        rounded.add(pStart)
        rounded.add(pEnd)
        continue
      let distC = d / cos(halfAngle)
      let center = (curr[0] + (bis[0] / bl) * distC, curr[1] + (bis[1] / bl) * distC)
      if segments >= 3 and arcR > 1e-7:
        # CCW outer loop: convex corner turns left, concave turns right.
        let crossZ = u2[0] * u1[1] - u2[1] * u1[0]
        let sameSense = crossZ >= 0.0
        filletCyls.add((cylinder(vec3(center[0], center[1], zMid), Vec3Z, arcR), sameSense))
      let a0 = arctan2(pStart[1] - center[1], pStart[0] - center[0])
      var a1 = arctan2(pEnd[1] - center[1], pEnd[0] - center[0])
      var da = a1 - a0
      while da > Pi:
        da -= 2.0 * Pi
      while da < -Pi:
        da += 2.0 * Pi
      a1 = a0 + da
      for s in 0..segments:
        let t = float(s) / float(segments)
        let a = a0 + (a1 - a0) * t
        rounded.add((center[0] + arcR * cos(a), center[1] + arcR * sin(a)))
  if not beveledAny:
    return none((PolyMesh, Option[float]))
  let roundedSimp = simplifyCollinear2d(rounded, 1e-8)
  if roundedSimp.len < 3 or polyHasSelfIntersection2d(roundedSimp):
    return none((PolyMesh, Option[float]))
  for hole in holes:
    if not loopsDisjointAndContained(roundedSimp, hole):
      return none((PolyMesh, Option[float]))
  var res: PolyMesh
  try:
    if holes.len == 0:
      res = makeExtrude2d(roundedSimp, z0, z1, opId)
    else:
      res = makeExtrude2dWithHoles(roundedSimp, holes, z0, z1, opId)
  except DrawingbadgerError:
    return none((PolyMesh, Option[float]))
  # Preserve exact analytic cylinders on filleted corners and inherited walls.
  filletCyls.add(collectZCylinderSurfaces(m))
  tagMatchingCurvedSurfaces(res, filletCyls)
  res.tagAllFaces("bevel")
  if m.materials.len == 1:
    assignMaterial(res, m.materials[0], none(string))
  elif m.materials.len > 1:
    transferFaceMaterials(m, res)
  res.smoothAngleDeg = m.smoothAngleDeg
  res.weightedNormals = m.weightedNormals
  some((res, minClampedD))

## Minimum 2D Euclidean distance between two closed polygons.
func minPolyClearance2d(a, b: seq[(float, float)]): float =
  var best = Inf
  for p in a:
    for j in 0..<b.len:
      best = fmin(best, pointSegDist2d(p, b[j], b[(j + 1) mod b.len]))
  for p in b:
    for j in 0..<a.len:
      best = fmin(best, pointSegDist2d(p, a[j], a[(j + 1) mod a.len]))
  best

## Exact top and/or bottom outer-rim bevel on an axis-aligned Z-prism with
## triangulated caps and/or inner through-holes.
proc tryBevelZRimsFootprint(
    m: PolyMesh, width: float, segments: int, doTop, doBot: bool, opId: uint32,
): Option[(PolyMesh, Option[float])] =
  let fpOpt = extractZPrismFootprint(m)
  if fpOpt.isNone:
    return none((PolyMesh, Option[float]))
  let foot = fpOpt.get
  let (z0, z1) = (foot.z0, foot.z1)
  let outer = foot.outer
  let holes = foot.holes
  let h = z1 - z0
  if h < 1e-9 or outer.len < 3:
    return none((PolyMesh, Option[float]))

  let zMax = if doTop and doBot: h * 0.45 else: h * 0.9
  var xyMax = maxSafePolyInset(outer)
  for hole in holes:
    let clr = minPolyClearance2d(outer, hole)
    if clr.isFinite:
      xyMax = fmin(xyMax, clr * 0.85)
  var w = min(min(width, zMax), xyMax)
  if w <= 1e-7:
    return none((PolyMesh, Option[float]))

  # Ensure the inset outer loop stays simple and encloses every through-hole.
  var insetOk = false
  for _ in 0..<6:
    let insetOuter = insetCcwPoly(outer, w)
    var holesContained = true
    for hole in holes:
      if not loopsDisjointAndContained(insetOuter, hole):
        holesContained = false
        break
    if not polyHasSelfIntersection2d(insetOuter) and holesContained:
      insetOk = true
      break
    w *= 0.5
    if w <= 1e-7:
      break
  if not insetOk:
    return none((PolyMesh, Option[float]))

  let clampedW = if w < width - 1e-9: some(w) else: none(float)
  let meshBb = m.aabb()
  let xyTol = fmax(1e-5 * fmax(meshBb.size.x, meshBb.size.y), 1e-9)
  let isSameXy = proc(a, b: seq[(float, float)]): bool =
    for i in 0..<min(a.len, b.len):
      if hypot(a[i][0] - b[i][0], a[i][1] - b[i][1]) >= xyTol:
        return false
    true

  var finalRings: seq[TaggedZPrismRing] = @[]
  if doBot:
    for s in 0..segments:
      let t = float(s) / float(segments)
      var ins, dz: float
      if segments == 1:
        ins = w * (1.0 - t)
        dz = w * t
      else:
        let a = t * Pi * 0.5
        ins = w * (1.0 - sin(a))
        dz = w * (1.0 - cos(a))
      finalRings.add((insetCcwPoly(outer, ins), z0 + dz, "bevel"))
  else:
    finalRings.add((outer, z0, "side"))

  if doTop:
    for s in 0..segments:
      let t = float(s) / float(segments)
      var ins, dz: float
      if segments == 1:
        ins = w * t
        dz = w * (1.0 - t)
      else:
        let a = t * Pi * 0.5
        ins = w * (1.0 - cos(a))
        dz = w * (1.0 - sin(a))
      let tag = if s == 0: "side" else: "bevel"
      finalRings.add((insetCcwPoly(outer, ins), z1 - dz, tag))
  else:
    finalRings.add((outer, z1, "side"))

  var cleanRings: seq[TaggedZPrismRing] = @[]
  for r in finalRings:
    if cleanRings.len > 0:
      let prev = cleanRings[^1]
      if abs(prev[1] - r[1]) < 1e-7 and isSameXy(prev[0], r[0]):
        continue
    cleanRings.add(r)
  if cleanRings.len < 2:
    return none((PolyMesh, Option[float]))

  var nm = newPolyMesh()
  nm.materials = m.materials
  nm.smoothAngleDeg = m.smoothAngleDeg
  nm.weightedNormals = m.weightedNormals
  let n = outer.len

  var rings: seq[seq[int]] = @[]
  for (p2, z, _) in cleanRings:
    var ring: seq[int] = @[]
    for (x, y) in p2:
      ring.add(nm.addVert(vec3(x, y, z)))
    rings.add(ring)

  # Outer side & bevel quad strips.
  for i in 0..<rings.len - 1:
    let tag = cleanRings[i + 1][2]
    for j in 0..<n:
      let nj = (j + 1) mod n
      discard nm.addFace(
        @[rings[i][j], rings[i][nj], rings[i + 1][nj], rings[i + 1][j]], opId, some(tag))

  # Inner through-hole vertical walls.
  var botHoles: seq[tuple[pts: seq[(float, float)], idx: seq[int]]] = @[]
  var topHoles: seq[tuple[pts: seq[(float, float)], idx: seq[int]]] = @[]
  for hole in holes:
    let hn = hole.len
    var hBot: seq[int] = @[]
    var hTop: seq[int] = @[]
    for (x, y) in hole:
      hBot.add(nm.addVert(vec3(x, y, z0)))
    for (x, y) in hole:
      hTop.add(nm.addVert(vec3(x, y, z1)))
    for j in 0..<hn:
      let nj = (j + 1) mod hn
      discard nm.addFace(@[hBot[j], hBot[nj], hTop[nj], hTop[j]], opId, some("side"))
    botHoles.add((hole, hBot))
    topHoles.add((hole, hTop))

  # Bottom & top caps.
  let topRing = rings[^1]
  if holes.len == 0:
    var botRev: seq[int] = @[]
    for i in countdown(rings[0].len - 1, 0):
      botRev.add(rings[0][i])
    discard nm.addFace(botRev, opId, some("bottom"))
    discard nm.addFace(topRing, opId, some("top"))
  else:
    var botHoleLoops: seq[HoleLoop2d] = @[]
    for hh in botHoles:
      botHoleLoops.add((hh.pts, hh.idx))
    var topHoleLoops: seq[HoleLoop2d] = @[]
    for hh in topHoles:
      topHoleLoops.add((hh.pts, hh.idx))
    let botTris = triangulatePolygonWithHoles2d(cleanRings[0][0], rings[0], botHoleLoops)
    let topTris = triangulatePolygonWithHoles2d(cleanRings[^1][0], topRing, topHoleLoops)
    if botTris.len == 0 or topTris.len == 0:
      return none((PolyMesh, Option[float]))
    for tri in botTris:
      discard nm.addFace(@[tri[0], tri[2], tri[1]], opId, some("bottom"))
    for tri in topTris:
      discard nm.addFace(@[tri[0], tri[1], tri[2]], opId, some("top"))

  discard nm.ensureOutwardWinding()
  let inv = compute(nm)
  if not isValidSolid(inv):
    return none((PolyMesh, Option[float]))
  some((nm, clampedW))

## Sector-based general polyhedral chamfer for arbitrary selected edges.
##
## Around each vertex touched by >= 2 selected edges, the cyclic fan of
## incident faces is partitioned into contiguous sectors separated by selected
## edges. Faces sharing an unselected edge stay welded on the same offset
## vertex (so triangulated flat caps never crack), while each selected edge
## receives a bevel strip and >= 3-selected-edge corners receive a
## topologically ordered corner polygon.
proc bevelGeneralPolyhedron(
    m: PolyMesh, selectedEdges: seq[(int, int)], width: float, opId: uint32,
): (PolyMesh, Option[float]) =
  var selSet = initHashSet[(int, int)]()
  for e in selectedEdges:
    selSet.incl(e)
  var outp = newPolyMesh()
  outp.materials = m.materials
  outp.surfaces = m.surfaces
  outp.smoothAngleDeg = m.smoothAngleDeg
  outp.weightedNormals = m.weightedNormals

  var affectedVerts = initHashSet[int]()
  for (u, v) in selSet:
    affectedVerts.incl(u)
    affectedVerts.incl(v)

  var faceNormals = newSeq[Vec3](m.faces.len)
  for fi in 0..<m.faces.len:
    faceNormals[fi] = m.faceNormal(fi)

  # Per-vertex incident face records: (fi, prevV, nextV).
  var vInc = newSeq[seq[(int, int, int)]](m.verts.len)
  for fi, f in m.faces:
    let n = f.verts.len
    for i in 0..<n:
      let v = f.verts[i]
      let prev = f.verts[(i + n - 1) mod n]
      let next = f.verts[(i + 1) mod n]
      vInc[v].add((fi, prev, next))

  # Output vertex list for every (fi, origV), plus tentative displacement from
  # origV so a global triangle-flip safety clamp can run before finalizing.
  var faceCornerMap: Table[(int, int), seq[int]]
  var outOrigPos: seq[Vec3] = @[]
  var outDisp: seq[Vec3] = @[]
  var cornerPolys: seq[seq[int]] = @[]
  var minClampedW = none(float)

  proc addOutVert(orig, disp: Vec3): int =
    let idx = outp.addVert(orig + disp)
    outOrigPos.add(orig)
    outDisp.add(disp)
    idx

  for vi, p in m.verts:
    let inc = vInc[vi]
    if vi notin affectedVerts:
      let nvi = addOutVert(p, Vec3Zero)
      for (fi, _, _) in inc:
        faceCornerMap[(fi, vi)] = @[nvi]
      continue
    if inc.len == 0:
      continue

    # Walk the cyclic face fan around `vi` using half-edge pairing.
    var byPrev: Table[int, (int, int)]
    var fanValid = true
    for (fi, prevV, nextV) in inc:
      if byPrev.hasKey(prevV):
        fanValid = false
        break
      byPrev[prevV] = (fi, nextV)

    var fan: seq[(int, int, int)] = @[]
    if fanValid:
      let (startFi, startPrev, startNext) = inc[0]
      var curFi = startFi
      var curPrev = startPrev
      var curNext = startNext
      for _ in 0..<inc.len:
        fan.add((curFi, curPrev, curNext))
        if byPrev.hasKey(curNext):
          let (nfi, nnext) = byPrev[curNext]
          curPrev = curNext
          curFi = nfi
          curNext = nnext
        else:
          fanValid = false
          break
      if curFi != startFi or fan.len != inc.len:
        fanValid = false

    if not fanValid:
      let nvi = addOutVert(p, Vec3Zero)
      for (fi, _, _) in inc:
        faceCornerMap[(fi, vi)] = @[nvi]
      continue

    let d = fan.len
    var selPos: seq[int] = @[]
    for k in 0..<d:
      if selSet.contains(edgeKey(vi, fan[k][2])):
        selPos.add(k)

    if selPos.len == 0:
      let nvi = addOutVert(p, Vec3Zero)
      for (fi, _, _) in fan:
        faceCornerMap[(fi, vi)] = @[nvi]
      continue

    if selPos.len == 1:
      # Isolated selected-edge endpoint: split the corner along the two
      # flanking non-selected edges so the bevel strip ends cleanly in-plane.
      let s = selPos[0]
      let recLeft = fan[s]
      let recRight = fan[(s + 1) mod d]
      let wSel = recLeft[2]
      let wLeft = recLeft[1]
      let wRight = recRight[2]
      let vSel = m.verts[wSel] - p
      let vLeft = m.verts[wLeft] - p
      let vRight = m.verts[wRight] - p
      let lSel = vSel.len
      let lLeft = vLeft.len
      let lRight = vRight.len
      let uSel = if lSel > 1e-12: vSel / lSel else: Vec3Zero
      let uLeft = if lLeft > 1e-12: vLeft / lLeft else: Vec3Zero
      let uRight = if lRight > 1e-12: vRight / lRight else: Vec3Zero
      let sinLeft = uLeft.cross(uSel).len
      let sinRight = uRight.cross(uSel).len
      let collinearCap = d >= 4 and uLeft.cross(uRight).len <= 1e-3
      if lLeft <= 1e-12 or lRight <= 1e-12 or sinLeft <= 1e-3 or sinRight <= 1e-3 or
          collinearCap:
        # Degenerate or straight T-junction endpoint: keep welded.
        let nvi = addOutVert(p, Vec3Zero)
        for (fi, _, _) in fan:
          faceCornerMap[(fi, vi)] = @[nvi]
        continue
      let fracLeft = if wLeft in affectedVerts: 0.45 else: 0.85
      let fracRight = if wRight in affectedVerts: 0.45 else: 0.85
      let tLeft = min(width / fmax(sinLeft, 0.35), fracLeft * lLeft)
      let tRight = min(width / fmax(sinRight, 0.35), fracRight * lRight)
      if tLeft * sinLeft < width - 1e-9:
        let eff = tLeft * sinLeft
        minClampedW = some(if minClampedW.isSome: fmin(minClampedW.get, eff) else: eff)
      if tRight * sinRight < width - 1e-9:
        let eff = tRight * sinRight
        minClampedW = some(if minClampedW.isSome: fmin(minClampedW.get, eff) else: eff)
      let vl = addOutVert(p, uLeft * tLeft)
      let vr = addOutVert(p, uRight * tRight)
      faceCornerMap[(recLeft[0], vi)] = @[vl]
      faceCornerMap[(recRight[0], vi)] = @[vr]
      if d == 3:
        let fCap = fan[(s + 2) mod 3][0]
        faceCornerMap[(fCap, vi)] = @[vr, vl]
      else:
        let vm = addOutVert(p, Vec3Zero)
        let startCap = (s + 2) mod d
        let endCap = (s + d - 1) mod d
        faceCornerMap[(fan[startCap][0], vi)] = @[vr, vm]
        faceCornerMap[(fan[endCap][0], vi)] = @[vm, vl]
        var k = (startCap + 1) mod d
        while k != endCap:
          faceCornerMap[(fan[k][0], vi)] = @[vm]
          k = (k + 1) mod d
        cornerPolys.add(@[vl, vm, vr])
      continue

    let mCount = selPos.len
    var sectorVerts: seq[int] = @[]
    for s in 0..<mCount:
      let startK = (selPos[s] + 1) mod d
      let endK = selPos[(s + 1) mod mCount]
      var secIndices: seq[int] = @[]
      var k = startK
      while true:
        secIndices.add(k)
        if k == endK:
          break
        k = (k + 1) mod d

      let firstRec = fan[startK]
      let lastRec = fan[endK]
      let wIn = firstRec[1] # selected spoke entering first face
      let wOut = lastRec[2] # selected spoke leaving last face
      let vIn = m.verts[wIn] - p
      let vOut = m.verts[wOut] - p
      let lIn = fmax(vIn.len, 1e-12)
      let lOut = fmax(vOut.len, 1e-12)
      let uIn = vIn / lIn
      let uOut = vOut / lOut

      let nFirst = faceNormals[firstRec[0]]
      let nLast = faceNormals[lastRec[0]]
      var allCoplanar = true
      for idx in secIndices:
        if faceNormals[fan[idx][0]].dot(nFirst) <= 0.995:
          allCoplanar = false
          break

      var dirScale: Vec3
      if allCoplanar:
        var nAvg = Vec3Zero
        for idx in secIndices:
          nAvg = nAvg + faceNormals[fan[idx][0]]
        let nS = if nAvg.lenSq > 1e-12: nAvg.normalized else: nFirst
        let mIn = uIn.cross(nS).normalized
        let mOut = nS.cross(uOut).normalized
        let denom = 1.0 + mIn.dot(mOut)
        if denom > 0.15:
          var miter = (mIn + mOut) / denom
          let ml = miter.len
          if ml > 2.5:
            miter = miter * (2.5 / ml)
          dirScale = miter
        else:
          let avg = mIn + mOut
          if avg.lenSq > 1e-12:
            dirScale = avg.normalized
          else:
            dirScale = (uIn + uOut).normalized
      else:
        # Non-coplanar sector: slide along the plane-plane crease line.
        let mIn = uIn.cross(nFirst).normalized
        let mOut = nLast.cross(uOut).normalized
        let mAvg = mIn + mOut
        var crease = nFirst.cross(nLast)
        if crease.lenSq > 1e-10:
          crease = crease.normalized
          if crease.dot(mAvg) < 0.0:
            crease = -crease
          let sinIn = crease.cross(uIn).len
          let sinOut = crease.cross(uOut).len
          let avgSin = fmax(0.5 * (sinIn + sinOut), 0.4)
          let scale = fmin(1.0 / avgSin, 2.5)
          dirScale = crease * scale
        elif mAvg.lenSq > 1e-12:
          dirScale = mAvg.normalized
        else:
          dirScale = Vec3Zero

      # Clamp effective width so displacement never crosses adjacent edges.
      var maxW = width
      let pIn = dirScale.dot(uIn)
      if pIn > 1e-6:
        maxW = fmin(maxW, 0.45 * lIn / pIn)
      let pOut = dirScale.dot(uOut)
      if pOut > 1e-6:
        maxW = fmin(maxW, 0.45 * lOut / pOut)
      # Interior unselected spoke edges of the sector.
      for idx in 0..<max(secIndices.len, 1) - 1:
        if idx >= secIndices.len - 1:
          break
        let wk = fan[secIndices[idx]][2]
        let vk = m.verts[wk] - p
        let lk = vk.len
        if lk > 1e-12:
          let uk = vk / lk
          let pk = dirScale.dot(uk)
          if pk > 1e-6:
            let frac = if wk in affectedVerts: 0.45 else: 0.85
            maxW = fmin(maxW, frac * lk / pk)
      if maxW < width - 1e-9:
        minClampedW = some(if minClampedW.isSome: fmin(minClampedW.get, maxW) else: maxW)

      let nvi = addOutVert(p, dirScale * maxW)
      sectorVerts.add(nvi)
      for idx in secIndices:
        faceCornerMap[(fan[idx][0], vi)] = @[nvi]

    if mCount >= 3:
      # Reverse fan sector order so every corner polygon edge opposes its
      # incident bevel quad.
      var polyVerts: seq[int] = @[]
      for i in countdown(sectorVerts.len - 1, 0):
        polyVerts.add(sectorVerts[i])
      cornerPolys.add(polyVerts)

  # Global face-orientation safety guard: ensure no original mesh triangle
  # flips or collapses.
  var globalScale = 1.0
  for fi, nOrig in faceNormals:
    if nOrig.lenSq < 1e-12:
      continue
    for tri in m.triangulateFace(fi):
      let (ia, ib, ic) = (tri[0], tri[1], tri[2])
      if not faceCornerMap.hasKey((fi, ia)) or not faceCornerMap.hasKey((fi, ib)) or
          not faceCornerMap.hasKey((fi, ic)):
        continue
      let mas = faceCornerMap[(fi, ia)]
      let mbs = faceCornerMap[(fi, ib)]
      let mcs = faceCornerMap[(fi, ic)]
      let orig2a = (m.verts[ib] - m.verts[ia]).cross(m.verts[ic] - m.verts[ia]).dot(nOrig)
      if orig2a <= 1e-12:
        continue
      let min2a = 0.05 * orig2a
      for maIdx in mas:
        for mbIdx in mbs:
          for mcIdx in mcs:
            if outDisp[maIdx].lenSq < 1e-24 and outDisp[mbIdx].lenSq < 1e-24 and
                outDisp[mcIdx].lenSq < 1e-24:
              continue
            let (ma, mb, mc) = (maIdx, mbIdx, mcIdx)
            let eval2a = proc(t: float): float =
              let pa = outOrigPos[ma] + outDisp[ma] * t
              let pb = outOrigPos[mb] + outDisp[mb] * t
              let pc = outOrigPos[mc] + outDisp[mc] * t
              (pb - pa).cross(pc - pa).dot(nOrig)
            if eval2a(globalScale) < min2a:
              var lo = 0.0
              var hi = globalScale
              for _ in 0..<16:
                let mid = 0.5 * (lo + hi)
                if eval2a(mid) >= min2a:
                  lo = mid
                else:
                  hi = mid
              globalScale = lo

  if globalScale < 1.0 - 1e-6:
    let clamped = width * globalScale
    minClampedW = some(if minClampedW.isSome: fmin(minClampedW.get, clamped) else: clamped)
    for vi in 0..<outp.verts.len:
      outp.verts[vi] = outOrigPos[vi] + outDisp[vi] * globalScale

  # 1. Emit original faces with their sector-mapped vertices.
  for fi, f in m.faces:
    var newFv: seq[int] = @[]
    for v in f.verts:
      if faceCornerMap.hasKey((fi, v)):
        for nvi in faceCornerMap[(fi, v)]:
          if newFv.len == 0 or newFv[^1] != nvi:
            newFv.add(nvi)
    if newFv.len > 1 and newFv[0] == newFv[^1]:
      discard newFv.pop()
    if newFv.len >= 3:
      let outFi = outp.addFaceWithTags(newFv, opId, some(f.lineage), f.tags)
      outp.faces[outFi].matId = f.matId
      outp.faces[outFi].surface = f.surface

  # 2. Emit bevel strips only across selected edges (deterministic sorted order).
  let adj = m.buildAdjacency()
  var sortedSel: seq[(int, int)] = @[]
  for e in selSet:
    sortedSel.add(e)
  sortedSel.sort()
  var stripsEmitted = 0
  for (u, v) in sortedSel:
    let key = edgeKey(u, v)
    if not adj.edgeFaces.hasKey(key):
      continue
    let incFaces = adj.edgeFaces[key]
    if incFaces.len != 2:
      continue
    let f0 = incFaces[0]
    let f1 = incFaces[1]
    let fv0 = m.faces[f0].verts
    var forward = false
    for i in 0..<fv0.len:
      if fv0[i] == u and fv0[(i + 1) mod fv0.len] == v:
        forward = true
        break
    let (a, b) = if forward: (u, v) else: (v, u)
    # `f0` traverses a -> b: its corner at `a` leaves along (a, b) (last mapped
    # vert), and its corner at `b` enters along (a, b) (first mapped vert).
    var a0 = -1
    var b0 = -1
    var b1 = -1
    var a1 = -1
    if faceCornerMap.hasKey((f0, a)) and faceCornerMap[(f0, a)].len > 0:
      a0 = faceCornerMap[(f0, a)][^1]
    if faceCornerMap.hasKey((f0, b)) and faceCornerMap[(f0, b)].len > 0:
      b0 = faceCornerMap[(f0, b)][0]
    if faceCornerMap.hasKey((f1, b)) and faceCornerMap[(f1, b)].len > 0:
      b1 = faceCornerMap[(f1, b)][^1]
    if faceCornerMap.hasKey((f1, a)) and faceCornerMap[(f1, a)].len > 0:
      a1 = faceCornerMap[(f1, a)][0]
    if a0 != -1 and b0 != -1 and b1 != -1 and a1 != -1:
      var quad: seq[int] = @[]
      for x in [a0, a1, b1, b0]:
        if quad.len == 0 or quad[^1] != x:
          quad.add(x)
      if quad.len > 1 and quad[0] == quad[^1]:
        discard quad.pop()
      if quad.len >= 3:
        discard outp.addFace(quad, opId, some("bevel"))
        inc stripsEmitted

  if stripsEmitted == 0:
    raise newException(
      DrawingbadgerError,
      "bevel: selected edges could not be beveled at this width (0 bevel strips emitted)")

  # 3. Emit vertex corner polygons at >= 3-selected-edge junctions.
  for polyVerts in cornerPolys:
    if polyVerts.len >= 3:
      discard outp.addFace(polyVerts, opId, some("bevel_corner"))

  let weldEps = clamp(m.aabb().size.len * 1e-8, 1e-12, 1e-7)
  outp.weldAndClean(weldEps)
  discard outp.ensureOutwardWinding()

  # Tag newly created planar chamfer & corner faces with exact Plane surfaces.
  let planarityTol = fmax(outp.aabb().size.len * 1e-5, 1e-7)
  for fi in 0..<outp.faces.len:
    if outp.faces[fi].surface.isSome or outp.faces[fi].verts.len < 3:
      continue
    let fnrm = outp.faceNormal(fi)
    if fnrm.lenSq < 0.5:
      continue
    let p0 = outp.verts[outp.faces[fi].verts[0]]
    var isPlanar = true
    for vi in outp.faces[fi].verts:
      if abs((outp.verts[vi] - p0).dot(fnrm)) > planarityTol:
        isPlanar = false
        break
    if isPlanar:
      let sid = outp.addSurface(plane(p0, fnrm))
      outp.faces[fi].surface = some(newSurfaceRef(sid, true))
  (outp, minClampedW)
