## Mesh modifiers.
##
## Port of `drawingbadger-core/src/deform.rs`:
## - True normal-offset `solidifyMesh` (angle-weighted vertex pseudonormals +
##   miter clamping)
## - Non-linear deformers: `deformSimple` (bend, twist, taper), `deformCurve`,
##   `deformLattice` with automatic edge pre-subdivision.

import std/[algorithm, math, options, strutils, tables]
import ./[analytic, boolean, curves, errors, invariants, mesh, vecmath]

func sortedKeys[K, V](t: Table[K, V]): seq[K] =
  for k in t.keys:
    result.add(k)
  result.sort()

## Subdivide edges longer than `max edge len` via midpoint triangle splitting
## (preserving watertightness).
proc subdivideForDeform*(m: PolyMesh, axis: char, stepsIn: int, opId: uint32): PolyMesh =
  let steps = clamp(stepsIn, 1, 24)
  let bb = m.aabb()
  let sz = bb.size
  let axisLen =
    case axis
    of 'x', 'X': sz.x
    of 'y', 'Y': sz.y
    else: sz.z
  let targetLen = fmax(axisLen / float(steps), 1e-4)

  # Triangulate first so midpoint splits never create T-junctions across
  # shared edges.
  var cur = newPolyMesh()
  cur.verts = m.verts
  cur.materials = m.materials
  cur.smoothAngleDeg = m.smoothAngleDeg
  cur.weightedNormals = m.weightedNormals
  cur.pivot = m.pivot
  for fi, f in m.faces:
    for tri in m.triangulateFace(fi):
      let nf = cur.addFace(@[tri[0], tri[1], tri[2]], opId, none(string))
      cur.faces[nf].matId = f.matId
      cur.faces[nf].tags = f.tags

  # Up to 4 uniform midpoint-refinement passes until longest edge <= target
  # (capped at 40k tris).
  for passIdx in 0..<4:
    var maxE = 0.0
    for f in cur.faces:
      if f.verts.len != 3:
        continue
      for edge in [(f.verts[0], f.verts[1]), (f.verts[1], f.verts[2]), (f.verts[2], f.verts[0])]:
        maxE = fmax(maxE, (cur.verts[edge[0]] - cur.verts[edge[1]]).len)
    if maxE <= targetLen * 1.15 or cur.faces.len * 4 > 40_000:
      break
    var next = newPolyMesh()
    next.verts = cur.verts
    next.materials = cur.materials
    next.smoothAngleDeg = cur.smoothAngleDeg
    next.weightedNormals = cur.weightedNormals
    next.pivot = cur.pivot
    var midCache: Table[(int, int), int]
    proc getMid(a, b: int, verts: var seq[Vec3]): int =
      let k = edgeKey(a, b)
      if midCache.hasKey(k):
        return midCache[k]
      let p = (verts[a] + verts[b]) * 0.5
      let id = verts.len
      verts.add(p)
      midCache[k] = id
      id
    for f in cur.faces:
      if f.verts.len != 3:
        continue
      let (a, b, c) = (f.verts[0], f.verts[1], f.verts[2])
      let ab = getMid(a, b, next.verts)
      let bc = getMid(b, c, next.verts)
      let ca = getMid(c, a, next.verts)
      for t in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]:
        let nf = next.addFace(@[t[0], t[1], t[2]], opId, none(string))
        next.faces[nf].matId = f.matId
        next.faces[nf].tags = f.tags
    cur = next
  cur

## Map an optional surface id through a per-index lookup table.
func mappedSurface(lookup: seq[Option[uint32]], id: uint32): Option[uint32] =
  if int(id) < lookup.len: lookup[int(id)] else: none(uint32)

proc solidifyTrimmedZCaps(
    m: PolyMesh, keepFaces: seq[int], outerVDisp: seq[Vec3], thickness: float,
    outerFac, innerFac: float, openTop: bool, opId: uint32,
): Option[PolyMesh]

## True normal-offset Solidify modifier (angle-weighted vertex pseudonormals +
## miter clamping).
proc solidifyMesh*(
    m: PolyMesh,
    thickness: float,
    offset: float,
    openTop: bool,
    opId: uint32,
): PolyMesh =
  if abs(thickness) < 1e-9:
    raise newException(DrawingbadgerError, "solidify thickness must be non-zero")
  if m.faces.len == 0 or m.verts.len == 0:
    raise newException(DrawingbadgerError, "solidify: empty mesh")

  let bb = m.aabb()
  let zTol = fmax(1e-4 * bb.size.z, 1e-9)
  var keepFaces: seq[int] = @[]
  var skippedTop = 0
  for fi, f in m.faces:
    if openTop:
      let n = m.faceNormal(fi)
      var zAvg = 0.0
      for vi in f.verts:
        zAvg += m.verts[vi].z
      zAvg /= float(max(f.verts.len, 1))
      var allAtTop = true
      for vi in f.verts:
        if abs(m.verts[vi].z - bb.max.z) >= zTol:
          allAtTop = false
          break
      if (n.z > 0.85 and abs(zAvg - bb.max.z) < zTol) or (n.lenSq < 1e-12 and allAtTop):
        inc skippedTop
        continue
    keepFaces.add(fi)
  if openTop and skippedTop == 0:
    raise newException(
      DrawingbadgerError,
      "open_top=true found no flat top face to open (cut a flat top first or pass open_top=false)",
    )
  if keepFaces.len == 0:
    raise newException(DrawingbadgerError, "solidify: no faces left after removing top")

  # Angle-weighted vertex pseudonormals & even-thickness miter scale factor.
  let nv = m.verts.len
  var vNorm = newSeq[Vec3](nv)
  var vFaceNormals: seq[seq[Vec3]] = newSeq[seq[Vec3]](nv)

  for fi in keepFaces:
    let f = m.faces[fi]
    let fnrm = m.faceNormal(fi)
    if fnrm.lenSq < 1e-12:
      continue
    let k = f.verts.len
    for ci in 0..<k:
      let vi = f.verts[ci]
      let p = m.verts[vi]
      let prev = m.verts[f.verts[(ci + k - 1) mod k]]
      let next = m.verts[f.verts[(ci + 1) mod k]]
      let e1 = (prev - p).normalized
      let e2 = (next - p).normalized
      let ang = fmax(arccos(clamp(e1.dot(e2), -1.0, 1.0)), 1e-4)
      vNorm[vi] = vNorm[vi] + fnrm * ang
      vFaceNormals[vi].add(fnrm)

  # Even-thickness offset: d_v = thickness / mean(dot(n_v, n_f)), miter-clamped.
  var vDisp = newSeq[Vec3](nv)
  for vi in 0..<nv:
    let n = vNorm[vi].normalized
    if n.lenSq < 1e-12:
      continue
    var minDot = 1.0
    for fnrm in vFaceNormals[vi]:
      let d = n.dot(fnrm)
      if d > 0.1:
        minDot = fmin(minDot, d)
    let miter = clamp(1.0 / fmax(minDot, 0.45), 1.0, 2.2)
    vDisp[vi] = n * (thickness * miter)

  # offset in [-1, +1]: -1 inward only, 0 centered, +1 outward only.
  let off = clamp(offset, -1.0, 1.0)
  let outerFac = (off + 1.0) * 0.5
  let innerFac = (off - 1.0) * 0.5

  var outp = newPolyMesh()
  outp.materials = m.materials
  outp.smoothAngleDeg = m.smoothAngleDeg
  outp.weightedNormals = m.weightedNormals
  outp.pivot = m.pivot

  # Exact offset analytic surfaces for outer and inner shells.
  var outerSurfMap = newSeq[Option[uint32]](m.surfaces.len)
  var innerSurfMap = newSeq[Option[uint32]](m.surfaces.len)
  var outerSurfNegMap = newSeq[Option[uint32]](m.surfaces.len)
  var innerSurfNegMap = newSeq[Option[uint32]](m.surfaces.len)
  if m.surfaces.len > 0:
    for idx, s in m.surfaces:
      let os = s.offset(thickness * outerFac)
      if os.isSome:
        outerSurfMap[idx] = some(outp.addSurface(os.get))
      let ins = s.offset(thickness * innerFac)
      if ins.isSome:
        innerSurfMap[idx] = some(outp.addSurface(ins.get))
      let osn = s.offset(-thickness * outerFac)
      if osn.isSome:
        outerSurfNegMap[idx] = some(outp.addSurface(osn.get))
      let isn = s.offset(-thickness * innerFac)
      if isn.isSome:
        innerSurfNegMap[idx] = some(outp.addSurface(isn.get))

  var outerMap = newSeq[Option[int]](nv)
  var innerMap = newSeq[Option[int]](nv)

  for fi in keepFaces:
    for vi in m.faces[fi].verts:
      if outerMap[vi].isNone:
        let pOut = m.verts[vi] + vDisp[vi] * outerFac
        let pIn = m.verts[vi] + vDisp[vi] * innerFac
        outerMap[vi] = some(outp.addVert(pOut))
        innerMap[vi] = some(outp.addVert(pIn))

  # Track directed boundary edges of the kept face set for deterministic rim bridging.
  var dirCount: Table[(int, int), int]
  var hasPinchedFace = false
  for fi in keepFaces:
    let f = m.faces[fi]
    let k = f.verts.len
    var ov: seq[int] = @[]
    var iv: seq[int] = @[]
    for vi in f.verts:
      ov.add(outerMap[vi].get)
      iv.add(innerMap[vi].get)
    let ofi = outp.addFace(ov, opId, some("outer"))
    outp.faces[ofi].matId = f.matId
    for t in f.tags:
      outp.faces[ofi].addTag(t)
    if f.surface.isSome:
      let sr = f.surface.get
      let oid =
        if sr.sameSense: mappedSurface(outerSurfMap, sr.id)
        else: mappedSurface(outerSurfNegMap, sr.id)
      if oid.isSome:
        outp.faces[ofi].surface = some(newSurfaceRef(oid.get, sr.sameSense))

    # Inner shell face (reversed winding).
    reverse(iv)
    let ifi = outp.addFace(iv, opId, some("cavity"))
    outp.faces[ifi].matId = f.matId
    if f.surface.isSome:
      let sr = f.surface.get
      let iid =
        if sr.sameSense: mappedSurface(innerSurfMap, sr.id)
        else: mappedSurface(innerSurfNegMap, sr.id)
      if iid.isSome:
        outp.faces[ifi].surface = some(newSurfaceRef(iid.get, not sr.sameSense))

    # Guard against excessive thickness folding/inverting offset faces.
    let origN = m.faceNormal(fi)
    if origN.lenSq > 1e-12:
      let outN = outp.faceNormal(ofi)
      let inN = outp.faceNormal(ifi)
      if outN.dot(origN) <= 1e-4:
        raise newException(
          DrawingbadgerError,
          "solidify thickness (" & rustFloat(thickness) &
            ") inverts outer offset faces / self-intersects; reduce thickness",
        )
      if inN.lenSq < 1e-12:
        hasPinchedFace = true
      elif (-inN).dot(origN) <= 1e-4:
        # Densely sampled solids with flat Z caps: fall back to side-only offsets
        # with the inner cavity trimmed at exact offset Z planes.
        if thickness > 0.0 and innerFac < -1e-9:
          let trimmed = solidifyTrimmedZCaps(
            m, keepFaces, vDisp, thickness, outerFac, innerFac, openTop, opId)
          if trimmed.isSome:
            return trimmed.get
        raise newException(
          DrawingbadgerError,
          "solidify thickness (" & rustFloat(thickness) &
            ") inverts offset faces / self-intersects; reduce thickness",
        )

    for ci in 0..<k:
      let a = f.verts[ci]
      let b = f.verts[(ci + 1) mod k]
      dirCount[(a, b)] = dirCount.getOrDefault((a, b), 0) + 1

  # Bridge every naked boundary half-edge with a rim quad.
  for ab in sortedKeys(dirCount):
    let (a, b) = ab
    let cnt = dirCount[ab]
    if cnt == 1 and not dirCount.hasKey((b, a)):
      let oa = outerMap[a].get
      let ob = outerMap[b].get
      let ib = innerMap[b].get
      let ia = innerMap[a].get
      discard outp.addFace(@[ob, oa, ia, ib], opId, some("rim"))

  if hasPinchedFace:
    let tol = clamp(bb.size.len * 1e-7, 1e-9, 1e-6)
    outp.weldAndClean(tol)

  discard outp.ensureOutwardWinding()
  if outp.faces.len <= 8_000 and hasSelfIntersections(outp):
    raise newException(
      DrawingbadgerError,
      "solidify thickness (" & rustFloat(thickness) &
        ") produces a self-intersecting shell; reduce thickness",
    )
  outp

# ---------------------------------------------------------------------------
# Solidify cap trimming
# ---------------------------------------------------------------------------

func segsIntersect2d(
    a, b, c, d: (float, float)): bool =
  let orient = proc(p, q, r: (float, float)): float =
    (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
  let o1 = orient(a, b, c)
  let o2 = orient(a, b, d)
  let o3 = orient(c, d, a)
  let o4 = orient(c, d, b)
  (o1 * o2 < 0.0) and (o3 * o4 < 0.0)

## True if a closed 2D polygon loop has non-adjacent self-intersecting edges.
func loopSelfIntersects2d(pts: seq[(float, float)]): bool =
  let n = pts.len
  if n < 4:
    return false
  for i in 0..<n:
    let a = pts[i]
    let b = pts[(i + 1) mod n]
    for j in (i + 2)..<n:
      if i == 0 and j == n - 1:
        continue
      let c = pts[j]
      let d = pts[(j + 1) mod n]
      if segsIntersect2d(a, b, c, d):
        return true
  false

## Clip an open triangle mesh against half-space `dir . p <= dPlane` (with
## `dir = +/-Z`), cap the resulting open loops on `z = zPlane` with outward
## normal `+dir`, and preserve the vertex-index map for untouched vertices.
proc clipAndCapWallZ(
    wall: PolyMesh,
    origNormals: seq[Vec3],
    origToWall: var seq[Option[int]],
    zPlane: float,
    keepAbove: bool,
    capMatId: uint16,
    opId: uint32,
): Option[(PolyMesh, seq[Vec3])] =
  let bb = wall.aabb()
  if not bb.isValid:
    return none((PolyMesh, seq[Vec3]))
  let eps = fmax(1e-6 * bb.size.len, 1e-10)
  let dir = if keepAbove: -Vec3Z else: Vec3Z
  var sd = newSeq[float](wall.verts.len)
  for i, v in wall.verts:
    sd[i] = if keepAbove: zPlane - v.z else: v.z - zPlane

  var outp = newPolyMesh()
  outp.materials = wall.materials
  var outNormals: seq[Vec3] = @[]
  var vertMap = newSeq[Option[int]](wall.verts.len)
  var edgeCut: Table[(int, int), int]

  proc getKeptV(vi: int): int =
    if vertMap[vi].isSome:
      return vertMap[vi].get
    var p = wall.verts[vi]
    if abs(sd[vi]) <= eps:
      p.z = zPlane
    let id = outp.addVert(p)
    vertMap[vi] = some(id)
    id
  proc getCutV(u, v: int): int =
    if abs(sd[u]) <= eps:
      return getKeptV(u)
    if abs(sd[v]) <= eps:
      return getKeptV(v)
    let key = edgeKey(u, v)
    if edgeCut.hasKey(key):
      return edgeCut[key]
    let (a, b) = if u < v: (u, v) else: (v, u)
    let t = clamp(sd[a] / (sd[a] - sd[b]), 0.0, 1.0)
    var p = lerp(wall.verts[a], wall.verts[b], t)
    p.z = zPlane
    let id = outp.addVert(p)
    edgeCut[key] = id
    id

  for fi, f in wall.faces:
    if f.verts.len != 3:
      continue
    let tri = [f.verts[0], f.verts[1], f.verts[2]]
    let origN = origNormals[fi]
    let matId = f.matId
    let emit = proc(a, b, c: int): bool =
      if a == b or b == c or c == a:
        return true
      let n = (outp.verts[b] - outp.verts[a]).cross(outp.verts[c] - outp.verts[a])
      let nl = n.len
      if nl > 1e-14 and origN.lenSq > 1e-12 and (n / nl).dot(origN) <= 1e-4:
        return false
      let id = outp.addFace(@[a, b, c], opId, none(string))
      outp.faces[id].matId = matId
      outNormals.add(origN)
      true

    let kept = [sd[tri[0]] <= eps, sd[tri[1]] <= eps, sd[tri[2]] <= eps]
    var nKept = 0
    for k in kept:
      if k:
        inc nKept
    case nKept
    of 0:
      discard
    of 3:
      if sd[tri[0]] < -eps or sd[tri[1]] < -eps or sd[tri[2]] < -eps:
        let a = getKeptV(tri[0])
        let b = getKeptV(tri[1])
        let c = getKeptV(tri[2])
        if not emit(a, b, c):
          return none((PolyMesh, seq[Vec3]))
    of 1:
      let k = if kept[0]: 0 elif kept[1]: 1 else: 2
      let aOrig = tri[k]
      let bOrig = tri[(k + 1) mod 3]
      let cOrig = tri[(k + 2) mod 3]
      if sd[aOrig] < -eps:
        let a = getKeptV(aOrig)
        let pAb = getCutV(aOrig, bOrig)
        let pAc = getCutV(aOrig, cOrig)
        if not emit(a, pAb, pAc):
          return none((PolyMesh, seq[Vec3]))
    of 2:
      let cPos = if not kept[0]: 0 elif not kept[1]: 1 else: 2
      let aOrig = tri[(cPos + 1) mod 3]
      let bOrig = tri[(cPos + 2) mod 3]
      let cOrig = tri[cPos]
      if abs(sd[aOrig]) <= eps and abs(sd[bOrig]) <= eps:
        continue
      let a = getKeptV(aOrig)
      let b = getKeptV(bOrig)
      let pBc = getCutV(bOrig, cOrig)
      let pAc = getCutV(aOrig, cOrig)
      if not emit(a, b, pBc):
        return none((PolyMesh, seq[Vec3]))
      if not emit(a, pBc, pAc):
        return none((PolyMesh, seq[Vec3]))
    else:
      discard

  if outp.faces.len == 0:
    return none((PolyMesh, seq[Vec3]))

  for slot in mitems(origToWall):
    if slot.isSome:
      let oldVi = slot.get
      slot = if oldVi < vertMap.len: vertMap[oldVi] else: none(int)

  let planeTol = fmax(2.0 * eps, 1e-9)
  var directed: Table[(int, int), int]
  for f in outp.faces:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      directed[(u, v)] = directed.getOrDefault((u, v), 0) + 1
  var nextMap: Table[int, seq[int]]
  var boundaryCount = 0
  for uv in sortedKeys(directed):
    let (u, v) = uv
    let cnt = directed[uv]
    let revCnt = directed.getOrDefault((v, u), 0)
    if cnt > revCnt and abs(outp.verts[u].z - zPlane) <= planeTol and
        abs(outp.verts[v].z - zPlane) <= planeTol:
      if cnt - revCnt != 1:
        return none((PolyMesh, seq[Vec3]))
      nextMap.mgetOrPut(v, @[]).add(u)
      inc boundaryCount
  if boundaryCount < 3:
    return none((PolyMesh, seq[Vec3]))

  let bu = Vec3X
  let bv = dir.cross(bu)
  let proj2d = proc(vi: int): (float, float) =
    (outp.verts[vi].dot(bu), outp.verts[vi].dot(bv))

  var loops: seq[seq[int]] = @[]
  while true:
    var startKey = -1
    for k in sortedKeys(nextMap):
      if nextMap[k].len > 0:
        startKey = k
        break
    if startKey == -1:
      break
    let start = startKey
    let firstNext = nextMap[start][0]
    var loopV = @[start]
    nextMap[start].delete(0)
    var prev = start
    var cur = firstNext
    var guard = boundaryCount + 2
    while cur != start and guard > 0:
      dec guard
      loopV.add(cur)
      if not nextMap.hasKey(cur):
        return none((PolyMesh, seq[Vec3]))
      if nextMap[cur].len == 0:
        return none((PolyMesh, seq[Vec3]))
      var pick = 0
      if nextMap[cur].len > 1:
        let pPrev = proj2d(prev)
        let pCur = proj2d(cur)
        let inAng = arctan2(pPrev[1] - pCur[1], pPrev[0] - pCur[0])
        var bestI = 0
        var bestAng = Inf
        for ci, nv in nextMap[cur]:
          let pn = proj2d(nv)
          let ang = arctan2(pn[1] - pCur[1], pn[0] - pCur[0])
          var diff = ang - inAng
          while diff <= 0.0:
            diff += TAU
          if diff < bestAng:
            bestAng = diff
            bestI = ci
        pick = bestI
      let nxt = nextMap[cur][pick]
      nextMap[cur].delete(pick)
      prev = cur
      cur = nxt
    if cur != start or loopV.len < 3:
      return none((PolyMesh, seq[Vec3]))
    loops.add(loopV)

  type OuterLoop2d = (seq[(float, float)], seq[int], float)
  var outers: seq[OuterLoop2d] = @[]
  var holes: seq[HoleLoop2d] = @[]
  for lv in loops:
    var pts: seq[(float, float)] = @[]
    for vi in lv:
      pts.add(proj2d(vi))
    if loopSelfIntersects2d(pts):
      return none((PolyMesh, seq[Vec3]))
    let area = polyArea2d(pts)
    if area > 1e-12:
      outers.add((pts, lv, area))
    elif area < -1e-12:
      holes.add((pts, lv))
  if outers.len == 0:
    return none((PolyMesh, seq[Vec3]))

  var assignedHoles = newSeq[seq[HoleLoop2d]](outers.len)
  for h in holes:
    let (hPts, hIdx) = h
    let probe = hPts[0]
    var bestOuter = -1
    var bestArea = 0.0
    for oi, outerLoop in outers:
      if ptInPoly2d(probe, outerLoop[0]) and (bestOuter == -1 or outerLoop[2] < bestArea):
        bestOuter = oi
        bestArea = outerLoop[2]
    if bestOuter == -1:
      return none((PolyMesh, seq[Vec3]))
    assignedHoles[bestOuter].add((hPts, hIdx))

  for oi, outerLoop in outers:
    let capTris = triangulatePolygonWithHoles2d(outerLoop[0], outerLoop[1], assignedHoles[oi])
    if capTris.len == 0:
      return none((PolyMesh, seq[Vec3]))
    for tri in capTris:
      let fi = outp.addFace(@[tri[0], tri[1], tri[2]], opId, none(string))
      outp.faces[fi].matId = capMatId
      outNormals.add(dir)

  some((outp, outNormals))

## Planar-trimmed cavity fallback for `solidifyMesh` on solids with flat Z
## caps meeting densely spaced side rings.
proc solidifyTrimmedZCaps(
    m: PolyMesh,
    keepFaces: seq[int],
    outerVDisp: seq[Vec3],
    thickness: float,
    outerFac: float,
    innerFac: float,
    openTop: bool,
    opId: uint32,
): Option[PolyMesh] =
  let bb = m.aabb()
  let zTol = fmax(1e-4 * bb.size.z, 1e-9)
  let inward = thickness * (-innerFac)
  if inward <= 1e-12 or inward >= bb.size.z - 2.0 * zTol:
    return none(PolyMesh)

  var botFaces: seq[int] = @[]
  var topFaces: seq[int] = @[]
  var sideFaces: seq[int] = @[]
  for fi in keepFaces:
    let f = m.faces[fi]
    let n = m.faceNormal(fi)
    var zAvg = 0.0
    for vi in f.verts:
      zAvg += m.verts[vi].z
    zAvg /= float(max(f.verts.len, 1))
    var allBot = true
    var allTop = true
    for vi in f.verts:
      if abs(m.verts[vi].z - bb.min.z) >= zTol:
        allBot = false
      if abs(m.verts[vi].z - bb.max.z) >= zTol:
        allTop = false
    if (n.z < -0.85 and abs(zAvg - bb.min.z) < zTol) or (n.lenSq < 1e-12 and allBot):
      botFaces.add(fi)
    elif not openTop and
        ((n.z > 0.85 and abs(zAvg - bb.max.z) < zTol) or (n.lenSq < 1e-12 and allTop)):
      topFaces.add(fi)
    else:
      sideFaces.add(fi)
  if sideFaces.len == 0 or (botFaces.len == 0 and topFaces.len == 0):
    return none(PolyMesh)

  let zFloor = if botFaces.len > 0: some(bb.min.z + inward) else: none(float)
  let zCeil = if topFaces.len > 0: some(bb.max.z - inward) else: none(float)
  if zFloor.isSome and zCeil.isSome:
    if zFloor.get >= zCeil.get - 2.0 * zTol:
      return none(PolyMesh)

  let nv = m.verts.len
  var vNorm = newSeq[Vec3](nv)
  var vFaceNormals: seq[seq[Vec3]] = newSeq[seq[Vec3]](nv)
  for fi in sideFaces:
    let f = m.faces[fi]
    let fnrm = m.faceNormal(fi)
    if fnrm.lenSq < 1e-12:
      continue
    let k = f.verts.len
    for ci in 0..<k:
      let vi = f.verts[ci]
      let p = m.verts[vi]
      let prev = m.verts[f.verts[(ci + k - 1) mod k]]
      let next = m.verts[f.verts[(ci + 1) mod k]]
      let e1 = (prev - p).normalized
      let e2 = (next - p).normalized
      let ang = fmax(arccos(clamp(e1.dot(e2), -1.0, 1.0)), 1e-4)
      vNorm[vi] = vNorm[vi] + fnrm * ang
      vFaceNormals[vi].add(fnrm)
  var vDispSide = newSeq[Vec3](nv)
  for vi in 0..<nv:
    let n = vNorm[vi].normalized
    if n.lenSq < 1e-12:
      continue
    var minDot = 1.0
    for fnrm in vFaceNormals[vi]:
      let d = n.dot(fnrm)
      if d > 0.1:
        minDot = fmin(minDot, d)
    let miter = clamp(1.0 / fmax(minDot, 0.45), 1.0, 2.2)
    vDispSide[vi] = n * (thickness * miter)

  var wall = newPolyMesh()
  wall.materials = m.materials
  var origToWall = newSeq[Option[int]](nv)
  var wallOrigNormals: seq[Vec3] = @[]
  for fi in sideFaces:
    let f = m.faces[fi]
    let matId = f.matId
    for tri in m.triangulateFace(fi):
      let (a, b, c) = (tri[0], tri[1], tri[2])
      let origN = (m.verts[b] - m.verts[a]).cross(m.verts[c] - m.verts[a]).normalized
      var tv: array[3, int]
      for slot, vi in [a, b, c]:
        if origToWall[vi].isSome:
          tv[slot] = origToWall[vi].get
        else:
          let pIn = m.verts[vi] + vDispSide[vi] * innerFac
          let id = wall.addVert(pIn)
          origToWall[vi] = some(id)
          tv[slot] = id
      let nfi = wall.addFace(@[tv[0], tv[1], tv[2]], opId, none(string))
      wall.faces[nfi].matId = matId
      wallOrigNormals.add(origN)

  if zFloor.isSome:
    let botMat = m.faces[botFaces[0]].matId
    let clipped = clipAndCapWallZ(wall, wallOrigNormals, origToWall, zFloor.get, true, botMat, opId)
    if clipped.isNone:
      return none(PolyMesh)
    wall = clipped.get[0]
    wallOrigNormals = clipped.get[1]
  if zCeil.isSome:
    let topMat = m.faces[topFaces[0]].matId
    let clipped = clipAndCapWallZ(wall, wallOrigNormals, origToWall, zCeil.get, false, topMat, opId)
    if clipped.isNone:
      return none(PolyMesh)
    wall = clipped.get[0]

  var outp = newPolyMesh()
  outp.materials = m.materials
  outp.smoothAngleDeg = m.smoothAngleDeg
  outp.weightedNormals = m.weightedNormals

  var outerMap = newSeq[Option[int]](nv)
  var dirCount: Table[(int, int), int]
  for fi in keepFaces:
    let f = m.faces[fi]
    let k = f.verts.len
    var ov: seq[int] = @[]
    for vi in f.verts:
      if outerMap[vi].isSome:
        ov.add(outerMap[vi].get)
      else:
        let pOut = m.verts[vi] + outerVDisp[vi] * outerFac
        let id = outp.addVert(pOut)
        outerMap[vi] = some(id)
        ov.add(id)
    let ofi = outp.addFace(ov, opId, some("outer"))
    outp.faces[ofi].matId = f.matId
    for t in f.tags:
      outp.faces[ofi].addTag(t)
    let origN = m.faceNormal(fi)
    if origN.lenSq > 1e-12 and outp.faceNormal(ofi).dot(origN) <= 1e-4:
      return none(PolyMesh)
    for ci in 0..<k:
      let a = f.verts[ci]
      let b = f.verts[(ci + 1) mod k]
      dirCount[(a, b)] = dirCount.getOrDefault((a, b), 0) + 1

  let innerBase = outp.verts.len
  for v in wall.verts:
    discard outp.addVert(v)
  for f in wall.faces:
    var iv: seq[int] = @[]
    for vi in f.verts:
      iv.add(innerBase + vi)
    reverse(iv)
    let ifi = outp.addFace(iv, opId, some("cavity"))
    outp.faces[ifi].matId = f.matId

  for ab in sortedKeys(dirCount):
    let (a, b) = ab
    let cnt = dirCount[ab]
    if cnt == 1 and not dirCount.hasKey((b, a)):
      if outerMap[a].isNone or outerMap[b].isNone:
        return none(PolyMesh)
      if origToWall[a].isNone or origToWall[b].isNone:
        return none(PolyMesh)
      let oa = outerMap[a].get
      let ob = outerMap[b].get
      let ia = innerBase + origToWall[a].get
      let ib = innerBase + origToWall[b].get
      discard outp.addFace(@[ob, oa, ia, ib], opId, some("rim"))

  discard outp.ensureOutwardWinding()
  let inv = compute(outp)
  if not inv.watertight or not inv.consistentWinding or inv.nonManifoldEdges != 0 or
      inv.boundaryEdges != 0 or inv.signedVolume <= 0.0:
    return none(PolyMesh)
  if checkSelfIntersections(outp, 4_000_000) == ocOverlap:
    return none(PolyMesh)
  some(outp)

# ---------------------------------------------------------------------------
# Nonlinear deformers
# ---------------------------------------------------------------------------

## Validate a deform axis letter (case-insensitive x, y or z).
func checkAxis(axis: char) =
  case axis.toLowerAscii
  of 'x', 'y', 'z':
    discard
  else:
    raise newException(DrawingbadgerError, "invalid deform axis '" & $axis & "' (use x, y, z)")

## Non-linear Simple Deform modifiers (`bend`, `twist`, `taper`) matching
## Blender's SimpleDeform math.
proc deformSimple*(
    m: PolyMesh,
    mode: string,
    axis: char,
    angleDeg: float,
    factor: float,
    subdivs: int,
    opId: uint32,
): PolyMesh =
  checkAxis(axis)
  if m.faces.len == 0:
    raise newException(DrawingbadgerError, "deform: empty mesh")
  let mLow = mode.toLowerAscii
  let autoSteps =
    if subdivs > 0: clamp(subdivs, 2, 24)
    elif mLow == "taper": 8
    else: clamp(int(ceil(abs(angleDeg) / 12.0)), 8, 24)

  # Subdivide along longitudinal axis for smooth curvature.
  var outp = subdivideForDeform(m, axis, autoSteps, opId)
  let bb = outp.aabb()
  let c = bb.center
  let sz = bb.size

  let (minT, spanT) =
    case axis
    of 'x', 'X': (bb.min.x, fmax(sz.x, 1e-6))
    of 'y', 'Y': (bb.min.y, fmax(sz.y, 1e-6))
    else: (bb.min.z, fmax(sz.z, 1e-6))

  case mLow
  of "twist":
    let totalRad = toRadians(angleDeg)
    for v in mitems(outp.verts):
      let rel = v - c
      let u =
        case axis
        of 'x', 'X': (v.x - minT) / spanT - 0.5
        of 'y', 'Y': (v.y - minT) / spanT - 0.5
        else: (v.z - minT) / spanT - 0.5
      let (s, cs) = (sin(u * totalRad), cos(u * totalRad))
      v =
        case axis
        of 'x', 'X': vec3(v.x, c.y + rel.y * cs - rel.z * s, c.z + rel.y * s + rel.z * cs)
        of 'y', 'Y': vec3(c.x + rel.x * cs + rel.z * s, v.y, c.z - rel.x * s + rel.z * cs)
        else: vec3(c.x + rel.x * cs - rel.y * s, c.y + rel.x * s + rel.y * cs, v.z)
  of "taper":
    let k = clamp(factor, -0.95, 4.0)
    for v in mitems(outp.verts):
      let rel = v - c
      let u =
        case axis
        of 'x', 'X': (v.x - minT) / spanT
        of 'y', 'Y': (v.y - minT) / spanT
        else: (v.z - minT) / spanT
      let sc = fmax(1.0 + k * u, 0.05)
      v =
        case axis
        of 'x', 'X': vec3(v.x, c.y + rel.y * sc, c.z + rel.z * sc)
        of 'y', 'Y': vec3(c.x + rel.x * sc, v.y, c.z + rel.z * sc)
        else: vec3(c.x + rel.x * sc, c.y + rel.y * sc, v.z)
  of "bend":
    let totalRad = toRadians(angleDeg)
    if abs(totalRad) > 1e-5:
      # Arc radius R = L / theta so arc length along neutral center axis is preserved.
      let radius = spanT / totalRad
      for v in mitems(outp.verts):
        let rel = v - c
        case axis
        of 'x', 'X':
          let theta = rel.x / radius
          let r = radius - rel.z
          let (s, cs) = (sin(theta), cos(theta))
          v = vec3(c.x + r * s, v.y, c.z + radius - r * cs)
        of 'y', 'Y':
          let theta = rel.y / radius
          let r = radius - rel.z
          let (s, cs) = (sin(theta), cos(theta))
          v = vec3(v.x, c.y + r * s, c.z + radius - r * cs)
        else:
          let theta = rel.z / radius
          let r = radius - rel.x
          let (s, cs) = (sin(theta), cos(theta))
          v = vec3(c.x + radius - r * cs, v.y, c.z + r * s)
  else:
    raise newException(
      DrawingbadgerError,
      "deform: unknown mode '" & mLow & "' (expected bend|twist|taper|curve|lattice)",
    )

  discard outp.ensureOutwardWinding()
  outp

## First index `i` in sorted `s` with `s[i] >= target` (Rust slice::partition_point).
func partitionPoint(s: seq[float], target: float): int =
  var lo = 0
  var hi = s.len
  while lo < hi:
    let mid = (lo + hi) div 2
    if s[mid] < target: lo = mid + 1
    else: hi = mid
  lo

## Deform a mesh smoothly along a 3D polyline/curve using twist-free parallel
## transport frames.
proc deformCurve*(m: PolyMesh, path: seq[Vec3], axis: char, opId: uint32): PolyMesh =
  checkAxis(axis)
  if path.len < 2:
    raise newException(DrawingbadgerError, "deform_curve requires at least 2 path points")
  if path.len > 256:
    raise newException(DrawingbadgerError, "deform_curve exceeds 256 path points")
  var outp = subdivideForDeform(m, axis, clamp(path.len, 8, 24), opId)
  let bb = outp.aabb()
  let c = bb.center
  let sz = bb.size

  # Arc-length parameterization of path.
  var cum = newSeq[float](path.len)
  for i in 1..<path.len:
    cum[i] = cum[i - 1] + (path[i] - path[i - 1]).len
  let totalLen = if cum.len > 0: cum[^1] else: 0.0
  if totalLen < 1e-6:
    raise newException(DrawingbadgerError, "deform_curve path has zero length")

  # Parallel-transport frames (T, N, B) along path.
  let n = path.len
  var tangents: seq[Vec3] = @[]
  for i in 0..<n:
    let t =
      if i == 0: path[1] - path[0]
      elif i == n - 1: path[n - 1] - path[n - 2]
      else: path[i + 1] - path[i - 1]
    tangents.add(t.normalized)
  var normals: seq[Vec3] = @[]
  var binormals: seq[Vec3] = @[]
  var curN =
    if abs(tangents[0].z) < 0.9: tangents[0].cross(Vec3Z).normalized
    else: tangents[0].cross(Vec3Y).normalized
  var curB = tangents[0].cross(curN).normalized
  normals.add(curN)
  binormals.add(curB)
  for i in 1..<n:
    let ax = tangents[i - 1].cross(tangents[i])
    let sa = ax.len
    if sa > 1e-9:
      let k = ax / sa
      let ang = arctan2(sa, clamp(tangents[i - 1].dot(tangents[i]), -1.0, 1.0))
      let (s, cs) = (sin(ang), cos(ang))
      curN = (curN * cs + k.cross(curN) * s + k * (k.dot(curN) * (1.0 - cs))).normalized
      curB = tangents[i].cross(curN).normalized
    normals.add(curN)
    binormals.add(curB)

  let (minT, spanT) =
    case axis
    of 'x', 'X': (bb.min.x, fmax(sz.x, 1e-6))
    of 'y', 'Y': (bb.min.y, fmax(sz.y, 1e-6))
    else: (bb.min.z, fmax(sz.z, 1e-6))

  for v in mitems(outp.verts):
    let (u, lx, ly) =
      case axis
      of 'x', 'X': ((v.x - minT) / spanT, v.y - c.y, v.z - c.z)
      of 'y', 'Y': ((v.y - minT) / spanT, v.x - c.x, v.z - c.z)
      else: ((v.z - minT) / spanT, v.x - c.x, v.y - c.y)
    let targetS = clamp(u, 0.0, 1.0) * totalLen
    let idx = min(max(partitionPoint(cum, targetS) - 1, 0), n - 2)
    let segL = fmax(cum[idx + 1] - cum[idx], 1e-9)
    let frac = clamp((targetS - cum[idx]) / segL, 0.0, 1.0)
    let p = path[idx] * (1.0 - frac) + path[idx + 1] * frac
    let nn = (normals[idx] * (1.0 - frac) + normals[idx + 1] * frac).normalized
    let nb = (binormals[idx] * (1.0 - frac) + binormals[idx + 1] * frac).normalized
    v = p + nn * lx + nb * ly

  discard outp.ensureOutwardWinding()
  outp

## Trilinear 3D Free-Form Deformation (FFD Lattice) mapping the mesh AABB into
## 8 deformed corner points: order `[000, 100, 010, 110, 001, 101, 011, 111]`
## in `(x, y, z)` bit order.
proc deformLattice*(m: PolyMesh, corners: array[8, Vec3], opId: uint32): PolyMesh =
  if m.faces.len == 0:
    raise newException(DrawingbadgerError, "lattice: empty mesh")
  var outp = subdivideForDeform(m, 'z', 6, opId)
  let bb = outp.aabb()
  let sz = bb.size
  let sx = fmax(sz.x, 1e-6)
  let sy = fmax(sz.y, 1e-6)
  let szl = fmax(sz.z, 1e-6)

  for v in mitems(outp.verts):
    let u = clamp((v.x - bb.min.x) / sx, 0.0, 1.0)
    let w = clamp((v.y - bb.min.y) / sy, 0.0, 1.0)
    let t = clamp((v.z - bb.min.z) / szl, 0.0, 1.0)
    let c00 = corners[0] * (1.0 - u) + corners[1] * u
    let c10 = corners[2] * (1.0 - u) + corners[3] * u
    let c01 = corners[4] * (1.0 - u) + corners[5] * u
    let c11 = corners[6] * (1.0 - u) + corners[7] * u
    let c0 = c00 * (1.0 - w) + c10 * w
    let c1 = c01 * (1.0 - w) + c11 * w
    v = c0 * (1.0 - t) + c1 * t

  discard outp.ensureOutwardWinding()
  outp
