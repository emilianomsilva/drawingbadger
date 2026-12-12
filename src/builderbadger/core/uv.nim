## LSCM (Least Squares Conformal Maps) UV Unwrapping + Rotating-Calipers
## orientation + MaxRects atlas packing.
##
## Port of `drawingbadger-core/src/uv.rs`. Populates `Face.uvs` for non-overlapping
## `[0, 1]^2` game-engine / baking-ready `TEXCOORD_0` export.

import std/[algorithm, deques, math, options, sequtils, sets, tables]
import ./[errors, mesh, uv_policy, vecmath]

type
  UvStats* = object
    charts*: int
    utilization*: float
    meanStretch*: float
    maxStretch*: float
    invertedTris*: int
    texelCv*: float

  ## Precomputed per-mesh geometry & face adjacency shared across feature
  ## extraction, chart segmentation, and chart bisection.
  UvMeshPrep = object
    faceN: seq[Vec3]
    faceC: seq[Vec3]
    faceA: seq[float]
    totalArea: float
    adj: EdgeAdjacency
    faceNbrs: seq[seq[int]]

  Chart = object
    ## Original face indices belonging to this chart.
    faces: seq[int]
    ## Per-face local corner vertex ids (parallel to `faces`).
    faceLocalVerts: seq[seq[int]]
    ## Solved 2D UVs per local vertex.
    uvs: seq[array[2, float]]
    ## Bounding box width/height in normalized texel-density units.
    w: float
    h: float
    ## Non-degenerate 3D triangles that inverted or collapsed in UV space.
    badTris: int

  Rect = object
    x, y, w, h: float

  PackHeuristic = enum
    phBssf  ## Best Short Side Fit
    phBlsf  ## Best Long Side Fit
    phBaf   ## Best Area Fit
    phBl    ## Bottom-Left
    phCp    ## Contact Point (maximizes touching perimeter)

  CutCandidate = object
    axis: int
    cutVal: float
    feats: array[UvSplitFeatureDim, float32]
    score: int32

  ## Offline oracle sample for training the chart split-cut pre-ranker.
  SplitOracleCandidate* = object
    feats*: array[UvSplitFeatureDim, float32]
    ## Exact post-LSCM relative bbox reduction (or -1.0 if bad).
    exactGain*: float

  SplitOracleGroup* = object
    candidates*: seq[SplitOracleCandidate]

func newUvMeshPrep(m: PolyMesh): UvMeshPrep =
  let nf = m.faces.len
  result.faceN = newSeqOfCap[Vec3](nf)
  result.faceC = newSeqOfCap[Vec3](nf)
  result.faceA = newSeqOfCap[float](nf)
  result.totalArea = 0.0
  for fi in 0..<nf:
    let a = fmax(m.faceArea(fi), 0.0)
    result.totalArea += a
    result.faceN.add(m.faceNormal(fi))
    result.faceC.add(m.faceCentroid(fi))
    result.faceA.add(a)
  result.adj = m.buildAdjacency()
  result.faceNbrs = newSeq[seq[int]](nf)
  for inc in result.adj.edgeFaces.values:
    if inc.len == 2:
      let (a, b) = (inc[0], inc[1])
      result.faceNbrs[a].add(b)
      result.faceNbrs[b].add(a)
  for nbrs in mitems(result.faceNbrs):
    nbrs.sort()
    nbrs = nbrs.deduplicate(isSorted = true)

func hasChartBoundary(m: PolyMesh, faces: seq[int]): bool

## Split a face list into face-edge-connected components so no UV chart ever
## has disconnected islands.
func splitConnectedComponents(faces: seq[int], faceNbrs: seq[seq[int]]): seq[seq[int]] =
  var set = initHashSet[int]()
  for f in faces:
    set.incl(f)
  var seen = initHashSet[int]()
  var comps: seq[seq[int]] = @[]
  var q: Deque[int]
  for start in faces:
    if seen.containsOrIncl(start):
      continue
    q.addLast(start)
    var comp: seq[int] = @[]
    while q.len > 0:
      let fi = q.popFirst()
      comp.add(fi)
      for nb in faceNbrs[fi]:
        if set.contains(nb) and not seen.containsOrIncl(nb):
          q.addLast(nb)
    comps.add(comp)
  comps

## Segment mesh faces into smooth dihedral-angle charts (`<= angleDeg`).
func segmentCharts(
    m: PolyMesh,
    prep: UvMeshPrep,
    angleDeg: float,
    seedDotMin: float,
    absorbSmall: bool,
): seq[seq[int]] =
  let nf = m.faces.len
  let cosThresh = cos(toRadians(clamp(angleDeg, 5.0, 179.0)))
  let faceN = prep.faceN
  let faceA = prep.faceA
  let faceNbrs = prep.faceNbrs

  # Seed flood-fill from largest-area faces first so major surfaces claim
  # coherent charts.
  var seedOrder: seq[int] = @[]
  for i in 0..<nf:
    seedOrder.add(i)
  seedOrder.sort(proc(a, b: int): int =
    result = totalCmp(faceA[b], faceA[a])
    if result == 0:
      result = cmp(a, b)
  )

  var faceChart = newSeq[int](nf)
  for i in 0..<nf:
    faceChart[i] = -1
  var rawCharts: seq[seq[int]] = @[]
  var chartAvgN: seq[Vec3] = @[]
  var q: Deque[int]

  for start in seedOrder:
    if faceChart[start] != -1 or faceN[start].lenSq <= 1e-18:
      continue
    let cid = rawCharts.len
    faceChart[start] = cid
    q.addLast(start)
    var chart: seq[int] = @[]
    let seedN = faceN[start]
    var avgN = Vec3Zero
    while q.len > 0:
      let fi = q.popFirst()
      chart.add(fi)
      avgN = avgN + faceN[fi] * fmax(faceA[fi], 1e-12)
      let curN = if avgN.lenSq > 1e-18: avgN.normalized else: seedN
      for nb in faceNbrs[fi]:
        if faceChart[nb] != -1:
          continue
        # Attach collinear/micro-sliver stitch faces directly to their chart.
        if faceN[nb].lenSq <= 1e-18:
          faceChart[nb] = cid
          chart.add(nb)
          continue
        # Local dihedral smoothness + bounded angular drift against both seed
        # and running mean.
        if faceN[fi].dot(faceN[nb]) >= cosThresh and
            seedN.dot(faceN[nb]) >= seedDotMin and
            curN.dot(faceN[nb]) >= seedDotMin * 0.90:
          faceChart[nb] = cid
          q.addLast(nb)
    rawCharts.add(chart)
    chartAvgN.add(avgN)

  # Any isolated degenerate faces not adjacent to a valid face get their own
  # fallback chart.
  for start in 0..<nf:
    if faceChart[start] == -1:
      let cid = rawCharts.len
      faceChart[start] = cid
      rawCharts.add(@[start])
      chartAvgN.add(faceN[start] * fmax(faceA[start], 1e-12))

  # Fold-free small-island absorption (up to 3 passes).
  let minAbsorbArea = prep.totalArea * 0.015
  let absorbCos = fmax(seedDotMin * 0.70, 0.35)
  for passIdx in 0..<(if absorbSmall: 3 else: 0):
    var mergedAny = false
    let numC = rawCharts.len
    for cid in 0..<numC:
      if rawCharts[cid].len == 0:
        continue
      var cArea = 0.0
      for fi in rawCharts[cid]:
        cArea += faceA[fi]
      if rawCharts[cid].len > 4 and cArea >= minAbsorbArea:
        continue
      if chartAvgN[cid].lenSq <= 1e-18:
        continue
      let myN = chartAvgN[cid].normalized
      var bestNbr = -1
      var bestNbrDot = 0.0
      for fi in rawCharts[cid]:
        for nbF in faceNbrs[fi]:
          let nbC = faceChart[nbF]
          if nbC == cid or nbC == -1 or rawCharts[nbC].len == 0:
            continue
          if chartAvgN[nbC].lenSq <= 1e-18:
            continue
          # Never merge across a sharp CAD crease (> angleDeg).
          if faceN[fi].lenSq > 1e-18 and faceN[nbF].lenSq > 1e-18 and
              faceN[fi].dot(faceN[nbF]) < cosThresh:
            continue
          let nbN = chartAvgN[nbC].normalized
          let d = myN.dot(nbN)
          if d > absorbCos and (bestNbr == -1 or d > bestNbrDot):
            bestNbr = nbC
            bestNbrDot = d
      if bestNbr != -1:
        let dst = bestNbr
        let sumN = chartAvgN[dst] + chartAvgN[cid]
        if sumN.lenSq <= 1e-18:
          continue
        let candAvg = sumN.normalized
        var foldFree = true
        for fi in rawCharts[cid]:
          if faceN[fi].lenSq > 1e-18 and faceN[fi].dot(candAvg) <= 0.25:
            foldFree = false
            break
        if foldFree:
          for fi in rawCharts[dst]:
            if faceN[fi].lenSq > 1e-18 and faceN[fi].dot(candAvg) <= 0.25:
              foldFree = false
              break
        if foldFree:
          let moved = rawCharts[cid]
          let movedN = chartAvgN[cid]
          rawCharts[cid] = @[]
          for fi in moved:
            faceChart[fi] = dst
          rawCharts[dst].add(moved)
          chartAvgN[dst] = chartAvgN[dst] + movedN
          mergedAny = true
    if not mergedAny:
      break

  var featuresOut: seq[seq[int]] = @[]
  var work: Deque[(seq[int], int)]
  for c in rawCharts:
    if c.len > 0:
      work.addLast((c, 0))
  while work.len > 0:
    let (chart, depth) = work.popFirst()
    if chart.len <= 2 or depth >= 2 or hasChartBoundary(m, chart):
      featuresOut.add(chart)
      continue
    var meanC = Vec3Zero
    for fi in chart:
      meanC = meanC + prep.faceC[fi]
    meanC = meanC / float(chart.len)
    var left: seq[int] = @[]
    var right: seq[int] = @[]
    for fi in chart:
      if prep.faceC[fi].x <= meanC.x:
        left.add(fi)
      else:
        right.add(fi)
    for half in @[left, right]:
      if half.len > 0:
        for comp in splitConnectedComponents(half, faceNbrs):
          work.addLast((comp, depth + 1))
  featuresOut

func hasChartBoundary(m: PolyMesh, faces: seq[int]): bool =
  var ec: Table[(int, int), int]
  for fi in faces:
    let vs = m.faces[fi].verts
    let k = vs.len
    for i in 0..<k:
      let key = edgeKey(vs[i], vs[(i + 1) mod k])
      ec[key] = ec.getOrDefault(key, 0) + 1
  for c in ec.values:
    if c == 1:
      return true
  false

## Count non-degenerate 3D triangles that have inverted or collapsed 2D UV area.
func countBadUvTris(
    m: PolyMesh,
    faces: seq[int],
    faceLocalVerts: seq[seq[int]],
    uvs: seq[array[2, float]],
    area3d: float,
): (int, float) =
  var uvAreaAbs = 0.0
  for idx, fi in faces:
    let lv = faceLocalVerts[idx]
    for tri in m.triangulateFaceCorners(fi):
      let (a, b, c) = (lv[tri[0]], lv[tri[1]], lv[tri[2]])
      uvAreaAbs += 0.5 * abs(
        (uvs[b][0] - uvs[a][0]) * (uvs[c][1] - uvs[a][1]) -
        (uvs[c][0] - uvs[a][0]) * (uvs[b][1] - uvs[a][1])
      )
  let scaleSq =
    if uvAreaAbs > 1e-18 and area3d > 1e-18: area3d / uvAreaAbs
    else: 1.0
  var bad = 0
  for idx, fi in faces:
    let lv = faceLocalVerts[idx]
    let fv = m.faces[fi].verts
    for tri in m.triangulateFaceCorners(fi):
      let va = m.verts[fv[tri[0]]]
      let vb = m.verts[fv[tri[1]]]
      let vc = m.verts[fv[tri[2]]]
      let a3 = 0.5 * (vb - va).cross(vc - va).len
      let (a, b, c) = (lv[tri[0]], lv[tri[1]], lv[tri[2]])
      let sa = 0.5 * (
        (uvs[b][0] - uvs[a][0]) * (uvs[c][1] - uvs[a][1]) -
        (uvs[c][0] - uvs[a][0]) * (uvs[b][1] - uvs[a][1])
      ) * scaleSq
      if a3 <= 1e-12:
        if not sa.isFinite or sa < -1e-12:
          inc bad
        continue
      if not sa.isFinite or sa <= 1e-6 * a3:
        inc bad
  (bad, uvAreaAbs)

func signedArea2(a, b, c: array[2, float]): float =
  (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

## Compute `(meanConformalStretch, texelCv)` for a chart's parameterization.
func chartUvDistortion(
    m: PolyMesh,
    localToGlobal: seq[int],
    tris: seq[array[3, int]],
    uvs: seq[array[2, float]],
): (float, float) =
  var strSum = 0.0
  var triCnt = 0
  var rhoSum = 0.0
  var rhoSqSum = 0.0
  var wSum = 0.0
  for tri in tris:
    let (i0, i1, i2) = (tri[0], tri[1], tri[2])
    let va = m.verts[localToGlobal[i0]]
    let vb = m.verts[localToGlobal[i1]]
    let vc = m.verts[localToGlobal[i2]]
    let a3 = 0.5 * (vb - va).cross(vc - va).len
    let ua = uvs[i0]
    let ub = uvs[i1]
    let uc = uvs[i2]
    let a2 = 0.5 * abs((ub[0] - ua[0]) * (uc[1] - ua[1]) - (uc[0] - ua[0]) * (ub[1] - ua[1]))
    if a3 > 1e-12 and a2 > 1e-12:
      let rho = sqrt(a2 / a3)
      rhoSum += a3 * rho
      rhoSqSum += a3 * rho * rho
      wSum += a3
      let e13 = (vb - va).lenSq
      let e23 = (vc - va).lenSq
      let e33 = (vc - vb).lenSq
      let e12 = (ub[0] - ua[0]) * (ub[0] - ua[0]) + (ub[1] - ua[1]) * (ub[1] - ua[1])
      let e22 = (uc[0] - ua[0]) * (uc[0] - ua[0]) + (uc[1] - ua[1]) * (uc[1] - ua[1])
      let e32 = (uc[0] - ub[0]) * (uc[0] - ub[0]) + (uc[1] - ub[1]) * (uc[1] - ub[1])
      let q3 = (e13 + e23 + e33) / (4.0 * sqrt(3.0) * a3)
      let q2 = (e12 + e22 + e32) / (4.0 * sqrt(3.0) * a2)
      strSum += clamp(fmax(q2 / fmax(q3, 1e-9), q3 / fmax(q2, 1e-9)), 1.0, 20.0)
      inc triCnt
  let meanStr = if triCnt > 0: strSum / float(triCnt) else: 1.0
  let cv =
    if wSum > 1e-12 and rhoSum > 1e-12:
      let m = rhoSum / wSum
      sqrt(fmax(rhoSqSum / wSum - m * m, 0.0)) / m
    else: 0.0
  (meanStr, cv)

## Fold-safe local-global 2D ARAP isometric relaxation for curved charts.
func relaxChartArap(
    m: PolyMesh,
    localToGlobal: seq[int],
    tris: seq[array[3, int]],
    uPos: var seq[array[2, float]],
    area3d: float,
    iters: int,
): bool =
  let nv = uPos.len
  if nv < 3 or tris.len == 0:
    return false
  var initArea2 = 0.0
  for tri in tris:
    initArea2 += signedArea2(uPos[tri[0]], uPos[tri[1]], uPos[tri[2]])
  if abs(initArea2) < 1e-12:
    return false
  let flipIso = initArea2 < 0.0
  let initScale = sqrt(area3d / (0.5 * abs(initArea2)))
  if not initScale.isFinite or initScale <= 0.0:
    return false
  for p in mitems(uPos):
    p[0] *= initScale
    p[1] *= initScale

  var isoTris: seq[array[3, array[2, float]]] = @[]
  var weights: seq[float] = @[]
  for tri in tris:
    let p0 = m.verts[localToGlobal[tri[0]]]
    let e1 = m.verts[localToGlobal[tri[1]]] - p0
    let e2 = m.verts[localToGlobal[tri[2]]] - p0
    let l1 = e1.len
    let a3 = 0.5 * e1.cross(e2).len
    if l1 < 1e-10 or a3 < 1e-12:
      isoTris.add([[0.0, 0.0], [0.0, 0.0], [0.0, 0.0]])
      weights.add(0.0)
    else:
      let x2 = e1.dot(e2) / l1
      let y2Abs = fmax(2.0 * a3 / l1, 1e-10)
      let y2 = if flipIso: -y2Abs else: y2Abs
      isoTris.add([[0.0, 0.0], [l1, 0.0], [x2, y2]])
      weights.add(a3)

  var accX = newSeq[float](nv)
  var accY = newSeq[float](nv)
  var accW = newSeq[float](nv)
  var accepted = false

  for _ in 0..<iters:
    for i in 0..<nv:
      accX[i] = 0.0
      accY[i] = 0.0
      accW[i] = 0.0
    for i, lt in tris:
      let w = weights[i]
      if w <= 0.0:
        continue
      let q = isoTris[i]
      let u = [uPos[lt[0]], uPos[lt[1]], uPos[lt[2]]]
      let qcx = (q[0][0] + q[1][0] + q[2][0]) / 3.0
      let qcy = (q[0][1] + q[1][1] + q[2][1]) / 3.0
      let ucx = (u[0][0] + u[1][0] + u[2][0]) / 3.0
      let ucy = (u[0][1] + u[1][1] + u[2][1]) / 3.0

      var cSum = 0.0
      var sSum = 0.0
      for k in 0..2:
        let qx = q[k][0] - qcx
        let qy = q[k][1] - qcy
        let ux = u[k][0] - ucx
        let uy = u[k][1] - ucy
        cSum += qx * ux + qy * uy
        sSum += qx * uy - qy * ux
      let norm = sqrt(cSum * cSum + sSum * sSum)
      if norm < 1e-12:
        continue
      let cosT = cSum / norm
      let sinT = sSum / norm
      for k in 0..2:
        let qx = q[k][0] - qcx
        let qy = q[k][1] - qcy
        let tx = ucx + cosT * qx - sinT * qy
        let ty = ucy + sinT * qx + cosT * qy
        let v = lt[k]
        accX[v] += w * tx
        accY[v] += w * ty
        accW[v] += w

    var cand = uPos
    for v in 0..<nv:
      if accW[v] > 1e-14:
        let nx = accX[v] / accW[v]
        let ny = accY[v] / accW[v]
        cand[v] = [
          uPos[v][0] + 0.65 * (nx - uPos[v][0]),
          uPos[v][1] + 0.65 * (ny - uPos[v][1]),
        ]

    var ok = true
    for i, lt in tris:
      if weights[i] <= 0.0:
        continue
      let a2 = signedArea2(cand[lt[0]], cand[lt[1]], cand[lt[2]])
      if not a2.isFinite or (not flipIso and a2 <= 1e-11) or (flipIso and a2 >= -1e-11):
        ok = false
        break
    if ok:
      uPos = cand
      accepted = true
    else:
      break
  accepted

## Project a single chart via planar orthonormal basis OR LSCM via sparse
## Conjugate Gradient for curved charts.
func solveChartLscm(m: PolyMesh, faces: seq[int]): Chart =
  var g2l: Table[int, int]
  var localToGlobal: seq[int] = @[]
  var faceLocalVerts: seq[seq[int]] = @[]
  var area3d = 0.0
  var avgN = Vec3Zero

  for fi in faces:
    let a = m.faceArea(fi)
    area3d += a
    let fnm = m.faceNormal(fi)
    if fnm.lenSq > 1e-18:
      avgN = avgN + fnm * fmax(a, 1e-12)
    var lv: seq[int] = @[]
    for gvi in m.faces[fi].verts:
      var lvi: int
      if g2l.hasKey(gvi):
        lvi = g2l[gvi]
      else:
        lvi = localToGlobal.len
        localToGlobal.add(gvi)
        g2l[gvi] = lvi
      lv.add(lvi)
    faceLocalVerts.add(lv)

  let nVerts = localToGlobal.len
  let nDir = if avgN.lenSq > 1e-18: avgN.normalized else: Vec3Z

  # Orthonormal tangent basis (t1, t2) orthogonal to avgN.
  let up = if abs(nDir.z) < 0.9: Vec3Z else: Vec3X
  let t1 = up.cross(nDir).normalized
  let t2 = nDir.cross(t1).normalized

  # Nearly planar chart (all non-degenerate normals within ~1 deg of avgN).
  var isPlanar = true
  for fi in faces:
    let fnm = m.faceNormal(fi)
    if not (fnm.lenSq <= 1e-18 or fnm.dot(nDir) > 0.99985):
      isPlanar = false
      break
  var uvs: seq[array[2, float]] = @[]
  for gvi in localToGlobal:
    let p = m.verts[gvi]
    uvs.add([p.dot(t1), p.dot(t2)])
  let (planarBad, _) = countBadUvTris(m, faces, faceLocalVerts, uvs, area3d)
  var bestBad = planarBad

  if not isPlanar and nVerts >= 4:
    # Collect triangles in local vertex indices.
    var tris: seq[array[3, int]] = @[]
    for idx, fi in faces:
      let lv = faceLocalVerts[idx]
      for tri in m.triangulateFaceCorners(fi):
        tris.add([lv[tri[0]], lv[tri[1]], lv[tri[2]]])

    # Find boundary vertices and pin the 2 farthest apart.
    var ec: Table[(int, int), int]
    for t in tris:
      for e in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])]:
        let key = edgeKey(e[0], e[1])
        ec[key] = ec.getOrDefault(key, 0) + 1
    var bverts = initHashSet[int]()
    for ab, c in ec:
      if c == 1:
        bverts.incl(ab[0])
        bverts.incl(ab[1])
    var bvec: seq[int] = @[]
    if bverts.len >= 2:
      for b in bverts:
        bvec.add(b)
    else:
      for i in 0..<nVerts:
        bvec.add(i)
    bvec.sort()
    var pin0 = bvec[0]
    var pin1 = bvec[1]
    var bestD2 = -1.0
    let step = max(bvec.len div 48, 1)
    for i in countup(0, bvec.len - 1, step):
      let pa = m.verts[localToGlobal[bvec[i]]]
      for j in countup(i + 1, bvec.len - 1, step):
        let pb = m.verts[localToGlobal[bvec[j]]]
        let d2 = (pa - pb).lenSq
        if d2 > bestD2:
          bestD2 = d2
          pin0 = bvec[i]
          pin1 = bvec[j]

    # Assemble sparse normal equations A^T A x = A^T b for free vertices.
    var freeMap = newSeq[int](nVerts)
    for i in 0..<nVerts:
      freeMap[i] = -1
    var freeVerts: seq[int] = @[]
    for vi in 0..<nVerts:
      if vi != pin0 and vi != pin1:
        freeMap[vi] = freeVerts.len
        freeVerts.add(vi)
    let nfDof = freeVerts.len * 2
    if nfDof > 0 and bestD2 > 1e-18:
      # Pin at well-conditioned canonical coordinates (0, 0) and (d3, 0).
      let d3 = sqrt(bestD2)
      let p0Uv = [0.0, 0.0]
      let p1Uv = [d3, 0.0]
      var pinVals = newSeq[array[2, float]](nVerts)
      pinVals[pin0] = p0Uv
      pinVals[pin1] = p1Uv

      # Similarity-align planar initial guess to the canonical pin frame.
      var initUv = uvs
      let du = uvs[pin1][0] - uvs[pin0][0]
      let dv = uvs[pin1][1] - uvs[pin0][1]
      let plen2 = du * du + dv * dv
      if plen2 > 1e-18:
        let invP = d3 / plen2
        let cu = du * invP
        let cv = dv * invP
        let o0 = uvs[pin0]
        for pi in 0..<initUv.len:
          let rx = initUv[pi][0] - o0[0]
          let ry = initUv[pi][1] - o0[1]
          initUv[pi][0] = rx * cu + ry * cv
          initUv[pi][1] = -rx * cv + ry * cu
      initUv[pin0] = p0Uv
      initUv[pin1] = p1Uv

      var triplets: seq[(uint32, uint32, float)] = @[]
      var atb = newSeq[float](nfDof)

      for t in tris:
        let (i0, i1, i2) = (t[0], t[1], t[2])
        let p0 = m.verts[localToGlobal[i0]]
        let p1 = m.verts[localToGlobal[i1]]
        let p2 = m.verts[localToGlobal[i2]]
        let e1 = p1 - p0
        let e2 = p2 - p0
        let l1Sq = e1.lenSq
        if l1Sq < 1e-24:
          continue
        let nTri = e1.cross(e2)
        let area2Sq = nTri.lenSq
        if area2Sq < 1e-24:
          continue

        let l1 = sqrt(l1Sq)
        let invL1 = 1.0 / l1
        let area2 = sqrt(area2Sq)
        let invSqrtA = 1.0 / sqrt(area2 * 0.5)
        let invL1S = invL1 * invSqrtA
        let invA2S = invSqrtA / area2
        let x2 = e2.dot(e1) * invL1

        let gx = [-invL1S, invL1S, 0.0]
        let gy = [(x2 - l1) * invA2S, -x2 * invA2S, l1 * invA2S]

        let vs = [i0, i1, i2]
        for rowKind in 0..1:
          var terms: array[6, (int, float)]
          var nTerms = 0
          var rhs = 0.0
          for k in 0..2:
            let (cu, cv) =
              if rowKind == 0: (gx[k], -gy[k])
              else: (gy[k], gx[k])
            let vi = vs[k]
            if freeMap[vi] == -1:
              rhs -= cu * pinVals[vi][0] + cv * pinVals[vi][1]
            else:
              let fi = freeMap[vi]
              if abs(cu) > 1e-14:
                terms[nTerms] = (2 * fi, cu)
                inc nTerms
              if abs(cv) > 1e-14:
                terms[nTerms] = (2 * fi + 1, cv)
                inc nTerms
          for k in 0..<nTerms:
            let (ra, va) = terms[k]
            atb[ra] += va * rhs
            for kk in 0..<nTerms:
              let (cb, vb) = terms[kk]
              triplets.add((uint32(ra), uint32(cb), va * vb))

      for r in 0..<nfDof:
        triplets.add((uint32(r), uint32(r), 1e-9))
      # Stable sort preserves exact triangle accumulation order per entry.
      triplets.sort(proc(a, b: (uint32, uint32, float)): int =
        let ka = (uint64(a[0]) shl 32) or uint64(a[1])
        let kb = (uint64(b[0]) shl 32) or uint64(b[1])
        cmp(ka, kb)
      )

      var invDiag = newSeq[float](nfDof)
      for i in 0..<nfDof:
        invDiag[i] = 1.0
      var rowPtr = newSeq[int](nfDof + 1)
      var colIdx: seq[int] = @[]
      var rowVal: seq[float] = @[]
      var ti = 0
      while ti < triplets.len:
        let (r, c, sum0) = triplets[ti]
        var sum = sum0
        inc ti
        while ti < triplets.len and triplets[ti][0] == r and triplets[ti][1] == c:
          sum += triplets[ti][2]
          inc ti
        if r == c:
          invDiag[int(r)] = 1.0 / sum
        colIdx.add(int(c))
        rowVal.add(sum)
        rowPtr[int(r) + 1] += 1
      for r in 0..<nfDof:
        rowPtr[r + 1] += rowPtr[r]

      var x = newSeq[float](nfDof)
      for fi, vi in freeVerts:
        x[2 * fi] = initUv[vi][0]
        x[2 * fi + 1] = initUv[vi][1]
      var ap = newSeq[float](nfDof)
      let matvecInto = proc(v: seq[float], y: var seq[float]) =
        for r in 0..<nfDof:
          var s = 0.0
          for idx in rowPtr[r]..<rowPtr[r + 1]:
            s += rowVal[idx] * v[colIdx[idx]]
          y[r] = s

      var ax0 = newSeq[float](nfDof)
      matvecInto(x, ax0)
      var r = newSeq[float](nfDof)
      var z = newSeq[float](nfDof)
      for i in 0..<nfDof:
        r[i] = atb[i] - ax0[i]
        z[i] = r[i] * invDiag[i]
      var p = z
      var rz = 0.0
      for i in 0..<nfDof:
        rz += r[i] * z[i]
      let rzTol = fmax(abs(rz) * 1e-14, 1e-18)
      let maxIters = clamp(nfDof * 3, 80, 480)

      for _ in 0..<maxIters:
        if abs(rz) <= rzTol:
          break
        matvecInto(p, ap)
        var pap = 0.0
        for i in 0..<nfDof:
          pap += p[i] * ap[i]
        if abs(pap) < 1e-22:
          break
        let alpha = rz / pap
        for i in 0..<nfDof:
          x[i] += alpha * p[i]
          r[i] -= alpha * ap[i]
        var rzNew = 0.0
        for i in 0..<nfDof:
          z[i] = r[i] * invDiag[i]
          rzNew += r[i] * z[i]
        let beta = rzNew / fmax(rz, 1e-24)
        for i in 0..<nfDof:
          p[i] = z[i] + beta * p[i]
        rz = rzNew

      var solvedUvs = initUv
      var allOk = true
      for fi, vi in freeVerts:
        let (u, v) = (x[2 * fi], x[2 * fi + 1])
        if not u.isFinite or not v.isFinite:
          allOk = false
          break
        solvedUvs[vi] = [u, v]
      if allOk:
        var uvArea = 0.0
        for t in tris:
          let (u0, v0) = (solvedUvs[t[0]][0], solvedUvs[t[0]][1])
          let (u1, v1) = (solvedUvs[t[1]][0], solvedUvs[t[1]][1])
          let (u2, v2) = (solvedUvs[t[2]][0], solvedUvs[t[2]][1])
          uvArea += 0.5 * ((u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0))
        if uvArea < 0.0:
          for uv in mitems(solvedUvs):
            uv[0] = -uv[0]
        if abs(uvArea) > 1e-12:
          let (lscmBad, _) = countBadUvTris(m, faces, faceLocalVerts, solvedUvs, area3d)
          # Prefer LSCM whenever it achieves zero inversions or beats planar.
          if lscmBad == 0 or lscmBad <= bestBad:
            uvs = solvedUvs
            bestBad = lscmBad

    # Fold-safe local-global 2D ARAP isometric relaxation.
    if bestBad == 0 and tris.len >= 2 and tris.len <= 8000 and area3d > 1e-12:
      let (lscmStr, lscmCv) = chartUvDistortion(m, localToGlobal, tris, uvs)
      if lscmCv > 0.08:
        var arapUvs = uvs
        if relaxChartArap(m, localToGlobal, tris, arapUvs, area3d, 5):
          let (arapBad, _) = countBadUvTris(m, faces, faceLocalVerts, arapUvs, area3d)
          if arapBad == 0:
            let (arapStr, arapCv) = chartUvDistortion(m, localToGlobal, tris, arapUvs)
            if arapCv < lscmCv * 0.95 and arapStr <= lscmStr + 0.004:
              uvs = arapUvs

  # Exact 2D Monotone-Chain Convex Hull + Edge-Aligned Rotating Calipers OBB.
  var pts = uvs
  pts.sort(proc(a, b: array[2, float]): int =
    result = totalCmp(a[0], b[0])
    if result == 0:
      result = totalCmp(a[1], b[1])
  )
  # dedup_by with 1e-11 tolerance (consecutive).
  if pts.len > 1:
    var deduped: seq[array[2, float]] = @[pts[0]]
    for i in 1..<pts.len:
      let a = deduped[^1]
      let b = pts[i]
      if not (abs(a[0] - b[0]) < 1e-11 and abs(a[1] - b[1]) < 1e-11):
        deduped.add(b)
    pts = deduped
  let cross2 = proc(o, a, b: array[2, float]): float =
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
  var hull: seq[array[2, float]] = @[]
  if pts.len >= 3:
    var lower: seq[array[2, float]] = @[]
    for p in pts:
      while lower.len >= 2 and cross2(lower[^2], lower[^1], p) <= 0.0:
        discard lower.pop()
      lower.add(p)
    var upper: seq[array[2, float]] = @[]
    for i in countdown(pts.len - 1, 0):
      let p = pts[i]
      while upper.len >= 2 and cross2(upper[^2], upper[^1], p) <= 0.0:
        discard upper.pop()
      upper.add(p)
    discard lower.pop()
    discard upper.pop()
    hull = lower
    hull.add(upper)
  let testPts = if hull.len >= 3: hull else: uvs
  var bestSc = (0.0, 1.0)
  var bestBbArea = Inf
  if hull.len >= 3:
    let nh = hull.len
    for i in 0..<nh:
      let a = hull[i]
      let b = hull[(i + 1) mod nh]
      let dx = b[0] - a[0]
      let dy = b[1] - a[1]
      let lenSq = dx * dx + dy * dy
      if lenSq < 1e-18:
        continue
      let invL = 1.0 / sqrt(lenSq)
      let c = dx * invL
      let s = -dy * invL
      var minU = Inf
      var maxU = NegInf
      var minV = Inf
      var maxV = NegInf
      for tp in testPts:
        let ru = tp[0] * c - tp[1] * s
        let rv = tp[0] * s + tp[1] * c
        minU = fmin(minU, ru)
        maxU = fmax(maxU, ru)
        minV = fmin(minV, rv)
        maxV = fmax(maxV, rv)
      let area = (maxU - minU) * (maxV - minV)
      if area < bestBbArea:
        bestBbArea = area
        bestSc = (s, c)
  let (s, c) = bestSc
  var minU = Inf
  var maxU = NegInf
  var minV = Inf
  var maxV = NegInf
  for uv in mitems(uvs):
    let ru = uv[0] * c - uv[1] * s
    let rv = uv[0] * s + uv[1] * c
    uv[0] = ru
    uv[1] = rv
    minU = fmin(minU, ru)
    maxU = fmax(maxU, ru)
    minV = fmin(minV, rv)
    maxV = fmax(maxV, rv)

  # Normalize chart to uniform texel density: scale UV area to 3D area.
  var uvAreaAbs = 0.0
  for idx, fi in faces:
    let lv = faceLocalVerts[idx]
    for tri in m.triangulateFaceCorners(fi):
      let (a, b, c2) = (lv[tri[0]], lv[tri[1]], lv[tri[2]])
      uvAreaAbs += 0.5 * abs(
        (uvs[b][0] - uvs[a][0]) * (uvs[c2][1] - uvs[a][1]) -
        (uvs[c2][0] - uvs[a][0]) * (uvs[b][1] - uvs[a][1])
      )
  let texelScale =
    if uvAreaAbs > 1e-12 and area3d > 1e-12: sqrt(area3d / uvAreaAbs)
    else: 1.0
  for uv in mitems(uvs):
    uv[0] = (uv[0] - minU) * texelScale
    uv[1] = (uv[1] - minV) * texelScale
  let w = fmax((maxU - minU) * texelScale, 1e-5)
  let h = fmax((maxV - minV) * texelScale, 1e-5)

  Chart(
    faces: faces,
    faceLocalVerts: faceLocalVerts,
    uvs: uvs,
    w: w,
    h: h,
    badTris: bestBad,
  )

# ---------------------------------------------------------------------------
# MaxRects packing
# ---------------------------------------------------------------------------

## Try packing rectangles into `[0, bin] x [0, bin]` with one sort order and
## MaxRects heuristic.
func tryPackSingle(
    sizes: seq[(float, float)],
    order: seq[int],
    heur: PackHeuristic,
    bin, pad: float,
): Option[seq[(float, float, bool)]] =
  var free: seq[Rect] = @[Rect(x: 0.0, y: 0.0, w: bin, h: bin)]
  var placed = newSeq[(float, float, bool)](sizes.len)
  var used: seq[Rect] = @[]

  for idx in order:
    let rw = sizes[idx][0] + pad
    let rh = sizes[idx][1] + pad
    var bestP1 = Inf
    var bestP2 = Inf
    var hasBest = false
    var bestX, bestY, bestW, bestH: float
    var bestRot = false

    for fr in free:
      for cand in @[(rw, rh, false), (rh, rw, true)]:
        let (candW, candH, rot) = cand
        if candW <= fr.w + 1e-9 and candH <= fr.h + 1e-9:
          var p1, p2: float
          case heur
          of phBssf:
            p1 = fmin(fr.w - candW, fr.h - candH)
            p2 = fmax(fr.w - candW, fr.h - candH)
          of phBlsf:
            p1 = fmax(fr.w - candW, fr.h - candH)
            p2 = fmin(fr.w - candW, fr.h - candH)
          of phBaf:
            p1 = fr.w * fr.h - candW * candH
            p2 = fmin(fr.w - candW, fr.h - candH)
          of phBl:
            p1 = fr.y + candH
            p2 = fr.x
          of phCp:
            var contact = 0.0
            if fr.x < 1e-6 or abs(fr.x + candW - bin) < 1e-6:
              contact += candH
            if fr.y < 1e-6 or abs(fr.y + candH - bin) < 1e-6:
              contact += candW
            for u in used:
              if abs(u.x - (fr.x + candW)) < 1e-5 or abs(u.x + u.w - fr.x) < 1e-5:
                let ov = fmin(u.y + u.h, fr.y + candH) - fmax(u.y, fr.y)
                if ov > 0.0:
                  contact += ov
              if abs(u.y - (fr.y + candH)) < 1e-5 or abs(u.y + u.h - fr.y) < 1e-5:
                let ov = fmin(u.x + u.w, fr.x + candW) - fmax(u.x, fr.x)
                if ov > 0.0:
                  contact += ov
            p1 = -contact
            p2 = fmin(fr.w - candW, fr.h - candH)
          if p1 < bestP1 - 1e-9 or (abs(p1 - bestP1) <= 1e-9 and p2 < bestP2):
            bestP1 = p1
            bestP2 = p2
            hasBest = true
            bestX = fr.x
            bestY = fr.y
            bestW = candW
            bestH = candH
            bestRot = rot

    if not hasBest:
      return none(seq[(float, float, bool)])
    placed[idx] = (bestX + pad * 0.5, bestY + pad * 0.5, bestRot)
    if heur == phCp:
      used.add(Rect(x: bestX, y: bestY, w: bestW, h: bestH))

    var nextFree: seq[Rect] = @[]
    for fr in free:
      if bestX >= fr.x + fr.w - 1e-9 or bestX + bestW <= fr.x + 1e-9 or
          bestY >= fr.y + fr.h - 1e-9 or bestY + bestH <= fr.y + 1e-9:
        nextFree.add(fr)
        continue
      if bestX > fr.x + 1e-9:
        nextFree.add(Rect(x: fr.x, y: fr.y, w: bestX - fr.x, h: fr.h))
      if bestX + bestW < fr.x + fr.w - 1e-9:
        nextFree.add(Rect(x: bestX + bestW, y: fr.y, w: (fr.x + fr.w) - (bestX + bestW), h: fr.h))
      if bestY > fr.y + 1e-9:
        nextFree.add(Rect(x: fr.x, y: fr.y, w: fr.w, h: bestY - fr.y))
      if bestY + bestH < fr.y + fr.h - 1e-9:
        nextFree.add(Rect(x: fr.x, y: bestY + bestH, w: fr.w, h: (fr.y + fr.h) - (bestY + bestH)))
    var pruned: seq[Rect] = @[]
    for i in 0..<nextFree.len:
      let a = nextFree[i]
      if a.w < 1e-6 or a.h < 1e-6:
        continue
      var contained = false
      for j, b in nextFree:
        if i == j:
          continue
        if a.x >= b.x - 1e-9 and a.y >= b.y - 1e-9 and
            a.x + a.w <= b.x + b.w + 1e-9 and a.y + a.h <= b.y + b.h + 1e-9:
          contained = true
          break
      if not contained:
        pruned.add(a)
    free = pruned
  some(placed)

## Multi-strategy MaxRects packer: tries the policy's predicted
## `(sort, heuristic)` first, then falls back across sort orders and
## heuristics, ContactPoint, and deterministic 2-opt swaps.
func tryPackMaxrects(
    sizes: seq[(float, float)],
    bin, pad: float,
    policy: UvPolicy,
): Option[seq[(float, float, bool)]] =
  let n = sizes.len
  var ordMax: seq[int] = @[]
  var ordArea: seq[int] = @[]
  var ordPerim: seq[int] = @[]
  var ordDiff: seq[int] = @[]
  var ordMin: seq[int] = @[]
  var ordRatio: seq[int] = @[]
  for i in 0..<n:
    ordMax.add(i)
    ordArea.add(i)
    ordPerim.add(i)
    ordDiff.add(i)
    ordMin.add(i)
    ordRatio.add(i)
  ordMax.sort(proc(a, b: int): int =
    result = totalCmp(fmax(sizes[b][0], sizes[b][1]), fmax(sizes[a][0], sizes[a][1]))
    if result == 0:
      result = totalCmp(sizes[b][0] * sizes[b][1], sizes[a][0] * sizes[a][1])
  )
  ordArea.sort(proc(a, b: int): int =
    totalCmp(sizes[b][0] * sizes[b][1], sizes[a][0] * sizes[a][1]))
  ordPerim.sort(proc(a, b: int): int =
    totalCmp(sizes[b][0] + sizes[b][1], sizes[a][0] + sizes[a][1]))
  ordDiff.sort(proc(a, b: int): int =
    result = totalCmp(abs(sizes[b][0] - sizes[b][1]), abs(sizes[a][0] - sizes[a][1]))
    if result == 0:
      result = totalCmp(sizes[b][0] * sizes[b][1], sizes[a][0] * sizes[a][1])
  )
  ordMin.sort(proc(a, b: int): int =
    result = totalCmp(fmin(sizes[b][0], sizes[b][1]), fmin(sizes[a][0], sizes[a][1]))
    if result == 0:
      result = totalCmp(fmax(sizes[b][0], sizes[b][1]), fmax(sizes[a][0], sizes[a][1]))
  )
  ordRatio.sort(proc(a, b: int): int =
    let ra = fmax(sizes[a][0], sizes[a][1]) / fmax(fmin(sizes[a][0], sizes[a][1]), 1e-6)
    let rb = fmax(sizes[b][0], sizes[b][1]) / fmax(fmin(sizes[b][0], sizes[b][1]), 1e-6)
    result = totalCmp(rb, ra)
    if result == 0:
      result = totalCmp(sizes[b][0] * sizes[b][1], sizes[a][0] * sizes[a][1])
  )

  let allOrds = @[ordMax, ordArea, ordPerim, ordDiff, ordMin, ordRatio]
  let pSort = min(int(policy.primarySort), allOrds.len - 1)
  let pHeur =
    case policy.primaryHeur
    of 0: phBssf
    of 1: phBlsf
    of 2: phBaf
    of 3: phBl
    else: phCp
  if pHeur != phCp or n <= 36:
    let packed = tryPackSingle(sizes, allOrds[pSort], pHeur, bin, pad)
    if packed.isSome:
      return packed

  # Fast heuristics first, then deeper ContactPoint & extra sort orders.
  for oi, ord in allOrds:
    for hi, heur in [phBssf, phBlsf, phBaf, phBl]:
      if oi == pSort and hi == int(policy.primaryHeur):
        continue
      let packed = tryPackSingle(sizes, ord, heur, bin, pad)
      if packed.isSome:
        return packed
  if n <= 36:
    for (oi, ord) in [(1, ordArea), (0, ordMax), (2, ordPerim)]:
      if oi == pSort and pHeur == phCp:
        continue
      let packed = tryPackSingle(sizes, ord, phCp, bin, pad)
      if packed.isSome:
        return packed
  # Deterministic local 2-opt order swap search for compact chart sets.
  let permTrials = policy.permTrials
  if n >= 4 and n <= 28 and permTrials > 0:
    var ord = ordArea
    var seed: uint64 = 0x9E37_79B9_7F4A_7C15'u64 xor uint64(n)
    for _ in 0..<permTrials:
      seed = seed * 6364136223846793005'u64 + 1442695040888963407'u64
      let i = int(seed shr 33) mod n
      seed = seed * 6364136223846793005'u64 + 1442695040888963407'u64
      let j = int(seed shr 33) mod n
      if i == j:
        continue
      swap(ord[i], ord[j])
      var packed = tryPackSingle(sizes, ord, phBssf, bin, pad)
      if packed.isSome:
        return packed
      packed = tryPackSingle(sizes, ord, phBaf, bin, pad)
      if packed.isSome:
        return packed
      swap(ord[i], ord[j])
  none(seq[(float, float, bool)])

# ---------------------------------------------------------------------------
# Chart split-cut candidates
# ---------------------------------------------------------------------------

const CutAxes: array[4, (float, float, float, float)] = [
  (1.0, 0.0, 0.0, 1.0),
  (0.0, 1.0, -1.0, 0.0),
  (1.0 / sqrt(2.0), 1.0 / sqrt(2.0), -1.0 / sqrt(2.0), 1.0 / sqrt(2.0)),
  (1.0 / sqrt(2.0), -1.0 / sqrt(2.0), 1.0 / sqrt(2.0), 1.0 / sqrt(2.0)),
]

## Extract cheap O(F_chart) 2D features for up to 28 candidate cuts on a
## concave chart, and score each candidate with `scoreSplitCut`.
func generateCutCandidates(
    ch: Chart,
    faceA: seq[float],
    chBb: float,
    area3: float,
    fill: float,
    depth, minChildFaces: int,
): seq[CutCandidate] =
  let nf = ch.faces.len
  let maxWh = fmax(fmax(ch.w, ch.h), 1e-9)
  let area3Safe = fmax(area3, 1e-12)

  var fUvC: seq[array[2, float]] = @[]
  var fArea: seq[float] = @[]
  for lfi, fi in ch.faces:
    let lv = ch.faceLocalVerts[lfi]
    let invK = 1.0 / float(max(lv.len, 1))
    var su = 0.0
    var sv = 0.0
    for v in lv:
      su += ch.uvs[v][0]
      sv += ch.uvs[v][1]
    fUvC.add([su * invK, sv * invK])
    fArea.add(faceA[fi])

  var cands: seq[CutCandidate] = @[]
  var fP = newSeq[float](nf)
  var fQ = newSeq[float](nf)
  var fPmin = newSeq[float](nf)
  var fPmax = newSeq[float](nf)
  var fQmin = newSeq[float](nf)
  var fQmax = newSeq[float](nf)

  for axis, ax in CutAxes:
    let (dx, dy, qx, qy) = ax
    var loP = Inf
    var hiP = NegInf
    var loQ = Inf
    var hiQ = NegInf
    for lfi in 0..<nf:
      let cp = fUvC[lfi][0] * dx + fUvC[lfi][1] * dy
      let cq = fUvC[lfi][0] * qx + fUvC[lfi][1] * qy
      fP[lfi] = cp
      fQ[lfi] = cq
      var pmn = Inf
      var pmx = NegInf
      var qmn = Inf
      var qmx = NegInf
      for v in ch.faceLocalVerts[lfi]:
        let p = ch.uvs[v][0] * dx + ch.uvs[v][1] * dy
        let q = ch.uvs[v][0] * qx + ch.uvs[v][1] * qy
        pmn = fmin(pmn, p)
        pmx = fmax(pmx, p)
        qmn = fmin(qmn, q)
        qmx = fmax(qmx, q)
      fPmin[lfi] = pmn
      fPmax[lfi] = pmx
      fQmin[lfi] = qmn
      fQmax[lfi] = qmx
      loP = fmin(loP, pmn)
      hiP = fmax(hiP, pmx)
      loQ = fmin(loQ, qmn)
      hiQ = fmax(hiQ, qmx)
    let spanP = fmax(hiP - loP, 1e-9)
    let spanQ = fmax(hiQ - loQ, 1e-9)
    let slabHalf = spanP * 0.055

    for frac in SplitFracs:
      let cutVal = loP + spanP * frac
      var lCnt = 0
      var rCnt = 0
      var lArea = 0.0
      var rArea = 0.0
      var slabArea = 0.0
      var crossCnt = 0

      var lPmn = Inf
      var lPmx = NegInf
      var lQmn = Inf
      var lQmx = NegInf
      var rPmn = Inf
      var rPmx = NegInf
      var rQmn = Inf
      var rQmx = NegInf
      var cQmn = Inf
      var cQmx = NegInf

      for lfi in 0..<nf:
        let a = fArea[lfi]
        if fP[lfi] <= cutVal:
          inc lCnt
          lArea += a
          lPmn = fmin(lPmn, fPmin[lfi])
          lPmx = fmax(lPmx, fPmax[lfi])
          lQmn = fmin(lQmn, fQmin[lfi])
          lQmx = fmax(lQmx, fQmax[lfi])
        else:
          inc rCnt
          rArea += a
          rPmn = fmin(rPmn, fPmin[lfi])
          rPmx = fmax(rPmx, fPmax[lfi])
          rQmn = fmin(rQmn, fQmin[lfi])
          rQmx = fmax(rQmx, fQmax[lfi])
        if abs(fP[lfi] - cutVal) <= slabHalf:
          slabArea += a
        if fPmin[lfi] <= cutVal and fPmax[lfi] >= cutVal:
          inc crossCnt
          cQmn = fmin(cQmn, fQmin[lfi])
          cQmx = fmax(cQmx, fQmax[lfi])
      if lCnt < minChildFaces or rCnt < minChildFaces:
        continue
      let lBb = fmax(fmax(lPmx - lPmn, 1e-7) * fmax(lQmx - lQmn, 1e-7), 1e-9)
      let rBb = fmax(fmax(rPmx - rPmn, 1e-7) * fmax(rQmx - rQmn, 1e-7), 1e-9)
      let aabbGain = clamp((chBb - (lBb + rBb)) / chBb, -0.5, 1.0)
      let crossSpanFill =
        if cQmn <= cQmx: clamp((cQmx - cQmn) / spanQ, 0.0, 1.0)
        else: 0.0

      let feats: array[UvSplitFeatureDim, float32] = [
        float32(frac),
        float32(abs(frac - 0.5) * 2.0),
        (if axis >= 2: 1.0'f32 else: 0.0'f32),
        float32(clamp(spanP / maxWh, 0.0, 1.5)),
        float32(clamp(lArea / area3Safe, 0.0, 1.0)),
        float32(clamp((float(min(lCnt, rCnt)) / float(nf)) * 2.0, 0.0, 1.0)),
        float32(clamp(lBb / chBb, 0.0, 1.5)),
        float32(clamp(rBb / chBb, 0.0, 1.5)),
        float32(aabbGain),
        float32(clamp(lArea / lBb, 0.0, 1.0)),
        float32(clamp(rArea / rBb, 0.0, 1.0)),
        float32(clamp(slabArea / area3Safe, 0.0, 1.0)),
        float32(crossSpanFill),
        float32(clamp(float(crossCnt) / float(nf), 0.0, 1.0)),
        float32(clamp(fill, 0.0, 1.0)),
        float32(clamp(float(depth) / 5.0, 0.0, 1.0)),
      ]
      let score = scoreSplitCut(feats)
      cands.add(CutCandidate(axis: axis, cutVal: cutVal, feats: feats, score: score))
  cands

func partitionChartByCut(ch: Chart, axis: int, cutVal: float): (seq[int], seq[int]) =
  let (dx, dy, _, _) = CutAxes[axis]
  var aFaces: seq[int] = @[]
  var bFaces: seq[int] = @[]
  for lfi, fi in ch.faces:
    let lv = ch.faceLocalVerts[lfi]
    let invK = 1.0 / float(max(lv.len, 1))
    var su = 0.0
    var sv = 0.0
    for v in lv:
      su += ch.uvs[v][0]
      sv += ch.uvs[v][1]
    let proj = (su * dx + sv * dy) * invK
    if proj <= cutVal:
      aFaces.add(fi)
    else:
      bFaces.add(fi)
  (aFaces, bFaces)

# ---------------------------------------------------------------------------
# Top-level unwrap
# ---------------------------------------------------------------------------

func unwrapLscmInner(
    m: var PolyMesh,
    prep: UvMeshPrep,
    angleDeg: float,
    margin: float32,
    policy: UvPolicy,
    oracleOut: var seq[SplitOracleGroup],
    collectOracle: bool,
): UvStats =
  let chartFaceLists = segmentCharts(m, prep, angleDeg, policy.seedDotMin, policy.absorbSmall)
  let faceNbrs = prep.faceNbrs
  let totalMeshArea = prep.totalArea

  # Pass 1: zero-inversion repair + recursive concave/hollow chart bisection.
  var charts: seq[Chart] = @[]
  var pending: Deque[(seq[int], int)]
  for fl in chartFaceLists:
    pending.addLast((fl, 0))
  let splitFillThresh = policy.splitFillThresh
  let splitMinFaces = policy.splitMinFaces
  let splitGainRatio = policy.splitGainRatio
  let splitMaxDepth = policy.splitMaxDepth
  let wasteFrac = policy.wasteFrac
  let minChildFaces = if splitMinFaces <= 4: 1 else: 2
  let invMaxDepth = 10
  while pending.len > 0:
    let (fl, depth) = pending.popFirst()
    let ch = solveChartLscm(m, fl)

    # Priority 1: eliminate inverted or collapsed UV triangles by splitting.
    if ch.badTris > 0 and fl.len >= 2 and depth < invMaxDepth:
      var badFaces: seq[int] = @[]
      var goodFaces: seq[int] = @[]
      for lfi, fi in ch.faces:
        let lv = ch.faceLocalVerts[lfi]
        let fv = m.faces[fi].verts
        var faceBad = false
        for tri in m.triangulateFaceCorners(fi):
          let a3 = 0.5 * (m.verts[fv[tri[1]]] - m.verts[fv[tri[0]]]).cross(
            m.verts[fv[tri[2]]] - m.verts[fv[tri[0]]]).len
          let (a, b, c) = (lv[tri[0]], lv[tri[1]], lv[tri[2]])
          let sa = 0.5 * (
            (ch.uvs[b][0] - ch.uvs[a][0]) * (ch.uvs[c][1] - ch.uvs[a][1]) -
            (ch.uvs[c][0] - ch.uvs[a][0]) * (ch.uvs[b][1] - ch.uvs[a][1])
          )
          if a3 <= 1e-12:
            if not sa.isFinite or sa < -1e-12:
              faceBad = true
              break
            continue
          if not sa.isFinite or sa <= 1e-6 * a3:
            faceBad = true
            break
        if faceBad:
          badFaces.add(fi)
        else:
          goodFaces.add(fi)
      var halves: array[2, seq[int]]
      if badFaces.len > 0 and goodFaces.len > 0:
        halves = [goodFaces, badFaces]
      else:
        # Split along the longest 3D bounding-box axis (or mid-index fallback).
        var aFaces: seq[int] = @[]
        var bFaces: seq[int] = @[]
        var bbMin = splat(Inf)
        var bbMax = splat(NegInf)
        for fi in fl:
          let c = m.faceCentroid(fi)
          bbMin = bbMin.min(c)
          bbMax = bbMax.max(c)
        let ext = bbMax - bbMin
        let axis =
          if ext.x >= ext.y and ext.x >= ext.z: 0
          elif ext.y >= ext.z: 1
          else: 2
        let mid = 0.5 * (toArray(bbMin)[axis] + toArray(bbMax)[axis])
        for fi in fl:
          if toArray(m.faceCentroid(fi))[axis] <= mid:
            aFaces.add(fi)
          else:
            bFaces.add(fi)
        if aFaces.len == 0 or bFaces.len == 0:
          let half = fl.len div 2
          aFaces = fl[0..<half]
          bFaces = fl[half..^1]
        halves = [aFaces, bFaces]
      for half in halves:
        for comp in splitConnectedComponents(half, faceNbrs):
          pending.addLast((comp, depth + 1))
      continue

    # Priority 2: bisect hollow/concave charts that waste significant atlas area.
    let chBb = fmax(ch.w * ch.h, 1e-9)
    var area3 = 0.0
    for fi in ch.faces:
      area3 += prep.faceA[fi]
    let fill = area3 / chBb
    let wasteSignificant = (chBb - area3) > wasteFrac * fmax(totalMeshArea, 1e-6)
    if depth < splitMaxDepth and fl.len >= splitMinFaces and fill < splitFillThresh and wasteSignificant:
      var bestChildren = -1.0
      var bestComps: seq[seq[int]] = @[]
      var hasBest = false
      let splitPadWeight = 0.0050
      var cands = generateCutCandidates(ch, prep.faceA, chBb, area3, fill, depth, minChildFaces)
      cands.sort(proc(a, b: CutCandidate): int = cmp(b.score, a.score))

      let evalLimit = if collectOracle: cands.len else: min(cands.len, 3)
      var oracleCands: seq[SplitOracleCandidate] = @[]

      for ci in 0..<evalLimit:
        let cand = cands[ci]
        let (aFaces, bFaces) = partitionChartByCut(ch, cand.axis, cand.cutVal)
        if aFaces.len < minChildFaces or bFaces.len < minChildFaces:
          continue
        var comps: seq[seq[int]] = @[]
        var sumBb = 0.0
        var anyBad = false
        for half in [aFaces, bFaces]:
          for comp in splitConnectedComponents(half, faceNbrs):
            let sub = solveChartLscm(m, comp)
            if sub.badTris > 0:
              anyBad = true
              break
            let p = splitPadWeight * fmax(ch.w, ch.h)
            sumBb += (sub.w + p) * (sub.h + p)
            comps.add(comp)
          if anyBad:
            break
        if collectOracle:
          let exactGain =
            if anyBad: -1.0
            else: clamp((chBb - sumBb) / chBb, -1.0, 1.0)
          oracleCands.add(SplitOracleCandidate(feats: cand.feats, exactGain: exactGain))
        let better = (not hasBest) or sumBb < bestChildren
        if not anyBad and sumBb < chBb * splitGainRatio and better:
          hasBest = true
          bestChildren = sumBb
          bestComps = comps
      if collectOracle and oracleCands.len >= 4:
        oracleOut.add(SplitOracleGroup(candidates: oracleCands))
      if hasBest:
        for comp in bestComps:
          pending.addLast((comp, depth + 1))
        continue
    charts.add(ch)

  # Pass 2: bisect ultra-elongated multi-face strips.
  let targetMaxSide = fmax(sqrt(totalMeshArea) * policy.targetMaxSideMult, 1e-4)
  var finalCharts: seq[Chart] = @[]
  var longQueue: Deque[(Chart, int)]
  for c in charts:
    longQueue.addLast((c, 0))
  while longQueue.len > 0:
    let (ch, depth) = longQueue.popFirst()
    let maxSide = fmax(ch.w, ch.h)
    if depth < policy.stripMaxDepth and ch.faces.len >= 2 and maxSide > targetMaxSide:
      let splitU = ch.w >= ch.h
      let span = if splitU: ch.w else: ch.h
      var bestSplit = Inf
      var bestSubs: seq[Chart] = @[]
      var hasBest = false
      for frac in [0.50, 0.40, 0.60, 0.30, 0.70]:
        let cut = span * frac
        var aFaces: seq[int] = @[]
        var bFaces: seq[int] = @[]
        for lfi, fi in ch.faces:
          let lv = ch.faceLocalVerts[lfi]
          var sum = 0.0
          for v in lv:
            sum += (if splitU: ch.uvs[v][0] else: ch.uvs[v][1])
          let avg = sum / float(max(lv.len, 1))
          if avg <= cut:
            aFaces.add(fi)
          else:
            bFaces.add(fi)
        if aFaces.len == 0 or bFaces.len == 0:
          continue
        var subs: seq[Chart] = @[]
        var worstSide = 0.0
        var ok = true
        for half in [aFaces, bFaces]:
          for comp in splitConnectedComponents(half, faceNbrs):
            let sub = solveChartLscm(m, comp)
            if sub.badTris > ch.badTris:
              ok = false
              break
            worstSide = fmax(worstSide, fmax(sub.w, sub.h))
            subs.add(sub)
          if not ok:
            break
        let better = (not hasBest) or worstSide < bestSplit
        if ok and worstSide < maxSide * policy.stripGainRatio and better:
          hasBest = true
          bestSplit = worstSide
          bestSubs = subs
      if hasBest:
        for sub in bestSubs:
          longQueue.addLast((sub, depth + 1))
        continue
    finalCharts.add(ch)
  charts = finalCharts

  let sizes: seq[(float, float)] = block:
    var s: seq[(float, float)] = @[]
    for c in charts:
      s.add((c.w, c.h))
    s
  var totalRectArea = 0.0
  var maxDim = 0.0
  for (w, h) in sizes:
    totalRectArea += w * h
    maxDim = fmax(maxDim, fmax(w, h))
  # Guard NaN margins and cap fractional margin so N * m_frac^2 <= 0.45.
  var mFrac = if margin.classify in {fcNormal, fcSubnormal, fcZero, fcNegZero}: clamp(float(margin), 0.0, 0.05) else: 0.0
  if sizes.len > 0 and mFrac > 0.0:
    let maxFeasible = sqrt(0.45 / float(sizes.len))
    if mFrac > maxFeasible:
      mFrac = maxFeasible

  # Multi-strategy MaxRects binary search.
  var lo = fmax(sqrt(totalRectArea), maxDim) * 0.96
  var hi = fmax(sqrt(totalRectArea) * 2.5, maxDim * 2.0) + 1e-4
  var growSteps = 0
  while tryPackMaxrects(sizes, hi, hi * mFrac, policy).isNone:
    hi *= 1.5
    inc growSteps
    if not hi.isFinite or growSteps >= 64:
      # Fall back to zero padding with a guaranteed finite shelf bound.
      mFrac = 0.0
      var sumMax = 0.0
      for (w, h) in sizes:
        sumMax += fmax(w, h)
      hi = fmax(sumMax, 1e-3) * 1.1
      break

  var mrPack: seq[(float, float, bool)]
  let first = tryPackMaxrects(sizes, hi + hi * mFrac, hi * mFrac, policy)
  if first.isSome:
    mrPack = first.get
  else:
    mFrac = 0.0
    var sumMax = 0.0
    for (w, h) in sizes:
      sumMax += fmax(w, h)
    let safeHi = fmax(sumMax, 1e-3) * 1.1
    hi = safeHi
    let second = tryPackMaxrects(sizes, safeHi, 0.0, policy)
    if second.isSome:
      mrPack = second.get
    else:
      # Ultimate non-panicking strip fallback.
      var x = 0.0
      var strip: seq[(float, float, bool)] = @[]
      for (w, hh) in sizes:
        strip.add((x, 0.0, false))
        x += w
      hi = fmax(fmax(x, maxDim), 1e-4)
      mrPack = strip
  var bestBin = hi
  for _ in 0..<16:
    let mid = 0.5 * (lo + hi)
    let pad = mid * mFrac
    let packed = tryPackMaxrects(sizes, mid + pad, pad, policy)
    if packed.isSome:
      let p = packed.get
      # Verify all placed islands fit within [0, mid] after removing half-pad.
      var ok = true
      for i, pos in p:
        let (w, h) = if pos[2]: (sizes[i][1], sizes[i][0]) else: sizes[i]
        let nx = pos[0] - pad * 0.5
        let ny = pos[1] - pad * 0.5
        if not (nx >= -1e-9 and ny >= -1e-9 and nx + w <= mid + 1e-6 and ny + h <= mid + 1e-6):
          ok = false
          break
      if ok:
        var newPack: seq[(float, float, bool)] = @[]
        for pos in p:
          newPack.add((fmax(pos[0] - pad * 0.5, 0.0), fmax(pos[1] - pad * 0.5, 0.0), pos[2]))
        mrPack = newPack
        bestBin = mid
        hi = mid
      else:
        lo = mid
    else:
      lo = mid

  let invBin = 1.0 / fmax(bestBin, 1e-9)
  var totalUvArea = 0.0
  var stretchSum = 0.0
  var maxStretch = 1.0
  var triCnt = 0
  var invertedTris = 0
  var densitySum = 0.0
  var densitySqSum = 0.0
  var densityWSum = 0.0

  for ci, chart in charts:
    let (ox, oy, rot) = mrPack[ci]
    var packedUv: seq[array[2, float32]] = @[]
    for uv in chart.uvs:
      let (u, v) = (uv[0], uv[1])
      let (ru, rv) =
        case rot
        of false: (u, v)
        of true: (v, chart.w - u)
      let pu = float32(clamp((ox + ru) * invBin, 0.0, 1.0))
      let pv = float32(clamp((oy + rv) * invBin, 0.0, 1.0))
      packedUv.add([pu, pv])
    for localFi, fi in chart.faces:
      let lv = chart.faceLocalVerts[localFi]
      var faceUvs: seq[array[2, float32]] = @[]
      for lvi in lv:
        faceUvs.add(packedUv[lvi])
      # UV area, conformal stretch, and texel-density CV metrics.
      for tri in m.triangulateFaceCorners(fi):
        let (ca, cb, cc) = (tri[0], tri[1], tri[2])
        let ua = faceUvs[ca]
        let ub = faceUvs[cb]
        let uc = faceUvs[cc]
        let signedA = 0.5 * (
          float(ub[0] - ua[0]) * float(uc[1] - ua[1]) -
          float(uc[0] - ua[0]) * float(ub[1] - ua[1])
        )
        if signedA < -1e-10:
          inc invertedTris
        let uvA = abs(signedA)
        totalUvArea += uvA
        let va = m.verts[m.faces[fi].verts[ca]]
        let vb = m.verts[m.faces[fi].verts[cb]]
        let vc = m.verts[m.faces[fi].verts[cc]]
        let a3 = 0.5 * (vb - va).cross(vc - va).len
        if a3 > 1e-12 and uvA > 1e-12:
          let rho = sqrt(uvA / a3)
          densitySum += a3 * rho
          densitySqSum += a3 * rho * rho
          densityWSum += a3
          let e13 = (vb - va).lenSq
          let e23 = (vc - va).lenSq
          let e33 = (vc - vb).lenSq
          let e12 = float(ub[0] - ua[0]) * float(ub[0] - ua[0]) + float(ub[1] - ua[1]) * float(ub[1] - ua[1])
          let e22 = float(uc[0] - ua[0]) * float(uc[0] - ua[0]) + float(uc[1] - ua[1]) * float(uc[1] - ua[1])
          let e32 = float(uc[0] - ub[0]) * float(uc[0] - ub[0]) + float(uc[1] - ub[1]) * float(uc[1] - ub[1])
          let q3 = (e13 + e23 + e33) / (4.0 * sqrt(3.0) * a3)
          let q2 = (e12 + e22 + e32) / (4.0 * sqrt(3.0) * uvA)
          let ratio = clamp(fmax(q2 / fmax(q3, 1e-9), q3 / fmax(q2, 1e-9)), 1.0, 20.0)
          stretchSum += ratio
          maxStretch = fmax(maxStretch, ratio)
          inc triCnt
      m.faces[fi].uvs = faceUvs

  let texelCv =
    if densityWSum > 1e-12 and densitySum > 1e-12:
      let meanRho = densitySum / densityWSum
      let varRho = fmax(densitySqSum / densityWSum - meanRho * meanRho, 0.0)
      sqrt(varRho) / meanRho
    else: 0.0

  UvStats(
    charts: charts.len,
    utilization: clamp(totalUvArea, 0.0, 1.0),
    meanStretch: if triCnt > 0: stretchSum / float(triCnt) else: 1.0,
    maxStretch: maxStretch,
    invertedTris: invertedTris,
    texelCv: texelCv,
  )

## Unwrap `m` using dihedral angle seam segmentation + LSCM + ARAP +
## rotating-calipers + multi-strategy MaxRects atlas packing guided by the
## 2-stage `int4` decision models. Writes non-overlapping `[0, 1]^2` UV
## coordinates directly onto `m.faces[fi].uvs`.
proc unwrapLscm*(m: var PolyMesh, angleDeg: float, margin: float32): UvStats =
  if m.faces.len == 0 or m.verts.len == 0:
    raise newException(DrawingbadgerError, "unwrap: empty mesh")
  let prep = newUvMeshPrep(m)
  let arm = predictPolicyArmCached(
    m, angleDeg, prep.faceN, prep.faceC, prep.faceA, prep.totalArea, prep.adj)
  var oracle: seq[SplitOracleGroup] = @[]
  unwrapLscmInner(m, prep, angleDeg, margin, UvPolicyArms[arm], oracle, false)

## Unwrap `m` with an explicit `UvPolicy`.
proc unwrapLscmWithPolicy*(
    m: var PolyMesh, angleDeg: float, margin: float32, policy: UvPolicy): UvStats =
  if m.faces.len == 0 or m.verts.len == 0:
    raise newException(DrawingbadgerError, "unwrap: empty mesh")
  let prep = newUvMeshPrep(m)
  var oracle: seq[SplitOracleGroup] = @[]
  unwrapLscmInner(m, prep, angleDeg, margin, policy, oracle, false)

## Collect exact 28-cut ground-truth split groups across Pass 1 concave charts
## (used offline to train the tiny `int4` `UvSplitNet` pre-ranker).
proc collectSplitOracleGroups*(
    m: PolyMesh, angleDeg: float, margin: float32, policy: UvPolicy): seq[SplitOracleGroup] =
  if m.faces.len == 0 or m.verts.len == 0:
    return @[]
  var clone = m
  let prep = newUvMeshPrep(clone)
  var groups: seq[SplitOracleGroup] = @[]
  discard unwrapLscmInner(clone, prep, angleDeg, margin, policy, groups, true)
  groups
