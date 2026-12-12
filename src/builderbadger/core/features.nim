## Deterministic geometric feature compiler ("compile at ingest, query compact
## facts").
##
## Port of `drawingbadger-core/src/features.rs`. Extracts compact, machine-verified
## CAD facts from any `PolyMesh` (including imported meshes) so agents can
## query mounting planes, cylindrical bores/bosses, symmetry, and wall
## thickness without blind coordinate guesswork.

import std/[algorithm, math, options, sequtils, sets, strformat, strutils, tables]
import ./[analytic, mesh, spatial, units, vecmath]

type
  ## A merged coplanar face region (flat mounting face, plate top/bottom, ...).
  PlanarRegion* = object
    orientation*: string
    normal*: array[3, float]
    offset*: float
    area*: float
    centroid*: array[3, float]
    bboxMin*: array[3, float]
    bboxMax*: array[3, float]
    span*: array[3, float]
    faceCount*: int

  ## A detected cylindrical surface: internal `bore` (hole) or external `boss`.
  CylindricalFeature* = object
    kind*: string
    axisLabel*: string
    axis*: array[3, float]
    center*: array[3, float]
    radius*: float
    diameter*: float
    height*: float
    arcDeg*: float
    faceCount*: int

  ## Opposite-wall raycast thickness screen (`min`, 1st percentile, median).
  WallThicknessReport* = object
    min*: float
    p01*: float
    median*: float
    samples*: int

  ## Compiled geometric fact sheet for a mesh, cached lazily per part.
  MeshFeatures* = object
    bboxMin*: array[3, float]
    bboxMax*: array[3, float]
    size*: array[3, float]
    center*: array[3, float]
    surfaceArea*: float
    symmetry*: array[3, bool]
    wallThickness*: Option[WallThicknessReport]
    planes*: seq[PlanarRegion]
    cylinders*: seq[CylindricalFeature]

func z0(v: float): float =
  if abs(v) < 5e-4: 0.0 else: v

## Rust `{:.0}`: fixed-point with zero decimals and no trailing dot.
func fmt0(v: float): string =
  result = formatFloat(v, ffDecimal, 0)
  if result.endsWith('.'):
    result.setLen(result.len - 1)

## Format a compact, agent-readable geometric fact sheet.
func summary*(f: MeshFeatures, name: string, unit: Unit): string =
  var symStr = ""
  if f.symmetry[0]:
    symStr.add('X')
  if f.symmetry[1]:
    symStr.add('Y')
  if f.symmetry[2]:
    symStr.add('Z')
  if symStr.len == 0:
    symStr = "none"
  let unitSuffix = if unit == Unit.Meter: "" else: " unit=" & unit.symbol()
  var wallSuffix = ""
  if f.wallThickness.isSome:
    let w = f.wallThickness.get
    wallSuffix = &" wall_min={z0(w.min):.3f} wall_p01={z0(w.p01):.3f} wall_med={z0(w.median):.3f}"

  var lines: seq[string] = @[]
  lines.add(&"features({name}): size=[{z0(f.size[0]):.3f},{z0(f.size[1]):.3f},{z0(f.size[2]):.3f}] center=[{z0(f.center[0]):.3f},{z0(f.center[1]):.3f},{z0(f.center[2]):.3f}] sym={symStr}{wallSuffix}{unitSuffix}")

  if f.planes.len > 0:
    let shown = min(f.planes.len, 6)
    let extra = if f.planes.len > shown: &" (top {shown} of {f.planes.len})" else: ""
    lines.add(&"  planes({f.planes.len}){extra}:")
    for i in 0..<shown:
      let p = f.planes[i]
      let coordDesc =
        case p.orientation
        of "+z": &"z={z0(p.offset):.3f}"
        of "-z": &"z={z0(-p.offset):.3f}"
        of "+x": &"x={z0(p.offset):.3f}"
        of "-x": &"x={z0(-p.offset):.3f}"
        of "+y": &"y={z0(p.offset):.3f}"
        of "-y": &"y={z0(-p.offset):.3f}"
        else:
          &"n=[{z0(p.normal[0]):.2f},{z0(p.normal[1]):.2f},{z0(p.normal[2]):.2f}] d={z0(p.offset):.3f}"
      lines.add(&"    {p.orientation} @ {coordDesc} area={z0(p.area):.3f} center=[{z0(p.centroid[0]):.3f},{z0(p.centroid[1]):.3f},{z0(p.centroid[2]):.3f}] span=[{z0(p.span[0]):.3f},{z0(p.span[1]):.3f},{z0(p.span[2]):.3f}]")

  if f.cylinders.len > 0:
    let shown = min(f.cylinders.len, 12)
    let extra = if f.cylinders.len > shown: &" (top {shown} of {f.cylinders.len})" else: ""
    lines.add(&"  cylinders({f.cylinders.len}){extra}:")
    for i in 0..<shown:
      let c = f.cylinders[i]
      let axisDesc =
        if c.axisLabel == "oblique":
          &"[{z0(c.axis[0]):.2f},{z0(c.axis[1]):.2f},{z0(c.axis[2]):.2f}]"
        else:
          c.axisLabel
      let arc = fmt0(c.arcDeg)
      lines.add(&"    {c.kind} axis={axisDesc} r={z0(c.radius):.3f} d={z0(c.diameter):.3f} h={z0(c.height):.3f} center=[{z0(c.center[0]):.3f},{z0(c.center[1]):.3f},{z0(c.center[2]):.3f}] arc={arc}deg")

  lines.join("\n")

type
  CoplanarPatch = object
    faces: seq[int]
    normal: Vec3
    centroid: Vec3
    area: float
    bbox: Aabb

const AxisCos = 0.996 ## ~5 degrees

func orientLabel(n: Vec3): string =
  if n.z >= AxisCos: "+z"
  elif n.z <= -AxisCos: "-z"
  elif n.x >= AxisCos: "+x"
  elif n.x <= -AxisCos: "-x"
  elif n.y >= AxisCos: "+y"
  elif n.y <= -AxisCos: "-y"
  else: "oblique"

func canonicalAxis(a: Vec3): Vec3 =
  let u = a.normalized
  if u.lenSq < 0.5:
    return Vec3Z
  # Canonical sign: largest-magnitude component positive (tie-break Z > Y > X).
  let (ax, ay, az) = (abs(u.x), abs(u.y), abs(u.z))
  var sign = 1.0
  if az >= ay and az >= ax:
    sign = if u.z < 0.0: -1.0 else: 1.0
  elif ay >= ax:
    sign = if u.y < 0.0: -1.0 else: 1.0
  elif u.x < 0.0:
    sign = -1.0
  u * sign

func axisLabel(a: Vec3): string =
  if abs(a.z) >= AxisCos: "+z"
  elif abs(a.x) >= AxisCos: "+x"
  elif abs(a.y) >= AxisCos: "+y"
  else: "oblique"

## Solve 3x3 linear system `m * x = b` via partial pivoting.
func solve3x3(m0: array[3, array[3, float]], b0: array[3, float]): Option[array[3, float]] =
  var m = m0
  var b = b0
  for col in 0..<3:
    var pivot = col
    var best = abs(m[col][col])
    for r in (col + 1)..<3:
      let v = abs(m[r][col])
      if v > best:
        best = v
        pivot = r
    if best < 1e-14:
      return none(array[3, float])
    if pivot != col:
      swap(m[col], m[pivot])
      swap(b[col], b[pivot])
    let diag = m[col][col]
    let pivotRow = m[col]
    for r in (col + 1)..<3:
      let factor = m[r][col] / diag
      for k in col..<3:
        m[r][k] -= factor * pivotRow[k]
      b[r] -= factor * b[col]
  var x: array[3, float]
  for i in countdown(2, 0):
    var sum = b[i]
    for j in (i + 1)..<3:
      sum -= m[i][j] * x[j]
    x[i] = sum / m[i][i]
  for v in x:
    if not v.isFinite:
      return none(array[3, float])
  some(x)

## Numerically stable Kasa 2D algebraic circle fit returning `(cx, cy, radius)`.
func fitCircle2d(pts: seq[(float, float)]): Option[(float, float, float)] =
  if pts.len < 3:
    return none((float, float, float))
  let invN = 1.0 / float(pts.len)
  var mx = 0.0
  var my = 0.0
  for (x, y) in pts:
    mx += x
    my += y
  mx *= invN
  my *= invN

  var sxx = 0.0
  var sxy = 0.0
  var syy = 0.0
  var sx = 0.0
  var sy = 0.0
  var bx = 0.0
  var by = 0.0
  var b1 = 0.0
  let n = float(pts.len)

  for (px, py) in pts:
    let x = px - mx
    let y = py - my
    let z = x * x + y * y
    sxx += x * x
    sxy += x * y
    syy += y * y
    sx += x
    sy += y
    bx += x * z
    by += y * z
    b1 += z

  # [2*sxx 2*sxy sx; 2*sxy 2*syy sy; 2*sx 2*sy n] * [cx', cy', d'] = [bx, by, b1]
  let m = [
    [2.0 * sxx, 2.0 * sxy, sx],
    [2.0 * sxy, 2.0 * syy, sy],
    [2.0 * sx, 2.0 * sy, n],
  ]
  let sol = solve3x3(m, [bx, by, b1])
  if sol.isNone:
    return none((float, float, float))
  let cxRel = sol.get[0]
  let cyRel = sol.get[1]
  let dRel = sol.get[2]
  let r2 = cxRel * cxRel + cyRel * cyRel + dRel
  if not r2.isFinite or r2 <= 0.0:
    return none((float, float, float))
  some((cxRel + mx, cyRel + my, sqrt(r2)))

func buildFaceAdjacency(m: PolyMesh, faceValid: seq[bool]): seq[seq[int]] =
  var edgeFaces: Table[(int, int), seq[int]]
  for fi, f in m.faces:
    if not faceValid[fi]:
      continue
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u == v:
        continue
      let key = if u < v: (u, v) else: (v, u)
      edgeFaces.mgetOrPut(key, @[]).add(fi)
  var faceAdj = newSeq[seq[int]](m.faces.len)
  for faces in edgeFaces.values:
    for i in 0..<faces.len:
      for j in (i + 1)..<faces.len:
        let a = faces[i]
        let b = faces[j]
        if a != b:
          faceAdj[a].add(b)
          faceAdj[b].add(a)
  for nb in mitems(faceAdj):
    nb.sort()
    nb = nb.deduplicate(isSorted = true)
  faceAdj

func segmentCoplanarPatches(
    m: PolyMesh,
    faceN: seq[Vec3],
    faceA: seq[float],
    faceC: seq[Vec3],
    faceAdj: seq[seq[int]],
    diag: float,
): (seq[CoplanarPatch], seq[Option[int]]) =
  let nf = m.faces.len
  var patchOfFace = newSeq[Option[int]](nf)
  var patches: seq[CoplanarPatch] = @[]
  let coplanarCos = cos(toRadians(1.5))
  let planeTol = fmax(1e-4 * diag, 1e-6)

  for seed in 0..<nf:
    if patchOfFace[seed].isSome or faceA[seed] <= 1e-12 or faceN[seed].lenSq < 0.5:
      continue
    let pid = patches.len
    let n0 = faceN[seed]
    let c0 = faceC[seed]

    var queue: seq[int] = @[seed]
    patchOfFace[seed] = some(pid)

    var faces: seq[int] = @[]
    var areaSum = 0.0
    var nAcc = Vec3Zero
    var cAcc = Vec3Zero
    var bb = emptyAabb()

    var head = 0
    while head < queue.len:
      let fi = queue[head]
      inc head
      faces.add(fi)
      let a = faceA[fi]
      areaSum += a
      nAcc = nAcc + faceN[fi] * a
      cAcc = cAcc + faceC[fi] * a
      for vi in m.faces[fi].verts:
        bb.includePoint(m.verts[vi])

      for nb in faceAdj[fi]:
        if patchOfFace[nb].isSome or faceA[nb] <= 1e-12 or faceN[nb].lenSq < 0.5:
          continue
        if n0.dot(faceN[nb]) < coplanarCos:
          continue
        if abs((faceC[nb] - c0).dot(n0)) > planeTol:
          continue
        var vertsOnPlane = true
        for vi in m.faces[nb].verts:
          if abs((m.verts[vi] - c0).dot(n0)) > 2.5 * planeTol:
            vertsOnPlane = false
            break
        if not vertsOnPlane:
          continue
        patchOfFace[nb] = some(pid)
        queue.add(nb)

    let normal =
      if nAcc.lenSq > 1e-18: nAcc.normalized
      else: n0
    let centroid =
      if areaSum > 1e-18: cAcc / areaSum
      else: faceC[seed]
    patches.add(CoplanarPatch(
      faces: faces, normal: normal, centroid: centroid, area: areaSum, bbox: bb,
    ))

  (patches, patchOfFace)

type
  AnalyticCylGroup = object
    surf: AnalyticSurface
    sameSense: bool
    faces: seq[int]

func detectAnalyticCylinders(
    m: PolyMesh,
    patchOfFace: seq[Option[int]],
    faceValid: seq[bool],
    faceC: seq[Vec3],
    diag: float,
    claimed: var seq[bool],
): seq[CylindricalFeature] =
  if m.surfaces.len == 0:
    return @[]
  let mergeTol = fmax(1e-4 * diag, 1e-7)

  # Group faces by canonical oriented analytic cylinder (merges CSG-split
  # pieces of the same bore/boss).
  var groups: seq[AnalyticCylGroup] = @[]

  for fi, f in m.faces:
    if not faceValid[fi]:
      continue
    if f.surface.isNone:
      continue
    let sr = f.surface.get
    if int(sr.id) >= m.surfaces.len:
      continue
    let surf = m.surfaces[int(sr.id)]
    if surf.kind != skCylinder or not surf.isValid:
      continue
    var found = -1
    for gi, g in groups:
      if g.surf.sameOrientedQuadric(g.sameSense, surf, sr.sameSense, mergeTol):
        found = gi
        break
    if found >= 0:
      groups[found].faces.add(fi)
    else:
      groups.add(AnalyticCylGroup(surf: surf, sameSense: sr.sameSense, faces: @[fi]))

  var feats: seq[CylindricalFeature] = @[]
  for g in groups:
    if g.surf.kind != skCylinder:
      continue
    let origin = g.surf.cylOrigin
    let rawAxis = g.surf.cylAxis
    let radius = g.surf.cylRadius
    if not radius.isFinite or radius <= 1e-5 * diag or radius > 100.0 * diag:
      continue
    let axis = canonicalAxis(rawAxis)
    let refV = if abs(axis.z) < 0.9: Vec3Z else: Vec3X
    let u = refV.cross(axis).normalized
    let v = axis.cross(u)

    var vertIds: seq[int] = @[]
    for fi in g.faces:
      vertIds.add(m.faces[fi].verts)
    vertIds.sort()
    vertIds = vertIds.deduplicate(isSorted = true)
    if vertIds.len < 6:
      continue

    # Verify vertices still conform to the analytic cylinder (guards against
    # deformed meshes).
    let maxTol = fmax(0.04 * radius, 1e-4 * diag)
    var tMin = Inf
    var tMax = NegInf
    var validGeom = true
    for vi in vertIds:
      let p = m.verts[vi]
      let d = p - origin
      let t = p.dot(axis)
      let radial = (d - axis * d.dot(axis)).len
      if abs(radial - radius) > maxTol:
        validGeom = false
        break
      tMin = fmin(tMin, t)
      tMax = fmax(tMax, t)
    let height = tMax - tMin
    if not validGeom or not height.isFinite or height <= 1e-5 * diag:
      continue

    # Compute angular sweep around the exact cylinder axis from face centroids.
    var angles: seq[float] = @[]
    for fi in g.faces:
      let d = faceC[fi] - origin
      angles.add(arctan2(d.dot(v), d.dot(u)))
    angles.sort(proc(a, b: float): int = totalCmp(a, b))
    var gaps: seq[float] = @[]
    for i in 0..<angles.len:
      let gap =
        if i + 1 < angles.len: angles[i + 1] - angles[i]
        else: TAU + angles[0] - angles[i]
      gaps.add(fmax(gap, 0.0))
    gaps.sort(proc(a, b: float): int = totalCmp(a, b))
    let maxGap = if gaps.len > 0: gaps[^1] else: TAU
    let medGap = gaps[gaps.len div 2]
    let isFullRing = maxGap <= toRadians(52.0) and maxGap <= fmax(1.6 * medGap, 1e-6)
    let arcDeg =
      if isFullRing: 360.0
      else: clamp(360.0 - radToDeg(maxGap) + radToDeg(medGap), 0.0, 360.0)
    if arcDeg < 175.0:
      continue

    let tMid = 0.5 * (tMin + tMax)
    let center3d = origin + axis * (tMid - origin.dot(axis))
    let kind = if g.sameSense: "boss" else: "bore"

    for fi in g.faces:
      if patchOfFace[fi].isSome:
        claimed[patchOfFace[fi].get] = true
    feats.add(CylindricalFeature(
      kind: kind,
      axisLabel: axisLabel(axis),
      axis: toArray(axis),
      center: toArray(center3d),
      radius: radius,
      diameter: 2.0 * radius,
      height: height,
      arcDeg: arcDeg,
      faceCount: g.faces.len,
    ))
  feats

func detectCylinders(
    m: PolyMesh,
    patches: seq[CoplanarPatch],
    patchOfFace: seq[Option[int]],
    faceAdj: seq[seq[int]],
    faceValid: seq[bool],
    faceC: seq[Vec3],
    diag: float,
): (seq[CylindricalFeature], seq[bool]) =
  let np = patches.len
  var patchAdj = newSeq[seq[int]](np)
  for fi, nbs in faceAdj:
    if patchOfFace[fi].isNone:
      continue
    let pa = patchOfFace[fi].get
    for nb in nbs:
      if patchOfFace[nb].isNone:
        continue
      let pb = patchOfFace[nb].get
      if pa != pb:
        patchAdj[pa].add(pb)
  for nbs in mitems(patchAdj):
    nbs.sort()
    nbs = nbs.deduplicate(isSorted = true)

  let minCos = cos(toRadians(50.0))
  let maxCos = cos(toRadians(1.5))
  var claimed = newSeq[bool](np)
  var cylinders = detectAnalyticCylinders(m, patchOfFace, faceValid, faceC, diag, claimed)

  for p0 in 0..<np:
    if claimed[p0]:
      continue
    # Find a smooth curved neighbor to establish a candidate cylinder axis.
    var seedAxis: Option[Vec3] = none(Vec3)
    for q0 in patchAdj[p0]:
      if claimed[q0]:
        continue
      let d = patches[p0].normal.dot(patches[q0].normal)
      if d >= minCos and d <= maxCos:
        let cross = patches[p0].normal.cross(patches[q0].normal)
        if cross.lenSq > 1e-10:
          seedAxis = some(canonicalAxis(cross))
          break
    if seedAxis.isNone:
      continue
    let initAxis = seedAxis.get

    # Grow connected patch cluster whose normals stay perpendicular to
    # `initAxis` and transition smoothly across shared edges.
    var clusterSet: HashSet[int]
    var cluster: seq[int] = @[]
    var queue: seq[int] = @[p0]
    clusterSet.incl(p0)

    var head = 0
    while head < queue.len:
      let cur = queue[head]
      inc head
      cluster.add(cur)
      for nb in patchAdj[cur]:
        if claimed[nb] or clusterSet.contains(nb):
          continue
        if abs(patches[nb].normal.dot(initAxis)) > 0.05:
          continue
        let d = patches[cur].normal.dot(patches[nb].normal)
        if d >= minCos:
          clusterSet.incl(nb)
          queue.add(nb)

    if cluster.len < 5:
      continue

    # Refine cylinder axis from all smooth internal pairs in the cluster.
    var axisAcc = Vec3Zero
    for a in cluster:
      for b in patchAdj[a]:
        if b > a and clusterSet.contains(b):
          let cross = patches[a].normal.cross(patches[b].normal)
          if cross.lenSq > 1e-10:
            let aligned = if cross.dot(initAxis) < 0.0: -cross else: cross
            axisAcc = axisAcc + aligned
    let axis =
      if axisAcc.lenSq > 1e-12: canonicalAxis(axisAcc)
      else: initAxis

    # Re-verify all patches remain perpendicular to the refined axis.
    var anyTilted = false
    for p in cluster:
      if abs(patches[p].normal.dot(axis)) > 0.06:
        anyTilted = true
        break
    if anyTilted:
      continue

    # Orthonormal 2D basis (u, v) perpendicular to axis.
    let refV = if abs(axis.z) < 0.9: Vec3Z else: Vec3X
    let u = refV.cross(axis).normalized
    let v = axis.cross(u)

    # Gather unique vertices in cluster and project to (x, y, t).
    var vertIds: seq[int] = @[]
    var faceCount = 0
    for pid in cluster:
      faceCount += patches[pid].faces.len
      for fi in patches[pid].faces:
        vertIds.add(m.faces[fi].verts)
    vertIds.sort()
    vertIds = vertIds.deduplicate(isSorted = true)
    if vertIds.len < 6:
      continue

    var pts2d: seq[(float, float)] = @[]
    var tMin = Inf
    var tMax = NegInf
    for vi in vertIds:
      let p = m.verts[vi]
      pts2d.add((p.dot(u), p.dot(v)))
      let t = p.dot(axis)
      tMin = fmin(tMin, t)
      tMax = fmax(tMax, t)
    let height = tMax - tMin
    if not height.isFinite or height <= 1e-5 * diag:
      continue

    let fit = fitCircle2d(pts2d)
    if fit.isNone:
      continue
    let (cx, cy, radius) = fit.get
    if not radius.isFinite or radius <= 1e-5 * diag or radius > 100.0 * diag:
      continue

    # Radial fit verification against all cluster vertices.
    let maxTol = fmax(0.04 * radius, 1e-4 * diag)
    let rmsTol = fmax(0.02 * radius, 5e-5 * diag)
    var sumSq = 0.0
    var maxErr = 0.0
    for (x, y) in pts2d:
      let err = abs(hypot(x - cx, y - cy) - radius)
      maxErr = fmax(maxErr, err)
      sumSq += err * err
    let rms = sqrt(sumSq / float(pts2d.len))
    if maxErr > maxTol or rms > rmsTol:
      continue

    # Compute angular sweep around fitted circle center.
    var angles: seq[float] = @[]
    for pid in cluster:
      let c = patches[pid].centroid
      angles.add(arctan2(c.dot(v) - cy, c.dot(u) - cx))
    angles.sort(proc(a, b: float): int = totalCmp(a, b))
    var gaps: seq[float] = @[]
    for i in 0..<angles.len:
      let gap =
        if i + 1 < angles.len: angles[i + 1] - angles[i]
        else: TAU + angles[0] - angles[i]
      gaps.add(fmax(gap, 0.0))
    gaps.sort(proc(a, b: float): int = totalCmp(a, b))
    let maxGap = if gaps.len > 0: gaps[^1] else: TAU
    let medGap = gaps[gaps.len div 2]
    let isFullRing = maxGap <= toRadians(52.0) and maxGap <= fmax(1.6 * medGap, 1e-6)
    let arcDeg =
      if isFullRing: 360.0
      else: clamp(360.0 - radToDeg(maxGap) + radToDeg(medGap), 0.0, 360.0)
    if arcDeg < 175.0:
      continue

    # Guard against equatorial bands on spheres and curved-axis tube slices on tori.
    let smoothTiltCos = cos(toRadians(25.0))
    var smoothTiltedNeighbors = 0
    var posAxialBend = 0
    var negAxialBend = 0
    for pid in cluster:
      var hasTilted = false
      for nb in patchAdj[pid]:
        if clusterSet.contains(nb):
          continue
        let nAx = patches[nb].normal.dot(axis)
        if abs(nAx) > 0.06 and patches[pid].normal.dot(patches[nb].normal) >= smoothTiltCos:
          hasTilted = true
          let dt = (patches[nb].centroid - patches[pid].centroid).dot(axis)
          let bend = nAx * (if dt >= 0.0: 1.0 else: -1.0)
          if bend > 0.06:
            inc posAxialBend
          elif bend < -0.06:
            inc negAxialBend
      if hasTilted:
        inc smoothTiltedNeighbors
    # Mixed +/- axial curvature across the ring boundary indicates a curved
    # tube/torus; short bands with mostly smooth tilted neighbors indicate a
    # sphere equator strip.
    if (posAxialBend >= 2 and negAxialBend >= 2) or
        (smoothTiltedNeighbors * 2 >= cluster.len and height < 0.35 * radius):
      continue

    # Classify internal bore vs. external boss from radial normal sign.
    var radialSign = 0.0
    for pid in cluster:
      let p = patches[pid].centroid
      let dx = p.dot(u) - cx
      let dy = p.dot(v) - cy
      let nx = patches[pid].normal.dot(u)
      let ny = patches[pid].normal.dot(v)
      radialSign += patches[pid].area * (dx * nx + dy * ny)
    let kind = if radialSign < 0.0: "bore" else: "boss"

    let tMid = 0.5 * (tMin + tMax)
    let center3d = u * cx + v * cy + axis * tMid

    for pid in cluster:
      claimed[pid] = true
    cylinders.add(CylindricalFeature(
      kind: kind,
      axisLabel: axisLabel(axis),
      axis: toArray(axis),
      center: toArray(center3d),
      radius: radius,
      diameter: 2.0 * radius,
      height: height,
      arcDeg: arcDeg,
      faceCount: faceCount,
    ))

  # Absorb boolean-split sliver patches lying directly on a detected cylinder
  # so stray narrow triangles along a bore/boss seam never leak into `planes`.
  if cylinders.len > 0:
    for pid in 0..<np:
      if claimed[pid]:
        continue
      let p = patches[pid]
      for ci in 0..<cylinders.len:
        let axis = fromArray(cylinders[ci].axis)
        if abs(p.normal.dot(axis)) > 0.06:
          continue
        let center = fromArray(cylinders[ci].center)
        let halfH = 0.5 * cylinders[ci].height + fmax(1e-3 * diag, 1e-5)
        let rTol = fmax(0.04 * cylinders[ci].radius, 1e-4 * diag)
        var onCyl = true
        for fi in p.faces:
          for vi in m.faces[fi].verts:
            let d = m.verts[vi] - center
            let t = d.dot(axis)
            let radial = (d - axis * t).len
            if not (abs(t) <= halfH and abs(radial - cylinders[ci].radius) <= rTol):
              onCyl = false
              break
          if not onCyl:
            break
        if not onCyl:
          continue
        let dC = p.centroid - center
        let radialVec = dC - axis * dC.dot(axis)
        let sign = radialVec.dot(p.normal)
        let matchesKind =
          (cylinders[ci].kind == "bore" and sign < 0.0) or
          (cylinders[ci].kind == "boss" and sign > 0.0)
        if matchesKind:
          claimed[pid] = true
          cylinders[ci].faceCount += p.faces.len
          break

  # Deterministic sort: bores before bosses, then descending radius, then coordinates.
  cylinders.sort(proc(a, b: CylindricalFeature): int =
    let ka = if a.kind == "bore": 0 else: 1
    let kb = if b.kind == "bore": 0 else: 1
    result = cmp(ka, kb)
    if result == 0:
      result = totalCmp(b.radius, a.radius)
      if result == 0:
        result = totalCmp(a.center[0], b.center[0])
        if result == 0:
          result = totalCmp(a.center[1], b.center[1])
          if result == 0:
            result = totalCmp(a.center[2], b.center[2])
  )
  cylinders.setLen(min(cylinders.len, 32))

  (cylinders, claimed)

func faceSurfacePoint(m: PolyMesh, fi: int, centroid: Vec3, tolerance: float): Vec3 =
  var largest: Option[Vec3] = none(Vec3)
  var largestAreaSq = 0.0
  for tri in m.triangulateFace(fi):
    let a = m.verts[tri[0]]
    let b = m.verts[tri[1]]
    let c = m.verts[tri[2]]
    let areaSq = (b - a).cross(c - a).lenSq
    if not areaSq.isFinite or areaSq <= 0.0:
      continue
    let closest = closestPtOnTri(centroid, a, b, c)
    if (centroid - closest).lenSq <= tolerance * tolerance:
      return centroid
    if areaSq > largestAreaSq:
      largestAreaSq = areaSq
      largest = some((a + b + c) / 3.0)
  if largest.isSome: largest.get else: centroid

func detectSymmetry(
    m: PolyMesh,
    faceValid: seq[bool],
    faceA: seq[float],
    faceC: seq[Vec3],
    bb: Aabb,
    diag: float,
): array[3, bool] =
  if m.verts.len == 0 or not bb.isValid:
    return [false, false, false]
  let center = bb.center
  let tol = fmax(1e-3 * diag, 1e-5)
  let tol2 = tol * tol
  let invCell = 1.0 / tol

  let cellOf = proc(p: Vec3): (int64, int64, int64) =
    let rel = p - center
    (
      int64(floor(rel.x * invCell)),
      int64(floor(rel.y * invCell)),
      int64(floor(rel.z * invCell)),
    )

  var grid: Table[(int64, int64, int64), seq[int]]
  for vi, v in m.verts:
    if v.isFinite:
      grid.mgetOrPut(cellOf(v), @[]).add(vi)

  var trisCache: Option[seq[(array[3, Vec3], Aabb)]] = none(seq[(array[3, Vec3], Aabb)])
  let pointOnSurface = proc(p: Vec3, cache: var Option[seq[(array[3, Vec3], Aabb)]]): bool =
    if cache.isNone:
      var triList: seq[(array[3, Vec3], Aabb)] = @[]
      for fi, ok in faceValid:
        if not ok:
          continue
        for tri in m.triangulateFace(fi):
          let va = m.verts[tri[0]]
          let vb = m.verts[tri[1]]
          let vc = m.verts[tri[2]]
          triList.add(([va, vb, vc], Aabb(min: va.min(vb).min(vc), max: va.max(vb).max(vc))))
      cache = some(triList)
    let tris = cache.get
    for (tri, tbb) in tris:
      if p.x < tbb.min.x - tol or p.x > tbb.max.x + tol or
          p.y < tbb.min.y - tol or p.y > tbb.max.y + tol or
          p.z < tbb.min.z - tol or p.z > tbb.max.z + tol:
        continue
      let q = closestPtOnTri(p, tri[0], tri[1], tri[2])
      if (p - q).lenSq <= tol2:
        return true
    false

  let vStride = max(m.verts.len div 2048, 1)
  let fStride = max(m.faces.len div 1024, 1)
  let checkAxis = proc(axis: int): bool =
    let mirror = proc(v: Vec3): Vec3 =
      case axis
      of 0: vec3(2.0 * center.x - v.x, v.y, v.z)
      of 1: vec3(v.x, 2.0 * center.y - v.y, v.z)
      else: vec3(v.x, v.y, 2.0 * center.z - v.z)

    # 1. Vertex check (spatial hash with surface-distance fallback for
    # asymmetric tessellation).
    var checked = 0
    var misses = 0
    let maxMisses = max((m.verts.len div vStride) div 100, 2)
    for vi in countup(0, m.verts.len - 1, vStride):
      let v = m.verts[vi]
      if not v.isFinite:
        continue
      let mirrored = mirror(v)
      inc checked
      let (cx, cy, cz) = cellOf(mirrored)
      var found = false
      block search:
        for dx in -1..1:
          for dy in -1..1:
            for dz in -1..1:
              if grid.hasKey((cx + int64(dx), cy + int64(dy), cz + int64(dz))):
                for ovi in grid[(cx + int64(dx), cy + int64(dy), cz + int64(dz))]:
                  if (m.verts[ovi] - mirrored).lenSq <= tol2:
                    found = true
                    break search
      if not found and not pointOnSurface(mirrored, trisCache):
        inc misses
        if misses > maxMisses:
          return false
    if checked == 0 or float(checked - misses) / float(checked) < 0.99:
      return false

    # 2. Face-centroid surface check: catches asymmetric through-holes whose
    # vertices all sit on symmetric cap planes while wall centroids do not.
    var fChecked = 0
    var fMisses = 0
    let maxFMisses = max((m.faces.len div fStride) div 100, 1)
    for fi in countup(0, m.faces.len - 1, fStride):
      if not faceValid[fi] or faceA[fi] <= 1e-10:
        continue
      let c = faceC[fi]
      if not c.isFinite:
        continue
      inc fChecked
      if not pointOnSurface(mirror(c), trisCache):
        inc fMisses
        if fMisses > maxFMisses:
          return false
    fChecked == 0 or float(fChecked - fMisses) / float(fChecked) >= 0.99

  [checkAxis(0), checkAxis(1), checkAxis(2)]

# ---------------------------------------------------------------------------
# Wall thickness
# ---------------------------------------------------------------------------

type
  RayTri = object
    v0: Vec3
    e1: Vec3
    e2: Vec3
    normal: Vec3
    aabb: Aabb

func rayHitsAabb(orig, dir: Vec3, aabb: Aabb, tMaxIn: float): bool =
  var tmin = 0.0
  var tmax = tMaxIn
  let axes = [
    (orig.x, dir.x, aabb.min.x, aabb.max.x),
    (orig.y, dir.y, aabb.min.y, aabb.max.y),
    (orig.z, dir.z, aabb.min.z, aabb.max.z),
  ]
  for (o, d, bmin, bmax) in axes:
    if abs(d) < 1e-15:
      if o < bmin or o > bmax:
        return false
    else:
      let inv = 1.0 / d
      var t1 = (bmin - o) * inv
      var t2 = (bmax - o) * inv
      if t1 > t2:
        swap(t1, t2)
      tmin = fmax(tmin, t1)
      tmax = fmin(tmax, t2)
      if tmin > tmax:
        return false
  true

func rayTriHit(orig, dir: Vec3, tri: RayTri, tMin, tMax: float): Option[float] =
  let pvec = dir.cross(tri.e2)
  let det = tri.e1.dot(pvec)
  if abs(det) < 1e-12:
    return none(float)
  let invDet = 1.0 / det
  let tvec = orig - tri.v0
  let u = tvec.dot(pvec) * invDet
  if not (u >= 0.0 and u <= 1.0):
    return none(float)
  let qvec = tvec.cross(tri.e1)
  let v = dir.dot(qvec) * invDet
  if v < 0.0 or u + v > 1.0:
    return none(float)
  let t = tri.e2.dot(qvec) * invDet
  if t > tMin and t < tMax:
    some(t)
  else:
    none(float)

func estimateWallThickness(
    m: PolyMesh,
    faceValid: seq[bool],
    faceN: seq[Vec3],
    faceA: seq[float],
    faceC: seq[Vec3],
    totalArea: float,
    diag: float,
): Option[WallThicknessReport] =
  var tris: seq[RayTri] = @[]
  for fi, valid in faceValid:
    if not valid:
      continue
    for tri in m.triangulateFace(fi):
      let a = tri[0]
      let b = tri[1]
      let c = tri[2]
      if a >= m.verts.len or b >= m.verts.len or c >= m.verts.len:
        continue
      let v0 = m.verts[a]
      let v1 = m.verts[b]
      let v2 = m.verts[c]
      if not v0.isFinite or not v1.isFinite or not v2.isFinite:
        continue
      let e1 = v1 - v0
      let e2 = v2 - v0
      let n = e1.cross(e2).normalized
      if n.lenSq < 0.5:
        continue
      tris.add(RayTri(
        v0: v0, e1: e1, e2: e2, normal: n,
        aabb: Aabb(min: v0.min(v1).min(v2), max: v0.max(v1).max(v2)),
      ))
  if tris.len == 0:
    return none(WallThicknessReport)

  # Deterministically pick top large faces + evenly strided faces so both
  # major walls and thinner ribs/flanges are sampled.
  let areaFloor = fmax(totalArea * 1e-7, 1e-12)
  var validFaces: seq[int] = @[]
  for fi in 0..<m.faces.len:
    if faceA[fi] >= areaFloor and faceN[fi].lenSq > 0.5:
      validFaces.add(fi)
  if validFaces.len == 0:
    for fi in 0..<m.faces.len:
      if faceA[fi] > 0.0 and faceN[fi].lenSq > 0.5:
        validFaces.add(fi)
  if validFaces.len == 0:
    return none(WallThicknessReport)
  validFaces.sort(proc(a, b: int): int =
    result = totalCmp(faceA[b], faceA[a])
    if result == 0:
      result = cmp(a, b)
  )

  let maxRays = if tris.len > 20_000: 64 else: 128
  var sampleFaces: seq[int] = @[]
  if validFaces.len <= maxRays:
    sampleFaces = validFaces
  else:
    let topK = min(maxRays div 3, validFaces.len)
    for i in 0..<topK:
      sampleFaces.add(validFaces[i])
    let need = maxRays - topK
    let stride = max((validFaces.len - topK) div need, 1)
    var i = topK
    while i < validFaces.len and sampleFaces.len < maxRays:
      sampleFaces.add(validFaces[i])
      i += stride

  let eps = fmax(1e-5 * diag, 1e-7)
  var distances: seq[float] = @[]

  for fi in sampleFaces:
    let fn0 = faceN[fi]
    let dir = -fn0
    let orig = faceC[fi] + dir * eps

    var bestT = Inf
    var bestDot = 0.0
    for tri in tris:
      if not rayHitsAabb(orig, dir, tri.aabb, bestT):
        continue
      let hit = rayTriHit(orig, dir, tri, eps, bestT)
      if hit.isSome:
        bestT = hit.get
        bestDot = tri.normal.dot(fn0)
    if bestT.isFinite and bestDot < -0.5:
      distances.add(bestT + eps)

  if distances.len == 0:
    return none(WallThicknessReport)
  distances.sort(proc(a, b: float): int = totalCmp(a, b))
  let quantile = proc(q: float): float =
    let n = distances.len
    if n == 1:
      return distances[0]
    let pos = clamp(q, 0.0, 1.0) * float(n - 1)
    let lo = min(int(floor(pos)), n - 1)
    let hi = min(int(ceil(pos)), n - 1)
    let t = pos - float(lo)
    distances[lo] + (distances[hi] - distances[lo]) * t
  some(WallThicknessReport(
    min: distances[0],
    p01: quantile(0.01),
    median: quantile(0.50),
    samples: distances.len,
  ))

func exactAnalyticPlane(m: PolyMesh, patch: CoplanarPatch, diag: float): Option[(Vec3, float)] =
  if m.surfaces.len == 0 or patch.faces.len == 0:
    return none((Vec3, float))
  if m.faces[patch.faces[0]].surface.isNone:
    return none((Vec3, float))
  let firstSr = m.faces[patch.faces[0]].surface.get
  if int(firstSr.id) >= m.surfaces.len:
    return none((Vec3, float))
  let firstSurf = m.surfaces[int(firstSr.id)]
  if firstSurf.kind != skPlane:
    return none((Vec3, float))
  let origin = firstSurf.planeOrigin
  let tol = fmax(1e-4 * diag, 1e-7)
  let n = firstSurf.orientedNormal(origin, firstSr.sameSense)
  if n.dot(patch.normal) < 0.999:
    return none((Vec3, float))
  for fi in patch.faces:
    if m.faces[fi].surface.isNone:
      return none((Vec3, float))
    let sr = m.faces[fi].surface.get
    if int(sr.id) >= m.surfaces.len:
      return none((Vec3, float))
    let s = m.surfaces[int(sr.id)]
    if not firstSurf.sameOrientedPlane(firstSr.sameSense, s, sr.sameSense, tol):
      return none((Vec3, float))
    for vi in m.faces[fi].verts:
      if abs((m.verts[vi] - origin).dot(n)) > tol:
        return none((Vec3, float))
  some((n, n.dot(origin)))

func emptyFeatures(): MeshFeatures =
  MeshFeatures(
    bboxMin: [0.0, 0.0, 0.0],
    bboxMax: [0.0, 0.0, 0.0],
    size: [0.0, 0.0, 0.0],
    center: [0.0, 0.0, 0.0],
    surfaceArea: 0.0,
    symmetry: [false, false, false],
    wallThickness: none(WallThicknessReport),
    planes: @[],
    cylinders: @[],
  )

## Compile compact, deterministic geometric facts from `m`.
func extractFeatures*(m: PolyMesh): MeshFeatures =
  if m.verts.len == 0 or m.faces.len == 0:
    return emptyFeatures()

  let nv = m.verts.len
  let nf = m.faces.len
  var faceValid = newSeq[bool](nf)
  for fi, f in m.faces:
    var ok = f.verts.len >= 3
    if ok:
      for vi in f.verts:
        if vi >= nv or not m.verts[vi].isFinite:
          ok = false
          break
    faceValid[fi] = ok

  var bb = emptyAabb()
  for fi, f in m.faces:
    if not faceValid[fi]:
      continue
    for vi in f.verts:
      bb.includePoint(m.verts[vi])
  if not bb.isValid or not bb.min.isFinite or not bb.max.isFinite:
    return emptyFeatures()

  let size = bb.size
  let diag = size.len
  if not diag.isFinite or diag <= 1e-12:
    return emptyFeatures()

  var faceN = newSeq[Vec3](nf)
  var faceA = newSeq[float](nf)
  var faceC = newSeq[Vec3](nf)
  for fi in 0..<nf:
    if faceValid[fi]:
      faceN[fi] = m.faceNormal(fi)
      faceA[fi] = m.faceArea(fi)
      faceC[fi] = m.faceCentroid(fi)
    else:
      faceN[fi] = Vec3Zero
      faceA[fi] = 0.0
      faceC[fi] = Vec3Zero
  var totalArea = 0.0
  for a in faceA:
    if a.isFinite:
      totalArea += a

  let faceAdj = buildFaceAdjacency(m, faceValid)
  let (patches, patchOfFace) =
    segmentCoplanarPatches(m, faceN, faceA, faceC, faceAdj, diag)
  let (cylinders, claimedByCyl) =
    detectCylinders(m, patches, patchOfFace, faceAdj, faceValid, faceC, diag)

  let areaFloor = fmax(totalArea * 1e-5, 1e-10)
  var planes: seq[PlanarRegion] = @[]
  for pid, p in patches:
    if not claimedByCyl[pid] and p.area >= areaFloor:
      let psize = p.bbox.size
      # Prefer exact analytic plane normal & offset when all faces share one
      # validated Plane.
      let exact = exactAnalyticPlane(m, p, diag)
      let (normal, offset) =
        if exact.isSome: exact.get
        else: (p.normal, p.normal.dot(p.centroid))
      planes.add(PlanarRegion(
        orientation: orientLabel(normal),
        normal: toArray(normal),
        offset: offset,
        area: p.area,
        centroid: toArray(p.centroid),
        bboxMin: toArray(p.bbox.min),
        bboxMax: toArray(p.bbox.max),
        span: toArray(psize),
        faceCount: p.faces.len,
      ))
  planes.sort(proc(a, b: PlanarRegion): int =
    result = totalCmp(b.area, a.area)
    if result == 0:
      result = cmp(a.orientation, b.orientation)
      if result == 0:
        result = totalCmp(a.offset, b.offset)
  )
  planes.setLen(min(planes.len, 16))

  var surfaceC = newSeq[Vec3](nf)
  for fi in 0..<nf:
    if faceValid[fi] and m.faces[fi].verts.len > 3:
      surfaceC[fi] = faceSurfacePoint(m, fi, faceC[fi], fmax(diag * 1e-9, 1e-12))
    else:
      surfaceC[fi] = faceC[fi]
  let symmetry = detectSymmetry(m, faceValid, faceA, surfaceC, bb, diag)
  let wallThickness =
    estimateWallThickness(m, faceValid, faceN, faceA, surfaceC, totalArea, diag)

  MeshFeatures(
    bboxMin: toArray(bb.min),
    bboxMax: toArray(bb.max),
    size: toArray(size),
    center: toArray(bb.center),
    surfaceArea: totalArea,
    symmetry: symmetry,
    wallThickness: wallThickness,
    planes: planes,
    cylinders: cylinders,
  )
