## Pure-Nim print orientation solver using canonical axes, spherical-
## quantized planar face clusters, 3D incremental convex hull facets, and
## fast DFM scoring.
##
## Port of `drawingbadger-print/src/orient.rs`.

import std/[algorithm, json, math, options, tables]

import ../core/[mesh, vecmath]
import ./[dfm, errors, profiles]

type
  OrientCandidate* = object
    index*: int
    source*: string
    downDirection*: array[3, float]
    zYawDeg*: float
    rotationDeg*: array[3, float]
    rotationMatrix*: array[3, array[3, float]]
    score*: float
    printableFast*: bool
    buildVolumeOk*: bool
    bedAdhesionOk*: bool
    criticalCount*: int
    warningCount*: int
    floatingIslandCount*: int
    unsupportedCeilingCount*: int
    overhangAreaMm2*: float
    supportVolumeProxyMm3*: float
    bedContactAreaMm2*: float
    heightToWidthRatio*: float
    zHeightMm*: float
    amsSwapCount*: int
    purgeMassG*: float

  OrientResult* = object
    mesh*: PolyMesh
    report*: DfmReport
    best*: OrientCandidate
    rotatedFromInput*: bool
    candidatesEvaluated*: int
    candidates*: seq[OrientCandidate]

  HullFace = object
    verts: array[3, int]
    normal: Vec3
    area: float

proc validateMesh(mesh: PolyMesh) {.raises: [InvalidMeshError].} =
  if mesh.verts.len == 0 or mesh.faces.len == 0:
    invalidMesh("cannot auto-orient empty mesh")
  for v in mesh.verts:
    if not v.isFinite:
      invalidMesh("mesh contains non-finite vertex coordinates")
  for f in mesh.faces:
    for vi in f.verts:
      if vi >= mesh.verts.len:
        invalidMesh("mesh contains out-of-bounds vertex index")

type Mat3 = array[3, array[3, float]]

const identityMat3: Mat3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0],
  [0.0, 0.0, 1.0]]

func rotationAlignToNegZ(downDir: Vec3): Mat3 =
  let u = downDir.normalized
  if u.lenSq < 0.5 or not u.isFinite:
    return identityMat3
  let t = vec3(0.0, 0.0, -1.0)
  let c = clamp(u.dot(t), -1.0, 1.0)
  if c > 1.0 - 1e-12:
    return identityMat3
  if c < -1.0 + 1e-12:
    return [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
  let v = u.cross(t)
  let k = (1.0 - c) / v.lenSq
  let rotCol = proc(e: Vec3): Vec3 =
    let ve = v.cross(e)
    e + ve + v.cross(ve) * k
  let cx = rotCol(Vec3X)
  let cy = rotCol(Vec3Y)
  let cz = rotCol(Vec3Z)
  [[cx.x, cy.x, cz.x], [cx.y, cy.y, cz.y], [cx.z, cy.z, cz.z]]

func rotateMatZDeg(r: Mat3, yawDeg: float): Mat3 =
  if abs(yawDeg) <= 1e-12:
    return r
  let rad = toRadians(yawDeg)
  let col = proc(j: int): Vec3 =
    rotateZ(vec3(r[0][j], r[1][j], r[2][j]), rad)
  let c0 = col(0)
  let c1 = col(1)
  let c2 = col(2)
  [[c0.x, c1.x, c2.x], [c0.y, c1.y, c2.y], [c0.z, c1.z, c2.z]]

func cleanNegZero(v: float): float =
  if abs(v) < 1e-9: 0.0 else: v

func matrixToEulerXyzDeg(r: Mat3): array[3, float] =
  let beta = arcsin(clamp(-r[2][0], -1.0, 1.0))
  let cosB = cos(beta)
  var alpha = 0.0
  var gamma = 0.0
  if abs(cosB) > 1e-8:
    alpha = arctan2(r[2][1], r[2][2])
    gamma = arctan2(r[1][0], r[0][0])
  else:
    if r[2][0] < 0.0:
      alpha = arctan2(r[0][1], r[1][1])
    else:
      alpha = arctan2(-r[0][1], r[1][1])
    gamma = 0.0
  [cleanNegZero(alpha * 180.0 / PI), cleanNegZero(beta * 180.0 / PI),
    cleanNegZero(gamma * 180.0 / PI)]

func applyMat3(r: Mat3, v: Vec3): Vec3 =
  vec3(r[0][0] * v.x + r[0][1] * v.y + r[0][2] * v.z,
    r[1][0] * v.x + r[1][1] * v.y + r[1][2] * v.z,
    r[2][0] * v.x + r[2][1] * v.y + r[2][2] * v.z)

proc transformAndAlignMesh(
    mesh: PolyMesh, rot: Mat3, origBb: Aabb,
    printer: PrinterProfile, options: DfmOptions,
): PolyMesh =
  result = mesh
  for v in mitems(result.verts):
    v = applyMat3(rot, v)
  let bb = result.aabb
  let dz = -bb.min.z
  let rotCenter = bb.center
  let (dx, dy) =
    if options.plateCenterXy:
      (printer.usableOriginOffsetMm[0] +
        0.5 * printer.buildVolumeMm[0] - rotCenter.x,
       printer.usableOriginOffsetMm[1] +
        0.5 * printer.buildVolumeMm[1] - rotCenter.y)
    else:
      let oc = origBb.center
      var mdx = oc.x - rotCenter.x
      var mdy = oc.y - rotCenter.y
      if origBb.min.x >= 0.0 and bb.min.x + mdx < 0.0:
        mdx = -bb.min.x
      if origBb.min.y >= 0.0 and bb.min.y + mdy < 0.0:
        mdy = -bb.min.y
      (mdx, mdy)
  result.translate(vec3(dx, dy, dz))

func cross2d(o: (float, float), a: (float, float),
    b: (float, float)): float =
  (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

func normDeg360(deg: float): float =
  let r = deg - floor(deg / 360.0) * 360.0
  if abs(360.0 - r) < 1e-9 or abs(r) < 1e-9: 0.0 else: r

func angleDiffMod360(a: float, b: float): float =
  var d = abs(a - b)
  d = d - floor(d / 360.0) * 360.0
  fmin(d, 360.0 - d)

proc mbrXyYawDeg(mesh: PolyMesh): Option[float] =
  type Pt2 = (float, float)
  var pts: seq[Pt2] = @[]
  for v in mesh.verts:
    if v.isFinite:
      pts.add((v.x, v.y))
  if pts.len < 2:
    return none(float)
  var minX = Inf
  var maxX = NegInf
  var minY = Inf
  var maxY = NegInf
  for p in pts:
    minX = fmin(minX, p[0])
    maxX = fmax(maxX, p[0])
    minY = fmin(minY, p[1])
    maxY = fmax(maxY, p[1])
  let diag = sqrt((maxX - minX) * (maxX - minX) +
    (maxY - minY) * (maxY - minY))
  if not diag.isFinite or diag <= 1e-12:
    return none(float)
  pts.sort(proc(a, b: Pt2): int =
    result = totalCmp(a[0], b[0])
    if result == 0:
      result = totalCmp(a[1], b[1]))
  let dedupTol = 1e-8 * fmax(diag, 1.0)
  let dedupTolSq = dedupTol * dedupTol
  var uniq: seq[Pt2] = @[]
  for p in pts:
    var dup = false
    for qi in countdown(uniq.len - 1, 0):
      let q = uniq[qi]
      if p[0] - q[0] > dedupTol:
        break
      let dx = p[0] - q[0]
      let dy = p[1] - q[1]
      if dx * dx + dy * dy <= dedupTolSq:
        dup = true
        break
    if not dup:
      uniq.add(p)
  if uniq.len < 2:
    return none(float)
  if uniq.len == 2:
    let dx = uniq[1][0] - uniq[0][0]
    let dy = uniq[1][1] - uniq[0][1]
    return some(normDeg360(-arctan2(dy, dx) * 180.0 / PI))
  let epsCollinear = 1e-12 * diag * diag
  var lower: seq[Pt2] = @[]
  for p in uniq:
    while lower.len >= 2 and
        cross2d(lower[lower.len - 2], lower[lower.len - 1], p) <=
          epsCollinear:
      discard lower.pop()
    lower.add(p)
  var upper: seq[Pt2] = @[]
  for i in countdown(uniq.len - 1, 0):
    let p = uniq[i]
    while upper.len >= 2 and
        cross2d(upper[upper.len - 2], upper[upper.len - 1], p) <=
          epsCollinear:
      discard upper.pop()
    upper.add(p)
  discard lower.pop()
  discard upper.pop()
  for p in upper:
    lower.add(p)
  let hull = lower
  let m = hull.len
  if m < 2:
    return none(float)
  if m == 2:
    let dx = hull[1][0] - hull[0][0]
    let dy = hull[1][1] - hull[0][1]
    return some(normDeg360(-arctan2(dy, dx) * 180.0 / PI))
  var bestArea = Inf
  var bestYaw = 0.0
  if m <= 512:
    for i in 0..<m:
      let p0 = hull[i]
      let p1 = hull[(i + 1) mod m]
      let ex = p1[0] - p0[0]
      let ey = p1[1] - p0[1]
      let elen = sqrt(ex * ex + ey * ey)
      if elen <= 1e-12 * diag:
        continue
      let ux = ex / elen
      let uy = ey / elen
      let vx = -uy
      var minU = Inf
      var maxU = NegInf
      var minV = Inf
      var maxV = NegInf
      for p in hull:
        let pu = p[0] * ux + p[1] * uy
        let pv = p[0] * vx + p[1] * ux
        minU = fmin(minU, pu)
        maxU = fmax(maxU, pu)
        minV = fmin(minV, pv)
        maxV = fmax(maxV, pv)
      let area = (maxU - minU) * (maxV - minV)
      if area.isFinite and area < bestArea:
        bestArea = area
        bestYaw = normDeg360(-arctan2(ey, ex) * 180.0 / PI)
  else:
    let dot2 = proc(p: Pt2, d: Pt2): float = p[0] * d[0] + p[1] * d[1]
    let e0x = hull[1][0] - hull[0][0]
    let e0y = hull[1][1] - hull[0][1]
    let e0l = fmax(sqrt(e0x * e0x + e0y * e0y), 1e-15)
    let u0: Pt2 = (e0x / e0l, e0y / e0l)
    let v0: Pt2 = (-u0[1], u0[0])
    var jMaxU = 0
    var jMinU = 0
    var jMaxV = 0
    for j, p in hull:
      if dot2(p, u0) > dot2(hull[jMaxU], u0):
        jMaxU = j
      if dot2(p, u0) < dot2(hull[jMinU], u0):
        jMinU = j
      if dot2(p, v0) > dot2(hull[jMaxV], v0):
        jMaxV = j
    for i in 0..<m:
      let p0 = hull[i]
      let p1 = hull[(i + 1) mod m]
      let ex = p1[0] - p0[0]
      let ey = p1[1] - p0[1]
      let elen = sqrt(ex * ex + ey * ey)
      if elen <= 1e-12 * diag:
        continue
      let u: Pt2 = (ex / elen, ey / elen)
      let v: Pt2 = (-u[1], u[0])
      for _ in 0..<m:
        let nxt = (jMaxU + 1) mod m
        if dot2(hull[nxt], u) > dot2(hull[jMaxU], u):
          jMaxU = nxt
        else:
          break
      for _ in 0..<m:
        let nxt = (jMaxV + 1) mod m
        if dot2(hull[nxt], v) > dot2(hull[jMaxV], v):
          jMaxV = nxt
        else:
          break
      for _ in 0..<m:
        let nxt = (jMinU + 1) mod m
        if dot2(hull[nxt], u) < dot2(hull[jMinU], u):
          jMinU = nxt
        else:
          break
      let width = dot2(hull[jMaxU], u) - dot2(hull[jMinU], u)
      let height = dot2(hull[jMaxV], v) - dot2(p0, v)
      let area = width * height
      if area.isFinite and area < bestArea:
        bestArea = area
        bestYaw = normDeg360(-arctan2(ey, ex) * 180.0 / PI)
  if bestArea.isFinite:
    some(bestYaw)
  else:
    none(float)

func cmpVec3DescNormal(a: Vec3, b: Vec3): int =
  result = totalCmp(a.z, b.z)
  if result == 0:
    result = totalCmp(a.y, b.y)
  if result == 0:
    result = totalCmp(a.x, b.x)

proc planarFaceClusterCandidates(
    mesh: PolyMesh
): seq[(string, Vec3)] =
  var buckets: Table[(int, int, int), (float, Vec3)]
  for fi in 0..<mesh.faces.len:
    let area = mesh.faceArea(fi)
    if not area.isFinite or area < 1e-8:
      continue
    let n = mesh.faceNormal(fi)
    if not n.isFinite or n.lenSq < 0.5:
      continue
    let key = (int(round(n.x * 24.0)), int(round(n.y * 24.0)),
      int(round(n.z * 24.0)))
    var entry = buckets.getOrDefault(key, (0.0, Vec3Zero))
    entry[0] += area
    entry[1] = entry[1] + n * area
    buckets[key] = entry
  var cells: seq[(float, Vec3)] = @[]
  for (_, entry) in buckets.pairs:
    let area = entry[0]
    let dir = entry[1].normalized
    if area > 1e-8 and dir.lenSq > 0.5:
      cells.add((area, dir))
  cells.sort(proc(a, b: (float, Vec3)): int =
    result = totalCmp(b[0], a[0])
    if result == 0:
      result = cmpVec3DescNormal(a[1], b[1]))
  let cosCluster = cos(toRadians(8.0))
  var clusters: seq[(float, Vec3)] = @[]
  for (area, dir) in cells:
    var merged = false
    for cl in mitems(clusters):
      let clDir = cl[1].normalized
      if clDir.dot(dir) >= cosCluster:
        cl[0] += area
        cl[1] = cl[1] + dir * area
        merged = true
        break
    if not merged:
      clusters.add((area, dir * area))
  clusters.sort(proc(a, b: (float, Vec3)): int =
    result = totalCmp(b[0], a[0])
    if result == 0:
      result = cmpVec3DescNormal(a[1].normalized, b[1].normalized))
  result = @[]
  for idx, entry in clusters:
    if idx >= 16:
      break
    let d = entry[1].normalized
    if d.lenSq > 0.5:
      result.add(("face_cluster_" & $idx, d))

func makeHullFace(
    pts: seq[Vec3], a: int, b: int, c: int, interior: Vec3
): Option[HullFace] =
  let va = pts[a]
  let vb = pts[b]
  let vc = pts[c]
  let cr = (vb - va).cross(vc - va)
  let len = cr.len
  if not len.isFinite or len <= 1e-12:
    return none(HullFace)
  var n = cr / len
  var verts: array[3, int] = [a, b, c]
  if (interior - va).dot(n) > 0.0:
    swap(verts[1], verts[2])
    n = -n
  some(HullFace(verts: verts, normal: n, area: 0.5 * len))

proc collectHullPoints(mesh: PolyMesh, diag: float): seq[Vec3] =
  let dedupTol = fmax(1e-6 * fmax(diag, 1.0), 1e-6)
  let dedupTolSq = dedupTol * dedupTol
  var raw: seq[Vec3]
  if mesh.verts.len > 512:
    var dirs: seq[Vec3] = @[
      Vec3X, -Vec3X, Vec3Y, -Vec3Y, Vec3Z, -Vec3Z]
    let nFib = 256
    let golden = PI * (3.0 - sqrt(5.0))
    for i in 0..<nFib:
      let y = 1.0 - (float(i) / float(nFib - 1)) * 2.0
      let r = sqrt(fmax(1.0 - y * y, 0.0))
      let theta = golden * float(i)
      dirs.add(vec3(cos(theta) * r, y, sin(theta) * r))
    raw = @[]
    for d in dirs:
      var bestP = mesh.verts[0]
      var bestDot = NegInf
      for v in mesh.verts:
        let p = v.dot(d)
        if p > bestDot:
          bestDot = p
          bestP = v
      raw.add(bestP)
  else:
    raw = mesh.verts
  raw.sort(proc(a, b: Vec3): int =
    result = totalCmp(a.x, b.x)
    if result == 0:
      result = totalCmp(a.y, b.y)
    if result == 0:
      result = totalCmp(a.z, b.z))
  var uniq: seq[Vec3] = @[]
  for p in raw:
    if not p.isFinite:
      continue
    var duplicate = false
    for qi in countdown(uniq.len - 1, 0):
      let q = uniq[qi]
      if p.x - q.x > dedupTol:
        break
      if (p - q).lenSq <= dedupTolSq:
        duplicate = true
        break
    if not duplicate:
      uniq.add(p)
  uniq

proc convexHullFacetCandidates(
    mesh: PolyMesh
): seq[(string, Vec3)] =
  let bb = mesh.aabb
  let diag = fmax(bb.size.len, 1e-6)
  let pts = collectHullPoints(mesh, diag)
  if pts.len < 3:
    return @[]
  let i0 = 0
  var i1 = 0
  var bestD2 = 0.0
  for i, p in pts:
    let d2 = (p - pts[i0]).lenSq
    if d2 > bestD2:
      bestD2 = d2
      i1 = i
  if bestD2 <= (1e-6 * diag) * (1e-6 * diag):
    return @[]
  let e01 = pts[i1] - pts[i0]
  var i2 = i0
  var bestArea2 = 0.0
  for i, p in pts:
    if i == i0 or i == i1:
      continue
    let a2 = e01.cross(p - pts[i0]).lenSq
    if a2 > bestArea2:
      bestArea2 = a2
      i2 = i
  let planeCross = e01.cross(pts[i2] - pts[i0])
  let planeLen = planeCross.len
  if planeLen <= 1e-9 * diag * diag:
    return @[]
  let planeN = planeCross / planeLen
  var i3 = i0
  var bestH = 0.0
  for i, p in pts:
    if i == i0 or i == i1 or i == i2:
      continue
    let h = abs((p - pts[i0]).dot(planeN))
    if h > bestH:
      bestH = h
      i3 = i
  if bestH <= 1e-6 * diag:
    return @[("hull_coplanar_0", planeN), ("hull_coplanar_1", -planeN)]
  let interior = (pts[i0] + pts[i1] + pts[i2] + pts[i3]) * 0.25
  var faces: seq[HullFace] = @[]
  for (a, b, c) in [(i0, i1, i2), (i0, i1, i3), (i0, i2, i3),
      (i1, i2, i3)]:
    let hf = makeHullFace(pts, a, b, c, interior)
    if hf.isSome:
      faces.add(hf.get)
  if faces.len != 4:
    return @[]
  let eps = 1e-6 * diag
  for pi, p in pts:
    if pi == i0 or pi == i1 or pi == i2 or pi == i3:
      continue
    var visible = newSeq[bool](faces.len)
    var visCount = 0
    for fi, f in faces:
      if (p - pts[f.verts[0]]).dot(f.normal) > eps:
        visible[fi] = true
        inc visCount
    if visCount == 0 or visCount == faces.len:
      continue
    var directedVis: Table[(int, int), int]
    for fi, f in faces:
      if not visible[fi]:
        continue
      for k in 0..<3:
        let u = f.verts[k]
        let v = f.verts[(k + 1) mod 3]
        directedVis[(u, v)] = directedVis.getOrDefault((u, v), 0) + 1
    var horizon: seq[(int, int)] = @[]
    for uv in directedVis.keys:
      if not directedVis.hasKey((uv[1], uv[0])):
        horizon.add(uv)
    if horizon.len < 3:
      continue
    var outDeg: Table[int, int]
    var inDeg: Table[int, int]
    for (u, v) in horizon:
      outDeg[u] = outDeg.getOrDefault(u, 0) + 1
      inDeg[v] = inDeg.getOrDefault(v, 0) + 1
    var cleanHorizon = outDeg.len == horizon.len
    if cleanHorizon:
      for d in outDeg.values:
        if d != 1:
          cleanHorizon = false
          break
    if cleanHorizon:
      for d in inDeg.values:
        if d != 1:
          cleanHorizon = false
          break
    if not cleanHorizon:
      continue
    var newFaces: seq[HullFace] = @[]
    var validAll = true
    for (u, v) in horizon:
      let hf = makeHullFace(pts, u, v, pi, interior)
      if hf.isSome:
        newFaces.add(hf.get)
      else:
        validAll = false
        break
    if not validAll:
      continue
    var nextFaces: seq[HullFace] = @[]
    for fi, f in faces:
      if not visible[fi]:
        nextFaces.add(f)
    for f in newFaces:
      nextFaces.add(f)
    faces = nextFaces
  let cosCoplanar = cos(toRadians(1.0))
  var grouped: seq[(float, Vec3)] = @[]
  for f in faces:
    if f.area <= 1e-9 or not f.normal.isFinite:
      continue
    var merged = false
    for g in mitems(grouped):
      if g[1].normalized.dot(f.normal) >= cosCoplanar:
        g[0] += f.area
        g[1] = g[1] + f.normal * f.area
        merged = true
        break
    if not merged:
      grouped.add((f.area, f.normal * f.area))
  grouped.sort(proc(a, b: (float, Vec3)): int =
    result = totalCmp(b[0], a[0])
    if result == 0:
      result = cmpVec3DescNormal(a[1].normalized, b[1].normalized))
  result = @[]
  for idx, entry in grouped:
    if idx >= 12:
      break
    let d = entry[1].normalized
    if d.lenSq > 0.5:
      result.add(("hull_facet_" & $idx, d))

proc generateDownDirections(
    mesh: PolyMesh
): seq[(string, Vec3)] =
  var raw: seq[(string, Vec3)] = @[
    ("current", vec3(0.0, 0.0, -1.0)),
    ("canon_pos_z", vec3(0.0, 0.0, 1.0)),
    ("canon_neg_x", vec3(-1.0, 0.0, 0.0)),
    ("canon_pos_x", vec3(1.0, 0.0, 0.0)),
    ("canon_neg_y", vec3(0.0, -1.0, 0.0)),
    ("canon_pos_y", vec3(0.0, 1.0, 0.0)),
  ]
  for item in planarFaceClusterCandidates(mesh):
    raw.add(item)
  for item in convexHullFacetCandidates(mesh):
    raw.add(item)
  let cosDedup = cos(toRadians(3.0))
  var outDirs: seq[(string, Vec3)] = @[]
  for (src, dir) in raw:
    let u = dir.normalized
    if not u.isFinite or u.lenSq < 0.5:
      continue
    var dup = false
    for (_, existing) in outDirs:
      if existing.dot(u) >= cosDedup:
        dup = true
        break
    if dup:
      continue
    outDirs.add((src, u))
    if outDirs.len >= 24:
      break
  outDirs

proc computeSupportVolumeProxy(
    mesh: PolyMesh, report: DfmReport, printer: PrinterProfile,
    material: MaterialProfile, options: DfmOptions,
): float =
  let limitDeg =
    if options.overhangDeg.isSome: options.overhangDeg.get
    else: fmin(printer.defaultOverhangDeg, material.maxOverhangDeg)
  if printer.tech == techSls or limitDeg >= 89.9:
    return 0.0
  let layerH = fmax(
    if options.layerHeightMm.isSome: options.layerHeightMm.get
    else: printer.defaultLayerHeightMm, 0.01)
  let nzWarn = -sin(toRadians(limitDeg))
  let zMin = report.stats.bboxMinMm[2]
  let bedTol = fmax(layerH * 0.5, 0.05)
  var supportVol = 0.0
  for fi in 0..<mesh.faces.len:
    if fi < report.faceSeverities.len and
        report.faceSeverities[fi] == fsBridge:
      continue
    let n = mesh.faceNormal(fi)
    if n.z >= nzWarn:
      continue
    var fZMax = NegInf
    for vi in mesh.faces[fi].verts:
      if vi < mesh.verts.len:
        fZMax = fmax(fZMax, mesh.verts[vi].z)
    if fZMax <= zMin + bedTol:
      continue
    let area = mesh.faceArea(fi)
    let centroid = mesh.faceCentroid(fi)
    if area.isFinite and centroid.isFinite:
      supportVol += area * (-n.z) * fmax(centroid.z - zMin, 0.0)
  if supportVol.isFinite: supportVol else: 0.0

proc scoreCandidate(
    mesh: PolyMesh, report: DfmReport, printer: PrinterProfile,
    material: MaterialProfile, options: DfmOptions,
): (float, float, bool, bool, int, int) =
  let buildVolOk =
    report.checks.getOrDefault("build_volume", dcsPass) != dcsFail
  let bedOk =
    report.checks.getOrDefault("bed_adhesion", dcsPass) != dcsFail
  var criticalCount = 0
  var warningCount = 0
  var nonFitNonBedCriticals = 0
  for iss in report.issues:
    if iss.severity == fsCritical:
      inc criticalCount
      if iss.check != "build_volume" and iss.check != "bed_adhesion":
        inc nonFitNonBedCriticals
    elif iss.severity == fsWarning:
      inc warningCount
  let supportVol = computeSupportVolumeProxy(
    mesh, report, printer, material, options)
  let maxAspect =
    if printer.kinematics == kinBedslinger: 3.0 else: 4.0
  let aspectExcess =
    if printer.tech == techFdm:
      fmax(report.stats.heightToWidthRatio - maxAspect, 0.0)
    else:
      0.0
  let lowBedPenalty =
    if printer.tech == techFdm and
        report.stats.bedContactAreaMm2 < 100.0:
      (100.0 - report.stats.bedContactAreaMm2) / 100.0
    else:
      0.0
  var score = 0.0
  if not buildVolOk:
    score += 1_000_000.0
  if not bedOk:
    score += 500_000.0
  score += 100_000.0 * float(nonFitNonBedCriticals)
  score += 50_000.0 * float(report.stats.floatingIslandCount)
  score += 20_000.0 * float(report.stats.unsupportedCeilingCount)
  score += 10.0 * report.stats.overhangAreaMm2
  score += 0.2 * supportVol
  score += 500.0 * aspectExcess
  score += 200.0 * lowBedPenalty
  score -= 0.05 * fmin(report.stats.bedContactAreaMm2, 10_000.0)
  score += 0.5 * report.stats.sizeMm[2]
  score += 2.0 * float(report.stats.amsSwapCount)
  score += 5.0 * report.stats.purgeMassG
  (score, supportVol, buildVolOk, bedOk, criticalCount, warningCount)

proc autoOrient*(
    mesh: PolyMesh, printer: PrinterProfile,
    material: MaterialProfile, options: DfmOptions,
): OrientResult =
  validateMesh(mesh)
  let origBb = mesh.aabb
  let dirs = generateDownDirections(mesh)
  var fastOpts = options
  fastOpts.skipWallThickness = true
  var candidates: seq[OrientCandidate] = @[]
  var bestCand: Option[OrientCandidate] = none(OrientCandidate)
  var bestMesh: Option[PolyMesh] = none(PolyMesh)

  proc evalOne(source: string, downDir: Vec3, baseRot: Mat3,
      yawDeg: float, computeMbr: bool,
      candidates: var seq[OrientCandidate],
      bestCand: var Option[OrientCandidate],
      bestMesh: var Option[PolyMesh],
  ): (bool, Option[float]) =
    let rot = rotateMatZDeg(baseRot, yawDeg)
    let candMesh = transformAndAlignMesh(
      mesh, rot, origBb, printer, options)
    let fastReport = auditMesh(candMesh, printer, material, fastOpts)
    let (score, supportVol, buildVolOk, bedOk, criticalCount,
      warningCount) = scoreCandidate(
        candMesh, fastReport, printer, material, options)
    let mbrYaw =
      if computeMbr and not buildVolOk:
        mbrXyYawDeg(candMesh)
      else:
        none(float)
    let idx = candidates.len
    let cand = OrientCandidate(
      index: idx, source: source, downDirection: downDir.toArray,
      zYawDeg: yawDeg, rotationDeg: matrixToEulerXyzDeg(rot),
      rotationMatrix: rot, score: score,
      printableFast: fastReport.printable, buildVolumeOk: buildVolOk,
      bedAdhesionOk: bedOk, criticalCount: criticalCount,
      warningCount: warningCount,
      floatingIslandCount: fastReport.stats.floatingIslandCount,
      unsupportedCeilingCount:
        fastReport.stats.unsupportedCeilingCount,
      overhangAreaMm2: fastReport.stats.overhangAreaMm2,
      supportVolumeProxyMm3: supportVol,
      bedContactAreaMm2: fastReport.stats.bedContactAreaMm2,
      heightToWidthRatio: fastReport.stats.heightToWidthRatio,
      zHeightMm: fastReport.stats.sizeMm[2],
      amsSwapCount: fastReport.stats.amsSwapCount,
      purgeMassG: fastReport.stats.purgeMassG)
    let isBetter =
      if bestCand.isNone: true
      else: cand.score + 1e-9 < bestCand.get.score
    if isBetter:
      bestCand = some(cand)
      bestMesh = some(candMesh)
    candidates.add(cand)
    (buildVolOk, mbrYaw)

  for (source, downDir) in dirs:
    let baseRot = rotationAlignToNegZ(downDir)
    let (fit0, mbrYaw) = evalOne(source, downDir, baseRot, 0.0, true,
      candidates, bestCand, bestMesh)
    if not fit0:
      let yawSrc = source & "_yaw"
      var testedYaws: seq[float] = @[0.0, 90.0, 180.0, 270.0]
      for y in [90.0, 180.0, 270.0]:
        discard evalOne(yawSrc, downDir, baseRot, y, false,
          candidates, bestCand, bestMesh)
      if mbrYaw.isSome:
        let mbrSrc = source & "_mbr"
        for offset in [0.0, 90.0, 180.0, 270.0]:
          let y = normDeg360(mbrYaw.get + offset)
          var alreadyTested = false
          for t in testedYaws:
            if angleDiffMod360(y, t) < 0.05:
              alreadyTested = true
              break
          if not alreadyTested:
            testedYaws.add(y)
            discard evalOne(mbrSrc, downDir, baseRot, y, false,
              candidates, bestCand, bestMesh)
  if bestCand.isNone:
    invalidMesh("no valid orientation candidates generated")
  if bestMesh.isNone:
    invalidMesh("missing winning orientation mesh")
  let best = bestCand.get
  let winningMesh = bestMesh.get
  let rotatedFromInput =
    not (best.source == "current" and abs(best.zYawDeg) <= 1e-6)
  let finalReport = auditMesh(winningMesh, printer, material, options)
  OrientResult(
    mesh: winningMesh, report: finalReport, best: best,
    rotatedFromInput: rotatedFromInput,
    candidatesEvaluated: candidates.len, candidates: candidates)

func jsonNum(x: float): JsonNode =
  if x != x or x == Inf or x == NegInf: newJNull() else: %x

proc toJson*(c: OrientCandidate): JsonNode =
  var rot = newJArray()
  for row in c.rotationMatrix:
    rot.add(%*[jsonNum(row[0]), jsonNum(row[1]), jsonNum(row[2])])
  %*{
    "index": c.index,
    "source": c.source,
    "down_direction": %*[jsonNum(c.downDirection[0]),
      jsonNum(c.downDirection[1]), jsonNum(c.downDirection[2])],
    "z_yaw_deg": jsonNum(c.zYawDeg),
    "rotation_deg": %*[jsonNum(c.rotationDeg[0]),
      jsonNum(c.rotationDeg[1]), jsonNum(c.rotationDeg[2])],
    "rotation_matrix": rot,
    "score": jsonNum(c.score),
    "printable_fast": c.printableFast,
    "build_volume_ok": c.buildVolumeOk,
    "bed_adhesion_ok": c.bedAdhesionOk,
    "critical_count": c.criticalCount,
    "warning_count": c.warningCount,
    "floating_island_count": c.floatingIslandCount,
    "unsupported_ceiling_count": c.unsupportedCeilingCount,
    "overhang_area_mm2": jsonNum(c.overhangAreaMm2),
    "support_volume_proxy_mm3": jsonNum(c.supportVolumeProxyMm3),
    "bed_contact_area_mm2": jsonNum(c.bedContactAreaMm2),
    "height_to_width_ratio": jsonNum(c.heightToWidthRatio),
    "z_height_mm": jsonNum(c.zHeightMm),
    "ams_swap_count": c.amsSwapCount,
    "purge_mass_g": jsonNum(c.purgeMassG),
  }

# Internal helpers re-exported for tests (Rust `#[cfg(test)]` scope).
proc rotationAlignToNegZForTest*(d: Vec3): Mat3 =
  rotationAlignToNegZ(d)

proc rotateMatZDegForTest*(r: Mat3, yaw: float): Mat3 =
  rotateMatZDeg(r, yaw)

proc matrixToEulerXyzDegForTest*(r: Mat3): array[3, float] =
  matrixToEulerXyzDeg(r)

proc applyMat3ForTest*(r: Mat3, v: Vec3): Vec3 =
  applyMat3(r, v)

proc mbrXyYawDegForTest*(m: PolyMesh): Option[float] =
  mbrXyYawDeg(m)

proc convexHullFacetCandidatesForTest*(
    m: PolyMesh
): seq[(string, Vec3)] =
  convexHullFacetCandidates(m)

proc collectHullPointsForTest*(m: PolyMesh, diag: float): seq[Vec3] =
  collectHullPoints(m, diag)
