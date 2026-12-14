## Curves & 2D Sketch Extrusion with Holes.
##
## Port of `drawingbadger-core/src/curves.rs`:
## - Bezier & clamped uniform B-Spline / NURBS 3D curve evaluators (Cox-de Boor)
## - 2D polygon extrusion with arbitrary inner holes (mutual-visibility bridge
##   + ear-clipping)
## - Variable-scale & twist 3D rail sweep (`makeSweepAdvanced`)

import std/[algorithm, math, options, sequtils, strutils]
import ./[analytic, errors, mesh, primitives, vecmath]

type
  Point2d* = (float, float)
  HoleLoop2d* = (seq[Point2d], seq[int])

## Evaluate a Bezier curve (De Casteljau) across `segs` segments.
func evalBezier3d*(ctrl: seq[Vec3], segsIn: int): seq[Vec3] =
  if ctrl.len < 2:
    raise newException(DrawingbadgerError, "bezier requires at least 2 control points")
  if ctrl.len > 64:
    raise newException(DrawingbadgerError, "bezier exceeds 64 control points")
  let segs = clamp(segsIn, 4, 128)
  var work = newSeq[Vec3](ctrl.len)
  for i in 0..segs:
    let t = float(i) / float(segs)
    for j in 0..<ctrl.len:
      work[j] = ctrl[j]
    var n = work.len
    while n > 1:
      for j in 0..<n - 1:
        work[j] = work[j] * (1.0 - t) + work[j + 1] * t
      dec n
    result.add(work[0])

## Evaluate a clamped uniform B-Spline / NURBS curve (Cox-de Boor) of
## `degree` (1..=5).
func evalNurbs3d*(
    ctrl: seq[Vec3],
    weights: Option[seq[float]],
    degree: int,
    segsIn: int,
): seq[Vec3] =
  let n = ctrl.len
  if n < 2:
    raise newException(DrawingbadgerError, "nurbs requires at least 2 control points")
  if n > 128:
    raise newException(DrawingbadgerError, "nurbs exceeds 128 control points")
  let p = clamp(degree, 1, min(n - 1, 5))
  let segs = clamp(segsIn, 4, 128)

  # Clamped uniform knot vector of length n + p + 1.
  let m = n + p
  var knots = newSeq[float](m + 1)
  let internal = m - 2 * p
  for i in 0..m:
    if i <= p:
      knots[i] = 0.0
    elif i >= m - p:
      knots[i] = 1.0
    else:
      knots[i] = float(i - p) / float(max(internal, 1))

  for s in 0..segs:
    let u = if s == segs: 1.0 - 1e-12 else: float(s) / float(segs)
    # Cox-de Boor basis evaluation.
    var basis = newSeq[float](n)
    for i in 0..<n:
      if u >= knots[i] and u < knots[i + 1]:
        basis[i] = 1.0
    for d in 1..p:
      var next = newSeq[float](n)
      for i in 0..<n:
        let d1 = knots[i + d] - knots[i]
        let t1 = if abs(d1) > 1e-12: ((u - knots[i]) / d1) * basis[i] else: 0.0
        var t2 = 0.0
        if i + 1 < n:
          let d2 = knots[i + d + 1] - knots[i + 1]
          if abs(d2) > 1e-12:
            t2 = ((knots[i + d + 1] - u) / d2) * basis[i + 1]
        next[i] = t1 + t2
      basis = next
    var num = Vec3Zero
    var den = 0.0
    for i in 0..<n:
      var w = 1.0
      if weights.isSome and i < weights.get.len:
        w = weights.get[i]
      w = max(w, 1e-6)
      let bw = basis[i] * w
      num = num + ctrl[i] * bw
      den += bw
    result.add(if abs(den) > 1e-12: num / den else: ctrl[n - 1])
  result[^1] = ctrl[n - 1]

## Signed area of a 2D polygon.
func polyArea2d*(pts: seq[Point2d]): float =
  let n = pts.len
  var a = 0.0
  for i in 0..<n:
    let (x0, y0) = pts[i]
    let (x1, y1) = pts[(i + 1) mod n]
    a += x0 * y1 - x1 * y0
  0.5 * a

func cross2d(a, b, c: Point2d): float =
  (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

func ptInTri2d(p, a, b, c: Point2d): bool =
  let c1 = cross2d(a, b, p)
  let c2 = cross2d(b, c, p)
  let c3 = cross2d(c, a, p)
  c1 >= -1e-11 and c2 >= -1e-11 and c3 >= -1e-11

## True when segments a-b and c-d properly cross.
func segsProperlyIntersect*(a, b, c, d: Point2d): bool =
  let d1 = cross2d(a, b, c)
  let d2 = cross2d(a, b, d)
  let d3 = cross2d(c, d, a)
  let d4 = cross2d(c, d, b)
  ((d1 > 1e-11 and d2 < -1e-11) or (d1 < -1e-11 and d2 > 1e-11)) and
    ((d3 > 1e-11 and d4 < -1e-11) or (d3 < -1e-11 and d4 > 1e-11))

func earClip2d(poly: seq[Point2d], indices: seq[int]): seq[array[3, int]] =
  var rem: seq[int] = @[]
  for i in 0..<poly.len:
    rem.add(i)
  var tris: seq[array[3, int]] = @[]
  var guard = poly.len * poly.len + 16
  while rem.len > 3 and guard > 0:
    dec guard
    let m = rem.len
    var clipped = false
    for i in 0..<m:
      let ip = rem[(i + m - 1) mod m]
      let ic = rem[i]
      let inx = rem[(i + 1) mod m]
      let a = poly[ip]
      let b = poly[ic]
      let c = poly[inx]
      if cross2d(a, b, c) <= 1e-11:
        continue
      var hasInside = false
      for k in rem:
        if k == ip or k == ic or k == inx:
          continue
        let pk = poly[k]
        # Ignore bridge duplicate coordinates.
        if abs(pk[0] - a[0]) < 1e-10 and abs(pk[1] - a[1]) < 1e-10:
          continue
        if abs(pk[0] - b[0]) < 1e-10 and abs(pk[1] - b[1]) < 1e-10:
          continue
        if abs(pk[0] - c[0]) < 1e-10 and abs(pk[1] - c[1]) < 1e-10:
          continue
        if ptInTri2d(pk, a, b, c):
          hasInside = true
          break
      if not hasInside:
        if indices[ip] != indices[ic] and indices[ic] != indices[inx] and
            indices[inx] != indices[ip]:
          tris.add([indices[ip], indices[ic], indices[inx]])
        rem.delete(i)
        clipped = true
        break
    if not clipped:
      # Degenerate/collinear fallback: clip best positive-area corner.
      var bestI = 0
      var bestA = -1e30
      for i in 0..<m:
        let a = cross2d(poly[rem[(i + m - 1) mod m]], poly[rem[i]], poly[rem[(i + 1) mod m]])
        if a > bestA:
          bestA = a
          bestI = i
      let ip = rem[(bestI + m - 1) mod m]
      let ic = rem[bestI]
      let inx = rem[(bestI + 1) mod m]
      if indices[ip] != indices[ic] and indices[ic] != indices[inx] and
          indices[inx] != indices[ip]:
        tris.add([indices[ip], indices[ic], indices[inx]])
      rem.delete(bestI)
  if rem.len == 3:
    let (a, b, c) = (indices[rem[0]], indices[rem[1]], indices[rem[2]])
    if a != b and b != c and c != a:
      tris.add([a, b, c])
  tris

## Ray-casting point-in-polygon test in 2D (even-odd rule).
func ptInPoly2d*(p: Point2d, poly: seq[Point2d]): bool =
  let n = poly.len
  var inside = false
  var j = max(n, 1) - 1
  for i in 0..<n:
    let (xi, yi) = poly[i]
    let (xj, yj) = poly[j]
    let cond = (yi > p[1]) != (yj > p[1])
    if cond:
      let xInt = (xj - xi) * (p[1] - yi) / (yj - yi) + xi
      if p[0] < xInt:
        inside = not inside
    j = i
  inside

## Whether `p` lies on the open segment `a`-`b` (not at its ends), within a
## scale-relative tolerance.
func ptOnOpenSeg2d(p, a, b: Point2d): bool =
  let (dx, dy) = (b[0] - a[0], b[1] - a[1])
  let len2 = dx * dx + dy * dy
  if len2 <= 1e-24:
    return false
  let len = sqrt(len2)
  let tol = 1e-9 * fmax(len, 1.0)
  if abs(cross2d(a, b, p)) / len > tol:
    return false
  let t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2
  let endEps = tol / len
  t > endEps and t < 1.0 - endEps

## Whether the direction from loop vertex `a` (between `prev` and `next`)
## toward `b` points into the region on the loop's left.
func locallyInside2d(prev, a, next, b: Point2d): bool =
  if cross2d(prev, a, next) > 0.0:
    cross2d(a, next, b) > 0.0 and cross2d(prev, a, b) > 0.0
  else:
    cross2d(a, next, b) > 0.0 or cross2d(prev, a, b) > 0.0

func samePoint(a, b: Point2d): bool =
  abs(a[0] - b[0]) < 1e-10 and abs(a[1] - b[1]) < 1e-10

## Index of the vertex of `stitched` to bridge hole vertex `hPts[hStart]` to.
## Prefers the closest vertex (penalising ones to the left) whose bridge
## provably stays inside the region.
func chooseHoleBridge(
    stitched: seq[Point2d],
    hPts: seq[Point2d],
    hStart: int,
    pending: seq[seq[Point2d]],
    outer: seq[Point2d],
    allHoles: seq[seq[Point2d]],
): int =
  let hp = hPts[hStart]
  let sn = stitched.len
  let hn = hPts.len
  for strict in [true, false]:
    var bestOi = -1
    var bestScore = 0.0
    for oi in 0..<sn:
      let op = stitched[oi]
      let dx = op[0] - hp[0]
      let dy = op[1] - hp[1]
      var blocked = false
      for ei in 0..<sn:
        let en = (ei + 1) mod sn
        if ei != oi and en != oi and segsProperlyIntersect(hp, op, stitched[ei], stitched[en]):
          blocked = true
          break
      if not blocked:
        for ei in 0..<hn:
          let en = (ei + 1) mod hn
          if ei != hStart and en != hStart and
              segsProperlyIntersect(hp, op, hPts[ei], hPts[en]):
            blocked = true
            break
      if not blocked and strict:
        # Enter each end through its material-side wedge.
        let sp = stitched[(oi + sn - 1) mod sn]
        let sn2 = stitched[(oi + 1) mod sn]
        let hpPrev = hPts[(hStart + hn - 1) mod hn]
        let hpNext = hPts[(hStart + 1) mod hn]
        if not locallyInside2d(sp, op, sn2, hp) or not locallyInside2d(hpPrev, hp, hpNext, op):
          blocked = true
      if not blocked and strict:
        var loops: seq[seq[Point2d]] = @[stitched, hPts]
        for lp in pending:
          loops.add(lp)
        for lp in loops:
          let n = lp.len
          for i in 0..<n:
            let (e0, e1) = (lp[i], lp[(i + 1) mod n])
            if segsProperlyIntersect(hp, op, e0, e1) or
                (not samePoint(e0, hp) and not samePoint(e0, op) and ptOnOpenSeg2d(e0, hp, op)):
              blocked = true
              break
          if blocked:
            break
        let mid = ((hp[0] + op[0]) * 0.5, (hp[1] + op[1]) * 0.5)
        if not blocked:
          if not ptInPoly2d(mid, outer):
            blocked = true
          else:
            for h in allHoles:
              if ptInPoly2d(mid, h):
                blocked = true
                break
      if not blocked:
        let penalty = if dx < -1e-9: 10.0 else: 1.0
        let score = (dx * dx + dy * dy) * penalty
        if bestOi == -1 or score < bestScore:
          bestOi = oi
          bestScore = score
    if bestOi != -1:
      return bestOi
  0

## Triangulate a CCW 2D outer polygon with zero or more CW inner holes,
## returning triangle index triples using the caller's mesh vertex indices.
func triangulatePolygonWithHoles2d*(
    outerPts: seq[Point2d],
    outerIdx: seq[int],
    holes: seq[HoleLoop2d],
): seq[array[3, int]] =
  if outerPts.len < 3 or outerPts.len != outerIdx.len:
    return @[]
  var stitchedPts = outerPts
  var stitchedIdx = outerIdx

  # Sort holes descending by rightmost X so earlier bridges never obstruct
  # later holes.
  var holeOrder: seq[(int, int, float)] = @[]
  for hi, (pts, idx) in holes:
    if pts.len < 3 or pts.len != idx.len:
      continue
    var bestJ = 0
    var bestX = pts[0][0]
    for j in 1..<pts.len:
      if totalCmp(pts[j][0], bestX) >= 0:
        bestJ = j
        bestX = pts[j][0]
    holeOrder.add((hi, bestJ, bestX))
  holeOrder.sort(proc(a, b: (int, int, float)): int = totalCmp(b[2], a[2]))

  var allHoles: seq[seq[Point2d]] = @[]
  for (p, _) in holes:
    allHoles.add(p)
  var pending: seq[int] = @[]
  for h in holeOrder:
    pending.add(h[0])
  for (hi, hStart, _) in holeOrder:
    pending.keepItIf(it != hi)
    let (hPts, hIdx) = holes[hi]
    var pend: seq[seq[Point2d]] = @[]
    for p in pending:
      pend.add(holes[p][0])
    let bestOi = chooseHoleBridge(stitchedPts, hPts, hStart, pend, outerPts, allHoles)
    let sn = stitchedPts.len
    let hn = hPts.len
    var newPts: seq[Point2d] = @[]
    var newIdx: seq[int] = @[]
    for i in 0..bestOi:
      newPts.add(stitchedPts[i])
      newIdx.add(stitchedIdx[i])
    for k in 0..hn:
      let idx = (hStart + k) mod hn
      newPts.add(hPts[idx])
      newIdx.add(hIdx[idx])
    for i in bestOi..<sn:
      newPts.add(stitchedPts[i])
      newIdx.add(stitchedIdx[i])
    stitchedPts = newPts
    stitchedIdx = newIdx

  earClip2d(stitchedPts, stitchedIdx)

## Extrude a 2D polygon with arbitrary inner holes along Z in `[z0, z1]` into
## a watertight solid.
func makeExtrude2dWithHoles*(
    outerIn: seq[Point2d],
    holesIn: seq[seq[Point2d]],
    z0, z1: float,
    opId: uint32,
): PolyMesh =
  if outerIn.len < 3:
    raise newException(DrawingbadgerError, "extrude2d requires at least 3 outer polygon points")
  if holesIn.len > 32:
    raise newException(DrawingbadgerError, "extrude2d exceeds maximum of 32 holes")
  let (zLo, zHi) = if z0 <= z1: (z0, z1) else: (z1, z0)
  if abs(zHi - zLo) < 1e-6:
    raise newException(DrawingbadgerError, "extrude2d height must be non-zero")

  var outer = outerIn
  if polyArea2d(outer) < 0.0:
    reverse(outer) # CCW

  var holes: seq[seq[Point2d]] = @[]
  for h in holesIn:
    if h.len < 3:
      raise newException(DrawingbadgerError, "each hole polygon must have >= 3 points")
    var hv = h
    if polyArea2d(hv) > 0.0:
      reverse(hv) # CW for inner holes
    holes.add(hv)

  var m = newPolyMesh()
  var botLoops: seq[seq[int]] = @[]
  var topLoops: seq[seq[int]] = @[]

  proc addLoop(pts: seq[Point2d]): (seq[int], seq[int]) =
    var bl: seq[int] = @[]
    var tl: seq[int] = @[]
    for (x, y) in pts:
      bl.add(m.addVert(vec3(x, y, zLo)))
      tl.add(m.addVert(vec3(x, y, zHi)))
    (bl, tl)

  let (ob, ot) = addLoop(outer)
  botLoops.add(ob)
  topLoops.add(ot)
  for h in holes:
    let (hb, ht) = addLoop(h)
    botLoops.add(hb)
    topLoops.add(ht)

  # Side walls: outer (CCW -> outward) and inner holes (CW -> inward).
  for li in 0..<botLoops.len:
    let bl = botLoops[li]
    let tl = topLoops[li]
    let k = bl.len
    let tag = if li == 0: "side" else: "hole"
    for i in 0..<k:
      let ni = (i + 1) mod k
      discard m.addFace(@[bl[i], bl[ni], tl[ni], tl[i]], opId, some(tag))

  # Bridge all holes into the outer polygon.
  var holeOrder: seq[(int, int, float)] = @[]
  for hi, h in holes:
    var bestJ = 0
    var bestX = h[0][0]
    for j in 1..<h.len:
      if totalCmp(h[j][0], bestX) >= 0:
        bestJ = j
        bestX = h[j][0]
    holeOrder.add((hi, bestJ, bestX))
  holeOrder.sort(proc(a, b: (int, int, float)): int = totalCmp(b[2], a[2]))

  var stitchedPts = outer
  var stitchedTop = topLoops[0]
  var stitchedBot = botLoops[0]

  var allHoles: seq[seq[Point2d]] = @[]
  for h in holes:
    allHoles.add(h)
  var pending: seq[int] = @[]
  for h in holeOrder:
    pending.add(h[0])
  for (hi, hStart, _) in holeOrder:
    pending.keepItIf(it != hi)
    let hPts = holes[hi]
    let hTop = topLoops[hi + 1]
    let hBot = botLoops[hi + 1]
    var pend: seq[seq[Point2d]] = @[]
    for p in pending:
      pend.add(holes[p])
    let bestOi = chooseHoleBridge(stitchedPts, hPts, hStart, pend, outer, allHoles)
    let sn = stitchedPts.len

    let hn = hPts.len
    var newPts: seq[Point2d] = @[]
    var newTop: seq[int] = @[]
    var newBot: seq[int] = @[]
    for i in 0..bestOi:
      newPts.add(stitchedPts[i])
      newTop.add(stitchedTop[i])
      newBot.add(stitchedBot[i])
    for k in 0..hn:
      let idx = (hStart + k) mod hn
      newPts.add(hPts[idx])
      newTop.add(hTop[idx])
      newBot.add(hBot[idx])
    for i in bestOi..<sn:
      newPts.add(stitchedPts[i])
      newTop.add(stitchedTop[i])
      newBot.add(stitchedBot[i])
    stitchedPts = newPts
    stitchedTop = newTop
    stitchedBot = newBot

  # Triangulate top cap (CCW -> +Z) and bottom cap (CW -> -Z).
  let topTris = earClip2d(stitchedPts, stitchedTop)
  let botTris = earClip2d(stitchedPts, stitchedBot)
  let sTop = m.addSurface(plane(vec3(0.0, 0.0, zHi), Vec3Z))
  let sBot = m.addSurface(plane(vec3(0.0, 0.0, zLo), -Vec3Z))
  let sideCount = m.faces.len
  for tri in topTris:
    let fi = m.addFace(@[tri[0], tri[1], tri[2]], opId, some("top"))
    m.faces[fi].surface = some(newSurfaceRef(sTop, true))
  for tri in botTris:
    let fi = m.addFace(@[tri[0], tri[2], tri[1]], opId, some("bottom"))
    m.faces[fi].surface = some(newSurfaceRef(sBot, true))
  discard m.ensureOutwardWinding()
  for fi in 0..<sideCount:
    let n = m.faceNormal(fi)
    if n.lenSq > 0.5:
      let p0 = m.verts[m.faces[fi].verts[0]]
      let sid = m.addSurface(plane(p0, n))
      m.faces[fi].surface = some(newSurfaceRef(sid, true))
  m

## Advanced 3D rail sweep supporting linear taper (`scaleEnd`) and progressive
## twist (`twistDeg`).
proc makeSweepAdvanced*(
    profile2d: seq[Point2d],
    path: seq[Vec3],
    scaleEnd: float,
    twistDeg: float,
    closed: bool,
    opId: uint32,
): PolyMesh =
  if profile2d.len < 3:
    raise newException(DrawingbadgerError, "sweep requires >= 3 profile points")
  if path.len < 2:
    raise newException(DrawingbadgerError, "sweep requires >= 2 path points")
  if path.len > 256:
    raise newException(DrawingbadgerError, "sweep path exceeds 256 points")
  var prof = profile2d
  if polyArea2d(prof) < 0.0:
    reverse(prof)
  let n = path.len
  var m = newPolyMesh()
  let twistRad = toRadians(twistDeg)
  let scEnd = clamp(scaleEnd, 0.05, 10.0)
  let section = proc(i: int): seq[Point2d] =
    let u = float(i) / float(max(n - 1, 1))
    let sc = 1.0 + (scEnd - 1.0) * u
    let (st, ct) = (sin(twistRad * u), cos(twistRad * u))
    for (px, py) in prof:
      result.add(((px * ct - py * st) * sc, (px * st + py * ct) * sc))
  let rings = addSweepRings(m, path, closed, Vec3Z, "sweep", section)

  let segCount = if closed: n else: n - 1
  let np = prof.len
  for i in 0..<segCount:
    let ni = (i + 1) mod n
    for j in 0..<np:
      let nj = (j + 1) mod np
      discard m.addFace(
        @[rings[i][j], rings[ni][j], rings[ni][nj], rings[i][nj]], opId, some("sweep"))
  if not closed:
    var startCap: seq[int] = @[]
    for v in rings[0]:
      startCap.add(v)
    discard m.addFace(startCap, opId, some("cap_start"))
    var endCap: seq[int] = @[]
    for i in countdown(rings[n - 1].len - 1, 0):
      endCap.add(rings[n - 1][i])
    discard m.addFace(endCap, opId, some("cap_end"))
  discard m.ensureOutwardWinding()
  m


## Watertight involute-approximated metric spur gear aligned with Z, centered
## at origin (`z in [-height/2, +height/2]`), tooth 0 centered on +X (angle 0).
proc makeGear*(
    teeth: int,
    module: float,
    height: float,
    pressureAngleDeg: float,
    bore: float,
    opId: uint32,
): PolyMesh =
  if teeth < 4 or teeth > 200:
    raise newException(DrawingbadgerError, "gear: teeth must be in 4..=200 (got " & $teeth & ")")
  if not module.isFinite or module <= 1e-6:
    raise newException(DrawingbadgerError, "gear: module must be finite and > 0 (got " & rustFloat(module) & ")")
  if not height.isFinite or height <= 1e-6:
    raise newException(DrawingbadgerError, "gear: height must be finite and > 0 (got " & rustFloat(height) & ")")
  if not pressureAngleDeg.isFinite or pressureAngleDeg < 5.0 or pressureAngleDeg > 45.0:
    raise newException(
      DrawingbadgerError,
      "gear: pressure_angle must be in 5..=45 degrees (got " & rustFloat(pressureAngleDeg) & ")")
  if not bore.isFinite or bore < 0.0:
    raise newException(
      DrawingbadgerError, "gear: bore radius must be finite and >= 0 (got " & rustFloat(bore) & ")")

  let z = float(teeth)
  let rp = module * z * 0.5
  let addendum = module
  let dedendum = 1.25 * module
  let ra = rp + addendum
  let rf = fmax(rp - dedendum, 0.1 * rp)
  let alpha = toRadians(pressureAngleDeg)
  let rb = rp * cos(alpha)

  if bore > 0.0 and bore >= rf - 1e-4:
    raise newException(
      DrawingbadgerError,
      "gear: bore radius (" & formatFloat(bore, ffDecimal, 4) &
        ") must be smaller than root radius (" & formatFloat(rf, ffDecimal, 4) & ")")

  let invP = tan(alpha) - alpha
  # Standard circumferential backlash (~0.04 * module) ensures meshing teeth clear.
  let backlashHalfAng = (0.04 * module) / (2.0 * rp)
  let halfToothAng = (PI / (2.0 * z)) - backlashHalfAng
  let halfPitch = PI / z
  let maxHalfAng = halfPitch * 0.92
  let minTipAng = fmin(halfPitch * 0.06, 0.01)

  let invAtR = proc(r: float): float =
    if r <= rb:
      0.0
    else:
      let phi = arccos(clamp(rb / r, -1.0, 1.0))
      tan(phi) - phi
  let rawHalfAng = proc(r: float): float = halfToothAng + invP - invAtR(r)

  let rStart = fmax(rb, rf)
  # Truncate tip radius if flanks would cross.
  var rTip: float
  if rawHalfAng(ra) >= minTipAng:
    rTip = ra
  else:
    var lo = rStart
    var hi = ra
    for _ in 0..<24:
      let mid = 0.5 * (lo + hi)
      if rawHalfAng(mid) >= minTipAng:
        lo = mid
      else:
        hi = mid
    rTip = lo

  let hasRootStep = rf < rb - 1e-6 * module
  let nFlank = if teeth <= 64: 4 else: 3
  var flankSamples: seq[(float, float)] = @[]
  for j in 0..<nFlank:
    let t = float(j) / float(nFlank - 1)
    let r = rStart + t * (rTip - rStart)
    let ang = clamp(rawHalfAng(r), minTipAng, maxHalfAng)
    flankSamples.add((r, ang))
  let rootAng = flankSamples[0][1]
  let tipAng = flankSamples[nFlank - 1][1]
  let emitValleyMid = (halfPitch - rootAng) > 0.015
  let emitTipMid = tipAng > 0.015
  var profile: seq[(float, float)] = @[]

  for k in 0..<teeth:
    let thetaC = 2.0 * PI * float(k) / z
    if emitValleyMid:
      let a = thetaC - halfPitch
      profile.add((rf * cos(a), rf * sin(a)))
    if hasRootStep:
      let a = thetaC - rootAng
      profile.add((rf * cos(a), rf * sin(a)))
    for sample in flankSamples:
      let (r, ang) = sample
      let a = thetaC - ang
      profile.add((r * cos(a), r * sin(a)))
    if emitTipMid:
      profile.add((rTip * cos(thetaC), rTip * sin(thetaC)))
    for j in countdown(flankSamples.len - 1, 0):
      let (r, ang) = flankSamples[j]
      let a = thetaC + ang
      profile.add((r * cos(a), r * sin(a)))
    if hasRootStep:
      let a = thetaC + rootAng
      profile.add((rf * cos(a), rf * sin(a)))

  let hz = height * 0.5
  if bore > 0.0:
    let boreSegs = 32
    var hole: seq[(float, float)] = @[]
    for i in 0..<boreSegs:
      let a = 2.0 * PI * float(i) / float(boreSegs)
      hole.add((bore * cos(a), bore * sin(a)))
    makeExtrude2dWithHoles(profile, @[hole], -hz, hz, opId)
  else:
    makeExtrude2d(profile, -hz, hz, opId)
