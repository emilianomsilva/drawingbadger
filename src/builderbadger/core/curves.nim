## Curves & 2D Sketch Extrusion with Holes.
##
## Port of `drawingbadger-core/src/curves.rs`:
## - Bezier & clamped uniform B-Spline / NURBS 3D curve evaluators (Cox-de Boor)
## - Variable-scale & twist 3D rail sweep (`makeSweepAdvanced`)
##
## The 2D polygon extrusion with holes (`makeExtrude2dWithHoles`), its
## ear-clip triangulation helpers and `makeGear` live in `primitives.nim`
## (primitive generators, like their Rust counterparts); they are
## re-exported below so existing `curves` importers keep working.

import std/[algorithm, math, options]
import ./[errors, mesh, primitives, vecmath]

export primitives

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


