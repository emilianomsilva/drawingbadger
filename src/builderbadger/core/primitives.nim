## Watertight, manifold, semantically tagged primitive generators.
##
## Port of `drawingbadger-core/src/primitives.rs`. All primitives follow Z-up
## right-handed coordinates with exact outward winding.

import std/[algorithm, math, options, sequtils, strutils, unicode]
import ./[analytic, boolean, errors, mesh, vecmath]

template tagPlanarFace(mesh: var PolyMesh, fi: int) =
  let nrm = mesh.faceNormal(fi)
  if nrm.lenSq() > 0.5:
    let p0 = mesh.verts[mesh.faces[fi].verts[0]]
    let sid = mesh.addSurface(plane(p0, nrm))
    mesh.faces[fi].surface = some(newSurfaceRef(sid, true))

## Axis-aligned box centered at the origin with dimensions (sx, sy, sz).
func makeBox*(sx, sy, sz: float, opId: uint32): PolyMesh =
  if not sx.isFinite or not sy.isFinite or not sz.isFinite or
      sx <= 1e-9 or sy <= 1e-9 or sz <= 1e-9:
    return newPolyMesh()
  let hx = sx * 0.5
  let hy = sy * 0.5
  let hz = sz * 0.5
  result = newPolyMesh()
  let v = [
    result.addVert(vec3(-hx, -hy, -hz)), # 0
    result.addVert(vec3(hx, -hy, -hz)),  # 1
    result.addVert(vec3(hx, hy, -hz)),   # 2
    result.addVert(vec3(-hx, hy, -hz)),  # 3
    result.addVert(vec3(-hx, -hy, hz)),  # 4
    result.addVert(vec3(hx, -hy, hz)),   # 5
    result.addVert(vec3(hx, hy, hz)),    # 6
    result.addVert(vec3(-hx, hy, hz)),   # 7
  ]
  let sTop = result.addSurface(plane(vec3(0.0, 0.0, hz), Vec3Z))
  let sBot = result.addSurface(plane(vec3(0.0, 0.0, -hz), -Vec3Z))
  let sFront = result.addSurface(plane(vec3(0.0, -hy, 0.0), -Vec3Y))
  let sBack = result.addSurface(plane(vec3(0.0, hy, 0.0), Vec3Y))
  let sLeft = result.addSurface(plane(vec3(-hx, 0.0, 0.0), -Vec3X))
  let sRight = result.addSurface(plane(vec3(hx, 0.0, 0.0), Vec3X))
  let fTop = result.addFace(@[v[4], v[5], v[6], v[7]], opId, some("top"))
  let fBot = result.addFace(@[v[0], v[3], v[2], v[1]], opId, some("bottom"))
  let fFront = result.addFace(@[v[0], v[1], v[5], v[4]], opId, some("front"))
  let fBack = result.addFace(@[v[2], v[3], v[7], v[6]], opId, some("back"))
  let fLeft = result.addFace(@[v[3], v[0], v[4], v[7]], opId, some("left"))
  let fRight = result.addFace(@[v[1], v[2], v[6], v[5]], opId, some("right"))
  result.faces[fTop].surface = some(newSurfaceRef(sTop, true))
  result.faces[fBot].surface = some(newSurfaceRef(sBot, true))
  result.faces[fFront].surface = some(newSurfaceRef(sFront, true))
  result.faces[fBack].surface = some(newSurfaceRef(sBack, true))
  result.faces[fLeft].surface = some(newSurfaceRef(sLeft, true))
  result.faces[fRight].surface = some(newSurfaceRef(sRight, true))

func makeCone*(rBot, rTop, height: float, segsIn: int, opId: uint32): PolyMesh

## Regular N-sided prism (cylinder when segs is large) aligned with Z.
func makeCylinder*(radius, height: float, segs: int, opId: uint32): PolyMesh =
  makeCone(radius, radius, height, segs, opId)

## Cone or frustum aligned with Z, centered at origin.
func makeCone*(rBot, rTop, height: float, segsIn: int, opId: uint32): PolyMesh =
  let segs = clamp(segsIn, 3, 128)
  let hz = height * 0.5
  result = newPolyMesh()

  if not height.isFinite or height <= 1e-9 or not rBot.isFinite or not rTop.isFinite or
      rBot < 0.0 or rTop < 0.0 or (rTop <= 1e-9 and rBot <= 1e-9):
    return newPolyMesh()

  if rTop <= 1e-9:
    let apex = result.addVert(vec3(0.0, 0.0, hz))
    var botRing = newSeqOfCap[int](segs)
    for i in 0..<segs:
      let a = 2.0 * PI * float(i) / float(segs)
      botRing.add(result.addVert(vec3(rBot * cos(a), rBot * sin(a), -hz)))
    var sideSurf: Option[SurfaceRef] = none(SurfaceRef)
    if segs >= MinAnalyticCurvedSegs:
      let semi = arctan(rBot / height)
      sideSurf = some(newSurfaceRef(
        result.addSurface(cone(vec3(0.0, 0.0, hz), -Vec3Z, 0.0, semi)), true))
    for i in 0..<segs:
      let j = (i + 1) mod segs
      let fi = result.addFace(@[botRing[i], botRing[j], apex], opId, some("side"))
      if sideSurf.isSome:
        result.faces[fi].surface = sideSurf
      else:
        tagPlanarFace(result, fi)
    let fb = result.addFace(reversed(botRing), opId, some("bottom"))
    let sb = result.addSurface(plane(vec3(0.0, 0.0, -hz), -Vec3Z))
    result.faces[fb].surface = some(newSurfaceRef(sb, true))
    if result.faces.len >= 64:
      result.addCertificates(true, true)
    return

  if rBot <= 1e-9:
    let apex = result.addVert(vec3(0.0, 0.0, -hz))
    var topRing = newSeqOfCap[int](segs)
    for i in 0..<segs:
      let a = 2.0 * PI * float(i) / float(segs)
      topRing.add(result.addVert(vec3(rTop * cos(a), rTop * sin(a), hz)))
    var sideSurf: Option[SurfaceRef] = none(SurfaceRef)
    if segs >= MinAnalyticCurvedSegs:
      let semi = arctan(rTop / height)
      sideSurf = some(newSurfaceRef(
        result.addSurface(cone(vec3(0.0, 0.0, -hz), Vec3Z, 0.0, semi)), true))
    for i in 0..<segs:
      let j = (i + 1) mod segs
      let fi = result.addFace(@[apex, topRing[j], topRing[i]], opId, some("side"))
      if sideSurf.isSome:
        result.faces[fi].surface = sideSurf
      else:
        tagPlanarFace(result, fi)
    let ft = result.addFace(topRing, opId, some("top"))
    let st = result.addSurface(plane(vec3(0.0, 0.0, hz), Vec3Z))
    result.faces[ft].surface = some(newSurfaceRef(st, true))
    if result.faces.len >= 64:
      result.addCertificates(true, true)
    return

  var botRing = newSeqOfCap[int](segs)
  var topRing = newSeqOfCap[int](segs)
  for i in 0..<segs:
    let a = 2.0 * PI * float(i) / float(segs)
    let (s, c) = (sin(a), cos(a))
    botRing.add(result.addVert(vec3(rBot * c, rBot * s, -hz)))
    topRing.add(result.addVert(vec3(rTop * c, rTop * s, hz)))
  var sideSurf: Option[SurfaceRef] = none(SurfaceRef)
  if segs >= MinAnalyticCurvedSegs:
    if abs(rTop - rBot) <= 1e-12:
      sideSurf = some(newSurfaceRef(
        result.addSurface(cylinder(Vec3Zero, Vec3Z, rBot)), true))
    elif rTop > rBot:
      let semi = arctan((rTop - rBot) / height)
      sideSurf = some(newSurfaceRef(
        result.addSurface(cone(vec3(0.0, 0.0, -hz), Vec3Z, rBot, semi)), true))
    else:
      let semi = arctan((rBot - rTop) / height)
      sideSurf = some(newSurfaceRef(
        result.addSurface(cone(vec3(0.0, 0.0, hz), -Vec3Z, rTop, semi)), true))
  for i in 0..<segs:
    let j = (i + 1) mod segs
    let fi = result.addFace(
      @[botRing[i], botRing[j], topRing[j], topRing[i]], opId, some("side"))
    if sideSurf.isSome:
      result.faces[fi].surface = sideSurf
    else:
      tagPlanarFace(result, fi)
  let fb = result.addFace(reversed(botRing), opId, some("bottom"))
  let sb = result.addSurface(plane(vec3(0.0, 0.0, -hz), -Vec3Z))
  result.faces[fb].surface = some(newSurfaceRef(sb, true))
  let ft = result.addFace(topRing, opId, some("top"))
  let st = result.addSurface(plane(vec3(0.0, 0.0, hz), Vec3Z))
  result.faces[ft].surface = some(newSurfaceRef(st, true))
  if result.faces.len >= 64:
    result.addCertificates(true, true)

## UV sphere centered at origin.
func makeSphere*(radius: float, uSegsIn, vSegsIn: int, opId: uint32): PolyMesh =
  if not radius.isFinite or radius <= 1e-9:
    return newPolyMesh()
  let uSegs = clamp(uSegsIn, 4, 96)
  let vSegs = clamp(vSegsIn, 3, 48)
  result = newPolyMesh()
  let south = result.addVert(vec3(0.0, 0.0, -radius))
  let north = result.addVert(vec3(0.0, 0.0, radius))
  var rings = newSeqOfCap[seq[int]](vSegs - 1)
  for iv in 1..<vSegs:
    let phi = -PI * 0.5 + PI * float(iv) / float(vSegs)
    let (sp, cp) = (sin(phi), cos(phi))
    var ring = newSeqOfCap[int](uSegs)
    for iu in 0..<uSegs:
      let th = 2.0 * PI * float(iu) / float(uSegs)
      let (st, ct) = (sin(th), cos(th))
      ring.add(result.addVert(vec3(radius * cp * ct, radius * cp * st, radius * sp)))
    rings.add(ring)
  # South cap
  for iu in 0..<uSegs:
    let j = (iu + 1) mod uSegs
    discard result.addFace(@[south, rings[0][j], rings[0][iu]], opId, some("surface"))
  # Middle quads
  for ir in 0..<rings.len - 1:
    for iu in 0..<uSegs:
      let j = (iu + 1) mod uSegs
      discard result.addFace(
        @[rings[ir][iu], rings[ir][j], rings[ir + 1][j], rings[ir + 1][iu]],
        opId, some("surface"))
  # North cap
  let last = rings.len - 1
  for iu in 0..<uSegs:
    let j = (iu + 1) mod uSegs
    discard result.addFace(@[north, rings[last][iu], rings[last][j]], opId, some("surface"))
  if uSegs >= MinAnalyticCurvedSegs and vSegs >= 8:
    let sid = result.addSurface(sphere(Vec3Zero, radius))
    let sr = newSurfaceRef(sid, true)
    for f in mitems(result.faces):
      f.surface = some(sr)
  if result.faces.len >= 64:
    result.addCertificates(true, true)

## Torus centered at origin lying in the XY plane.
func makeTorus*(
    majorR, minorR: float, majorSegsIn, minorSegsIn: int, opId: uint32): PolyMesh =
  if not majorR.isFinite or not minorR.isFinite or majorR <= 1e-9 or minorR <= 1e-9:
    return newPolyMesh()
  let majorSegs = clamp(majorSegsIn, 3, 96)
  let minorSegs = clamp(minorSegsIn, 3, 48)
  result = newPolyMesh()
  var rings = newSeqOfCap[seq[int]](majorSegs)
  for i in 0..<majorSegs:
    let u = 2.0 * PI * float(i) / float(majorSegs)
    let (su, cu) = (sin(u), cos(u))
    var ring = newSeqOfCap[int](minorSegs)
    for j in 0..<minorSegs:
      let v = 2.0 * PI * float(j) / float(minorSegs)
      let (sv, cv) = (sin(v), cos(v))
      let r = majorR + minorR * cv
      ring.add(result.addVert(vec3(r * cu, r * su, minorR * sv)))
    rings.add(ring)
  for i in 0..<majorSegs:
    let ni = (i + 1) mod majorSegs
    for j in 0..<minorSegs:
      let nj = (j + 1) mod minorSegs
      discard result.addFace(
        @[rings[i][j], rings[ni][j], rings[ni][nj], rings[i][nj]],
        opId, some("surface"))
  discard result.ensureOutwardWinding()
  if majorSegs >= MinAnalyticCurvedSegs and minorSegs >= 12 and majorR > minorR + 1e-9:
    let sid = result.addSurface(torus(Vec3Zero, Vec3Z, majorR, minorR))
    let sr = newSurfaceRef(sid, true)
    for f in mitems(result.faces):
      f.surface = some(sr)
  if result.faces.len >= 64:
    result.addCertificates(majorR > minorR + 1e-9, true)

# ---------------------------------------------------------------------------
# Polyline sweep rings (shared by tube, sweep, and curves.make_sweep_advanced)
# ---------------------------------------------------------------------------

## A turn with cos(turn/2) below this doubles back on itself.
const MinMiterCos = 1e-6

func rodrigues(v, axis: Vec3, angle: float): Vec3 =
  let (s, c) = (sin(angle), cos(angle))
  v * c + axis.cross(v) * s + axis * (axis.dot(v) * (1.0 - c))

## Adds the cross-section rings of a polyline sweep with miter joints to `m`
## and returns their vertex indices, one ring per path point.
##
## `section(i)` is the 2D cross-section at path point `i`; `path` has at least
## 2 points. Each segment carries a frame, turned from the previous segment's
## by the minimal rotation between their directions, so a straight run never
## twists, even on a non-planar path. Errors name what cannot be built instead
## of returning a folded solid.
proc addSweepRings*(
    m: var PolyMesh,
    path: seq[Vec3],
    closed: bool,
    up: Vec3,
    what: string,
    section: proc(i: int): seq[(float, float)],
): seq[seq[int]] =
  let n = path.len
  let segCount = if closed: n else: n - 1
  var dirs: seq[Vec3] = @[]
  for k in 0..<segCount:
    let d = (path[(k + 1) mod n] - path[k]).normalized
    if d.lenSq < 1e-12:
      raise newException(DrawingbadgerError, what & " path contains duplicate adjacent points")
    dirs.add(d)
  # `normal` turned by the minimal rotation from direction `from` to `to`.
  let turn = proc(normal, fromm, too: Vec3): Option[Vec3] =
    let axis = fromm.cross(too)
    let sinA = axis.len
    let angle = arctan2(sinA, clamp(fromm.dot(too), -1.0, 1.0))
    if sinA > 1e-9:
      some(rodrigues(normal, axis / sinA, angle).normalized)
    else:
      none(Vec3)
  # The first frame is built for the direction at point 0 and turned onto the
  # first segment. On a closed path that direction is `p[1] - p[n-1]`.
  var seed = if closed: (path[1] - path[n - 1]).normalized else: dirs[0]
  if seed.lenSq < 1e-12:
    seed = dirs[0]
  var normal =
    if abs(seed.dot(up)) < 0.9: seed.cross(up).normalized
    else: seed.cross(Vec3X).normalized
  let turnedSeed = turn(normal, seed, dirs[0])
  if turnedSeed.isSome:
    normal = turnedSeed.get
  var binormal = dirs[0].cross(normal).normalized
  var frames: seq[(Vec3, Vec3)] = @[(normal, binormal)]
  for k in 1..<segCount:
    let turned = turn(normal, dirs[k - 1], dirs[k])
    if turned.isSome:
      normal = turned.get
      binormal = dirs[k].cross(normal).normalized
    frames.add((normal, binormal))

  var rings: seq[seq[Vec3]] = @[]
  for i, origin in path:
    # The ring comes from the segment leaving the point; an open path's last
    # point has none.
    let k = if closed or i + 1 < n: i else: i - 1
    var incoming = none(Vec3)
    if closed:
      incoming = some(dirs[(i + n - 1) mod n])
    elif i > 0 and i + 1 < n:
      incoming = some(dirs[i - 1])
    var miter = none(Vec3)
    if incoming.isSome:
      let dIn = incoming.get
      let bisector = dIn + dirs[k]
      if 0.5 * bisector.len < MinMiterCos:
        raise newException(
          DrawingbadgerError,
          what & ": path turns back on itself at (" & rustFloat(origin.x) & ", " & rustFloat(origin.y) &
            ", " & rustFloat(origin.z) & "): a 180-degree turn has no miter joint (widen the U-turn with an extra point)",
        )
      if dIn.cross(dirs[k]).len > 1e-9:
        miter = some(bisector.normalized)
    let (normalK, binormalK) = frames[k]
    let dir = dirs[k]
    var ring: seq[Vec3] = @[]
    for (x, y) in section(i):
      if miter.isNone:
        ring.add(origin + normalK * x + binormalK * y)
      else:
        let planeN = miter.get
        let o = normalK * x + binormalK * y
        ring.add(origin + o - dir * (o.dot(planeN) / dir.dot(planeN)))
    rings.add(ring)

  # A miter that reaches past the far end of its segment makes some
  # cross-section point run backwards along the segment, folding the solid.
  for k in 0..<segCount:
    let (a, b) = (path[k], path[(k + 1) mod n])
    let minRun = 1e-9 * (b - a).len
    var folded = false
    for j in 0..<rings[k].len:
      let (p, q) = (rings[k][j], rings[(k + 1) mod n][j])
      if (q - p).dot(dirs[k]) <= minRun:
        folded = true
        break
    if folded:
      raise newException(
        DrawingbadgerError,
        what & ": the segment from (" & rustFloat(a.x) & ", " & rustFloat(a.y) & ", " & rustFloat(a.z) & ") to (" &
          rustFloat(b.x) & ", " & rustFloat(b.y) & ", " & rustFloat(b.z) &
          ") is too short for the miter joints at its ends, so the sweep self-intersects (lengthen it, soften the turn or shrink the cross-section)",
      )
  for ring in rings:
    var ids: seq[int] = @[]
    for p in ring:
      ids.add(m.addVert(p))
    result.add(ids)

## Extrude a 2D polygon along Z in `[z0, z1]` into a watertight solid.
func makeExtrude2d*(pts2dIn: seq[(float, float)], z0, z1: float, opId: uint32): PolyMesh =
  if pts2dIn.len < 3:
    raise newException(DrawingbadgerError, "extrude_2d requires at least 3 2D points")
  if not z0.isFinite or not z1.isFinite or abs(z1 - z0) <= 1e-9:
    raise newException(
      DrawingbadgerError,
      "extrude_2d requires |z1 - z0| > 0 (got z0=" & rustFloat(z0) & ", z1=" & rustFloat(z1) & ")")
  # Ensure CCW winding in XY.
  var area2 = 0.0
  let n = pts2dIn.len
  for i in 0..<n:
    let (x0, y0) = pts2dIn[i]
    let (x1, y1) = pts2dIn[(i + 1) mod n]
    area2 += x0 * y1 - x1 * y0
  if not area2.isFinite or abs(area2) <= 1e-12:
    raise newException(
      DrawingbadgerError, "extrude_2d requires non-degenerate 2D polygon with positive area")
  var pts = pts2dIn
  if area2 < 0.0:
    reverse(pts)

  result = newPolyMesh()
  var bot: seq[int] = @[]
  var top: seq[int] = @[]
  for (x, y) in pts:
    bot.add(result.addVert(vec3(x, y, z0)))
    top.add(result.addVert(vec3(x, y, z1)))
  for i in 0..<n:
    let j = (i + 1) mod n
    discard result.addFace(@[bot[i], bot[j], top[j], top[i]], opId, some("side"))
  var botRev: seq[int] = @[]
  for i in countdown(n - 1, 0):
    botRev.add(bot[i])
  discard result.addFace(botRev, opId, some("bottom"))
  discard result.addFace(top, opId, some("top"))
  discard result.ensureOutwardWinding()
  for fi in 0..<result.faces.len:
    let fnrm = result.faceNormal(fi)
    if fnrm.lenSq > 0.5:
      let p0 = result.verts[result.faces[fi].verts[0]]
      let sid = result.addSurface(plane(p0, fnrm))
      result.faces[fi].surface = some(newSurfaceRef(sid, true))

## Hollow cylinder / pipe aligned with Z, centered at origin.
func makePipe*(rOut, rIn, height: float, segsIn: int, opId: uint32): PolyMesh =
  if rOut <= 1e-6 or rIn <= 1e-6 or rIn >= rOut - 1e-6:
    raise newException(
      DrawingbadgerError, "pipe requires 0 < r_in (" & rustFloat(rIn) & ") < r_out (" & rustFloat(rOut) & ")")
  if height <= 1e-6:
    raise newException(DrawingbadgerError, "pipe height must be positive")
  let segs = clamp(segsIn, 3, 128)
  let hz = height * 0.5
  result = newPolyMesh()
  var ob: seq[int] = @[]
  var ot: seq[int] = @[]
  var ib: seq[int] = @[]
  var it: seq[int] = @[]
  for i in 0..<segs:
    let a = 2.0 * PI * float(i) / float(segs)
    let (sn, cs) = (sin(a), cos(a))
    ob.add(result.addVert(vec3(rOut * cs, rOut * sn, -hz)))
    ot.add(result.addVert(vec3(rOut * cs, rOut * sn, hz)))
    ib.add(result.addVert(vec3(rIn * cs, rIn * sn, -hz)))
    it.add(result.addVert(vec3(rIn * cs, rIn * sn, hz)))
  let sTop = result.addSurface(plane(vec3(0.0, 0.0, hz), Vec3Z))
  let sBot = result.addSurface(plane(vec3(0.0, 0.0, -hz), -Vec3Z))
  var outerSr = none(SurfaceRef)
  var innerSr = none(SurfaceRef)
  if segs >= MinAnalyticCurvedSegs:
    let so = result.addSurface(cylinder(Vec3Zero, Vec3Z, rOut))
    let si = result.addSurface(cylinder(Vec3Zero, Vec3Z, rIn))
    outerSr = some(newSurfaceRef(so, true))
    innerSr = some(newSurfaceRef(si, false))
  for i in 0..<segs:
    let j = (i + 1) mod segs
    # Outer wall (outward normal).
    let fo = result.addFace(@[ob[i], ob[j], ot[j], ot[i]], opId, some("side"))
    if outerSr.isSome:
      result.faces[fo].surface = outerSr
    else:
      let nrm = result.faceNormal(fo)
      if nrm.lenSq > 0.5:
        let sid = result.addSurface(plane(result.verts[ob[i]], nrm))
        result.faces[fo].surface = some(newSurfaceRef(sid, true))
    # Inner bore (inward normal toward Z axis).
    let fi = result.addFace(@[ib[j], ib[i], it[i], it[j]], opId, some("bore"))
    if innerSr.isSome:
      result.faces[fi].surface = innerSr
    else:
      let nrm = result.faceNormal(fi)
      if nrm.lenSq > 0.5:
        let sid = result.addSurface(plane(result.verts[ib[j]], nrm))
        result.faces[fi].surface = some(newSurfaceRef(sid, true))
    # Top annulus (+Z normal).
    let ft = result.addFace(@[ot[i], ot[j], it[j], it[i]], opId, some("top"))
    result.faces[ft].surface = some(newSurfaceRef(sTop, true))
    # Bottom annulus (-Z normal).
    let fb = result.addFace(@[ob[j], ob[i], ib[i], ib[j]], opId, some("bottom"))
    result.faces[fb].surface = some(newSurfaceRef(sBot, true))
  discard result.ensureOutwardWinding()

## Revolve a 2D (radius, z) profile around the Z axis to form a watertight
## solid of revolution. If the first or last point has radius > 0, it is
## automatically closed to the Z axis at that Z.
func makeRevolve*(profile: seq[(float, float)], segsIn: int, opId: uint32): PolyMesh =
  if profile.len < 2:
    raise newException(DrawingbadgerError, "revolve profile requires at least 2 (r, z) points")
  for i, p in profile:
    if not p[0].isFinite or not p[1].isFinite:
      raise newException(
        DrawingbadgerError, "revolve: profile point " & $i & " (" & rustFloat(p[0]) & ", " & rustFloat(p[1]) &
          ") is not finite")
  for i, p in profile:
    if p[0] < 0.0:
      raise newException(
        DrawingbadgerError,
        "revolve: profile point " & $i & " (" & rustFloat(p[0]) & ", " & rustFloat(p[1]) &
          ") has a negative radius; radii must be >= 0 (the profile is (r, z) on one side of the axis)")
  let segs = clamp(segsIn, 3, 128)
  # Clean consecutive duplicates and build explicit list starting/ending at r=0.
  var pts: seq[(float, float)] = @[]
  for p in profile:
    let r = fmax(p[0], 0.0)
    if pts.len > 0:
      let (pr, pz) = pts[^1]
      if hypot(pr - r, pz - p[1]) < 1e-9:
        continue
    pts.add((r, p[1]))
  if pts.len < 2:
    raise newException(DrawingbadgerError, "revolve profile collapsed to fewer than 2 distinct points")
  let last = pts[^1]
  let closedLoop = hypot(pts[0][0] - last[0], pts[0][1] - last[1]) < 1e-7
  if closedLoop:
    discard pts.pop()
  else:
    if pts[0][0] > 1e-7:
      pts.insert((0.0, pts[0][1]), 0)
    if pts[^1][0] > 1e-7:
      pts.add((0.0, pts[^1][1]))

  result = newPolyMesh()
  var ringPole: seq[int] = @[]     # pole vertex or -1
  var ringCircle: seq[seq[int]] = @[]
  for p in pts:
    let (r, z) = p
    if r <= 1e-7:
      ringPole.add(result.addVert(vec3(0.0, 0.0, z)))
      ringCircle.add(@[])
    else:
      var ring: seq[int] = @[]
      for j in 0..<segs:
        let a = 2.0 * PI * float(j) / float(segs)
        ring.add(result.addVert(vec3(r * cos(a), r * sin(a), z)))
      ringPole.add(-1)
      ringCircle.add(ring)

  let n = ringPole.len
  let segCount = if closedLoop: n else: n - 1
  var bandFaces: seq[(int, int, seq[int])] = @[]
  for i in 0..<segCount:
    let ni = (i + 1) mod n
    var facesI: seq[int] = @[]
    if ringPole[i] >= 0 and ringPole[ni] >= 0:
      discard
    elif ringPole[i] >= 0:
      let pole = ringPole[i]
      let c = ringCircle[ni]
      for j in 0..<segs:
        let nj = (j + 1) mod segs
        facesI.add(result.addFace(@[pole, c[nj], c[j]], opId, some("cap")))
    elif ringPole[ni] >= 0:
      let c = ringCircle[i]
      let pole = ringPole[ni]
      for j in 0..<segs:
        let nj = (j + 1) mod segs
        facesI.add(result.addFace(@[c[j], c[nj], pole], opId, some("cap")))
    else:
      let c0 = ringCircle[i]
      let c1 = ringCircle[ni]
      for j in 0..<segs:
        let nj = (j + 1) mod segs
        facesI.add(result.addFace(@[c0[j], c0[nj], c1[nj], c1[j]], opId, some("profile")))
    if facesI.len > 0:
      bandFaces.add((i, ni, facesI))
  discard result.ensureOutwardWinding()
  if segs >= MinAnalyticCurvedSegs:
    for band in bandFaces:
      let (i, ni, fis) = band
      let (r0, z0) = pts[i]
      let (r1, z1) = pts[ni]
      let dz = z1 - z0
      var dr = r1 - r0
      var surf: Option[AnalyticSurface] = none(AnalyticSurface)
      if abs(dz) <= 1e-9:
        let n0 = result.faceNormal(fis[0])
        let nz = if n0.z >= 0.0: Vec3Z else: -Vec3Z
        surf = some(plane(vec3(0.0, 0.0, z0), nz))
      elif abs(dr) <= 1e-9 and r0 > 1e-7:
        surf = some(cylinder(Vec3Zero, Vec3Z, r0))
      elif abs(dz) > 1e-9 and abs(dr) > 1e-9:
        let semi = arctan(abs(dr) / abs(dz))
        if r1 > r0:
          let axis = if dz > 0.0: Vec3Z else: -Vec3Z
          surf = some(cone(vec3(0.0, 0.0, z0), axis, r0, semi))
        else:
          let axis = if dz > 0.0: -Vec3Z else: Vec3Z
          surf = some(cone(vec3(0.0, 0.0, z1), axis, r1, semi))
      if surf.isSome and surf.get.isValid:
        let c0 = result.faceCentroid(fis[0])
        let fn0 = result.faceNormal(fis[0])
        let sameSense = fn0.dot(surf.get.unitNormal(c0)) >= 0.0
        let sid = result.addSurface(surf.get)
        let sr = newSurfaceRef(sid, sameSense)
        for fi in fis:
          result.faces[fi].surface = some(sr)

## Sweep a circular tube along a 3D polyline using twist-free parallel
## transport frames and miter joints.
proc makeTube*(pointsIn: seq[Vec3], radius: float, ringSegsIn: int, closedIn: bool,
    opId: uint32): PolyMesh =
  if not radius.isFinite or radius <= 1e-9:
    raise newException(DrawingbadgerError, "tube requires radius > 0 (got " & rustFloat(radius) & ")")
  if pointsIn.len < 2:
    raise newException(DrawingbadgerError, "tube requires at least 2 path points")
  if pointsIn.len > 256:
    raise newException(DrawingbadgerError, "tube path exceeds maximum of 256 points")
  for i, p in pointsIn:
    if not p.isFinite:
      raise newException(DrawingbadgerError, "tube: path point " & $i & " is not finite")
  # Repeated consecutive points carry no direction; a path returning to its
  # first point is a closed loop (no caps), not two overlapping ends.
  let sameTolSq = (radius * 1e-6) * (radius * 1e-6)
  var cleaned: seq[Vec3] = @[]
  for p in pointsIn:
    if cleaned.len == 0 or (p - cleaned[^1]).lenSq > sameTolSq:
      cleaned.add(p)
  var closed = closedIn
  if cleaned.len >= 3 and (cleaned[0] - cleaned[^1]).lenSq <= sameTolSq:
    discard cleaned.pop()
    closed = true
  if cleaned.len < 2 or (closed and cleaned.len < 3):
    raise newException(
      DrawingbadgerError,
      "tube: path has only " & $cleaned.len &
        " distinct point(s) after removing repeats (need 2, or 3 for a closed loop)")
  let points = cleaned
  let ringSegs = clamp(ringSegsIn, 6, 64)
  let n = points.len
  var circle: seq[(float, float)] = @[]
  for j in 0..<ringSegs:
    let a = 2.0 * PI * float(j) / float(ringSegs)
    circle.add((radius * cos(a), radius * sin(a)))
  var m = newPolyMesh()
  let rings = addSweepRings(m, points, closed, Vec3Y, "tube",
    proc(_: int): seq[(float, float)] = circle)

  let segCount = if closed: n else: n - 1
  var segFaceRanges: seq[(int, int, Vec3, Vec3)] = @[]
  for i in 0..<segCount:
    let ni = (i + 1) mod n
    let fStart = m.faces.len
    for j in 0..<ringSegs:
      let nj = (j + 1) mod ringSegs
      discard m.addFace(
        @[rings[i][j], rings[ni][j], rings[ni][nj], rings[i][nj]], opId, some("tube"))
    let axis = (points[ni] - points[i]).normalized
    segFaceRanges.add((fStart, m.faces.len, points[i], axis))
  var capStartFi = none((int, int))
  if not closed:
    # Start cap traverses forward, end cap reverse for consistent winding.
    discard m.addFace(rings[0], opId, some("cap_start"))
    var endCap: seq[int] = @[]
    for i in countdown(rings[n - 1].len - 1, 0):
      endCap.add(rings[n - 1][i])
    discard m.addFace(endCap, opId, some("cap_end"))
    capStartFi = some((m.faces.len - 2, m.faces.len - 1))
  discard m.ensureOutwardWinding()
  if hasSelfIntersections(m):
    raise newException(
      DrawingbadgerError,
      "tube: sweep self-intersects (the path folds back or turns tighter than radius " &
        rustFloat(radius) & " allows; widen the turn or reduce r)")
  # Tag each straight cylindrical tube segment and planar caps.
  if ringSegs >= 12:
    for range in segFaceRanges:
      let (fStart, fEnd, orig, axis) = range
      if axis.lenSq > 0.5:
        let sid = m.addSurface(cylinder(orig, axis, radius))
        let sr = newSurfaceRef(sid, true)
        for fi in fStart..<fEnd:
          m.faces[fi].surface = some(sr)
  if capStartFi.isSome:
    for fi in [capStartFi.get[0], capStartFi.get[1]]:
      let fnrm = m.faceNormal(fi)
      if fnrm.lenSq > 0.5:
        let p0 = m.verts[m.faces[fi].verts[0]]
        let sid = m.addSurface(plane(p0, fnrm))
        m.faces[fi].surface = some(newSurfaceRef(sid, true))
  m

## Elliptical arc tube in the XZ plane (handles, arches, hooks).
proc makeArcTube*(
    center: Vec3, rx, rz: float, startDeg, endDeg, tubeR: float,
    arcSegsIn, ringSegsIn: int, opId: uint32): PolyMesh =
  if not tubeR.isFinite or tubeR <= 1e-9:
    raise newException(DrawingbadgerError, "arc_tube requires r > 0 (got " & rustFloat(tubeR) & ")")
  if not rx.isFinite or not rz.isFinite or (abs(rx) <= 1e-9 and abs(rz) <= 1e-9):
    raise newException(
      DrawingbadgerError, "arc_tube requires non-zero rx or rz (got rx=" & rustFloat(rx) & ", rz=" & rustFloat(rz) & ")")
  if not (endDeg - startDeg).isFinite or abs(endDeg - startDeg) <= 1e-6:
    raise newException(DrawingbadgerError, "arc_tube requires non-zero angular span")
  let arcSegs = clamp(arcSegsIn, 4, 128)
  let ringSegs = clamp(ringSegsIn, 6, 64)

  # Exact circular arc in XZ plane: build on the true torus surface.
  let majorR = abs(rx)
  let spanDeg = abs(endDeg - startDeg)
  if abs(rx - rz) <= 1e-6 * fmax(majorR, 1.0) and majorR > tubeR * 1.001 and
      spanDeg < 360.0 - 1e-3:
    var m = newPolyMesh()
    var rings: seq[seq[int]] = @[]
    for i in 0..arcSegs:
      let u = toRadians(startDeg + (endDeg - startDeg) * float(i) / float(arcSegs))
      let (su, cu) = (sin(u), cos(u))
      let radDir = vec3(cu, 0.0, su)
      let ringC = center + radDir * majorR
      var ring: seq[int] = @[]
      for j in 0..<ringSegs:
        let v = 2.0 * PI * float(j) / float(ringSegs)
        let (sv, cv) = (sin(v), cos(v))
        let p = ringC + radDir * (tubeR * cv) + Vec3Y * (tubeR * sv)
        ring.add(m.addVert(p))
      rings.add(ring)
    let wallStart = m.faces.len
    for i in 0..<arcSegs:
      for j in 0..<ringSegs:
        let nj = (j + 1) mod ringSegs
        discard m.addFace(
          @[rings[i][j], rings[i + 1][j], rings[i + 1][nj], rings[i][nj]],
          opId, some("tube"))
    let wallEnd = m.faces.len
    let fs = m.addFace(rings[0], opId, some("cap_start"))
    var endCap: seq[int] = @[]
    for i in countdown(rings[arcSegs].len - 1, 0):
      endCap.add(rings[arcSegs][i])
    let fe = m.addFace(endCap, opId, some("cap_end"))
    discard m.ensureOutwardWinding()
    if arcSegs >= 12 and ringSegs >= 12:
      let sid = m.addSurface(torus(center, Vec3Y, majorR, tubeR))
      let sr = newSurfaceRef(sid, true)
      for fi in wallStart..<wallEnd:
        m.faces[fi].surface = some(sr)
    for fi in [fs, fe]:
      let fnrm = m.faceNormal(fi)
      if fnrm.lenSq > 0.5:
        let p0 = m.verts[m.faces[fi].verts[0]]
        let sid = m.addSurface(plane(p0, fnrm))
        m.faces[fi].surface = some(newSurfaceRef(sid, true))
    return m

  var pts: seq[Vec3] = @[]
  for i in 0..arcSegs:
    let t = toRadians(startDeg + (endDeg - startDeg) * float(i) / float(arcSegs))
    pts.add(vec3(center.x + rx * cos(t), center.y, center.z + rz * sin(t)))
  makeTube(pts, tubeR, ringSegs, false, opId)

## Sweep a 2D profile along a 3D path (miter joints).
proc makeSweep*(profile2d: seq[(float, float)], path: seq[Vec3], closed: bool,
    opId: uint32): PolyMesh =
  if profile2d.len < 3:
    raise newException(DrawingbadgerError, "sweep requires a 2D profile with at least 3 points")
  if path.len < 2:
    raise newException(DrawingbadgerError, "sweep requires a 3D path with at least 2 points")
  for p in profile2d:
    if not p[0].isFinite or not p[1].isFinite:
      raise newException(DrawingbadgerError, "sweep profile contains non-finite coordinates")
  for p in path:
    if not p.isFinite:
      raise newException(DrawingbadgerError, "sweep path contains non-finite coordinates")
  # Ensure CCW profile in 2D.
  var area2 = 0.0
  let np = profile2d.len
  for i in 0..<np:
    let (x0, y0) = profile2d[i]
    let (x1, y1) = profile2d[(i + 1) mod np]
    area2 += x0 * y1 - x1 * y0
  if not area2.isFinite or abs(area2) <= 1e-12:
    raise newException(
      DrawingbadgerError, "sweep requires a non-degenerate 2D profile with non-zero area")
  var prof = profile2d
  if area2 < 0.0:
    reverse(prof)

  let n = path.len
  var m = newPolyMesh()
  let rings = addSweepRings(m, path, closed, Vec3Z, "sweep",
    proc(_: int): seq[(float, float)] = prof)

  let segCount = if closed: n else: n - 1
  for i in 0..<segCount:
    let ni = (i + 1) mod n
    for j in 0..<np:
      let nj = (j + 1) mod np
      discard m.addFace(
        @[rings[i][j], rings[ni][j], rings[ni][nj], rings[i][nj]], opId, some("sweep"))
  if not closed:
    discard m.addFace(rings[0], opId, some("cap_start"))
    var endCap: seq[int] = @[]
    for i in countdown(rings[n - 1].len - 1, 0):
      endCap.add(rings[n - 1][i])
    discard m.addFace(endCap, opId, some("cap_end"))
  discard m.ensureOutwardWinding()
  m

# ---------------------------------------------------------------------------
# Loft / sheet / thread / text
# ---------------------------------------------------------------------------

## Resample a closed 2D CCW polygon uniformly by perimeter arc-length to `n`
## vertices, phase-aligned so vertex 0 stays at the original index 0.
proc resampleClosed2d(ptsRaw: seq[(float, float)], n: int): seq[(float, float)] =
  if ptsRaw.len < 3:
    raise newException(DrawingbadgerError, "loft profile requires at least 3 2D points")
  for p in ptsRaw:
    if not p[0].isFinite or not p[1].isFinite:
      raise newException(DrawingbadgerError, "loft profile contains non-finite coordinates")
  var area2 = 0.0
  let m = ptsRaw.len
  for i in 0..<m:
    let (x0, y0) = ptsRaw[i]
    let (x1, y1) = ptsRaw[(i + 1) mod m]
    area2 += x0 * y1 - x1 * y0
  var pts = ptsRaw
  if area2 < 0.0:
    var rev: seq[(float, float)] = @[]
    for i in countdown(ptsRaw.len - 1, 0):
      rev.add(ptsRaw[i])
    # rotate_right(1)
    if rev.len > 0:
      let last = rev[^1]
      for i in countdown(rev.len - 1, 1):
        rev[i] = rev[i - 1]
      rev[0] = last
    pts = rev
  var cum = newSeq[float](m + 1)
  var total = 0.0
  cum[0] = total
  for i in 0..<m:
    let a = pts[i]
    let b = pts[(i + 1) mod m]
    total += hypot(b[0] - a[0], b[1] - a[1])
    cum[i + 1] = total
  if total < 1e-9:
    raise newException(DrawingbadgerError, "loft profile has zero perimeter")
  var sampled: seq[(float, float)] = @[]
  var seg = 0
  for k in 0..<n:
    let target = total * float(k) / float(n)
    while seg + 1 < m and cum[seg + 1] < target:
      inc seg
    let s0 = cum[seg]
    let s1 = cum[seg + 1]
    let t = if s1 - s0 > 1e-12: (target - s0) / (s1 - s0) else: 0.0
    let a = pts[seg]
    let b = pts[(seg + 1) mod m]
    sampled.add((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
  sampled

## Cyclically rotate `curr` to minimize centered squared correspondence
## distance to `prev` (translation-invariant, twist-free).
proc alignRingToPrev(prev: seq[(float, float)], curr: var seq[(float, float)]) =
  let n = prev.len
  if n == 0 or curr.len != n:
    return
  let invN = 1.0 / float(n)
  var px = 0.0
  var py = 0.0
  var cx = 0.0
  var cy = 0.0
  for i in 0..<n:
    px += prev[i][0]
    py += prev[i][1]
    cx += curr[i][0]
    cy += curr[i][1]
  px *= invN
  py *= invN
  cx *= invN
  cy *= invN

  var bestShift = 0
  var bestCost = Inf
  for shift in 0..<n:
    var cost = 0.0
    for i, pv in prev:
      let j = (i + shift) mod n
      let dx = (curr[j][0] - cx) - (pv[0] - px)
      let dy = (curr[j][1] - cy) - (pv[1] - py)
      cost += dx * dx + dy * dy
      if cost >= bestCost:
        break
    if cost < bestCost - 1e-12:
      bestCost = cost
      bestShift = shift
  # rotate_left(bestShift)
  if bestShift > 0 and n > 0:
    var rotated = newSeq[(float, float)](n)
    for i in 0..<n:
      rotated[i] = curr[(i + bestShift) mod n]
    curr = rotated

proc makeLoftExt*(
    sections: seq[(float, seq[(float, float)])],
    segsIn: int,
    thickness: float,
    align: bool,
    opId: uint32,
): PolyMesh

## Watertight loft interpolating arbitrary 2D cross-section polygons across
## elevations `(z, poly2d)`.
proc makeLoft*(sections: seq[(float, seq[(float, float)])], segs: int,
    opId: uint32): PolyMesh =
  makeLoftExt(sections, segs, 0.0, true, opId)

## Extended watertight loft supporting cyclic ring alignment and open-ended
## thin-walled hollow shells (`thickness > 0`).
proc makeLoftExt*(
    sections: seq[(float, seq[(float, float)])],
    segsIn: int,
    thickness: float,
    align: bool,
    opId: uint32,
): PolyMesh =
  if sections.len < 2:
    raise newException(DrawingbadgerError, "loft requires at least 2 (z, profile) sections")
  if not thickness.isFinite or thickness < 0.0:
    raise newException(
      DrawingbadgerError, "loft thickness must be finite and >= 0 (got " & rustFloat(thickness) & ")")
  for s in sections:
    if not s[0].isFinite:
      raise newException(DrawingbadgerError, "loft section z elevation must be finite")
  let segs = clamp(segsIn, 8, 128)
  var ordered = sections
  ordered.sort(proc(a, b: (float, seq[(float, float)])): int = totalCmp(a[0], b[0]))
  for i in 1..<ordered.len:
    if ordered[i - 1][0] == ordered[i][0]:
      raise newException(
        DrawingbadgerError,
        "loft requires distinct section elevations (z=" & rustFloat(ordered[i][0]) & " is repeated)")

  var rings2d: seq[(float, seq[(float, float)])] = @[]
  for sec in ordered:
    let z = sec[0]
    var resampled = resampleClosed2d(sec[1], segs)
    if align and rings2d.len > 0:
      alignRingToPrev(rings2d[^1][1], resampled)
    rings2d.add((z, resampled))

  if thickness > 1e-9:
    let nRings = rings2d.len
    var outerPts: seq[seq[Vec3]] = @[]
    for (z, ring) in rings2d:
      var pts: seq[Vec3] = @[]
      for p in ring:
        pts.add(vec3(p[0], p[1], z))
      outerPts.add(pts)

    # Smooth outward vertex normals from all incident outer quads.
    var normals = newSeq[seq[Vec3]](nRings)
    for s in 0..<nRings:
      normals[s] = newSeq[Vec3](segs)
    for s in 0..<nRings - 1:
      for i in 0..<segs:
        let j = (i + 1) mod segs
        let p00 = outerPts[s][i]
        let p01 = outerPts[s][j]
        let p11 = outerPts[s + 1][j]
        let p10 = outerPts[s + 1][i]
        let nTri1 = (p01 - p00).cross(p11 - p00)
        let nTri2 = (p11 - p00).cross(p10 - p00)
        let qn = nTri1 + nTri2
        if qn.lenSq > 1e-24:
          normals[s][i] = normals[s][i] + qn
          normals[s][j] = normals[s][j] + qn
          normals[s + 1][j] = normals[s + 1][j] + qn
          normals[s + 1][i] = normals[s + 1][i] + qn

    var m = newPolyMesh()
    var outerIdx: seq[seq[int]] = @[]
    var innerIdx: seq[seq[int]] = @[]
    for s in 0..<nRings:
      var cx = 0.0
      var cy = 0.0
      for p in outerPts[s]:
        cx += p.x
        cy += p.y
      cx /= float(segs)
      cy /= float(segs)
      var oRing: seq[int] = @[]
      var iRing: seq[int] = @[]
      for i in 0..<segs:
        let p = outerPts[s][i]
        var n = normals[s][i]
        if n.lenSq <= 1e-24:
          n = vec3(p.x - cx, p.y - cy, 0.0)
        let unitN = if n.lenSq > 1e-24: n.normalized else: Vec3X
        oRing.add(m.addVert(p))
        iRing.add(m.addVert(p - unitN * thickness))
      outerIdx.add(oRing)
      innerIdx.add(iRing)

    for s in 0..<nRings - 1:
      for i in 0..<segs:
        let j = (i + 1) mod segs
        discard m.addFace(
          @[outerIdx[s][i], outerIdx[s][j], outerIdx[s + 1][j], outerIdx[s + 1][i]],
          opId, some("loft"))
        discard m.addFace(
          @[innerIdx[s][i], innerIdx[s + 1][i], innerIdx[s + 1][j], innerIdx[s][j]],
          opId, some("inner"))
    let last = nRings - 1
    for i in 0..<segs:
      let j = (i + 1) mod segs
      discard m.addFace(
        @[outerIdx[0][i], innerIdx[0][i], innerIdx[0][j], outerIdx[0][j]],
        opId, some("bottom"))
      discard m.addFace(
        @[outerIdx[last][i], outerIdx[last][j], innerIdx[last][j], innerIdx[last][i]],
        opId, some("top"))
    discard m.ensureOutwardWinding()
    return m

  var m = newPolyMesh()
  var rings: seq[seq[int]] = @[]
  for (z, resampled) in rings2d:
    var ring: seq[int] = @[]
    for p in resampled:
      ring.add(m.addVert(vec3(p[0], p[1], z)))
    rings.add(ring)
  for s in 0..<rings.len - 1:
    for i in 0..<segs:
      let j = (i + 1) mod segs
      discard m.addFace(
        @[rings[s][i], rings[s][j], rings[s + 1][j], rings[s + 1][i]], opId, some("loft"))
  var botRev: seq[int] = @[]
  for i in countdown(rings[0].len - 1, 0):
    botRev.add(rings[0][i])
  discard m.addFace(botRev, opId, some("bottom"))
  discard m.addFace(rings[^1], opId, some("top"))
  discard m.ensureOutwardWinding()
  m

## Watertight thickened 3D parametric surface sheet from a `rows x cols` grid.
## `wrapU == false` emits an open-edged sealed patch (genus 0); `wrapU == true`
## wraps around the U columns (genus 1).
proc makeSheet*(grid: seq[seq[Vec3]], thickness: float, wrapU: bool,
    opId: uint32): PolyMesh =
  let rows = grid.len
  if rows < 2:
    raise newException(DrawingbadgerError, "sheet requires at least 2 rows of 3D points")
  let cols = grid[0].len
  let minCols = if wrapU: 3 else: 2
  if cols < minCols:
    raise newException(
      DrawingbadgerError, "sheet requires at least " & $minCols & " columns per row (got " &
        $cols & ")")
  if rows * cols > 65_536:
    raise newException(
      DrawingbadgerError, "sheet grid too large (" & $rows & "x" & $cols & " > 65536 vertices)")
  for r, row in grid:
    if row.len != cols:
      raise newException(
        DrawingbadgerError, "sheet row " & $r & " has " & $row.len &
          " points, expected uniform " & $cols)
    for p in row:
      if not p.x.isFinite or not p.y.isFinite or not p.z.isFinite:
        raise newException(DrawingbadgerError, "sheet grid contains non-finite coordinates")
  if not thickness.isFinite or thickness <= 1e-6:
    raise newException(
      DrawingbadgerError, "sheet thickness must be finite and > 0 (got " & rustFloat(thickness) & ")")

  let nU = if wrapU: cols else: cols - 1
  var normals = newSeq[seq[Vec3]](rows)
  for r in 0..<rows:
    normals[r] = newSeq[Vec3](cols)
  for r in 0..<rows - 1:
    for c in 0..<nU:
      let cn = (c + 1) mod cols
      let p00 = grid[r][c]
      let p01 = grid[r][cn]
      let p11 = grid[r + 1][cn]
      let p10 = grid[r + 1][c]
      let qn = (p01 - p00).cross(p11 - p00) + (p11 - p00).cross(p10 - p00)
      if qn.lenSq > 1e-24:
        normals[r][c] = normals[r][c] + qn
        normals[r][cn] = normals[r][cn] + qn
        normals[r + 1][cn] = normals[r + 1][cn] + qn
        normals[r + 1][c] = normals[r + 1][c] + qn

  var anyValidN = Vec3Z
  block findValid:
    for row in normals:
      for n in row:
        if n.lenSq > 1e-24:
          anyValidN = n.normalized
          break findValid

  let halfT = 0.5 * thickness
  var m = newPolyMesh()
  var front = newSeq[seq[int]](rows)
  var back = newSeq[seq[int]](rows)
  for r in 0..<rows:
    front[r] = newSeq[int](cols)
    back[r] = newSeq[int](cols)
  for r in 0..<rows:
    for c in 0..<cols:
      var n: Vec3
      if normals[r][c].lenSq > 1e-24:
        n = normals[r][c].normalized
      else:
        var fb = Vec3Zero
        for delta in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
          let nr = r + delta[0]
          let nc = c + delta[1]
          if nr >= 0 and nr < rows and nc >= 0 and nc < cols:
            let cand = normals[nr][nc]
            if cand.lenSq > 1e-24:
              fb = fb + cand.normalized
        n = if fb.lenSq > 1e-24: fb.normalized else: anyValidN
      let p = grid[r][c]
      front[r][c] = m.addVert(p + n * halfT)
      back[r][c] = m.addVert(p - n * halfT)

  for r in 0..<rows - 1:
    for c in 0..<nU:
      let cn = (c + 1) mod cols
      discard m.addFace(
        @[front[r][c], front[r][cn], front[r + 1][cn], front[r + 1][c]], opId, some("front"))
      discard m.addFace(
        @[back[r][c], back[r + 1][c], back[r + 1][cn], back[r][cn]], opId, some("back"))

  let lastR = rows - 1
  for c in 0..<nU:
    let cn = (c + 1) mod cols
    discard m.addFace(
      @[front[0][c], back[0][c], back[0][cn], front[0][cn]], opId, some("rim"))
    discard m.addFace(
      @[front[lastR][c], front[lastR][cn], back[lastR][cn], back[lastR][c]],
      opId, some("rim"))

  if not wrapU:
    let lastC = cols - 1
    for r in 0..<rows - 1:
      discard m.addFace(
        @[front[r][0], front[r + 1][0], back[r + 1][0], back[r][0]], opId, some("rim"))
      discard m.addFace(
        @[front[r][lastC], back[r][lastC], back[r + 1][lastC], front[r + 1][lastC]],
        opId, some("rim"))
  discard m.ensureOutwardWinding()
  m

const
  ## Rings per pitch that `makeThread` keeps for the trapezoid profile.
  ThreadRingsPerPitch* = 8
  ## Upper bound on thread rings.
  ThreadMaxRings* = 2048

## Number of z rings `makeThread` uses.
func threadRingCount*(turns: float): int =
  clamp(int(ceil(turns * float(ThreadRingsPerPitch))), 8, ThreadMaxRings)

## Watertight 3D-printable helical screw thread shaft aligned with Z
## (`z in [0, pitch*turns]`) with entry/exit runout tapers.
func makeThread*(rMinor, rMajor, pitch, turns: float, segsPerTurnIn: int,
    opId: uint32): PolyMesh =
  if not rMinor.isFinite or not rMajor.isFinite or rMinor <= 1e-5 or
      rMajor <= rMinor + 1e-5:
    raise newException(DrawingbadgerError, "thread requires finite 0 < r_minor < r_major")
  if not pitch.isFinite or not turns.isFinite or pitch <= 1e-5 or turns <= 0.25:
    raise newException(DrawingbadgerError, "thread requires finite pitch > 0 and turns > 0.25")
  if not (pitch * turns).isFinite or pitch * turns > 1e9 or rMajor > 1e9:
    raise newException(DrawingbadgerError, "thread dimensions exceed finite geometric bounds")
  let segs = clamp(segsPerTurnIn, 12, 96)
  let height = pitch * turns
  let nRings = threadRingCount(turns)
  let depth = rMajor - rMinor

  var m = newPolyMesh()
  var rings: seq[seq[int]] = @[]
  for ir in 0..nRings:
    let u = float(ir) / float(nRings)
    let z = u * height
    # Smooth entry/exit fade over the first & last 0.35 pitch.
    let fadeLo = clamp(z / (0.35 * pitch), 0.0, 1.0)
    let fadeHi = clamp((height - z) / (0.35 * pitch), 0.0, 1.0)
    let fade = fmin(fadeLo, fadeHi)
    var ring: seq[int] = @[]
    for j in 0..<segs:
      let frac = float(j) / float(segs)
      let a = 2.0 * PI * frac
      var phase = (z / pitch) - frac
      phase = phase - floor(phase) # rem_euclid(1.0)
      # Trapezoidal thread profile: root flat -> flank -> crest flat -> flank.
      var wave: float
      if phase < 0.12: wave = 0.0
      elif phase < 0.44: wave = (phase - 0.12) / 0.32
      elif phase < 0.56: wave = 1.0
      elif phase < 0.88: wave = 1.0 - (phase - 0.56) / 0.32
      else: wave = 0.0
      let r = rMinor + depth * wave * fade
      ring.add(m.addVert(vec3(r * cos(a), r * sin(a), z)))
    rings.add(ring)

  for ir in 0..<nRings:
    for j in 0..<segs:
      let nj = (j + 1) mod segs
      discard m.addFace(
        @[rings[ir][j], rings[ir][nj], rings[ir + 1][nj], rings[ir + 1][j]],
        opId, some("thread"))
  var botRev: seq[int] = @[]
  for i in countdown(rings[0].len - 1, 0):
    botRev.add(rings[0][i])
  discard m.addFace(botRev, opId, some("bottom"))
  discard m.addFace(rings[^1], opId, some("top"))
  discard m.ensureOutwardWinding()
  m

## 5x7 block font used by `makeText3d` (uppercase ASCII only).
func glyphFor(ch: char): array[7, uint8] =
  case ch.toUpperAscii
  of 'A': [0b01110'u8, 0b10001'u8, 0b10001'u8, 0b11111'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8]
  of 'B': [0b11110'u8, 0b10001'u8, 0b10001'u8, 0b11110'u8, 0b10001'u8, 0b10001'u8, 0b11110'u8]
  of 'C': [0b01111'u8, 0b10000'u8, 0b10000'u8, 0b10000'u8, 0b10000'u8, 0b10000'u8, 0b01111'u8]
  of 'D': [0b11110'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b11110'u8]
  of 'E': [0b11111'u8, 0b10000'u8, 0b10000'u8, 0b11110'u8, 0b10000'u8, 0b10000'u8, 0b11111'u8]
  of 'F': [0b11111'u8, 0b10000'u8, 0b10000'u8, 0b11110'u8, 0b10000'u8, 0b10000'u8, 0b10000'u8]
  of 'G': [0b01111'u8, 0b10000'u8, 0b10000'u8, 0b10111'u8, 0b10001'u8, 0b10001'u8, 0b01110'u8]
  of 'H': [0b10001'u8, 0b10001'u8, 0b10001'u8, 0b11111'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8]
  of 'I': [0b11111'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8, 0b11111'u8]
  of 'J': [0b00111'u8, 0b00010'u8, 0b00010'u8, 0b00010'u8, 0b10010'u8, 0b10010'u8, 0b01100'u8]
  of 'K': [0b10001'u8, 0b10010'u8, 0b10100'u8, 0b11000'u8, 0b10100'u8, 0b10010'u8, 0b10001'u8]
  of 'L': [0b10000'u8, 0b10000'u8, 0b10000'u8, 0b10000'u8, 0b10000'u8, 0b10000'u8, 0b11111'u8]
  of 'M': [0b10001'u8, 0b11011'u8, 0b10101'u8, 0b10101'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8]
  of 'N': [0b10001'u8, 0b11001'u8, 0b10101'u8, 0b10011'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8]
  of 'O': [0b01110'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b01110'u8]
  of 'P': [0b11110'u8, 0b10001'u8, 0b10001'u8, 0b11110'u8, 0b10000'u8, 0b10000'u8, 0b10000'u8]
  of 'Q': [0b01110'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10101'u8, 0b10010'u8, 0b01101'u8]
  of 'R': [0b11110'u8, 0b10001'u8, 0b10001'u8, 0b11110'u8, 0b10100'u8, 0b10010'u8, 0b10001'u8]
  of 'S': [0b01111'u8, 0b10000'u8, 0b10000'u8, 0b01110'u8, 0b00001'u8, 0b00001'u8, 0b11110'u8]
  of 'T': [0b11111'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8]
  of 'U': [0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b01110'u8]
  of 'V': [0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b01010'u8, 0b00100'u8]
  of 'W': [0b10001'u8, 0b10001'u8, 0b10001'u8, 0b10101'u8, 0b10101'u8, 0b11011'u8, 0b10001'u8]
  of 'X': [0b10001'u8, 0b10001'u8, 0b01010'u8, 0b00100'u8, 0b01010'u8, 0b10001'u8, 0b10001'u8]
  of 'Y': [0b10001'u8, 0b10001'u8, 0b01010'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8]
  of 'Z': [0b11111'u8, 0b00001'u8, 0b00010'u8, 0b00100'u8, 0b01000'u8, 0b10000'u8, 0b11111'u8]
  of '0': [0b01110'u8, 0b10001'u8, 0b10011'u8, 0b10101'u8, 0b11001'u8, 0b10001'u8, 0b01110'u8]
  of '1': [0b00100'u8, 0b01100'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8, 0b00100'u8, 0b01110'u8]
  of '2': [0b01110'u8, 0b10001'u8, 0b00001'u8, 0b00110'u8, 0b01000'u8, 0b10000'u8, 0b11111'u8]
  of '3': [0b11110'u8, 0b00001'u8, 0b00001'u8, 0b01110'u8, 0b00001'u8, 0b00001'u8, 0b11110'u8]
  of '4': [0b10010'u8, 0b10010'u8, 0b10010'u8, 0b11111'u8, 0b00010'u8, 0b00010'u8, 0b00010'u8]
  of '5': [0b11111'u8, 0b10000'u8, 0b11110'u8, 0b00001'u8, 0b00001'u8, 0b10001'u8, 0b01110'u8]
  of '6': [0b01110'u8, 0b10000'u8, 0b11110'u8, 0b10001'u8, 0b10001'u8, 0b10001'u8, 0b01110'u8]
  of '7': [0b11111'u8, 0b00001'u8, 0b00010'u8, 0b00100'u8, 0b01000'u8, 0b01000'u8, 0b01000'u8]
  of '8': [0b01110'u8, 0b10001'u8, 0b10001'u8, 0b01110'u8, 0b10001'u8, 0b10001'u8, 0b01110'u8]
  of '9': [0b01110'u8, 0b10001'u8, 0b10001'u8, 0b01111'u8, 0b00001'u8, 0b00001'u8, 0b01110'u8]
  of '-': [0b00000'u8, 0b00000'u8, 0b00000'u8, 0b11111'u8, 0b00000'u8, 0b00000'u8, 0b00000'u8]
  of '.': [0b00000'u8, 0b00000'u8, 0b00000'u8, 0b00000'u8, 0b00000'u8, 0b01100'u8, 0b01100'u8]
  of '_': [0b00000'u8, 0b00000'u8, 0b00000'u8, 0b00000'u8, 0b00000'u8, 0b00000'u8, 0b11111'u8]
  of ':': [0b00000'u8, 0b00100'u8, 0b00100'u8, 0b00000'u8, 0b00100'u8, 0b00100'u8, 0b00000'u8]
  else: [0'u8, 0, 0, 0, 0, 0, 0]

## Watertight 3D extruded block-stroke typography centered in XY, resting on
## z in [0, depth]. Supports A-Z, 0-9, '-', '.', '_', ':' and spaces.
## Glyph of a rune: ASCII goes through the 5x7 font, everything else is blank.
func glyphForRune(r: Rune): array[7, uint8] =
  if int(r) <= 126: glyphFor(char(int(r)))
  else: [0'u8, 0, 0, 0, 0, 0, 0]

## Rust `char::is_control` (the Cc category).
func isControlRune(r: Rune): bool =
  let v = int(r)
  v <= 0x1F or (v >= 0x7F and v <= 0x9F)

## Rust `char::escape_default`.
func escapeDefaultRune(r: Rune): string =
  let v = int(r)
  case v
  of 0x09: "\\t"
  of 0x0D: "\\r"
  of 0x0A: "\\n"
  of 0x5C: "\\\\"
  of 0x27: "\\'"
  of 0x22: "\\\""
  else:
    if v >= 0x20 and v <= 0x7E:
      $char(v)
    else:
      var hex = toHex(v).toLowerAscii
      # Rust prints the shortest hex form (`\u{1}`, not `\u{0000...1}`).
      while hex.len > 1 and hex[0] == '0':
        hex = hex[1..^1]
      "\\u{" & hex & "}"

proc makeText3d*(text: string, height, depth: float, opId: uint32): PolyMesh =
  if text.strip().len == 0:
    raise newException(DrawingbadgerError, "text3d requires non-empty text")
  if text.runeLen > 64:
    raise newException(DrawingbadgerError, "text3d exceeds maximum of 64 characters")
  if not height.isFinite or not depth.isFinite or height <= 1e-5 or depth <= 1e-5:
    raise newException(DrawingbadgerError, "text3d height and depth must be positive")

  # Iterate Unicode scalar values, exactly like Rust's `text.chars()`.
  var chars: seq[Rune] = @[]
  for ch in text.runes:
    chars.add ch
  # A character outside the built-in 5x7 font would render as a blank cell:
  # refuse it by name instead of silently dropping part of the text.
  const blankGlyph = [0'u8, 0, 0, 0, 0, 0, 0]
  var unsupported: seq[Rune] = @[]
  for ch in chars:
    if ch != Rune(' ') and glyphForRune(ch) == blankGlyph and ch notin unsupported:
      unsupported.add(ch)
  if unsupported.len > 0:
    var list: seq[string] = @[]
    for c in unsupported:
      if isControlRune(c):
        list.add("'" & escapeDefaultRune(c) & "'")
      else:
        list.add("'" & $c & "'")
    raise newException(
      DrawingbadgerError,
      "text3d: unsupported character(s) " & list.join(" ") &
        " (the built-in font has A-Z, 0-9, space and - . _ : only)")

  let cell = height / 7.0
  let pitchX = cell * 6.0
  let totalW = float(chars.len) * pitchX - cell
  let xOff = -0.5 * totalW
  let yOff = -0.5 * height

  var outp = newPolyMesh()
  let gap = cell * 0.04
  for ci, ch in chars:
    let rows = glyphForRune(ch)
    let gx = xOff + float(ci) * pitchX
    for ry, bits in rows:
      var col = 0
      while col < 5:
        if ((bits shr (4 - col)) and 1) == 0:
          inc col
          continue
        let start = col
        while col < 5 and ((bits shr (4 - col)) and 1) != 0:
          inc col
        let runW = float(col - start) * cell - gap
        let barH = cell - gap
        let cx = gx + (float(start) + 0.5 * float(col - start)) * cell
        let cy = yOff + (float(6 - ry) + 0.5) * cell
        var bar = makeBox(runW, barH, depth, opId)
        bar.translate(vec3(cx, cy, depth * 0.5))
        outp.appendMesh(bar)
  if outp.faces.len == 0:
    raise newException(DrawingbadgerError, "text3d produced no visible glyphs")
  outp.tagAllFaces("text")
  outp

# ---------------------------------------------------------------------------
# 2D polygon extrusion with holes + involute spur gear
# (moved from curves.nim: they are primitive generators built on the
# ear-clip triangulation below, and primitives.rs parity puts them here)
# ---------------------------------------------------------------------------

type
  Point2d* = (float, float)
  HoleLoop2d* = (seq[Point2d], seq[int])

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
