## Watertight, manifold, semantically tagged primitive generators.
##
## Port of `sculta-core/src/primitives.rs`. All primitives follow Z-up
## right-handed coordinates with exact outward winding. Currently ported:
## box, cone/cylinder, sphere, torus. Revolve/loft/sweep/pipe/thread/gear/text3d
## are still pending.

import std/[algorithm, math, options]
import ./[analytic, mesh, vecmath]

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
