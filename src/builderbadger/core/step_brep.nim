## Polyhedral-witnessed implicit lifting for analytic B-Rep STEP (AP214).
##
## Port of `drawingbadger-core/src/step_brep.rs`. Drawingbadger's watertight `PolyMesh` is a
## certified topological homotopy witness: each face's optional `SurfaceRef`
## is validated geometrically, faces are clustered across manifold edges into
## B-Rep regions, boundary chains lift to exact `LINE` / `CIRCLE` / `ELLIPSE`
## or C1 Hermite cubic `B_SPLINE_CURVE_WITH_KNOTS`, and every `EDGE_CURVE` is
## shared by exactly two `ORIENTED_EDGE`s of opposite sense - a watertight
## `CLOSED_SHELL` / `MANIFOLD_SOLID_BREP`.

import std/[algorithm, deques, math, options, sets, strutils, tables]
import ./[analytic, mesh, vecmath]

func sortedKeys[K, V](t: Table[K, V]): seq[K] =
  for k in t.keys:
    result.add(k)
  result.sort()

type
  ## Metadata returned when emitting one `MANIFOLD_SOLID_BREP` solid.
  StepSolidInfo* = object
    msbId*: int
    ## `(advancedFaceEntityId, meshMatId)` for every emitted `ADVANCED_FACE`.
    faceMats*: seq[(int, uint16)]

  ## Work triangle with validated canonical surface assignment.
  WorkTri = object
    v: array[3, int]
    surf: Option[SurfaceRef]
    matId: uint16

  ## Connected component of triangles sharing one canonical surface (or one
  ## untagged facet).
  BRepRegion = object
    surf: Option[SurfaceRef]
    tris: seq[int]

  ## Directed maximal boundary chain along a region's perimeter.
  DirChain = object
    ## `[v0, v1, ..., vm]`; closed loops have `vm == v0` and `isClosed`.
    verts: seq[int]
    isClosed: bool
    regLeft: int
    regRight: int

  ## Deduplicated undirected B-Rep edge linking two regions.
  BRepEdge = object
    verts: seq[int]
    isClosed: bool
    regA: int
    regB: int
    stepEdgeCurveId: int

  ## Closed sequence of oriented B-Rep edge indices forming one face bound.
  BRepLoop = object
    ## `(edgeIdx, sameSenseVsCanonicalEdge)`
    edges: seq[(int, bool)]
    ## Representative points for outer-vs-hole area classification.
    samplePts: seq[Vec3]

  StepWriter = ref object
    outp: string
    nextId: int

func alloc(w: StepWriter): int =
  result = w.nextId
  inc w.nextId

func fmtF(x: float, decimals: int): string =
  formatFloat(x, ffDecimal, decimals)

func cleanZero(x: float): float =
  if abs(x) < 1e-13: 0.0 else: x

func point(w: StepWriter, p: Vec3): int =
  let id = w.alloc()
  w.outp.add "#" & $id & "=CARTESIAN_POINT('',(" &
    fmtF(cleanZero(p.x), 8) & "," & fmtF(cleanZero(p.y), 8) & "," &
    fmtF(cleanZero(p.z), 8) & "));\n"
  id

func direction(w: StepWriter, d: Vec3): int =
  let u = if d.lenSq > 1e-24: d.normalized else: Vec3X
  let id = w.alloc()
  w.outp.add "#" & $id & "=DIRECTION('',(" &
    fmtF(cleanZero(u.x), 8) & "," & fmtF(cleanZero(u.y), 8) & "," &
    fmtF(cleanZero(u.z), 8) & "));\n"
  id

func axis2(w: StepWriter, origin, axis, refDir: Vec3): int =
  let a = if axis.lenSq > 1e-24: axis.normalized else: Vec3Z
  let r = orthoRefDir(a, some(refDir))
  let pId = w.point(origin)
  let aId = w.direction(a)
  let rId = w.direction(r)
  let axId = w.alloc()
  w.outp.add "#" & $axId & "=AXIS2_PLACEMENT_3D('',#" & $pId & ",#" & $aId &
    ",#" & $rId & ");\n"
  axId

func vertexPoint(w: StepWriter, p: Vec3): (int, int) =
  let cpId = w.point(p)
  let vpId = w.alloc()
  w.outp.add "#" & $vpId & "=VERTEX_POINT('',#" & $cpId & ");\n"
  (cpId, vpId)

func surface(w: StepWriter, surf: AnalyticSurface): int =
  case surf.kind
  of skPlane:
    let ax = w.axis2(surf.planeOrigin, surf.planeNormal, surf.planeRefDir)
    let id = w.alloc()
    w.outp.add "#" & $id & "=PLANE('',#" & $ax & ");\n"
    id
  of skCylinder:
    let ax = w.axis2(surf.cylOrigin, surf.cylAxis, surf.cylRefDir)
    let id = w.alloc()
    w.outp.add "#" & $id & "=CYLINDRICAL_SURFACE('',#" & $ax & "," &
      fmtF(surf.cylRadius, 10) & ");\n"
    id
  of skCone:
    let ax = w.axis2(surf.coneOrigin, surf.coneAxis, surf.coneRefDir)
    let id = w.alloc()
    w.outp.add "#" & $id & "=CONICAL_SURFACE('',#" & $ax & "," &
      fmtF(surf.coneBaseRadius, 10) & "," & fmtF(surf.coneSemiAngle, 10) & ");\n"
    id
  of skSphere:
    let ax = w.axis2(surf.sphereCenter, surf.sphereAxis, surf.sphereRefDir)
    let id = w.alloc()
    w.outp.add "#" & $id & "=SPHERICAL_SURFACE('',#" & $ax & "," &
      fmtF(surf.sphereRadius, 10) & ");\n"
    id
  of skTorus:
    let ax = w.axis2(surf.torusCenter, surf.torusAxis, surf.torusRefDir)
    let id = w.alloc()
    w.outp.add "#" & $id & "=TOROIDAL_SURFACE('',#" & $ax & "," &
      fmtF(surf.torusMajorRadius, 10) & "," & fmtF(surf.torusMinorRadius, 10) & ");\n"
    id

func lineCurve(w: StepWriter, cpStart: int, pStart, pEnd: Vec3): int =
  let diff = pEnd - pStart
  let dirId = w.direction(diff)
  let vecId = w.alloc()
  w.outp.add "#" & $vecId & "=VECTOR('',#" & $dirId & ",1.0);\n"
  let lineId = w.alloc()
  w.outp.add "#" & $lineId & "=LINE('',#" & $cpStart & ",#" & $vecId & ");\n"
  lineId

func circleCurve(w: StepWriter, center, axis, refDir: Vec3, radius: float): int =
  let ax = w.axis2(center, axis, refDir)
  let id = w.alloc()
  w.outp.add "#" & $id & "=CIRCLE('',#" & $ax & "," & fmtF(radius, 10) & ");\n"
  id

func ellipseCurve(
    w: StepWriter, center, axis, majorDir: Vec3, semiMajor, semiMinor: float): int =
  let ax = w.axis2(center, axis, majorDir)
  let id = w.alloc()
  w.outp.add "#" & $id & "=ELLIPSE('',#" & $ax & "," & fmtF(semiMajor, 10) & "," &
    fmtF(semiMinor, 10) & ");\n"
  id

func bsplineCubicCurve(
    w: StepWriter, ctrlPts: seq[Vec3], knots: seq[float], mults: seq[int], closed: bool): int =
  var cpIds: seq[int] = @[]
  for p in ctrlPts:
    cpIds.add(w.point(p))
  var cpList: seq[string] = @[]
  for id in cpIds:
    cpList.add("#" & $id)
  var multList: seq[string] = @[]
  for m in mults:
    multList.add($m)
  var knotList: seq[string] = @[]
  for u in knots:
    knotList.add(fmtF(u, 10))
  let closedFlag = if closed: ".T." else: ".F."
  let id = w.alloc()
  w.outp.add "#" & $id & "=B_SPLINE_CURVE_WITH_KNOTS('',3,(" & cpList.join(",") &
    "),.UNSPECIFIED.," & closedFlag & ",.F.,(" & multList.join(",") & "),(" &
    knotList.join(",") & "),.UNSPECIFIED.);\n"
  id

func edgeCurve(w: StepWriter, vpStart, vpEnd, curveId: int): int =
  let id = w.alloc()
  w.outp.add "#" & $id & "=EDGE_CURVE('',#" & $vpStart & ",#" & $vpEnd & ",#" &
    $curveId & ",.T.);\n"
  id

func orientedEdge(w: StepWriter, ecId: int, sameSense: bool): int =
  let id = w.alloc()
  let ss = if sameSense: ".T." else: ".F."
  w.outp.add "#" & $id & "=ORIENTED_EDGE('',*,*,#" & $ecId & "," & ss & ");\n"
  id

func edgeLoop(w: StepWriter, oeIds: seq[int]): int =
  let id = w.alloc()
  var list: seq[string] = @[]
  for e in oeIds:
    list.add("#" & $e)
  w.outp.add "#" & $id & "=EDGE_LOOP('',(" & list.join(",") & "));\n"
  id

func vertexLoop(w: StepWriter, vpId: int): int =
  let id = w.alloc()
  w.outp.add "#" & $id & "=VERTEX_LOOP('',#" & $vpId & ");\n"
  id

func faceBound(w: StepWriter, loopId: int, outer: bool): int =
  let id = w.alloc()
  let kw = if outer: "FACE_OUTER_BOUND" else: "FACE_BOUND"
  w.outp.add "#" & $id & "=" & kw & "('',#" & $loopId & ",.T.);\n"
  id

func advancedFace(w: StepWriter, boundIds: seq[int], surfId: int, sameSense: bool): int =
  let id = w.alloc()
  var list: seq[string] = @[]
  for b in boundIds:
    list.add("#" & $b)
  let ss = if sameSense: ".T." else: ".F."
  w.outp.add "#" & $id & "=ADVANCED_FACE('',(" & list.join(",") & "),#" & $surfId &
    "," & ss & ");\n"
  id

func stepEscapeStr*(s: string): string =
  for c in s:
    if c == '\'' or ord(c) < 0x20:
      result.add '_'
    else:
      result.add c

## Maximum legitimate chord sagitta for a `segs >= 16` polyhedral face split
## by CSG: returns `(inward, outward)` tolerances.
func surfaceValidationTol(surf: AnalyticSurface, charLen: float): (float, float) =
  let base = 1e-4 * charLen
  case surf.kind
  of skPlane:
    (base, base)
  of skCylinder:
    (fmax(base, 0.036 * surf.cylRadius), base)
  of skSphere:
    (fmax(base, 0.036 * surf.sphereRadius), base)
  of skCone:
    let effR = fmax(surf.coneBaseRadius, charLen * 0.25 * sin(surf.coneSemiAngle))
    (fmax(base, 0.036 * effR), base)
  of skTorus:
    (fmax(base, 0.036 * (surf.torusMajorRadius + surf.torusMinorRadius)), base)

## Dominant material of a region: most common, ties broken toward the lower id.
func dominantRegionMat(regionTris: seq[int], tris: seq[WorkTri]): uint16 =
  if regionTris.len == 0:
    return 0
  let first = tris[regionTris[0]].matId
  var allSame = true
  for ti in regionTris:
    if tris[ti].matId != first:
      allSame = false
      break
  if allSame:
    return first
  var counts: Table[uint16, int]
  for ti in regionTris:
    counts[tris[ti].matId] = counts.getOrDefault(tris[ti].matId, 0) + 1
  var bestMat = first
  var bestCount = -1
  var keys: seq[uint16] = @[]
  for k in counts.keys:
    keys.add(k)
  keys.sort()
  for k in keys:
    let cnt = counts[k]
    if cnt > bestCount or (cnt == bestCount and k < bestMat):
      bestCount = cnt
      bestMat = k
  bestMat

## Walk the manifold triangle fan of `rl` around vertex `v`, arriving via
## interior edge `(u -> v)`, until hitting the outgoing boundary `(v -> w)`.
func traceFanNext(
    tris: seq[WorkTri],
    halfEdgeTri: Table[(int, int), int],
    triRegion: seq[int],
    rl: int,
    uIn: int,
    v: int,
): Option[int] =
  var u = uIn
  if not halfEdgeTri.hasKey((u, v)):
    return none(int)
  var ti = halfEdgeTri[(u, v)]
  for _ in 0..<256:
    if triRegion[ti] != rl:
      return none(int)
    let tv = tris[ti].v
    var x: int
    if tv[0] == u and tv[1] == v: x = tv[2]
    elif tv[1] == u and tv[2] == v: x = tv[0]
    elif tv[2] == u and tv[0] == v: x = tv[1]
    else: return none(int)
    if not halfEdgeTri.hasKey((x, v)):
      return none(int)
    let twinTi = halfEdgeTri[(x, v)]
    if triRegion[twinTi] != rl:
      return some(x)
    u = x
    ti = twinTi
  none(int)

## Assemble a region's directed B-Rep edge chains into disjoint closed loops.
proc assembleRegionLoops(
    rl: int,
    dirChains: seq[DirChain],
    orientedChains: seq[(int, bool, int, int)],
    snappedVert: Table[int, Vec3],
    m: PolyMesh,
    tris: seq[WorkTri],
    halfEdgeTri: Table[(int, int), int],
    triRegion: seq[int],
): Option[seq[BRepLoop]] =
  let n = dirChains.len
  var used = newSeq[bool](n)
  var startHeToChain: Table[(int, int), int]
  for ci, ch in dirChains:
    startHeToChain[(ch.verts[0], ch.verts[1])] = ci

  var loops: seq[BRepLoop] = @[]
  for startCi in 0..<n:
    if used[startCi]:
      continue
    var loopEdges: seq[(int, bool)] = @[]
    var samplePts: seq[Vec3] = @[]
    let startV = orientedChains[startCi][2]
    var ci = startCi
    while true:
      if used[ci]:
        return none(seq[BRepLoop])
      used[ci] = true
      let (eIdx, ss, _, vEnd) = orientedChains[ci]
      loopEdges.add((eIdx, ss))
      let cv = dirChains[ci].verts
      for k, vi in cv:
        if k + 1 == cv.len:
          continue
        let pt = if snappedVert.hasKey(vi): snappedVert[vi] else: m.verts[vi]
        samplePts.add(pt)
      if vEnd == startV:
        break
      # Find the exact next outgoing half-edge at vEnd by fanning across rl.
      let prevV = cv[^2]
      let nextOpt = traceFanNext(tris, halfEdgeTri, triRegion, rl, prevV, vEnd)
      if nextOpt.isNone:
        return none(seq[BRepLoop])
      let nextV = nextOpt.get
      if not startHeToChain.hasKey((vEnd, nextV)):
        return none(seq[BRepLoop])
      ci = startHeToChain[(vEnd, nextV)]
    loops.add(BRepLoop(edges: loopEdges, samplePts: samplePts))
  some(loops)

## Choose which loop on an `ADVANCED_FACE` is `FACE_OUTER_BOUND`.
func pickOuterLoopIndex(
    surf: AnalyticSurface, sameSense: bool, loops: seq[BRepLoop]): Option[int] =
  if loops.len == 1:
    return some(0)
  if surf.kind == skPlane:
    let normal = surf.planeNormal
    let refDir = surf.planeRefDir
    let origin = surf.planeOrigin
    let n = if sameSense: normal else: -normal
    let uAx = orthoRefDir(n, some(refDir))
    let vAx = n.cross(uAx).normalized
    var bestPos = -1
    var bestArea = 0.0
    for li, lp in loops:
      let m = lp.samplePts.len
      if m < 3:
        continue
      var area2 = 0.0
      for i in 0..<m:
        let a = lp.samplePts[i] - origin
        let b = lp.samplePts[(i + 1) mod m] - origin
        let (ax, ay) = (a.dot(uAx), a.dot(vAx))
        let (bx, by) = (b.dot(uAx), b.dot(vAx))
        area2 += ax * by - ay * bx
      if area2 > 0.0 and (bestPos == -1 or area2 > bestArea):
        bestPos = li
        bestArea = area2
    if bestPos != -1:
      return some(bestPos)
    return some(0)

  # Curved surfaces: pick the loop with the largest spatial span.
  var bestI = 0
  var bestSpan = -1.0
  for li, lp in loops:
    var bb = emptyAabb()
    for p in lp.samplePts:
      bb.includePoint(p)
    let span = if bb.isValid: bb.size.len else: 0.0
    if span > bestSpan:
      bestSpan = span
      bestI = li
  some(bestI)

## Detect an interior singular cone apex (radius == 0) not on any boundary
## edge, so it can be emitted as a `VERTEX_LOOP`.
func findInteriorSingularApex(
    surf: AnalyticSurface,
    regionTris: seq[int],
    tris: seq[WorkTri],
    m: PolyMesh,
    isBrepVert: seq[bool],
    charLen: float,
): Option[Vec3] =
  if surf.kind != skCone:
    return none(Vec3)
  let apex = surf.coneOrigin - surf.coneAxis * (surf.coneBaseRadius / tan(surf.coneSemiAngle))
  let tol = 1e-4 * charLen
  for ti in regionTris:
    for vi in tris[ti].v:
      if not isBrepVert[vi] and (m.verts[vi] - apex).len <= tol:
        return some(apex)
  none(Vec3)

func isPolylineCollinear(poly: seq[Vec3], tol: float): bool =
  if poly.len <= 2:
    return true
  let a = poly[0]
  let b = poly[^1]
  let ab = b - a
  let len = ab.len
  if len <= 1e-12:
    return false
  let dir = ab / len
  for i in 1..<poly.len - 1:
    let d = poly[i] - a
    let perp = d - dir * d.dot(dir)
    if perp.len > tol:
      return false
  true

## Orient a circle/ellipse plane normal `axis` so `poly` progresses CCW.
func orientCcwAxis(center, axis: Vec3, poly: seq[Vec3]): Vec3 =
  let a = axis.normalized
  var signedSweep = 0.0
  for i in 0..<poly.len - 1:
    let r0 = poly[i] - center
    let r1 = poly[i + 1] - center
    signedSweep += r0.cross(r1).dot(a)
  if signedSweep < 0.0: -a else: a

## Verify all points in `poly` lie on a circle `(center, axis, radius)`.
func verifyCirclePoly(
    center, axis: Vec3, radius: float, poly: seq[Vec3], tol: float): bool =
  if not radius.isFinite or radius <= 1e-9:
    return false
  let a = axis.normalized
  for p in poly:
    let d = p - center
    let z = d.dot(a)
    let r = (d - a * z).len
    if not (abs(z) <= tol and abs(r - radius) <= tol):
      return false
  true

## Verify all points in `poly` lie on an ellipse within `tol`.
func verifyEllipsePoly(
    center, axis, majorDir: Vec3,
    semiMajor, semiMinor: float,
    poly: seq[Vec3],
    tol: float,
): bool =
  if not semiMajor.isFinite or not semiMinor.isFinite or semiMinor <= 1e-9 or
      semiMajor < semiMinor - 1e-12:
    return false
  let zAx = axis.normalized
  let xAx = majorDir.normalized
  let yAx = zAx.cross(xAx).normalized
  for p in poly:
    let d = p - center
    let z = d.dot(zAx)
    if abs(z) > tol:
      return false
    let u = d.dot(xAx)
    let v = d.dot(yAx)
    let q = hypot(u / semiMajor, v / semiMinor)
    # Approximate Euclidean radial distance to the ellipse.
    if not (((q - 1.0).abs() * semiMinor) <= tol * 2.0):
      return false
  true

func tryClosedFormCurve(
    w: StepWriter, sa, sb: AnalyticSurface, poly: seq[Vec3], isClosed: bool,
    cpStart: int, tol: float): Option[int]
func liftImplicitHermiteBspline(
    w: StepWriter, sa, sb: AnalyticSurface, poly: seq[Vec3], isClosed: bool,
    charLen, curveTol: float): Option[int]
func sharedRevolutionAxis(
    sa, sb: AnalyticSurface, tol: float): Option[(Vec3, Vec3)]
func exactCoaxialCircle(
    sa, sb: AnalyticSurface, ax, axOrig: Vec3, zHint: float): Option[(float, float)]

## Lift one B-Rep edge chain onto an exact geometric curve entity.
proc liftEdgeCurve(
    w: StepWriter,
    m: PolyMesh,
    verts: seq[int],
    isClosed: bool,
    cpStart: int,
    pStart, pEnd: Vec3,
    surfA, surfB: Option[AnalyticSurface],
    hasUntaggedSide: bool,
    charLen, curveTol: float,
): Option[int] =
  # Both sides untagged -> straight LINE segment.
  if surfA.isNone or surfB.isNone:
    if isClosed or verts.len > 2:
      return none(int)
    return some(w.lineCurve(cpStart, pStart, pEnd))
  let sa = surfA.get
  let sb = surfB.get

  # Polyline with snapped endpoints and original interior witnesses.
  var poly: seq[Vec3] = @[]
  for k, vi in verts:
    if k == 0:
      poly.add(pStart)
    elif k + 1 == verts.len:
      poly.add(pEnd)
    else:
      poly.add(m.verts[vi])

  # 1. Plane ∩ Plane -> LINE (if collinear).
  if sa.kind == skPlane and sb.kind == skPlane:
    if not isClosed and isPolylineCollinear(poly, curveTol):
      return some(w.lineCurve(cpStart, pStart, pEnd))
    return none(int)

  # 2. Closed-form analytic intersection (LINE / CIRCLE / ELLIPSE).
  let cf = tryClosedFormCurve(w, sa, sb, poly, isClosed, cpStart, curveTol)
  if cf.isSome:
    return cf

  # 2b. Tangent/ruling straight-line intersection -> exact LINE.
  if not isClosed and isPolylineCollinear(poly, curveTol):
    let mid = (pStart + pEnd) * 0.5
    if abs(sa.signedDistance(mid)) <= curveTol and abs(sb.signedDistance(mid)) <= curveTol:
      return some(w.lineCurve(cpStart, pStart, pEnd))

  # 3. General curved-curved SSI -> C1 piecewise cubic Hermite B-spline.
  let herm = liftImplicitHermiteBspline(w, sa, sb, poly, isClosed, charLen, curveTol)
  if herm.isSome:
    return herm

  # Fallback for short straight edges on mixed untagged-facet seams.
  if hasUntaggedSide and not isClosed and verts.len == 2:
    return some(w.lineCurve(cpStart, pStart, pEnd))
  none(int)

## Try exact closed-form `LINE`, `CIRCLE`, or `ELLIPSE` lifting for `sa ∩ sb`.
func tryClosedFormCurve(
    w: StepWriter,
    sa, sb: AnalyticSurface,
    poly: seq[Vec3],
    isClosed: bool,
    cpStart: int,
    tol: float,
): Option[int] =
  if poly.len == 0:
    return none(int)
  let pStart = poly[0]
  let pEnd = poly[^1]

  # Normalize Plane-first ordering when one operand is a Plane.
  var s0 = sa
  var s1 = sb
  if sb.kind == skPlane and sa.kind != skPlane:
    s0 = sb
    s1 = sa

  if s0.kind == skPlane and s1.kind == skCylinder:
    let po = s0.planeOrigin
    let pn = s0.planeNormal
    let co = s1.cylOrigin
    let ca = s1.cylAxis
    let r = s1.cylRadius
    let denom = ca.dot(pn)
    if abs(denom) < 1e-8:
      # Plane parallel to cylinder axis -> generator LINE.
      if not isClosed and isPolylineCollinear(poly, tol):
        return some(w.lineCurve(cpStart, pStart, pEnd))
      return none(int)
    let t = (po - co).dot(pn) / denom
    let center = co + ca * t
    if abs(denom) > 1.0 - 1e-8:
      # Plane perpendicular to cylinder axis -> exact CIRCLE.
      if verifyCirclePoly(center, ca, r, poly, tol):
        let axis = orientCcwAxis(center, ca, poly)
        let refDir = orthoRefDir(axis, some(pStart - center))
        return some(w.circleCurve(center, axis, refDir, r))
    else:
      # Oblique plane ∩ cylinder -> exact ELLIPSE.
      let minorDir = pn.cross(ca).normalized
      let majorDir = pn.cross(minorDir).normalized
      let semiMinor = r
      let semiMajor = r / abs(denom)
      let axis = orientCcwAxis(center, pn, poly)
      if verifyEllipsePoly(center, axis, majorDir, semiMajor, semiMinor, poly, tol):
        return some(w.ellipseCurve(center, axis, majorDir, semiMajor, semiMinor))
    return none(int)

  if s0.kind == skPlane and s1.kind == skCone:
    let po = s0.planeOrigin
    let pn = s0.planeNormal
    let co = s1.coneOrigin
    let ca = s1.coneAxis
    let baseRadius = s1.coneBaseRadius
    let semiAngle = s1.coneSemiAngle
    let denom = ca.dot(pn)
    if abs(denom) > 1.0 - 1e-8:
      let z = (po - co).dot(pn) / denom
      let center = co + ca * z
      let r = baseRadius + z * tan(semiAngle)
      if r > 1e-9 and verifyCirclePoly(center, ca, r, poly, tol):
        let axis = orientCcwAxis(center, ca, poly)
        let refDir = orthoRefDir(axis, some(pStart - center))
        return some(w.circleCurve(center, axis, refDir, r))
    elif not isClosed and isPolylineCollinear(poly, tol):
      return some(w.lineCurve(cpStart, pStart, pEnd))
    return none(int)

  if s0.kind == skPlane and s1.kind == skSphere:
    let po = s0.planeOrigin
    let pn = s0.planeNormal
    let sc = s1.sphereCenter
    let r = s1.sphereRadius
    let d = (po - sc).dot(pn)
    let r2 = r * r - d * d
    if r2 > 1e-18:
      let cr = sqrt(r2)
      let center = sc + pn * d
      if verifyCirclePoly(center, pn, cr, poly, tol):
        let axis = orientCcwAxis(center, pn, poly)
        let refDir = orthoRefDir(axis, some(pStart - center))
        return some(w.circleCurve(center, axis, refDir, cr))
    return none(int)

  if s0.kind == skPlane and s1.kind == skTorus:
    let po = s0.planeOrigin
    let pn = s0.planeNormal
    let tc = s1.torusCenter
    let ta = s1.torusAxis
    let majorRadius = s1.torusMajorRadius
    let minorRadius = s1.torusMinorRadius
    if abs(ta.dot(pn)) > 1.0 - 1e-8:
      let z = (po - tc).dot(ta)
      let rem = minorRadius * minorRadius - z * z
      if rem >= -1e-12:
        let dr = sqrt(max(rem, 0.0))
        let center = tc + ta * z
        let ps = pStart - center
        let rSample = (ps - ta * ps.dot(ta)).len
        let rOuter = majorRadius + dr
        let rInner = majorRadius - dr
        let cr =
          if abs(rSample - rOuter) <= abs(rSample - rInner): rOuter else: rInner
        if verifyCirclePoly(center, ta, cr, poly, tol):
          let axis = orientCcwAxis(center, ta, poly)
          let refDir = orthoRefDir(axis, some(pStart - center))
          return some(w.circleCurve(center, axis, refDir, cr))
    elif abs(ta.dot(pn)) < 1e-8 and abs((po - tc).dot(pn)) <= tol:
      # Meridian plane containing the torus axis -> exact meridian CIRCLE.
      let radDir = pn.cross(ta).normalized
      let side = if (pStart - tc).dot(radDir) >= 0.0: 1.0 else: -1.0
      let center = tc + radDir * (side * majorRadius)
      if verifyCirclePoly(center, pn, minorRadius, poly, tol):
        let axis = orientCcwAxis(center, pn, poly)
        let refDir = orthoRefDir(axis, some(pStart - center))
        return some(w.circleCurve(center, axis, refDir, minorRadius))
    return none(int)

  if sa.kind == skCylinder and sb.kind == skCylinder:
    let oa = sa.cylOrigin
    let aa = sa.cylAxis
    let ra = sa.cylRadius
    let ob = sb.cylOrigin
    let ab = sb.cylAxis
    let rb = sb.cylRadius
    if abs(ra - rb) <= tol and aa.cross(ab).len > 1e-6:
      # Check whether the two cylinder axes intersect.
      let cross = aa.cross(ab)
      let denom = cross.lenSq
      let diff = ob - oa
      let skew = abs(diff.dot(cross)) / sqrt(denom)
      if skew <= tol:
        let tA = diff.cross(ab).dot(cross) / denom
        let center = oa + aa * tA
        let minorDir = cross.normalized
        # Try both bisector planes (aa + ab) and (aa - ab).
        for bisRaw in [aa + ab, aa - ab]:
          if bisRaw.lenSq < 1e-12:
            continue
          let pn = bisRaw.normalized
          let cosAng = abs(aa.dot(pn))
          if cosAng <= 1e-6:
            continue
          let semiMinor = 0.5 * (ra + rb)
          let semiMajor = semiMinor / cosAng
          let majorDir = pn.cross(minorDir).normalized
          let axis = orientCcwAxis(center, pn, poly)
          if verifyEllipsePoly(center, axis, majorDir, semiMajor, semiMinor, poly, tol):
            return some(w.ellipseCurve(center, axis, majorDir, semiMajor, semiMinor))
    return none(int)

  if s0.kind == skSphere and s1.kind == skSphere:
    let ca = s0.sphereCenter
    let ra = s0.sphereRadius
    let cb = s1.sphereCenter
    let rb = s1.sphereRadius
    let diff = cb - ca
    let d = diff.len
    if d > 1e-9 and d < ra + rb and d > abs(ra - rb):
      let ax = diff / d
      let x = (d * d - rb * rb + ra * ra) / (2.0 * d)
      let cr2 = ra * ra - x * x
      if cr2 > 1e-18:
        let cr = sqrt(cr2)
        let center = ca + ax * x
        if verifyCirclePoly(center, ax, cr, poly, tol):
          let axis = orientCcwAxis(center, ax, poly)
          let refDir = orthoRefDir(axis, some(pStart - center))
          return some(w.circleCurve(center, axis, refDir, cr))
    return none(int)

  # Exact coaxial circle solver.
  let shared = sharedRevolutionAxis(s0, s1, tol)
  if shared.isSome:
    let (ax, axOrig) = shared.get
    var zSum = 0.0
    for p in poly:
      zSum += (p - axOrig).dot(ax)
    let zHint = zSum / float(poly.len)
    var zExact = 0.0
    var rExact = 0.0
    let solved = exactCoaxialCircle(s0, s1, ax, axOrig, zHint)
    if solved.isSome:
      (zExact, rExact) = solved.get
    else:
      let c = axOrig + ax * zHint
      var rSum = 0.0
      for p in poly:
        let d = p - c
        rSum += (d - ax * d.dot(ax)).len
      zExact = zHint
      rExact = rSum / float(poly.len)
    let center = axOrig + ax * zExact
    if verifyCirclePoly(center, ax, rExact, poly, tol):
      let axis = orientCcwAxis(center, ax, poly)
      let refDir = orthoRefDir(axis, some(pStart - center))
      return some(w.circleCurve(center, axis, refDir, rExact))
  none(int)

## Shared revolution axis `(axis, origin)` of two surfaces, if any.
func sharedRevolutionAxis(
    sa, sb: AnalyticSurface, tol: float): Option[(Vec3, Vec3)] =
  proc revAxis(s: AnalyticSurface): Option[(Vec3, Vec3)] =
    case s.kind
    of skCylinder, skCone:
      if s.kind == skCylinder: some((s.cylAxis, s.cylOrigin))
      else: some((s.coneAxis, s.coneOrigin))
    of skTorus: some((s.torusAxis, s.torusCenter))
    else: none((Vec3, Vec3))
  let ra = revAxis(sa)
  let rb = revAxis(sb)
  if ra.isSome and rb.isSome:
    let (aa, oa) = ra.get
    let (ab, ob) = rb.get
    if abs(aa.dot(ab)) > 1.0 - 1e-8:
      let d = ob - oa
      if (d - aa * d.dot(aa)).len <= tol:
        return some((aa, oa))
    return none((Vec3, Vec3))
  if ra.isSome:
    let (aa, oa) = ra.get
    if sb.kind == skSphere:
      let d = sb.sphereCenter - oa
      if (d - aa * d.dot(aa)).len <= tol:
        return some((aa, oa))
    return none((Vec3, Vec3))
  if rb.isSome:
    let (ab, ob) = rb.get
    if sa.kind == skSphere:
      let d = sa.sphereCenter - ob
      if (d - ab * d.dot(ab)).len <= tol:
        return some((ab, ob))
    return none((Vec3, Vec3))
  none((Vec3, Vec3))

## Solve the exact `(z, radius)` along a shared revolution axis for coaxial
## quadric pairs, choosing the root nearest `zHint`.
func exactCoaxialCircle(
    sa, sb: AnalyticSurface, ax, axOrig: Vec3, zHint: float,
): Option[(float, float)] =
  # Coaxial cone radius as linear function r(z) = r0 + slope*z.
  let coneLinear = proc(s: AnalyticSurface): Option[(float, float)] =
    if s.kind == skCone:
      let dirSign = if s.coneAxis.dot(ax) >= 0.0: 1.0 else: -1.0
      let z0 = (s.coneOrigin - axOrig).dot(ax)
      let slope = dirSign * tan(s.coneSemiAngle)
      some((s.coneBaseRadius - slope * z0, slope))
    else:
      none((float, float))

  let pickNearest = proc(cands: seq[(float, float)]): Option[(float, float)] =
    var best = none((float, float))
    var bestD = Inf
    for cand in cands:
      let (z, r) = cand
      if z.isFinite and r.isFinite and r > 1e-9:
        let d = abs(z - zHint)
        if d < bestD:
          bestD = d
          best = some(cand)
    best

  if (sa.kind == skCylinder and sb.kind == skCone) or
      (sa.kind == skCone and sb.kind == skCylinder):
    let radius = if sa.kind == skCylinder: sa.cylRadius else: sb.cylRadius
    var cl = coneLinear(sa)
    if cl.isNone:
      cl = coneLinear(sb)
    if cl.isNone:
      return none((float, float))
    let (r0, slope) = cl.get
    if abs(slope) < 1e-12:
      return none((float, float))
    return some(((radius - r0) / slope, radius))

  if sa.kind == skCone and sb.kind == skCone:
    let la = coneLinear(sa)
    let lb = coneLinear(sb)
    if la.isNone or lb.isNone:
      return none((float, float))
    let (ra0, saSl) = la.get
    let (rb0, sbSl) = lb.get
    let ds = saSl - sbSl
    if abs(ds) < 1e-12:
      return none((float, float))
    let z = (rb0 - ra0) / ds
    let r = ra0 + saSl * z
    if r > 1e-9:
      return some((z, r))
    return none((float, float))

  if (sa.kind == skCylinder and sb.kind == skSphere) or
      (sa.kind == skSphere and sb.kind == skCylinder):
    let cr = if sa.kind == skCylinder: sa.cylRadius else: sb.cylRadius
    let center = if sa.kind == skSphere: sa.sphereCenter else: sb.sphereCenter
    let sr = if sa.kind == skSphere: sa.sphereRadius else: sb.sphereRadius
    let dz2 = sr * sr - cr * cr
    if dz2 < -1e-12:
      return none((float, float))
    let dz = sqrt(max(dz2, 0.0))
    let zc = (center - axOrig).dot(ax)
    return pickNearest(@[(zc + dz, cr), (zc - dz, cr)])

  if (sa.kind == skCone and sb.kind == skSphere) or
      (sa.kind == skSphere and sb.kind == skCone):
    var cl = coneLinear(sa)
    if cl.isNone:
      cl = coneLinear(sb)
    if cl.isNone:
      return none((float, float))
    let (r0, sl) = cl.get
    let center = if sa.kind == skSphere: sa.sphereCenter else: sb.sphereCenter
    let sr = if sa.kind == skSphere: sa.sphereRadius else: sb.sphereRadius
    let zc = (center - axOrig).dot(ax)
    let a = 1.0 + sl * sl
    let b = 2.0 * (r0 * sl - zc)
    let c = r0 * r0 + zc * zc - sr * sr
    let disc = b * b - 4.0 * a * c
    if disc < -1e-10:
      return none((float, float))
    let sdisc = sqrt(max(disc, 0.0))
    let z1 = (-b + sdisc) / (2.0 * a)
    let z2 = (-b - sdisc) / (2.0 * a)
    return pickNearest(@[(z1, r0 + sl * z1), (z2, r0 + sl * z2)])

  if (sa.kind == skCylinder and sb.kind == skTorus) or
      (sa.kind == skTorus and sb.kind == skCylinder):
    let cr = if sa.kind == skCylinder: sa.cylRadius else: sb.cylRadius
    let center = if sa.kind == skTorus: sa.torusCenter else: sb.torusCenter
    let majorRadius = if sa.kind == skTorus: sa.torusMajorRadius else: sb.torusMajorRadius
    let minorRadius = if sa.kind == skTorus: sa.torusMinorRadius else: sb.torusMinorRadius
    let dr = cr - majorRadius
    let dz2 = minorRadius * minorRadius - dr * dr
    if dz2 < -1e-12:
      return none((float, float))
    let dz = sqrt(max(dz2, 0.0))
    let zc = (center - axOrig).dot(ax)
    return pickNearest(@[(zc + dz, cr), (zc - dz, cr)])

  none((float, float))

## Project a curved-curved witness polyline onto `{f_a = 0, f_b = 0}`,
## adaptively bisect, and emit a C1 Hermite B_SPLINE_CURVE_WITH_KNOTS.
func liftImplicitHermiteBspline(
    w: StepWriter,
    sa, sb: AnalyticSurface,
    poly: seq[Vec3],
    isClosed: bool,
    charLen, curveTol: float,
): Option[int] =
  if poly.len < 2:
    return none(int)
  let maxProj = 0.03 * charLen
  let bisectTol = 2e-6 * charLen
  let minSeg = 1e-7 * charLen

  # Project every interior vertex while keeping snapped endpoints exact.
  var pts: seq[Vec3] = @[]
  for k, p in poly:
    let q =
      if k == 0 or k + 1 == poly.len: p
      else: project2Surfaces(sa, sb, p, maxProj)
    if not q.isFinite:
      return none(int)
    if pts.len == 0 or (q - pts[^1]).len > minSeg:
      pts.add(q)
  if isClosed:
    if pts.len > 0:
      let first = pts[0]
      if pts.len == 0 or (pts[^1] - first).len > minSeg:
        pts.add(first)
      else:
        pts[^1] = first
  else:
    if pts.len > 0:
      pts[^1] = poly[^1]
  if pts.len < 2:
    return none(int)

  # Adaptive midpoint bisection (up to 4 passes, capped at 256 segments).
  for passIdx in 0..<4:
    if pts.len >= 256:
      break
    var refined: seq[Vec3] = @[]
    var inserted = false
    for si in 0..<pts.len - 1:
      let p0 = pts[si]
      let p1 = pts[si + 1]
      refined.add(p0)
      let chord = (p1 - p0).len
      if chord > bisectTol * 4.0 and refined.len < 256:
        let mid = (p0 + p1) * 0.5
        let midProj = project2Surfaces(sa, sb, mid, chord * 0.5)
        if midProj.isFinite and (midProj - mid).len > bisectTol and
            (midProj - p0).len > minSeg and (p1 - midProj).len > minSeg:
          refined.add(midProj)
          inserted = true
    refined.add(pts[^1])
    pts = refined
    if not inserted:
      break

  # Verify all projected knots lie on BOTH surfaces within tolerance.
  for p in pts:
    if abs(sa.signedDistance(p)) > curveTol or abs(sb.signedDistance(p)) > curveTol:
      return none(int)

  let nSegs = pts.len - 1
  var tangents: seq[Vec3] = @[]
  for i in 0..<pts.len:
    var hint: Vec3
    if isClosed and (i == 0 or i == nSegs):
      hint = pts[1] - pts[nSegs - 1]
    elif i == 0:
      hint = pts[1] - pts[0]
    elif i == nSegs:
      hint = pts[nSegs] - pts[nSegs - 1]
    else:
      hint = pts[i + 1] - pts[i - 1]
    tangents.add(intersectionTangent(sa, sb, pts[i], hint))
  if isClosed:
    tangents[nSegs] = tangents[0]

  # Convert C1 piecewise cubic Hermite into one clamped degree-3 B-spline:
  # control points = 3*nSegs + 1; knot multiplicities = [4, 3, ..., 3, 4].
  var ctrlPts: seq[Vec3] = @[pts[0]]
  var knots: seq[float] = @[0.0]
  var mults: seq[int] = @[4]
  var uAcc = 0.0
  for k in 0..<nSegs:
    let h = fmax((pts[k + 1] - pts[k]).len, 1e-12)
    let p1 = pts[k] + tangents[k] * (h / 3.0)
    let p2 = pts[k + 1] - tangents[k + 1] * (h / 3.0)
    ctrlPts.add(p1)
    ctrlPts.add(p2)
    ctrlPts.add(pts[k + 1])
    uAcc += h
    knots.add(uAcc)
    mults.add(if k + 1 == nSegs: 4 else: 3)

  some(w.bsplineCubicCurve(ctrlPts, knots, mults, isClosed))

## Emit a complete closed spherical solid as 2 hemispherical faces sharing 2
## semicircular equatorial edges.
func emitFullSphereSolid(
    w: StepWriter,
    solidName: string,
    center, axis, refDir: Vec3,
    radius: float,
    sameSense: bool,
    matId: uint16,
): StepSolidInfo =
  let z = axis.normalized
  let x = orthoRefDir(z, some(refDir))
  let (_, vPos) = w.vertexPoint(center + x * radius)
  let (_, vNeg) = w.vertexPoint(center - x * radius)

  # Front semicircle (+X -> +Y -> -X) and back semicircle, both CCW around +Z.
  let cFront = w.circleCurve(center, z, x, radius)
  let cBack = w.circleCurve(center, z, -x, radius)
  let ecFront = w.edgeCurve(vPos, vNeg, cFront)
  let ecBack = w.edgeCurve(vNeg, vPos, cBack)

  let surfId = w.surface(AnalyticSurface(
    kind: skSphere, sphereCenter: center, sphereAxis: z, sphereRefDir: x,
    sphereRadius: radius))

  # North hemisphere: outer loop winds CCW around +Z.
  let nOe0 = w.orientedEdge(ecFront, true)
  let nOe1 = w.orientedEdge(ecBack, true)
  let nEl = w.edgeLoop(@[nOe0, nOe1])
  let nFb = w.faceBound(nEl, true)
  let fNorth = w.advancedFace(@[nFb], surfId, sameSense)

  # South hemisphere: outer loop winds CW around +Z.
  let sOe0 = w.orientedEdge(ecBack, false)
  let sOe1 = w.orientedEdge(ecFront, false)
  let sEl = w.edgeLoop(@[sOe0, sOe1])
  let sFb = w.faceBound(sEl, true)
  let fSouth = w.advancedFace(@[sFb], surfId, sameSense)

  let shId = w.alloc()
  let msbId = w.alloc()
  w.outp.add "#" & $shId & "=CLOSED_SHELL('',(#" & $fNorth & ",#" & $fSouth & "));\n"
  w.outp.add "#" & $msbId & "=MANIFOLD_SOLID_BREP('" & stepEscapeStr(solidName) &
    "',#" & $shId & ");\n"
  StepSolidInfo(msbId: msbId, faceMats: @[(fNorth, matId), (fSouth, matId)])

## Emit a complete closed toroidal solid as 4 quadrant faces bounded by 8
## semicircular arcs sharing 4 vertex points.
func emitFullTorusSolid(
    w: StepWriter,
    solidName: string,
    center, axis, refDir: Vec3,
    majorR, minorR: float,
    sameSense: bool,
    matId: uint16,
): StepSolidInfo =
  let z = axis.normalized
  let x = orthoRefDir(z, some(refDir))
  let y = z.cross(x).normalized

  let (_, vO0) = w.vertexPoint(center + x * (majorR + minorR))
  let (_, vO1) = w.vertexPoint(center - x * (majorR + minorR))
  let (_, vI0) = w.vertexPoint(center + x * (majorR - minorR))
  let (_, vI1) = w.vertexPoint(center - x * (majorR - minorR))

  # Equatorial semicircular arcs (CCW around +Z).
  let ecOPos = w.edgeCurve(vO0, vO1, w.circleCurve(center, z, x, majorR + minorR))
  let ecONeg = w.edgeCurve(vO1, vO0, w.circleCurve(center, z, -x, majorR + minorR))
  let ecIPos = w.edgeCurve(vI0, vI1, w.circleCurve(center, z, x, majorR - minorR))
  let ecINeg = w.edgeCurve(vI1, vI0, w.circleCurve(center, z, -x, majorR - minorR))

  # Meridional tube cross-section arcs.
  let tc0 = center + x * majorR
  let ecM0Top = w.edgeCurve(vO0, vI0, w.circleCurve(tc0, -y, x, minorR))
  let ecM0Bot = w.edgeCurve(vI0, vO0, w.circleCurve(tc0, -y, -x, minorR))
  let tc1 = center - x * majorR
  let ecM1Top = w.edgeCurve(vO1, vI1, w.circleCurve(tc1, y, -x, minorR))
  let ecM1Bot = w.edgeCurve(vI1, vO1, w.circleCurve(tc1, y, x, minorR))

  let surfId = w.surface(AnalyticSurface(
    kind: skTorus, torusCenter: center, torusAxis: z, torusRefDir: x,
    torusMajorRadius: majorR, torusMinorRadius: minorR))

  let patches: array[4, array[4, (int, bool)]] = [
    [(ecOPos, true), (ecM1Top, true), (ecIPos, false), (ecM0Top, false)],
    [(ecONeg, true), (ecM0Top, true), (ecINeg, false), (ecM1Top, false)],
    [(ecIPos, true), (ecM1Bot, true), (ecOPos, false), (ecM0Bot, false)],
    [(ecINeg, true), (ecM0Bot, true), (ecONeg, false), (ecM1Bot, false)],
  ]

  var fIds: seq[int] = @[]
  for edges in patches:
    var oe: seq[int] = @[]
    for (ec, ss) in edges:
      oe.add(w.orientedEdge(ec, ss))
    let el = w.edgeLoop(oe)
    let fb = w.faceBound(el, true)
    fIds.add(w.advancedFace(@[fb], surfId, sameSense))

  let shId = w.alloc()
  let msbId = w.alloc()
  var fList: seq[string] = @[]
  for id in fIds:
    fList.add("#" & $id)
  w.outp.add "#" & $shId & "=CLOSED_SHELL('',(" & fList.join(",") & "));\n"
  w.outp.add "#" & $msbId & "=MANIFOLD_SOLID_BREP('" & stepEscapeStr(solidName) &
    "',#" & $shId & ");\n"
  var faceMats: seq[(int, uint16)] = @[]
  for id in fIds:
    faceMats.add((id, matId))
  StepSolidInfo(msbId: msbId, faceMats: faceMats)

# ---------------------------------------------------------------------------
# Main solid lifting
# ---------------------------------------------------------------------------

## Attempt to lift `m` into a watertight analytic B-Rep STEP solid.
##
## Returns `some(info)` when the mesh is closed, manifold, and carries at least
## one geometrically validated analytic surface. Returns `none` without
## mutating `outp` or `nextId` otherwise, so callers can fall back to faceted
## STEP export.
proc appendAnalyticStepSolid*(
    m: PolyMesh,
    solidName: string,
    outp: var string,
    nextId: var int,
): Option[StepSolidInfo] =
  if m.verts.len == 0 or m.faces.len == 0 or m.surfaces.len == 0:
    return none(StepSolidInfo)
  var anyFaceSurface = false
  for f in m.faces:
    if f.surface.isSome:
      anyFaceSurface = true
      break
  if not anyFaceSurface:
    return none(StepSolidInfo)

  let bb = m.aabb()
  if not bb.isValid:
    return none(StepSolidInfo)
  let charLen = fmax(bb.size.len, 1.0)
  let mergeTol = 1e-6 * charLen

  # 1. Canonicalize equivalent oriented surfaces.
  var canonSurfs: seq[AnalyticSurface] = @[]
  var canonMap: Table[(uint32, bool), SurfaceRef]
  proc canonicalize(sr: SurfaceRef): Option[SurfaceRef] =
    if canonMap.hasKey((sr.id, sr.sameSense)):
      return some(canonMap[(sr.id, sr.sameSense)])
    if int(sr.id) >= m.surfaces.len:
      return none(SurfaceRef)
    let s = m.surfaces[int(sr.id)]
    if not s.isValid:
      return none(SurfaceRef)
    for idx, existing in canonSurfs:
      if s.kind == skPlane and existing.sameOrientedPlane(true, s, sr.sameSense, mergeTol):
        let mapped = newSurfaceRef(uint32(idx), true)
        canonMap[(sr.id, sr.sameSense)] = mapped
        return some(mapped)
      if existing.sameOrientedQuadric(true, s, true, mergeTol):
        let mapped = newSurfaceRef(uint32(idx), sr.sameSense)
        canonMap[(sr.id, sr.sameSense)] = mapped
        return some(mapped)
    # Normalize Plane so its stored normal matches its effective outward
    # orientation (sameSense = true).
    var stored = s
    var sense = sr.sameSense
    if s.kind == skPlane and not sr.sameSense:
      let n = -s.planeNormal
      stored = AnalyticSurface(
        kind: skPlane, planeOrigin: s.planeOrigin, planeNormal: n,
        planeRefDir: orthoRefDir(n, some(s.planeRefDir)))
      sense = true
    let newId = uint32(canonSurfs.len)
    canonSurfs.add(stored)
    let mapped = newSurfaceRef(newId, sense)
    canonMap[(sr.id, sr.sameSense)] = mapped
    some(mapped)

  # Pre-canonicalize all face surface refs.
  var faceCanonSurfs: seq[Option[SurfaceRef]] = @[]
  for f in m.faces:
    if f.surface.isSome:
      faceCanonSurfs.add(canonicalize(f.surface.get))
    else:
      faceCanonSurfs.add(none(SurfaceRef))

  # 2. Triangulate & validate every triangle against its tagged surface.
  var tris: seq[WorkTri] = @[]
  var anyValidAnalytic = false
  for fi in 0..<m.faces.len:
    let canonSr = faceCanonSurfs[fi]
    for t in m.triangulateFace(fi):
      let (a, b, c) = (t[0], t[1], t[2])
      if a == b or b == c or c == a:
        continue
      let pa = m.verts[a]
      let pb = m.verts[b]
      let pc = m.verts[c]
      let cross = (pb - pa).cross(pc - pa)
      let cl = cross.len
      if not cl.isFinite or cl <= 1e-24:
        continue
      let nTri = cross / cl
      let centroid = (pa + pb + pc) * (1.0 / 3.0)
      var validated = none(SurfaceRef)
      if canonSr.isSome:
        let sr = canonSr.get
        let s = canonSurfs[int(sr.id)]
        let (inTol, outTol) = surfaceValidationTol(s, charLen)
        let inBand = proc(p: Vec3): bool =
          let d = s.signedDistance(p)
          d >= -inTol and d <= outTol
        let dOk = inBand(pa) and inBand(pb) and inBand(pc)
        let nSurf = s.orientedNormal(centroid, sr.sameSense)
        if dOk and nTri.dot(nSurf) > 0.65:
          validated = some(sr)
      if validated.isSome:
        anyValidAnalytic = true
      tris.add(WorkTri(v: [a, b, c], surf: validated, matId: m.faces[fi].matId))
  if not anyValidAnalytic or tris.len < 4:
    return none(StepSolidInfo)

  # 3. Manifold half-edge table: every directed edge appears once with a
  # unique opposite twin. Non-manifold/open meshes fall back to faceted STEP.
  var halfEdgeTri: Table[(int, int), int]
  for ti, t in tris:
    for k in 0..2:
      let u = t.v[k]
      let v = t.v[(k + 1) mod 3]
      if halfEdgeTri.hasKey((u, v)):
        return none(StepSolidInfo)
      halfEdgeTri[(u, v)] = ti
  for uv in halfEdgeTri.keys:
    let (u, v) = uv
    if not halfEdgeTri.hasKey((v, u)):
      return none(StepSolidInfo)

  # 4. Cluster connected manifold triangles sharing the same validated
  # SurfaceRef into B-Rep regions; untagged triangles stay individual facets.
  var triRegion = newSeq[int](tris.len)
  for i in 0..<triRegion.len:
    triRegion[i] = -1
  var regions: seq[BRepRegion] = @[]
  for start in 0..<tris.len:
    if triRegion[start] != -1:
      continue
    let regId = regions.len
    let surf = tris[start].surf
    if surf.isNone:
      triRegion[start] = regId
      regions.add(BRepRegion(surf: none(SurfaceRef), tris: @[start]))
      continue
    triRegion[start] = regId
    var queue: Deque[int]
    queue.addLast(start)
    var rTris: seq[int] = @[]
    while queue.len > 0:
      let ti = queue.popFirst()
      rTris.add(ti)
      let tv = tris[ti].v
      for k in 0..2:
        let nbr = halfEdgeTri[(tv[(k + 1) mod 3], tv[k])]
        if triRegion[nbr] == -1 and tris[nbr].surf == surf:
          triRegion[nbr] = regId
          queue.addLast(nbr)
    regions.add(BRepRegion(surf: surf, tris: rTris))

  # Stage into a buffer so any abort leaves the caller's output untouched.
  var stage = ""
  var stageId = nextId

  # Special case: closed periodic solid with zero boundary edges (full sphere
  # or torus).
  if regions.len == 1 and regions[0].surf.isSome:
    let sr = regions[0].surf.get
    let w = StepWriter(outp: "", nextId: stageId)
    let defaultMat = m.faces[0].matId
    var infoOpt = none(StepSolidInfo)
    let canon = canonSurfs[int(sr.id)]
    if canon.kind == skSphere:
      infoOpt = some(emitFullSphereSolid(w, solidName, canon.sphereCenter,
        canon.sphereAxis, canon.sphereRefDir, canon.sphereRadius, sr.sameSense, defaultMat))
    elif canon.kind == skTorus:
      infoOpt = some(emitFullTorusSolid(w, solidName, canon.torusCenter,
        canon.torusAxis, canon.torusRefDir, canon.torusMajorRadius,
        canon.torusMinorRadius, sr.sameSense, defaultMat))
    if infoOpt.isSome:
      outp.add w.outp
      nextId = w.nextId
      return infoOpt
    return none(StepSolidInfo)

  # 5. Extract all B-Rep boundary half-edges where left region != right region.
  var boundaryHe: Table[(int, int), (int, int)]
  var vertRegions = newSeq[HashSet[int]](m.verts.len)
  var vertUndirDeg = newSeq[int](m.verts.len)
  var regOutEdges = newSeq[Table[int, seq[int]]](regions.len)

  for tiL, t in tris:
    let rl = triRegion[tiL]
    for k in 0..2:
      let u = t.v[k]
      let v = t.v[(k + 1) mod 3]
      let tiR = halfEdgeTri[(v, u)]
      let rr = triRegion[tiR]
      if rl != rr:
        boundaryHe[(u, v)] = (rl, rr)
        vertRegions[u].incl(rl)
        vertRegions[u].incl(rr)
        vertRegions[v].incl(rl)
        vertRegions[v].incl(rr)
        if u < v:
          inc vertUndirDeg[u]
          inc vertUndirDeg[v]
        if regOutEdges[rl].hasKey(u):
          regOutEdges[rl][u].add(v)
        else:
          regOutEdges[rl][u] = @[v]
  if boundaryHe.len == 0:
    return none(StepSolidInfo)

  # 6. Identify true B-Rep corner vertices.
  var isBrepVert = newSeq[bool](m.verts.len)
  for vi in 0..<m.verts.len:
    if vertUndirDeg[vi] == 0:
      continue
    if vertRegions[vi].len >= 3 or vertUndirDeg[vi] != 2:
      isBrepVert[vi] = true
      continue
    # Turning angle across a degree-2 boundary vertex.
    var nbrs: array[2, int]
    var cnt = 0
    var regKeys: seq[int] = @[]
    for r in vertRegions[vi]:
      regKeys.add(r)
    regKeys.sort()
    for rl in regKeys:
      if regOutEdges[rl].hasKey(vi):
        for w in regOutEdges[rl][vi]:
          if cnt < 2 and (cnt == 0 or nbrs[0] != w):
            nbrs[cnt] = w
            inc cnt
    if cnt == 2:
      let d0 = (m.verts[vi] - m.verts[nbrs[0]]).normalized
      let d1 = (m.verts[nbrs[1]] - m.verts[vi]).normalized
      if d0.dot(d1) < 0.70:
        isBrepVert[vi] = true

  # 7. Trace maximal directed boundary chains for every region.
  var visitedHe: HashSet[(int, int)]
  var regDirChains = newSeq[seq[DirChain]](regions.len)

  # 7a. Open chains starting from B-Rep corner vertices.
  for he in sortedKeys(boundaryHe):
    let (u0, v0) = he
    let (rl, rr) = boundaryHe[he]
    if not isBrepVert[u0] or visitedHe.contains((u0, v0)):
      continue
    var verts = @[u0, v0]
    visitedHe.incl((u0, v0))
    var prev = u0
    var curr = v0
    var isClosed = false
    while not isBrepVert[curr]:
      let nextOpt = traceFanNext(tris, halfEdgeTri, triRegion, rl, prev, curr)
      if nextOpt.isNone:
        return none(StepSolidInfo)
      let next = nextOpt.get
      if not boundaryHe.hasKey((curr, next)):
        return none(StepSolidInfo)
      let (nrl, nrr) = boundaryHe[(curr, next)]
      if nrl != rl or nrr != rr or visitedHe.contains((curr, next)):
        return none(StepSolidInfo)
      visitedHe.incl((curr, next))
      verts.add(next)
      prev = curr
      curr = next
      if curr == u0:
        isClosed = true
        break
    if curr == u0:
      isClosed = true
    regDirChains[rl].add(DirChain(verts: verts, isClosed: isClosed,
      regLeft: rl, regRight: rr))

  # 7b. Remaining closed loops with zero B-Rep corner vertices.
  for he in sortedKeys(boundaryHe):
    let (u0, v0) = he
    let (rl, rr) = boundaryHe[he]
    if visitedHe.contains((u0, v0)):
      continue
    var verts = @[u0, v0]
    visitedHe.incl((u0, v0))
    var prev = u0
    var curr = v0
    while curr != u0:
      let nextOpt = traceFanNext(tris, halfEdgeTri, triRegion, rl, prev, curr)
      if nextOpt.isNone:
        return none(StepSolidInfo)
      let next = nextOpt.get
      if not boundaryHe.hasKey((curr, next)):
        return none(StepSolidInfo)
      let (nrl, nrr) = boundaryHe[(curr, next)]
      if nrl != rl or nrr != rr or visitedHe.contains((curr, next)):
        return none(StepSolidInfo)
      visitedHe.incl((curr, next))
      verts.add(next)
      prev = curr
      curr = next
    # Canonicalize the closed loop start to its minimum vertex index so twin
    # loops on rl and rr share the exact same single VERTEX_POINT.
    var ring = verts[0..^2]
    var minPos = 0
    for i in 1..<ring.len:
      if ring[i] < ring[minPos]:
        minPos = i
    var rotated: seq[int] = @[]
    for i in minPos..<ring.len:
      rotated.add(ring[i])
    for i in 0..<minPos:
      rotated.add(ring[i])
    rotated.add(ring[minPos])
    isBrepVert[ring[minPos]] = true
    regDirChains[rl].add(DirChain(verts: rotated, isClosed: true,
      regLeft: rl, regRight: rr))

  # 8. Deduplicate directed chains into canonical undirected B-Rep edges.
  var heToEdge: Table[(int, int), (int, bool)]
  var brepEdges: seq[BRepEdge] = @[]
  var regOrientedChains = newSeq[seq[(int, bool, int, int)]](regions.len)

  for rl in 0..<regions.len:
    for ch in regDirChains[rl]:
      if ch.verts.len < 2:
        return none(StepSolidInfo)
      let firstHe = (ch.verts[0], ch.verts[1])
      let revFirstHe = (ch.verts[^1], ch.verts[^2])
      var eIdx: int
      var sameSense: bool
      if heToEdge.hasKey(revFirstHe):
        eIdx = heToEdge[revFirstHe][0]
        # Verify the twin matches the exact reversed vertex sequence.
        let canonical = brepEdges[eIdx].verts
        if canonical.len != ch.verts.len:
          return none(StepSolidInfo)
        for i in 0..<canonical.len:
          if canonical[canonical.len - 1 - i] != ch.verts[i]:
            return none(StepSolidInfo)
        heToEdge[firstHe] = (eIdx, false)
        sameSense = false
      else:
        eIdx = brepEdges.len
        brepEdges.add(BRepEdge(verts: ch.verts, isClosed: ch.isClosed,
          regA: ch.regLeft, regB: ch.regRight, stepEdgeCurveId: 0))
        heToEdge[firstHe] = (eIdx, true)
        sameSense = true
      let vStart = ch.verts[0]
      let vEnd = ch.verts[^1]
      regOrientedChains[rl].add((eIdx, sameSense, vStart, vEnd))

  # Verify every B-Rep edge has exact twin usage (1 .T. + 1 .F.).
  var edgeUseCounts = newSeq[(uint8, uint8)](brepEdges.len)
  for chains in regOrientedChains:
    for chain in chains:
      let (eIdx, ss, _, _) = chain
      if ss:
        edgeUseCounts[eIdx][0] += 1
      else:
        edgeUseCounts[eIdx][1] += 1
  for use in edgeUseCounts:
    if use[0] != 1 or use[1] != 1:
      return none(StepSolidInfo)

  # 9. Snap all B-Rep corner vertices onto exact surface intersections.
  var snappedVert: Table[int, Vec3]
  let maxSnap = 0.03 * charLen
  for vi in 0..<m.verts.len:
    if not isBrepVert[vi]:
      continue
    let seed = m.verts[vi]
    # If this vertex touches any untagged planar facet, keep its exact
    # polyhedral position so adjacent planar facets never tilt.
    var touchesUntagged = false
    for ri in vertRegions[vi]:
      if regions[ri].surf.isNone:
        touchesUntagged = true
        break
    if touchesUntagged:
      snappedVert[vi] = seed
      continue
    # Collect unique analytic surfaces incident to vi.
    var incSurfs: seq[AnalyticSurface] = @[]
    var seenIds: seq[uint32] = @[]
    var regKeys: seq[int] = @[]
    for r in vertRegions[vi]:
      regKeys.add(r)
    regKeys.sort()
    for ri in regKeys:
      if regions[ri].surf.isSome:
        let sr = regions[ri].surf.get
        if sr.id notin seenIds:
          seenIds.add(sr.id)
          incSurfs.add(canonSurfs[int(sr.id)])
    var pFinal = seed
    if incSurfs.len >= 3:
      # Pick the 3 best-conditioned incident surfaces.
      var bestTriple = none((int, int, int, float))
      let k = min(incSurfs.len, 8)
      for a in 0..<k:
        let ga = incSurfs[a].unitNormal(seed)
        for b in (a + 1)..<k:
          let gb = incSurfs[b].unitNormal(seed)
          let ab = ga.cross(gb)
          for c in (b + 1)..<k:
            let det = abs(ab.dot(incSurfs[c].unitNormal(seed)))
            if bestTriple.isNone or det > bestTriple.get[3]:
              bestTriple = some((a, b, c, det))
      if bestTriple.isSome and bestTriple.get[3] > 1e-4:
        let (ia, ib, ic, _) = bestTriple.get
        let snapped = snap3Surfaces(incSurfs[ia], incSurfs[ib], incSurfs[ic], seed, maxSnap)
        if snapped.isSome:
          var allClose = true
          for s in incSurfs:
            if abs(s.signedDistance(snapped.get)) > 1e-6 * charLen:
              allClose = false
              break
          pFinal = if allClose: snapped.get else: seed
        else:
          pFinal = seed
      else:
        pFinal = project2Surfaces(incSurfs[0], incSurfs[1], seed, maxSnap)
    elif incSurfs.len == 2:
      pFinal = project2Surfaces(incSurfs[0], incSurfs[1], seed, maxSnap)
    elif incSurfs.len == 1:
      let proj = incSurfs[0].projectPoint(seed)
      if (proj - seed).len <= maxSnap:
        pFinal = proj
    snappedVert[vi] = pFinal

  # 10. Emit VERTEX_POINT entities for every B-Rep corner vertex.
  let w = StepWriter(outp: "", nextId: stageId)
  var vertStepIds: Table[int, (int, int)]
  var sortedBverts: seq[int] = @[]
  for vi in snappedVert.keys:
    sortedBverts.add(vi)
  sortedBverts.sort()
  for vi in sortedBverts:
    vertStepIds[vi] = w.vertexPoint(snappedVert[vi])

  # 11. Emit EDGE_CURVE entities for every canonical B-Rep edge.
  let curveTol = 2e-4 * charLen
  let regionPlane = proc(ri: int): Option[AnalyticSurface] =
    if regions[ri].tris.len == 0:
      return none(AnalyticSurface)
    let t = tris[regions[ri].tris[0]]
    let p0 = m.verts[t.v[0]]
    let p1 = m.verts[t.v[1]]
    let p2 = m.verts[t.v[2]]
    let n = (p1 - p0).cross(p2 - p0).normalized
    if n.lenSq >= 0.5:
      some(plane(p0, n))
    else:
      none(AnalyticSurface)
  for ei in 0..<brepEdges.len:
    let vStart = brepEdges[ei].verts[0]
    let vEnd = brepEdges[ei].verts[^1]
    let (cpStart, vpStart) = vertStepIds[vStart]
    let (_, vpEnd) = vertStepIds[vEnd]
    let pStart = snappedVert[vStart]
    let pEnd = snappedVert[vEnd]

    let surfA =
      if regions[brepEdges[ei].regA].surf.isSome:
        some(canonSurfs[int(regions[brepEdges[ei].regA].surf.get.id)])
      else:
        none(AnalyticSurface)
    let surfB =
      if regions[brepEdges[ei].regB].surf.isSome:
        some(canonSurfs[int(regions[brepEdges[ei].regB].surf.get.id)])
      else:
        none(AnalyticSurface)
    var effA = surfA
    if effA.isNone and surfB.isSome:
      effA = regionPlane(brepEdges[ei].regA)
    var effB = surfB
    if effB.isNone and surfA.isSome:
      effB = regionPlane(brepEdges[ei].regB)

    let curveId = liftEdgeCurve(
      w, m, brepEdges[ei].verts, brepEdges[ei].isClosed, cpStart, pStart, pEnd,
      effA, effB, surfA.isNone or surfB.isNone, charLen, curveTol)
    if curveId.isNone:
      return none(StepSolidInfo)
    brepEdges[ei].stepEdgeCurveId = w.edgeCurve(vpStart, vpEnd, curveId.get)

  # 12. Emit surfaces and ADVANCED_FACEs for every region.
  var canonSurfStepId = newSeq[Option[int]](canonSurfs.len)
  var faceIds: seq[int] = @[]
  var faceMats: seq[(int, uint16)] = @[]

  for ri in 0..<regions.len:
    let loopsOpt = assembleRegionLoops(
      ri, regDirChains[ri], regOrientedChains[ri], snappedVert, m, tris,
      halfEdgeTri, triRegion)
    if loopsOpt.isNone:
      return none(StepSolidInfo)
    let loops = loopsOpt.get
    if loops.len == 0:
      return none(StepSolidInfo)

    var surfStepId: int
    var sameSense: bool
    var outerIdx = none(int)
    if regions[ri].surf.isSome:
      let sr = regions[ri].surf.get
      if canonSurfStepId[int(sr.id)].isSome:
        surfStepId = canonSurfStepId[int(sr.id)].get
      else:
        surfStepId = w.surface(canonSurfs[int(sr.id)])
        canonSurfStepId[int(sr.id)] = some(surfStepId)
      let surf = canonSurfs[int(sr.id)]
      outerIdx = pickOuterLoopIndex(surf, sr.sameSense, loops)
      sameSense = sr.sameSense
    else:
      # Untagged single-triangle facet -> exact PLANE.
      let t = tris[regions[ri].tris[0]]
      let p0 = m.verts[t.v[0]]
      let p1 = m.verts[t.v[1]]
      let p2 = m.verts[t.v[2]]
      let n = (p1 - p0).cross(p2 - p0).normalized
      if n.lenSq < 0.5:
        return none(StepSolidInfo)
      surfStepId = w.surface(plane(p0, n))
      sameSense = true
      outerIdx = some(0)

    var boundIds: seq[int] = @[]
    for li, lp in loops:
      var oeIds: seq[int] = @[]
      for edge in lp.edges:
        let (eIdx, ss) = edge
        oeIds.add(w.orientedEdge(brepEdges[eIdx].stepEdgeCurveId, ss))
      let elId = w.edgeLoop(oeIds)
      let isOuter = outerIdx.isSome and outerIdx.get == li
      boundIds.add(w.faceBound(elId, isOuter))

    # Conical apex / spherical pole interior singular vertex -> VERTEX_LOOP.
    if regions[ri].surf.isSome:
      let sr = regions[ri].surf.get
      let apexOpt = findInteriorSingularApex(
        canonSurfs[int(sr.id)], regions[ri].tris, tris, m, isBrepVert, charLen)
      if apexOpt.isSome:
        let (_, vpApex) = w.vertexPoint(apexOpt.get)
        let vlId = w.vertexLoop(vpApex)
        boundIds.add(w.faceBound(vlId, false))

    let afId = w.advancedFace(boundIds, surfStepId, sameSense)
    faceIds.add(afId)
    faceMats.add((afId, dominantRegionMat(regions[ri].tris, tris)))

  if faceIds.len == 0:
    return none(StepSolidInfo)

  let shId = w.alloc()
  let msbId = w.alloc()
  var fList: seq[string] = @[]
  for id in faceIds:
    fList.add("#" & $id)
  w.outp.add "#" & $shId & "=CLOSED_SHELL('',(" & fList.join(",") & "));\n"
  w.outp.add "#" & $msbId & "=MANIFOLD_SOLID_BREP('" & stepEscapeStr(solidName) &
    "',#" & $shId & ");\n"

  outp.add w.outp
  nextId = w.nextId
  some(StepSolidInfo(msbId: msbId, faceMats: faceMats))
