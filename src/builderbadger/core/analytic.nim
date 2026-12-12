## Exact analytic surface metadata tracked alongside `PolyMesh`.
##
## Port of `drawingbadger-core/src/analytic.rs` (subset needed by the mesh core:
## constructors and rigid/uniform transforms). The polyhedral CSG kernel stays
## the topological oracle; these records are metadata for STEP export.

import std/[math, options]
import ./vecmath

const
  ## Minimum radial segment count for a revolved/cylindrical primitive to be
  ## tagged as a curved analytic quadric.
  MinAnalyticCurvedSegs* = 16
  FrcPi2 = PI / 2.0

type
  ## Reference from a `Face` to an `AnalyticSurface` entry on its owning mesh.
  SurfaceRef* = object
    ## Index into `PolyMesh.surfaces`.
    id*: uint32
    ## True when the face's outward solid normal agrees with the surface's
    ## canonical outward normal.
    sameSense*: bool

  SurfaceKind* = enum
    skPlane, skCylinder, skCone, skSphere, skTorus

  ## Exact implicit/parametric surface primitive aligned with STEP AP214.
  AnalyticSurface* = object
    case kind*: SurfaceKind
    of skPlane:
      planeOrigin*: Vec3
      planeNormal*: Vec3
      planeRefDir*: Vec3
    of skCylinder:
      cylOrigin*: Vec3
      cylAxis*: Vec3
      cylRefDir*: Vec3
      cylRadius*: float
    of skCone:
      coneOrigin*: Vec3
      coneAxis*: Vec3
      coneRefDir*: Vec3
      coneBaseRadius*: float
      coneSemiAngle*: float
    of skSphere:
      sphereCenter*: Vec3
      sphereAxis*: Vec3
      sphereRefDir*: Vec3
      sphereRadius*: float
    of skTorus:
      torusCenter*: Vec3
      torusAxis*: Vec3
      torusRefDir*: Vec3
      torusMajorRadius*: float
      torusMinorRadius*: float

func newSurfaceRef*(id: uint32, sameSense: bool): SurfaceRef =
  SurfaceRef(id: id, sameSense: sameSense)

func `==`*(a, b: AnalyticSurface): bool =
  ## Explicit equality for the variant object (Nim's generic `==` for case
  ## objects cannot compare branches with different fields).
  if a.kind != b.kind:
    return false
  case a.kind
  of skPlane:
    a.planeOrigin == b.planeOrigin and a.planeNormal == b.planeNormal and
      a.planeRefDir == b.planeRefDir
  of skCylinder:
    a.cylOrigin == b.cylOrigin and a.cylAxis == b.cylAxis and
      a.cylRefDir == b.cylRefDir and a.cylRadius == b.cylRadius
  of skCone:
    a.coneOrigin == b.coneOrigin and a.coneAxis == b.coneAxis and
      a.coneRefDir == b.coneRefDir and a.coneBaseRadius == b.coneBaseRadius and
      a.coneSemiAngle == b.coneSemiAngle
  of skSphere:
    a.sphereCenter == b.sphereCenter and a.sphereAxis == b.sphereAxis and
      a.sphereRefDir == b.sphereRefDir and a.sphereRadius == b.sphereRadius
  of skTorus:
    a.torusCenter == b.torusCenter and a.torusAxis == b.torusAxis and
      a.torusRefDir == b.torusRefDir and a.torusMajorRadius == b.torusMajorRadius and
      a.torusMinorRadius == b.torusMinorRadius

func flipped*(s: SurfaceRef): SurfaceRef =
  SurfaceRef(id: s.id, sameSense: not s.sameSense)

## Construct a deterministic unit vector orthogonal to unit vector `axis`.
func orthoRefDir*(axis: Vec3, preferred: Option[Vec3] = none(Vec3)): Vec3 =
  if preferred.isSome:
    let p = preferred.get
    let proj = p - axis * p.dot(axis)
    if proj.lenSq() > 1e-18:
      return proj.normalized()
  let fallback = if abs(axis.x) < 0.9: Vec3X else: Vec3Y
  fallback.cross(axis).normalized()

# ---------------------------------------------------------------------------
# Constructors
# ---------------------------------------------------------------------------

func plane*(origin, normal: Vec3): AnalyticSurface =
  let n = normal.normalized()
  AnalyticSurface(
    kind: skPlane,
    planeOrigin: origin,
    planeNormal: n,
    planeRefDir: orthoRefDir(n),
  )

func cylinder*(origin, axis: Vec3, radius: float): AnalyticSurface =
  let a = axis.normalized()
  AnalyticSurface(
    kind: skCylinder,
    cylOrigin: origin,
    cylAxis: a,
    cylRefDir: orthoRefDir(a, some(Vec3X)),
    cylRadius: radius,
  )

func cone*(origin, axis: Vec3, baseRadius, semiAngle: float): AnalyticSurface =
  let a = axis.normalized()
  AnalyticSurface(
    kind: skCone,
    coneOrigin: origin,
    coneAxis: a,
    coneRefDir: orthoRefDir(a, some(Vec3X)),
    coneBaseRadius: fmax(baseRadius, 0.0),
    coneSemiAngle: clamp(semiAngle, 1e-7, FrcPi2 - 1e-7),
  )

func sphere*(center: Vec3, radius: float): AnalyticSurface =
  AnalyticSurface(
    kind: skSphere,
    sphereCenter: center,
    sphereAxis: Vec3Z,
    sphereRefDir: Vec3X,
    sphereRadius: radius,
  )

func torus*(center, axis: Vec3, majorRadius, minorRadius: float): AnalyticSurface =
  let a = axis.normalized()
  AnalyticSurface(
    kind: skTorus,
    torusCenter: center,
    torusAxis: a,
    torusRefDir: orthoRefDir(a, some(Vec3X)),
    torusMajorRadius: majorRadius,
    torusMinorRadius: minorRadius,
  )

# ---------------------------------------------------------------------------
# Transforms
# ---------------------------------------------------------------------------

## Translate the surface by `delta`.
func translated*(s: AnalyticSurface, delta: Vec3): AnalyticSurface =
  result = s
  case s.kind
  of skPlane: result.planeOrigin = s.planeOrigin + delta
  of skCylinder: result.cylOrigin = s.cylOrigin + delta
  of skCone: result.coneOrigin = s.coneOrigin + delta
  of skSphere: result.sphereCenter = s.sphereCenter + delta
  of skTorus: result.torusCenter = s.torusCenter + delta

## Rotate the surface by proper orthogonal 3x3 matrix `m`.
func rotatedMat3*(s: AnalyticSurface, m: array[3, array[3, float]]): AnalyticSurface =
  case s.kind
  of skPlane:
    let n = s.planeNormal.mulMat3(m).normalized()
    AnalyticSurface(
      kind: skPlane,
      planeOrigin: s.planeOrigin.mulMat3(m),
      planeNormal: n,
      planeRefDir: orthoRefDir(n, some(s.planeRefDir.mulMat3(m))),
    )
  of skCylinder:
    let a = s.cylAxis.mulMat3(m).normalized()
    AnalyticSurface(
      kind: skCylinder,
      cylOrigin: s.cylOrigin.mulMat3(m),
      cylAxis: a,
      cylRefDir: orthoRefDir(a, some(s.cylRefDir.mulMat3(m))),
      cylRadius: s.cylRadius,
    )
  of skCone:
    let a = s.coneAxis.mulMat3(m).normalized()
    AnalyticSurface(
      kind: skCone,
      coneOrigin: s.coneOrigin.mulMat3(m),
      coneAxis: a,
      coneRefDir: orthoRefDir(a, some(s.coneRefDir.mulMat3(m))),
      coneBaseRadius: s.coneBaseRadius,
      coneSemiAngle: s.coneSemiAngle,
    )
  of skSphere:
    let a = s.sphereAxis.mulMat3(m).normalized()
    AnalyticSurface(
      kind: skSphere,
      sphereCenter: s.sphereCenter.mulMat3(m),
      sphereAxis: a,
      sphereRefDir: orthoRefDir(a, some(s.sphereRefDir.mulMat3(m))),
      sphereRadius: s.sphereRadius,
    )
  of skTorus:
    let a = s.torusAxis.mulMat3(m).normalized()
    AnalyticSurface(
      kind: skTorus,
      torusCenter: s.torusCenter.mulMat3(m),
      torusAxis: a,
      torusRefDir: orthoRefDir(a, some(s.torusRefDir.mulMat3(m))),
      torusMajorRadius: s.torusMajorRadius,
      torusMinorRadius: s.torusMinorRadius,
    )

## Apply component-wise scale `s`, including reflections. Returns `none` when a
## non-uniform scale turns a circular quadric into an unsupported elliptical one.
func scaled*(surf: AnalyticSurface, s: Vec3): Option[AnalyticSurface] =
  let ax = abs(s.x)
  let ay = abs(s.y)
  let az = abs(s.z)
  let maxS = fmax(fmax(ax, ay), az)
  if not maxS.isFinite or ax < 1e-12 or ay < 1e-12 or az < 1e-12:
    return none(AnalyticSurface)
  let scalePt = proc(p: Vec3): Vec3 = vec3(p.x * s.x, p.y * s.y, p.z * s.z)
  let isUniform = abs(ax - ay) <= 1e-9 * maxS and abs(ay - az) <= 1e-9 * maxS

  case surf.kind
  of skPlane:
    let invN = vec3(surf.planeNormal.x / s.x, surf.planeNormal.y / s.y, surf.planeNormal.z / s.z)
    if invN.lenSq() < 1e-24:
      return none(AnalyticSurface)
    let n = invN.normalized()
    let r = orthoRefDir(n, some(scalePt(surf.planeRefDir)))
    some(AnalyticSurface(
      kind: skPlane,
      planeOrigin: scalePt(surf.planeOrigin),
      planeNormal: n,
      planeRefDir: r,
    ))
  of skCylinder:
    if isUniform:
      let a = scalePt(surf.cylAxis).normalized()
      let r = orthoRefDir(a, some(scalePt(surf.cylRefDir)))
      return some(AnalyticSurface(
        kind: skCylinder,
        cylOrigin: scalePt(surf.cylOrigin),
        cylAxis: a,
        cylRefDir: r,
        cylRadius: surf.cylRadius * ax,
      ))
    # Preserve axis-aligned cylinders stretched along their axis when the two
    # perpendicular scale factors match.
    var perpScale: Option[float] = none(float)
    if abs(surf.cylAxis.x) > 1.0 - 1e-9 and abs(ay - az) <= 1e-9 * maxS:
      perpScale = some(ay)
    elif (abs(surf.cylAxis.y) > 1.0 - 1e-9 and abs(ax - az) <= 1e-9 * maxS) or
        (abs(surf.cylAxis.z) > 1.0 - 1e-9 and abs(ax - ay) <= 1e-9 * maxS):
      perpScale = some(ax)
    if perpScale.isNone:
      return none(AnalyticSurface)
    let a = scalePt(surf.cylAxis).normalized()
    let r = orthoRefDir(a, some(scalePt(surf.cylRefDir)))
    some(AnalyticSurface(
      kind: skCylinder,
      cylOrigin: scalePt(surf.cylOrigin),
      cylAxis: a,
      cylRefDir: r,
      cylRadius: surf.cylRadius * perpScale.get,
    ))
  of skCone:
    if isUniform:
      let a = scalePt(surf.coneAxis).normalized()
      let r = orthoRefDir(a, some(scalePt(surf.coneRefDir)))
      return some(AnalyticSurface(
        kind: skCone,
        coneOrigin: scalePt(surf.coneOrigin),
        coneAxis: a,
        coneRefDir: r,
        coneBaseRadius: surf.coneBaseRadius * ax,
        coneSemiAngle: surf.coneSemiAngle,
      ))
    var axialRadial: Option[(float, float)] = none((float, float))
    if abs(surf.coneAxis.x) > 1.0 - 1e-9 and abs(ay - az) <= 1e-9 * maxS:
      axialRadial = some((ax, ay))
    elif abs(surf.coneAxis.y) > 1.0 - 1e-9 and abs(ax - az) <= 1e-9 * maxS:
      axialRadial = some((ay, ax))
    elif abs(surf.coneAxis.z) > 1.0 - 1e-9 and abs(ax - ay) <= 1e-9 * maxS:
      axialRadial = some((az, ax))
    if axialRadial.isNone:
      return none(AnalyticSurface)
    let (axialScale, radialScale) = axialRadial.get
    let newAngle = arctan(tan(surf.coneSemiAngle) * (radialScale / axialScale))
    if newAngle < 1e-7 or newAngle > FrcPi2 - 1e-7:
      return none(AnalyticSurface)
    let a = scalePt(surf.coneAxis).normalized()
    let r = orthoRefDir(a, some(scalePt(surf.coneRefDir)))
    some(AnalyticSurface(
      kind: skCone,
      coneOrigin: scalePt(surf.coneOrigin),
      coneAxis: a,
      coneRefDir: r,
      coneBaseRadius: surf.coneBaseRadius * radialScale,
      coneSemiAngle: newAngle,
    ))
  of skSphere:
    if not isUniform:
      return none(AnalyticSurface)
    let a = scalePt(surf.sphereAxis).normalized()
    let r = orthoRefDir(a, some(scalePt(surf.sphereRefDir)))
    some(AnalyticSurface(
      kind: skSphere,
      sphereCenter: scalePt(surf.sphereCenter),
      sphereAxis: a,
      sphereRefDir: r,
      sphereRadius: surf.sphereRadius * ax,
    ))
  of skTorus:
    if not isUniform:
      return none(AnalyticSurface)
    let a = scalePt(surf.torusAxis).normalized()
    let r = orthoRefDir(a, some(scalePt(surf.torusRefDir)))
    some(AnalyticSurface(
      kind: skTorus,
      torusCenter: scalePt(surf.torusCenter),
      torusAxis: a,
      torusRefDir: r,
      torusMajorRadius: surf.torusMajorRadius * ax,
      torusMinorRadius: surf.torusMinorRadius * ax,
    ))

## Apply a similarity transform around `pivot`: `p' = pivot + R * ((p - pivot) * sc) + shift`.
func similarityTransformed*(
    s: AnalyticSurface,
    pivot: Vec3,
    sc: float,
    rot: Option[array[3, array[3, float]]],
    shift: Vec3,
): Option[AnalyticSurface] =
  let scaled = s.translated(-pivot).scaled(vec3(sc, sc, sc))
  if scaled.isNone:
    return none(AnalyticSurface)
  var t = scaled.get
  if rot.isSome:
    t = t.rotatedMat3(rot.get)
  some(t.translated(pivot + shift))

# ---------------------------------------------------------------------------
# Validity, distance fields, normals, projection
# ---------------------------------------------------------------------------

## True if all stored parameters are finite and strictly valid.
func isValid*(s: AnalyticSurface): bool =
  case s.kind
  of skPlane:
    s.planeOrigin.isFinite and s.planeNormal.isFinite and s.planeRefDir.isFinite and
      s.planeNormal.lenSq > 0.5 and s.planeRefDir.lenSq > 0.5
  of skCylinder:
    s.cylOrigin.isFinite and s.cylAxis.isFinite and s.cylRefDir.isFinite and
      s.cylAxis.lenSq > 0.5 and s.cylRadius.isFinite and s.cylRadius > 1e-9
  of skCone:
    s.coneOrigin.isFinite and s.coneAxis.isFinite and s.coneRefDir.isFinite and
      s.coneAxis.lenSq > 0.5 and s.coneBaseRadius.isFinite and s.coneBaseRadius >= 0.0 and
      s.coneSemiAngle.isFinite and s.coneSemiAngle > 1e-7 and
      s.coneSemiAngle < FrcPi2 - 1e-7
  of skSphere:
    s.sphereCenter.isFinite and s.sphereAxis.isFinite and s.sphereRefDir.isFinite and
      s.sphereRadius.isFinite and s.sphereRadius > 1e-9
  of skTorus:
    s.torusCenter.isFinite and s.torusAxis.isFinite and s.torusRefDir.isFinite and
      s.torusMajorRadius.isFinite and s.torusMinorRadius.isFinite and
      s.torusMinorRadius > 1e-9 and s.torusMajorRadius > s.torusMinorRadius + 1e-9

## Exact Euclidean signed distance `f(p)` (0 on the surface, positive outside).
func signedDistance*(s: AnalyticSurface, p: Vec3): float =
  case s.kind
  of skPlane:
    (p - s.planeOrigin).dot(s.planeNormal)
  of skCylinder:
    let d = p - s.cylOrigin
    let radial = d - s.cylAxis * d.dot(s.cylAxis)
    radial.len - s.cylRadius
  of skCone:
    let d = p - s.coneOrigin
    let z = d.dot(s.coneAxis)
    let radial = (d - s.coneAxis * z).len
    let (sa, ca) = (sin(s.coneSemiAngle), cos(s.coneSemiAngle))
    # Exact perpendicular signed distance to the cone's generator line:
    # (r - r_0) * cos(alpha) - z * sin(alpha)
    (radial - s.coneBaseRadius) * ca - z * sa
  of skSphere:
    (p - s.sphereCenter).len - s.sphereRadius
  of skTorus:
    let d = p - s.torusCenter
    let z = d.dot(s.torusAxis)
    let rXy = (d - s.torusAxis * z).len
    sqrt((rXy - s.torusMajorRadius) * (rXy - s.torusMajorRadius) + z * z) -
      s.torusMinorRadius

## Canonical outward unit normal `grad f(p)` (unit length away from singular axes).
func unitNormal*(s: AnalyticSurface, p: Vec3): Vec3 =
  case s.kind
  of skPlane:
    s.planeNormal
  of skCylinder:
    let d = p - s.cylOrigin
    let radial = d - s.cylAxis * d.dot(s.cylAxis)
    if radial.lenSq > 1e-24: radial.normalized else: s.cylRefDir
  of skCone:
    let d = p - s.coneOrigin
    let radial = d - s.coneAxis * d.dot(s.coneAxis)
    let er = if radial.lenSq > 1e-24: radial.normalized else: s.coneRefDir
    let (sa, ca) = (sin(s.coneSemiAngle), cos(s.coneSemiAngle))
    (er * ca - s.coneAxis * sa).normalized
  of skSphere:
    let d = p - s.sphereCenter
    if d.lenSq > 1e-24: d.normalized else: s.sphereAxis
  of skTorus:
    let d = p - s.torusCenter
    let z = d.dot(s.torusAxis)
    let radial = d - s.torusAxis * z
    let er = if radial.lenSq > 1e-24: radial.normalized else: s.torusRefDir
    let tubeCenter = s.torusCenter + er * s.torusMajorRadius
    let toP = p - tubeCenter
    if toP.lenSq > 1e-24: toP.normalized else: er

## Outward solid normal taking `SurfaceRef.sameSense` into account.
func orientedNormal*(s: AnalyticSurface, p: Vec3, sameSense: bool): Vec3 =
  let n = s.unitNormal(p)
  if sameSense: n else: -n

## Exact closed-form orthogonal projection of `p` onto this surface.
func projectPoint*(s: AnalyticSurface, p: Vec3): Vec3 =
  let f = s.signedDistance(p)
  let n = s.unitNormal(p)
  p - n * f

# ---------------------------------------------------------------------------
# Offsets and oriented quadric matching
# ---------------------------------------------------------------------------

## Offset the surface along its canonical outward normal by `d` (negative
## offsets inward). Returns `none` if offsetting collapses a curved surface to
## a non-positive radius.
func offset*(s: AnalyticSurface, d: float): Option[AnalyticSurface] =
  if not d.isFinite:
    return none(AnalyticSurface)
  case s.kind
  of skPlane:
    some(AnalyticSurface(
      kind: skPlane,
      planeOrigin: s.planeOrigin + s.planeNormal * d,
      planeNormal: s.planeNormal,
      planeRefDir: s.planeRefDir,
    ))
  of skCylinder:
    let r = s.cylRadius + d
    if r > 1e-9:
      some(AnalyticSurface(
        kind: skCylinder,
        cylOrigin: s.cylOrigin,
        cylAxis: s.cylAxis,
        cylRefDir: s.cylRefDir,
        cylRadius: r,
      ))
    else:
      none(AnalyticSurface)
  of skCone:
    let (sa, ca) = (sin(s.coneSemiAngle), cos(s.coneSemiAngle))
    let r0 = s.coneBaseRadius + d / ca
    if r0 >= 0.0:
      some(AnalyticSurface(
        kind: skCone,
        coneOrigin: s.coneOrigin,
        coneAxis: s.coneAxis,
        coneRefDir: s.coneRefDir,
        coneBaseRadius: r0,
        coneSemiAngle: s.coneSemiAngle,
      ))
    else:
      # Shift origin along +axis to the new apex where radius = 0.
      let shiftZ = -r0 / (sa / ca)
      some(AnalyticSurface(
        kind: skCone,
        coneOrigin: s.coneOrigin + s.coneAxis * shiftZ,
        coneAxis: s.coneAxis,
        coneRefDir: s.coneRefDir,
        coneBaseRadius: 0.0,
        coneSemiAngle: s.coneSemiAngle,
      ))
  of skSphere:
    let r = s.sphereRadius + d
    if r > 1e-9:
      some(AnalyticSurface(
        kind: skSphere,
        sphereCenter: s.sphereCenter,
        sphereAxis: s.sphereAxis,
        sphereRefDir: s.sphereRefDir,
        sphereRadius: r,
      ))
    else:
      none(AnalyticSurface)
  of skTorus:
    let r = s.torusMinorRadius + d
    if r > 1e-9 and s.torusMajorRadius > r + 1e-9:
      some(AnalyticSurface(
        kind: skTorus,
        torusCenter: s.torusCenter,
        torusAxis: s.torusAxis,
        torusRefDir: s.torusRefDir,
        torusMajorRadius: s.torusMajorRadius,
        torusMinorRadius: r,
      ))
    else:
      none(AnalyticSurface)

## Check if two plane surfaces (with their respective `sameSense` flags)
## represent the exact same oriented geometric plane within `distTol`.
func sameOrientedPlane*(
    s: AnalyticSurface, sameSenseA: bool, other: AnalyticSurface,
    sameSenseB: bool, distTol: float,
): bool =
  if s.kind != skPlane or other.kind != skPlane:
    return false
  let oa = s.planeOrigin
  let na = s.planeNormal
  let ob = other.planeOrigin
  let nb = other.planeNormal
  let effA = if sameSenseA: na else: -na
  let effB = if sameSenseB: nb else: -nb
  effA.dot(effB) > 1.0 - 1e-8 and abs((ob - oa).dot(effA)) <= distTol

## Check if two non-plane surfaces represent the same geometric quadric with
## the same oriented normal direction within `distTol`.
func sameOrientedQuadric*(
    s: AnalyticSurface, sameSenseA: bool, other: AnalyticSurface,
    sameSenseB: bool, distTol: float,
): bool =
  if sameSenseA != sameSenseB:
    return false
  if s.kind != other.kind:
    return false
  case s.kind
  of skCylinder:
    let d = other.cylOrigin - s.cylOrigin
    let perp = d - s.cylAxis * d.dot(s.cylAxis)
    abs(s.cylAxis.dot(other.cylAxis)) > 1.0 - 1e-8 and
      abs(s.cylRadius - other.cylRadius) <= distTol and perp.len <= distTol
  of skSphere:
    (s.sphereCenter - other.sphereCenter).len <= distTol and
      abs(s.sphereRadius - other.sphereRadius) <= distTol
  of skTorus:
    (s.torusCenter - other.torusCenter).len <= distTol and
      abs(s.torusAxis.dot(other.torusAxis)) > 1.0 - 1e-8 and
      abs(s.torusMajorRadius - other.torusMajorRadius) <= distTol and
      abs(s.torusMinorRadius - other.torusMinorRadius) <= distTol
  else:
    false

# ---------------------------------------------------------------------------
# Newton solvers for exact surface intersections (STEP B-Rep corners)
# ---------------------------------------------------------------------------

## Solve a 3x3 linear system `A x = b` via partial-pivoting Gaussian
## elimination. Returns `none` if the matrix is singular or ill-conditioned.
func solve3x3*(a0: array[3, array[3, float]], b0: array[3, float]): Option[array[3, float]] =
  var a = a0
  var b = b0
  for col in 0..<3:
    var pivot = col
    var maxAbs = abs(a[col][col])
    for offset in 0..<(3 - col - 1):
      let r = col + 1 + offset
      let v = abs(a[r][col])
      if v > maxAbs:
        maxAbs = v
        pivot = r
    if not maxAbs.isFinite or maxAbs < 1e-12:
      return none(array[3, float])
    if pivot != col:
      swap(a[col], a[pivot])
      swap(b[col], b[pivot])
    let diag = a[col][col]
    let pivotRow = a[col]
    for row in (col + 1)..<3:
      let factor = a[row][col] / diag
      a[row][col] = 0.0
      for k in (col + 1)..<3:
        a[row][k] -= factor * pivotRow[k]
      b[row] -= factor * b[col]
  var x: array[3, float]
  for row in countdown(2, 0):
    var sum = b[row]
    for k in (row + 1)..<3:
      sum -= a[row][k] * x[k]
    x[row] = sum / a[row][row]
    if not x[row].isFinite:
      return none(array[3, float])
  some(x)

## Snap a polyhedral corner vertex `seed` to the exact intersection of 3
## analytic surfaces via damped 3x3 Newton-Raphson.
func snap3Surfaces*(
    s0, s1, s2: AnalyticSurface, seed: Vec3, maxDisp: float,
): Option[Vec3] =
  var p = seed
  for _ in 0..<10:
    let f0 = s0.signedDistance(p)
    let f1 = s1.signedDistance(p)
    let f2 = s2.signedDistance(p)
    let err = fmax(fmax(abs(f0), abs(f1)), abs(f2))
    if err < 1e-12:
      if (p - seed).len <= maxDisp:
        return some(p)
      return none(Vec3)
    let g0 = s0.unitNormal(p)
    let g1 = s1.unitNormal(p)
    let g2 = s2.unitNormal(p)
    let det = abs(g0.dot(g1.cross(g2)))
    if det < 1e-6:
      return none(Vec3)
    let j = [
      [g0.x, g0.y, g0.z],
      [g1.x, g1.y, g1.z],
      [g2.x, g2.y, g2.z],
    ]
    let step = solve3x3(j, [-f0, -f1, -f2])
    if step.isNone:
      return none(Vec3)
    let dp = vec3(step.get[0], step.get[1], step.get[2])
    let dpLen = dp.len
    if not dpLen.isFinite or dpLen > maxDisp * 4.0:
      return none(Vec3)
    p = p + dp
    if (p - seed).len > maxDisp * 2.0:
      return none(Vec3)
    if dpLen < 1e-13:
      break
  let finalErr = fmax(
    fmax(abs(s0.signedDistance(p)), abs(s1.signedDistance(p))),
    abs(s2.signedDistance(p)),
  )
  if finalErr < 1e-10 and (p - seed).len <= maxDisp:
    some(p)
  else:
    none(Vec3)

## Project `seed` onto the intersection curve `{f_a(p) = 0, f_b(p) = 0}` via
## Levenberg-Marquardt damped 2x3 Gauss-Newton.
func project2Surfaces*(sa, sb: AnalyticSurface, seed: Vec3, maxDisp: float): Vec3 =
  var p = seed
  for _ in 0..<12:
    let fa = sa.signedDistance(p)
    let fb = sb.signedDistance(p)
    let err = fmax(abs(fa), abs(fb))
    if err < 1e-12:
      break
    let ga = sa.unitNormal(p)
    let gb = sb.unitNormal(p)
    let a00 = ga.dot(ga)
    let a01 = ga.dot(gb)
    let a11 = gb.dot(gb)
    let crossSq = ga.cross(gb).lenSq
    # Smooth LM damping when gradients are nearly parallel (tangential saddle).
    let lambda = if crossSq < 1e-6: 1e-5 else: 0.0
    let m00 = a00 + lambda
    let m11 = a11 + lambda
    let det = m00 * m11 - a01 * a01
    if not det.isFinite or abs(det) < 1e-18:
      break
    let invDet = 1.0 / det
    let y0 = (m11 * (-fa) - a01 * (-fb)) * invDet
    let y1 = (-a01 * (-fa) + m00 * (-fb)) * invDet
    var dp = ga * y0 + gb * y1
    let dpLen = dp.len
    if not dpLen.isFinite:
      break
    if dpLen > maxDisp:
      dp = dp * (maxDisp / dpLen)
    let cand = p + dp
    if (cand - seed).len > maxDisp * 1.5:
      break
    let candErr = fmax(abs(sa.signedDistance(cand)), abs(sb.signedDistance(cand)))
    if candErr <= err + 1e-13:
      p = cand
      if dpLen < 1e-13:
        break
    else:
      # Backtrack half-step once.
      let half = p + dp * 0.5
      let halfErr = fmax(abs(sa.signedDistance(half)), abs(sb.signedDistance(half)))
      if halfErr < err:
        p = half
      else:
        break
  p

## Exact unit tangent of the intersection curve `{f_a = 0, f_b = 0}` at `p`,
## oriented to agree with `chordHint`.
func intersectionTangent*(sa, sb: AnalyticSurface, p, chordHint: Vec3): Vec3 =
  let hint = if chordHint.lenSq > 1e-24: chordHint.normalized else: Vec3X
  let ga = sa.unitNormal(p)
  let gb = sb.unitNormal(p)
  let t = ga.cross(gb)
  let tl = t.len
  if tl > 1e-4:
    let dir = t / tl
    if dir.dot(hint) >= 0.0: dir else: -dir
  else:
    hint
