## Exact analytic surface metadata tracked alongside `PolyMesh`.
##
## Port of `sculta-core/src/analytic.rs` (subset needed by the mesh core:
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
