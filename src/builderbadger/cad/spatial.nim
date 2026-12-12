## Spatial grounding for CAD assemblies: point-at-the-part surface probing and
## persistent Named Spot anchor verification across parametric rebuilds.
##
## Port of `drawingbadger-cad/src/spatial.rs`. Powered by exact `AnalyticSurface` tags
## so a 3D point immediately identifies whether the surface is planar,
## cylindrical (exact bore/boss diameter and axis), conical, spherical,
## toroidal, or freeform.

import std/[math, options, strutils]
import ../core/[analytic, errors, mesh, scene, spatial, vecmath]
import ./errors

type
  ProbedKind* = enum
    pkPlane
    pkCylinder
    pkCone
    pkSphere
    pkTorus
    pkFreeform

  ## Classified geometric surface at a probed point.
  ProbedSurfaceKind* = object
    case kind*: ProbedKind
    of pkPlane:
      planeNormal*: array[3, float]
    of pkCylinder:
      cylDiameter*: float
      cylRadius*: float
      cylAxis*: array[3, float]
      cylOrigin*: array[3, float]
      cylConcaveBore*: bool
    of pkCone:
      coneApex*: array[3, float]
      coneAxis*: array[3, float]
      coneHalfAngleDeg*: float
      coneConcave*: bool
    of pkSphere:
      sphereCenter*: array[3, float]
      sphereDiameter*: float
      sphereRadius*: float
      sphereConcave*: bool
    of pkTorus:
      torusCenter*: array[3, float]
      torusAxis*: array[3, float]
      torusMajorDiameter*: float
      torusMinorDiameter*: float
      torusConcave*: bool
    of pkFreeform:
      freeformNormal*: array[3, float]

  ## Result of probing the closest surface to a 3D query point.
  SurfaceProbeResult* = object
    part*: string
    faceIndex*: int
    faceTag*: Option[string]
    queryPoint*: array[3, float]
    closestPoint*: array[3, float]
    distance*: float
    normal*: array[3, float]
    surface*: ProbedSurfaceKind

  ## A named surface anchor ("Named Spot") attached to a model feature so
  ## rebuilds can verify whether the underlying surface stayed attached.
  NamedAnchor* = object
    name*: string
    part*: Option[string]
    point*: array[3, float]
    expectedNormal*: Option[array[3, float]]

  AnchorStatus* = enum
    ## Anchor sits on the target surface within positional and normal tolerances.
    asOnSurface
    ## Anchor still projects onto a nearby face, but its surface moved or
    ## tilted past tolerance.
    asDrifted
    ## Target part disappeared or the nearest surface is far from the anchor.
    asDetached

  ## Verification result for one `NamedAnchor` against a rebuilt scene.
  AnchorCheckResult* = object
    name*: string
    status*: AnchorStatus
    part*: Option[string]
    displacement*: float
    normalAngleDeg*: Option[float]
    closestPoint*: Option[array[3, float]]
    surface*: Option[ProbedSurfaceKind]
    message*: string

func asStr*(s: AnchorStatus): string =
  case s
  of asOnSurface: "on_surface"
  of asDrifted: "drifted"
  of asDetached: "detached"

func asStr*(k: ProbedKind): string =
  case k
  of pkPlane: "plane"
  of pkCylinder: "cylinder"
  of pkCone: "cone"
  of pkSphere: "sphere"
  of pkTorus: "torus"
  of pkFreeform: "freeform"

proc classifyFaceSurface(
    m: PolyMesh, faceIdx: int, fallbackNormal: Vec3
): ProbedSurfaceKind =
  let srefOpt = m.faces[faceIdx].surface
  if srefOpt.isSome:
    let sref = srefOpt.get
    if int(sref.id) < m.surfaces.len:
      let surf = m.surfaces[int(sref.id)]
      case surf.kind
      of skPlane:
        let n = if not sref.sameSense: -surf.planeNormal else: surf.planeNormal
        return ProbedSurfaceKind(
          kind: pkPlane, planeNormal: [n.x, n.y, n.z]
        )
      of skCylinder:
        return ProbedSurfaceKind(
          kind: pkCylinder,
          cylDiameter: surf.cylRadius * 2.0,
          cylRadius: surf.cylRadius,
          cylAxis: [surf.cylAxis.x, surf.cylAxis.y, surf.cylAxis.z],
          cylOrigin: [surf.cylOrigin.x, surf.cylOrigin.y, surf.cylOrigin.z],
          cylConcaveBore: not sref.sameSense,
        )
      of skCone:
        let tanA = tan(surf.coneSemiAngle)
        let apex =
          if abs(tanA) > 1e-12:
            surf.coneOrigin - surf.coneAxis * (surf.coneBaseRadius / tanA)
          else:
            surf.coneOrigin
        return ProbedSurfaceKind(
          kind: pkCone,
          coneApex: [apex.x, apex.y, apex.z],
          coneAxis: [surf.coneAxis.x, surf.coneAxis.y, surf.coneAxis.z],
          coneHalfAngleDeg: surf.coneSemiAngle * (180.0 / PI),
          coneConcave: not sref.sameSense,
        )
      of skSphere:
        return ProbedSurfaceKind(
          kind: pkSphere,
          sphereCenter: [
            surf.sphereCenter.x, surf.sphereCenter.y, surf.sphereCenter.z
          ],
          sphereDiameter: surf.sphereRadius * 2.0,
          sphereRadius: surf.sphereRadius,
          sphereConcave: not sref.sameSense,
        )
      of skTorus:
        return ProbedSurfaceKind(
          kind: pkTorus,
          torusCenter: [
            surf.torusCenter.x, surf.torusCenter.y, surf.torusCenter.z
          ],
          torusAxis: [surf.torusAxis.x, surf.torusAxis.y, surf.torusAxis.z],
          torusMajorDiameter: surf.torusMajorRadius * 2.0,
          torusMinorDiameter: surf.torusMinorRadius * 2.0,
          torusConcave: not sref.sameSense,
        )
  ProbedSurfaceKind(
    kind: pkFreeform,
    freeformNormal: [fallbackNormal.x, fallbackNormal.y, fallbackNormal.z],
  )

## Probe the closest surface on a single `PolyMesh` to `queryPoint`.
proc probeMeshSurface*(
    partName: string, m: PolyMesh, queryPoint: array[3, float]
): SurfaceProbeResult =
  if m.faces.len == 0:
    raise newException(
      InvalidGeometryError, "part '" & partName & "' has no faces"
    )
  let q = vec3(queryPoint[0], queryPoint[1], queryPoint[2])
  var bestDistSq = Inf
  var bestFace = 0
  var bestPt = Vec3Zero

  for fi, face in m.faces:
    if face.verts.len < 3:
      continue
    let p0 = m.verts[face.verts[0]]
    for k in 1 ..< face.verts.len - 1:
      let p1 = m.verts[face.verts[k]]
      let p2 = m.verts[face.verts[k + 1]]
      let c = closestPtOnTri(q, p0, p1, p2)
      let d2 = (q - c).lenSq()
      if d2 < bestDistSq:
        bestDistSq = d2
        bestFace = fi
        bestPt = c

  if not isFinite(bestDistSq):
    raise newException(
      InvalidGeometryError,
      "part '" & partName & "' contains only degenerate faces",
    )

  let n = m.faceNormal(bestFace)
  let nUnit = if n.lenSq() > 1e-24: n.normalized() else: Vec3Z

  let surface = classifyFaceSurface(m, bestFace, nUnit)
  let faceTag =
    if m.faces[bestFace].tags.len > 0:
      some(m.faces[bestFace].tags[0])
    else:
      none(string)

  SurfaceProbeResult(
    part: partName,
    faceIndex: bestFace,
    faceTag: faceTag,
    queryPoint: queryPoint,
    closestPoint: [bestPt.x, bestPt.y, bestPt.z],
    distance: sqrt(bestDistSq),
    normal: [nUnit.x, nUnit.y, nUnit.z],
    surface: surface,
  )

## Probe the closest surface across an entire scene to `queryPoint`.
proc probeSceneSurface*(
    s: Scene, queryPoint: array[3, float], partFilter: Option[string]
): SurfaceProbeResult =
  var best: Option[SurfaceProbeResult] = none(SurfaceProbeResult)
  for name in s.partNames():
    if partFilter.isSome and name != partFilter.get:
      continue
    # Rust skips parts it cannot read and parts whose probe fails (empty or
    # degenerate meshes), so one bad part never aborts the whole probe.
    try:
      let m = s.getPart(name)[]
      let hit = probeMeshSurface(name, m, queryPoint)
      let replace =
        if best.isNone: true
        else: hit.distance < best.get.distance
      if replace:
        best = some(hit)
    except DrawingbadgerError:
      continue
  if best.isNone:
    if partFilter.isSome:
      raise newException(
        InvalidGeometryError,
        "part '" & partFilter.get & "' not found or has no faces",
      )
    raise newException(
      InvalidGeometryError, "scene has no faces to probe"
    )
  best.get

func fmt2(x: float): string = formatFloat(x, ffDecimal, 2)
func fmt1(x: float): string = formatFloat(x, ffDecimal, 1)

## Verify a list of `NamedAnchor` spots against a rebuilt scene.
##
## - `posTol`: maximum surface displacement still considered `OnSurface`
## - `detachTol`: displacement above which the anchor is `Detached`
## - `normalTolDeg`: maximum normal tilt still considered `OnSurface`
proc verifyAnchors*(
    s: Scene,
    anchors: seq[NamedAnchor],
    posTol: float,
    detachTol: float,
    normalTolDeg: float,
): seq[AnchorCheckResult] =
  for a in anchors:
    var probeErr = ""
    var hit: SurfaceProbeResult
    var ok = true
    try:
      hit = probeSceneSurface(s, a.point, a.part)
    except DrawingbadgerError as e:
      # Rust formats the caught `CadError` with its `Display` prefix.
      probeErr = if e of CadError: cadErrorMessage(e) else: e.msg
      ok = false
    if not ok:
      result.add(AnchorCheckResult(
        name: a.name,
        status: asDetached,
        part: a.part,
        displacement: Inf,
        normalAngleDeg: none(float),
        closestPoint: none(array[3, float]),
        surface: none(ProbedSurfaceKind),
        message: "anchor '" & a.name & "' detached: " & probeErr,
      ))
      continue
    var normalAngle: Option[float] = none(float)
    if a.expectedNormal.isSome:
      let en = a.expectedNormal.get
      let aN = vec3(en[0], en[1], en[2]).normalized()
      let bN = vec3(hit.normal[0], hit.normal[1], hit.normal[2]).normalized()
      normalAngle = some(
        arccos(clamp(aN.dot(bN), -1.0, 1.0)) * (180.0 / PI)
      )
    let normalOk =
      if normalAngle.isSome: normalAngle.get <= normalTolDeg
      else: true
    var status: AnchorStatus
    var message: string
    if hit.distance > detachTol:
      status = asDetached
      message = "anchor '" & a.name & "' is " & fmt2(hit.distance) &
        " units away from nearest surface on '" & hit.part & "'"
    elif hit.distance > posTol or not normalOk:
      status = asDrifted
      var tilt = ""
      if normalAngle.isSome:
        tilt = " (normal tilt " & fmt1(normalAngle.get) & "°)"
      message = "anchor '" & a.name & "' drifted " & fmt2(hit.distance) &
        " units" & tilt & " on '" & hit.part & "'"
    else:
      status = asOnSurface
      message = "anchor '" & a.name & "' remains attached to '" & hit.part & "'"
    result.add(AnchorCheckResult(
      name: a.name,
      status: status,
      part: some(hit.part),
      displacement: hit.distance,
      normalAngleDeg: normalAngle,
      closestPoint: some(hit.closestPoint),
      surface: some(hit.surface),
      message: message,
    ))
