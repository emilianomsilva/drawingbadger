## Subtractive / CNC machinability DFM auditor powered by exact
## `AnalyticSurface` tags and the feature compiler subset.
##
## Port of `drawingbadger-cad/src/cnc_dfm.rs`: six deterministic checks in
## millimetres (watertight solid, bore L/D ratio, internal corner radius,
## thin-wall chatter, standard drill size, setup accessibility).

import std/[math, options, strutils, tables]
import ../core/[analytic, features, invariants, mesh, scene, units, vecmath]
import ./errors

type
  ## Supported CNC machine classes.
  CncMachine* = enum
    cmThreeAxis
    cmFiveAxis
    cmLathe

  ## Supported CNC stock materials.
  CncMaterial* = enum
    cmAlu6061
    cmSteel304
    cmBrass360
    cmDelrin

  ## Configuration for `auditCncMesh` / `auditCncScene`.
  CncOptions* = object
    machine*: CncMachine
    material*: CncMaterial
    ## Minimum endmill radius (mm) for internal pocket corners (default 1 mm).
    minEndmillRadiusMm*: float
    ## Scale multiplier converting mesh coordinates to millimetres (default 1).
    scaleToMm*: float

  CncCheckStatus* = enum
    ccsPass
    ccsWarn
    ccsFail

  CncCheck* = object
    id*: string
    status*: CncCheckStatus
    summary*: string
    hint*: Option[string]

  CncReport* = object
    partName*: string
    machine*: CncMachine
    material*: CncMaterial
    overall*: CncCheckStatus
    sizeMm*: array[3, float]
    boreCount*: int
    estimatedSetups*: int
    checks*: seq[CncCheck]

# ---------------------------------------------------------------------------
# Enums
# ---------------------------------------------------------------------------

## Parse a machine name (`3axis`, `5axis`, `lathe`, ...).
proc parseMachine*(s: string): CncMachine =
  case s.strip().toLowerAscii()
  of "3axis", "3-axis", "vmc", "mill": cmThreeAxis
  of "5axis", "5-axis", "trunnion": cmFiveAxis
  of "lathe", "turning", "swiss": cmLathe
  else:
    raise newException(
      InvalidOptionError,
      "unknown CNC machine '" & s.strip().toLowerAscii() &
        "' (use 3axis, 5axis, or lathe)",
    )

## Human label for a machine class.
func label*(m: CncMachine): string =
  case m
  of cmThreeAxis: "3-axis VMC"
  of cmFiveAxis: "5-axis Mill"
  of cmLathe: "CNC Lathe"

## Parse a material name (`alu6061`, `steel304`, ...).
proc parseMaterial*(s: string): CncMaterial =
  case s.strip().toLowerAscii()
  of "alu6061", "al6061", "aluminum", "aluminium": cmAlu6061
  of "steel304", "steel", "ss304": cmSteel304
  of "brass360", "brass": cmBrass360
  of "delrin", "pom", "acetal", "plastic": cmDelrin
  else:
    raise newException(
      InvalidOptionError,
      "unknown CNC material '" & s.strip().toLowerAscii() &
        "' (use alu6061, steel304, brass360, or delrin)",
    )

## Minimum safe wall thickness (mm) for a stock material.
func minWallMm*(m: CncMaterial): float =
  case m
  of cmSteel304: 0.5
  of cmAlu6061, cmBrass360: 0.8
  of cmDelrin: 1.5

## Rust `{:?}` name of a material.
func debugName*(m: CncMaterial): string =
  case m
  of cmAlu6061: "Alu6061"
  of cmSteel304: "Steel304"
  of cmBrass360: "Brass360"
  of cmDelrin: "Delrin"

## JSON name of a check status (`pass` / `warn` / `fail`).
func asStr*(s: CncCheckStatus): string =
  case s
  of ccsPass: "pass"
  of ccsWarn: "warn"
  of ccsFail: "fail"

## JSON name of a machine class.
func asStr*(m: CncMachine): string =
  case m
  of cmThreeAxis: "three_axis"
  of cmFiveAxis: "five_axis"
  of cmLathe: "lathe"

## JSON name of a material.
func asStr*(m: CncMaterial): string =
  case m
  of cmAlu6061: "alu6061"
  of cmSteel304: "steel304"
  of cmBrass360: "brass360"
  of cmDelrin: "delrin"

## Default CNC options: 3-axis VMC, aluminium 6061, 1 mm endmill, scale 1.
func defaultCncOptions*(): CncOptions =
  CncOptions(
    machine: cmThreeAxis,
    material: cmAlu6061,
    minEndmillRadiusMm: 1.0,
    scaleToMm: 1.0,
  )

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

func isStandardMetricDrill(diameterMm: float): bool =
  if not isFinite(diameterMm) or diameterMm <= 0.0:
    return false
  # Common metric drill/ream increments: 0.5 mm up to 25 mm, 1.0 mm above.
  let step = if diameterMm <= 25.0: 0.5 else: 1.0
  let nearest = round(diameterMm / step) * step
  if abs(diameterMm - nearest) <= 0.02:
    return true
  # Also accept common ISO metric tap-drill sizes (M2..M12).
  const TapDrills = [1.6, 2.05, 2.5, 3.3, 4.2, 5.0, 6.8, 8.5, 10.2, 12.0]
  for d in TapDrills:
    if abs(diameterMm - d) <= 0.03:
      return true
  false

func countDistinctBoreAxes(bores: seq[CylindricalFeature]): int =
  var axes: seq[Vec3] = @[]
  for b in bores:
    let a = fromArray(b.axis).normalized()
    var seen = false
    for prev in axes:
      if abs(prev.dot(a)) > 0.995:
        seen = true
        break
    if not seen:
      axes.add(a)
  axes.len

proc minConcaveFilletRadius(m: PolyMesh): Option[float] =
  var best: Option[float] = none(float)
  for f in m.faces:
    if f.surface.isNone:
      continue
    let sr = f.surface.get
    # Concave cylindrical surfaces have `sameSense == false`.
    if sr.sameSense:
      continue
    if int(sr.id) < m.surfaces.len and m.surfaces[int(sr.id)].kind == skCylinder:
      let radius = m.surfaces[int(sr.id)].cylRadius
      if isFinite(radius) and radius > 1e-6:
        best =
          if best.isNone: some(radius)
          else: some(min(best.get, radius))
  best

proc countSharpConcaveInternalEdges(m: PolyMesh): int =
  let adj = m.buildAdjacency()
  var count = 0
  # Only count crisp plane-plane concave junctions; skip curved tessellation edges.
  proc isPlaneOrUntagged(fi: int): bool =
    if m.faces[fi].surface.isNone:
      return true
    let id = int(m.faces[fi].surface.get.id)
    if id >= m.surfaces.len:
      return true
    m.surfaces[id].kind == skPlane
  for ek, inc in adj.edgeFaces:
    let (u, v) = ek
    if inc.len != 2:
      continue
    let (f0, f1) = (inc[0], inc[1])
    if not (isPlaneOrUntagged(f0) and isPlaneOrUntagged(f1)):
      continue
    let n0 = m.faceNormal(f0)
    let n1 = m.faceNormal(f1)
    if n0.dot(n1) > 0.35:
      continue
    # Concavity: centroid of f1 lies in the +n0 half-space of the edge midpoint.
    let mid = (m.verts[u] + m.verts[v]) * 0.5
    let c1 = m.faceCentroid(f1)
    if (c1 - mid).dot(n0) > 1e-4:
      inc count
  count

# ---------------------------------------------------------------------------
# Audit
# ---------------------------------------------------------------------------

## Audit a single `PolyMesh` for CNC machinability.
proc auditCncMesh*(
    partName: string, m0: PolyMesh, opts: CncOptions
): CncReport =
  if m0.verts.len == 0 or m0.faces.len == 0:
    raise newException(
      InvalidGeometryError,
      "cannot run CNC DFM on empty mesh '" & partName & "'",
    )
  var scaled = m0
  if isFinite(opts.scaleToMm) and opts.scaleToMm > 0.0 and
      abs(opts.scaleToMm - 1.0) > 1e-12:
    scaled.scale(splat(opts.scaleToMm))

  let inv = compute(scaled)
  let feats = extractFeatures(scaled)
  var checks: seq[CncCheck] = @[]

  # 1. Watertight solid
  if isValidSolid(inv):
    checks.add(CncCheck(
      id: "watertight_solid",
      status: ccsPass,
      summary: "closed manifold solid (V=" & $scaled.verts.len & ", F=" &
        $scaled.faces.len & ")",
      hint: none(string),
    ))
  else:
    checks.add(CncCheck(
      id: "watertight_solid",
      status: ccsFail,
      summary: "non-watertight mesh (boundary=" & $inv.boundaryEdges &
        ", non_manifold=" & $inv.nonManifoldEdges & ")",
      hint: some(
        "CAM toolpaths require a watertight closed solid; repair open seams first"
      ),
    ))

  # 2. Bore L/D depth ratio
  var bores: seq[CylindricalFeature] = @[]
  for c in feats.cylinders:
    if c.kind == "bore":
      bores.add(c)
  var maxLd = 0.0
  var worstBoreDesc = ""
  for b in bores:
    if b.diameter > 1e-6:
      let ld = b.height / b.diameter
      if ld > maxLd:
        maxLd = ld
        worstBoreDesc = "Ø" & formatFloat(b.diameter, ffDecimal, 2) & "mm × " &
          formatFloat(b.height, ffDecimal, 2) & "mm deep (L/D=" &
          formatFloat(ld, ffDecimal, 1) & ")"
  if bores.len == 0:
    checks.add(CncCheck(
      id: "bore_depth_ratio",
      status: ccsPass,
      summary: "no drilled bores detected",
      hint: none(string),
    ))
  elif maxLd <= 4.0:
    checks.add(CncCheck(
      id: "bore_depth_ratio",
      status: ccsPass,
      summary: $bores.len & " bore(s), max L/D=" & formatFloat(maxLd, ffDecimal, 2) &
        " (" & worstBoreDesc & ")",
      hint: none(string),
    ))
  elif maxLd <= 8.0:
    checks.add(CncCheck(
      id: "bore_depth_ratio",
      status: ccsWarn,
      summary: "deep bore detected: " & worstBoreDesc,
      hint: some(
        "L/D > 4 requires peck drilling or parabolic flute drills; keep <= 4x where possible"
      ),
    ))
  else:
    checks.add(CncCheck(
      id: "bore_depth_ratio",
      status: ccsFail,
      summary: "excessive bore aspect ratio: " & worstBoreDesc,
      hint: some("widen bore diameter, reduce depth, or drill from both sides"),
    ))

  # 3. Internal concave corner radii
  let minConcaveR = minConcaveFilletRadius(scaled)
  let sharpConcaveEdges = countSharpConcaveInternalEdges(scaled)
  if minConcaveR.isSome:
    let r = minConcaveR.get
    if r + 1e-4 >= opts.minEndmillRadiusMm:
      checks.add(CncCheck(
        id: "internal_corner_radius",
        status: ccsPass,
        summary: "smallest internal concave fillet R=" &
          formatFloat(r, ffDecimal, 2) & "mm >= min tool R=" &
          formatFloat(opts.minEndmillRadiusMm, ffDecimal, 2) & "mm",
        hint: none(string),
      ))
    else:
      checks.add(CncCheck(
        id: "internal_corner_radius",
        status: ccsWarn,
        summary: "tight internal fillet R=" & formatFloat(r, ffDecimal, 2) &
          "mm < target endmill R=" &
          formatFloat(opts.minEndmillRadiusMm, ffDecimal, 2) & "mm",
        hint: some(
          "increase internal corner radius to >= " &
            formatFloat(opts.minEndmillRadiusMm, ffDecimal, 2) &
            "mm or use a smaller micro-endmill"
        ),
      ))
  elif sharpConcaveEdges > 0 and opts.machine != cmLathe:
    checks.add(CncCheck(
      id: "internal_corner_radius",
      status: ccsWarn,
      summary: $sharpConcaveEdges &
        " sharp internal concave edge(s) with R=0mm detected",
      hint: some(
        "add vertical pocket fillets R >= " &
          formatFloat(opts.minEndmillRadiusMm, ffDecimal, 2) &
          "mm (or dogbone relief) because rotating endmills cannot cut sharp 90° internal corners"
      ),
    ))
  else:
    checks.add(CncCheck(
      id: "internal_corner_radius",
      status: ccsPass,
      summary: "no tight or sharp internal pocket corners detected",
      hint: none(string),
    ))

  # 4. Thin-wall CNC chatter risk
  let minWallReq = opts.material.minWallMm()
  if feats.wallThickness.isSome:
    let wt = feats.wallThickness.get
    if wt.p01 < minWallReq * 0.7:
      checks.add(CncCheck(
        id: "thin_wall_chatter",
        status: ccsFail,
        summary: "wall_p01=" & formatFloat(wt.p01, ffDecimal, 2) & "mm (min=" &
          formatFloat(wt.min, ffDecimal, 2) & "mm) is below " &
          opts.material.debugName & " CNC minimum " &
          formatFloat(minWallReq, ffDecimal, 2) & "mm",
        hint: some(
          "thicken walls to >= " & formatFloat(minWallReq, ffDecimal, 2) &
            "mm to avoid deflection and machining chatter"
        ),
      ))
    elif wt.p01 < minWallReq:
      checks.add(CncCheck(
        id: "thin_wall_chatter",
        status: ccsWarn,
        summary: "thin wall_p01=" & formatFloat(wt.p01, ffDecimal, 2) &
          "mm approaches " & opts.material.debugName & " floor " &
          formatFloat(minWallReq, ffDecimal, 2) & "mm",
        hint: some(
          "target >= " & formatFloat(minWallReq, ffDecimal, 2) &
            "mm wall thickness for rigid milling"
        ),
      ))
    else:
      checks.add(CncCheck(
        id: "thin_wall_chatter",
        status: ccsPass,
        summary: "wall_p01=" & formatFloat(wt.p01, ffDecimal, 2) & "mm (med=" &
          formatFloat(wt.median, ffDecimal, 2) & "mm) >= " &
          opts.material.debugName & " floor " &
          formatFloat(minWallReq, ffDecimal, 2) & "mm",
        hint: none(string),
      ))
  else:
    checks.add(CncCheck(
      id: "thin_wall_chatter",
      status: ccsPass,
      summary: "wall thickness check skipped (insufficient opposing faces)",
      hint: none(string),
    ))

  # 5. Standard metric drill size check
  var nonStd: seq[string] = @[]
  for b in bores:
    if not isStandardMetricDrill(b.diameter):
      nonStd.add("Ø" & formatFloat(b.diameter, ffDecimal, 3) & "mm")
  if nonStd.len == 0:
    checks.add(CncCheck(
      id: "standard_drill_size",
      status: ccsPass,
      summary:
        if bores.len == 0: "no bores to check"
        else: "all " & $bores.len & " bore(s) match standard metric drill/ream sizes",
      hint: none(string),
    ))
  else:
    checks.add(CncCheck(
      id: "standard_drill_size",
      status: ccsWarn,
      summary: "non-standard bore diameter(s): " & nonStd.join(", "),
      hint: some(
        "use standard 0.5mm/1.0mm drill increments or plan helical interpolation / boring bar"
      ),
    ))

  # 6. Setup / approach-axis count
  let approachAxes = countDistinctBoreAxes(bores)
  let estimatedSetups =
    case opts.machine
    of cmFiveAxis: max(1, (if approachAxes > 3: 2 else: 1))
    of cmLathe: max(1, approachAxes)
    of cmThreeAxis: max(1, approachAxes)
  if estimatedSetups <= 2:
    checks.add(CncCheck(
      id: "setup_accessibility",
      status: ccsPass,
      summary: $estimatedSetups & " estimated setup(s) on " &
        opts.machine.label() & " (" & $approachAxes & " bore axis/axes)",
      hint: none(string),
    ))
  else:
    checks.add(CncCheck(
      id: "setup_accessibility",
      status: ccsWarn,
      summary: $estimatedSetups & " setups required on " &
        opts.machine.label() & " (" & $approachAxes & " distinct bore axes)",
      hint: some(
        "align features to fewer orthogonal faces or switch to 5-axis indexing"
      ),
    ))

  var overall = ccsPass
  for c in checks:
    if c.status == ccsFail:
      overall = ccsFail
      break
  if overall != ccsFail:
    for c in checks:
      if c.status == ccsWarn:
        overall = ccsWarn
        break

  CncReport(
    partName: partName,
    machine: opts.machine,
    material: opts.material,
    overall: overall,
    sizeMm: feats.size,
    boreCount: bores.len,
    estimatedSetups: estimatedSetups,
    checks: checks,
  )

## Audit all non-empty parts of a scene, scaling from `scene.unit` to
## millimetres automatically unless overridden via `opts.scaleToMm`.
proc auditCncScene*(s: Scene, opts0: CncOptions): seq[CncReport] =
  var opts = opts0
  if abs(opts.scaleToMm - 1.0) <= 1e-12 and s.unit != Unit.Millimeter:
    opts.scaleToMm = metersPerUnit(s.unit) * 1000.0
  for name in s.partNames():
    let part = s.getPart(name)[]
    if part.verts.len > 0 and part.faces.len > 0:
      result.add(auditCncMesh(name, part, opts))
  if result.len == 0:
    raise newException(InvalidGeometryError, "scene contains no parts")
