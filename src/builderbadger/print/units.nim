## Deterministic meters-to-millimeters unit detection and scaling bridge.
##
## Port of `drawingbadger-print/src/units.rs`.
##
## The Nim port keeps a scene as an ordered list of placed parts
## (`PrintPart`: name + world mesh + optional group), which is exactly the
## `placed_nodes()` view the Rust code consumes. `scaleSceneToMm` mirrors
## Rust `scale_scene_to_mm` (word-for-word semantics on that view).

import std/[json, math, options, strutils]

import ../core/[mesh, units, vecmath]
import ./errors

type
  UnitMode* = enum
    umAuto, umMeters, umMillimeters

  UnitScale* = object
    sourceUnit*: string
    scaleToMm*: float
    inferred*: bool
    warnings*: seq[string]

  ## One placed scene part in world coordinates (Rust `SceneExportNode`
  ## dereferenced): name, world mesh, optional hierarchy group.
  PrintPart* = object
    name*: string
    mesh*: PolyMesh
    group*: Option[string]

proc parseUnitMode*(s: string): UnitMode {.raises: [InvalidUnitError].} =
  ## Port of `UnitMode::parse`.
  case s.strip().toLowerAscii()
  of "auto": umAuto
  of "m", "meter", "meters": umMeters
  of "mm", "millimeter", "millimeters": umMillimeters
  else:
    invalidUnit("unknown unit '" & s.strip().toLowerAscii() &
      "' (use m, mm, or auto)")

func unitModeName*(m: UnitMode): string =
  ## Port of `Display for UnitMode` (`auto` / `m` / `mm`).
  case m
  of umAuto: "auto"
  of umMeters: "m"
  of umMillimeters: "mm"

func isEmptySentinel(a: Aabb): bool =
  a.min == splat(Inf) and a.max == splat(NegInf)

func vecFiniteScaled(v: Vec3, scale: float): bool =
  (v * scale).isFinite

proc resolveInputUnit*(
    mode: UnitMode,
    explicitScale: Option[float],
    sourceUnit: Option[Unit],
    aabb: Aabb,
): UnitScale {.raises: [InvalidUnitError, InvalidMeshError].} =
  ## Port of `resolve_input_unit` (crate-private in Rust).
  let emptySentinel = isEmptySentinel(aabb)
  if not emptySentinel and (not aabb.min.isFinite or not aabb.max.isFinite):
    invalidMesh("mesh AABB contains non-finite coordinates")
  let validAabb = aabb.isValid
  let sz = aabb.size
  let maxDim = fmax(fmax(sz.x, sz.y), sz.z)
  var warnings: seq[string] = @[]

  if explicitScale.isSome:
    let scale = explicitScale.get
    if not scale.isFinite or scale <= 0.0:
      invalidUnit("scale must be finite and > 0, got " & rustFloat(scale))
    if not emptySentinel and
        (not vecFiniteScaled(aabb.min, scale) or
          not vecFiniteScaled(aabb.max, scale)):
      invalidMesh("mesh coordinates overflow finite f64 range when scaled to mm")
    if mode != umAuto:
      warnings.add("explicit --scale=" & rustFloat(scale) &
        " overrides --unit " & unitModeName(mode))
    return UnitScale(
      sourceUnit: "custom", scaleToMm: scale, inferred: false,
      warnings: warnings)

  let knownUnit: Option[Unit] =
    case mode
    of umAuto: sourceUnit
    of umMeters: some(Unit.Meter)
    of umMillimeters: some(Unit.Millimeter)

  let unit: Unit =
    if knownUnit.isSome:
      let u = knownUnit.get
      if u == Unit.Meter and validAabb and maxDim > 5.0:
        warnings.add("input max dimension " &
          formatFloat(maxDim, ffDecimal, 3) & " m exceeds 5.0 m; verify units")
      u
    elif not validAabb:
      warnings.add(
        "mesh has empty or invalid AABB; defaulting unit to mm (scale=1.0)")
      Unit.Millimeter
    elif maxDim >= 2.0:
      Unit.Millimeter
    else:
      warnings.add("mesh max dimension " &
        formatFloat(maxDim, ffDecimal, 4) &
        " < 2.0; auto-inferred meters (scaling 1000x to mm); pass --unit mm for sub-2mm parts")
      Unit.Meter

  let resolved = UnitScale(
    sourceUnit: unit.symbol,
    scaleToMm: unit.metersPerUnit * 1000.0,
    inferred: knownUnit.isNone,
    warnings: warnings)
  if validAabb and not (maxDim * resolved.scaleToMm).isFinite:
    invalidMesh("mesh dimensions overflow finite f64 range when scaled to mm")
  if not emptySentinel and
      (not vecFiniteScaled(aabb.min, resolved.scaleToMm) or
        not vecFiniteScaled(aabb.max, resolved.scaleToMm)):
    invalidMesh("mesh coordinates overflow finite f64 range when scaled to mm")
  resolved

proc resolveUnitScale*(
    mode: UnitMode,
    explicitScale: Option[float],
    isDrawingbadgerSource: bool,
    aabb: Aabb,
): UnitScale {.raises: [InvalidUnitError, InvalidMeshError].} =
  ## Port of `resolve_unit_scale`.
  var scale = resolveInputUnit(
    mode, explicitScale,
    if isDrawingbadgerSource: some(Unit.Meter) else: none(Unit), aabb)
  if isDrawingbadgerSource and mode == umAuto and explicitScale.isNone:
    scale.inferred = true
  scale

proc scaleMeshToMm*(mesh: PolyMesh, scaleToMm: float): PolyMesh =
  ## Port of `scale_mesh_to_mm`.
  result = mesh
  if scaleToMm.isFinite and scaleToMm > 0.0 and
      abs(scaleToMm - 1.0) > 1e-12:
    result.scale(splat(scaleToMm))

proc scaleSceneToMm*(
    parts: seq[PrintPart], scaleToMm: float
): seq[PrintPart] =
  ## Port of `scale_scene_to_mm` on the placed-parts view. The caller sets
  ## the scene unit to millimetres (Rust assigns `scene.unit`); see
  ## `LoadedInput.scaledToMm` in `lib.nim`.
  if not scaleToMm.isFinite or scaleToMm <= 0.0:
    return parts
  if abs(scaleToMm - 1.0) <= 1e-12:
    return parts
  result = newSeqOfCap[PrintPart](parts.len)
  for part in parts:
    var m = part.mesh
    for v in mitems(m.verts):
      v = v * scaleToMm
    result.add(PrintPart(name: part.name, mesh: m, group: part.group))

func sceneAabb*(parts: seq[PrintPart]): Aabb =
  ## Port of `scene_aabb` on the placed-parts view.
  result = emptyAabb()
  for part in parts:
    let bb = part.mesh.aabb
    if bb.isValid:
      result.includePoint(bb.min)
      result.includePoint(bb.max)

proc toJson*(u: UnitScale): JsonNode =
  var warns = newJArray()
  for w in u.warnings:
    warns.add(%w)
  %*{
    "source_unit": u.sourceUnit,
    "scale_to_mm": u.scaleToMm,
    "inferred": u.inferred,
    "warnings": warns,
  }
