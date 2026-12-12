## JSON serialization for the CAD companion types.
##
## Mirrors the serde field names and enum renames of the Rust reference so MCP
## and CLI payloads stay byte-compatible where the underlying values are.

import std/[algorithm, json, math, options, tables]
import ./[cnc_dfm, fits, params, spatial, step_import]

## JSON number for a float; serde_json renders non-finite floats as `null`.
func num(x: float): JsonNode =
  if x.isNaN or x == Inf or x == NegInf: newJNull() else: %x

func arr3(a: array[3, float]): JsonNode =
  %*[num(a[0]), num(a[1]), num(a[2])]

func countMap(t: Table[string, int]): JsonNode =
  result = newJObject()
  var keys: seq[string] = @[]
  for k in t.keys:
    keys.add(k)
  keys.sort()
  for k in keys:
    result[k] = %t[k]

## Recursively rebuild objects with alphabetically sorted keys, matching
## `serde_json::Value`'s BTreeMap-backed map order.
proc sortKeys*(n: JsonNode): JsonNode =
  case n.kind
  of JObject:
    result = newJObject()
    var keys: seq[string] = @[]
    for k in n.keys:
      keys.add(k)
    keys.sort()
    for k in keys:
      result[k] = sortKeys(n[k])
  of JArray:
    result = newJArray()
    for item in n:
      result.add(sortKeys(item))
  else:
    result = n

# ---------------------------------------------------------------------------
# STEP
# ---------------------------------------------------------------------------

proc toJson*(c: StepColor): JsonNode =
  %*{"name": c.name, "rgb": arr3(c.rgb)}

proc toJson*(a: StepAssemblyNode): JsonNode =
  %*{"parent": a.parent, "child": a.child, "instance_name": a.instanceName}

proc toJson*(s: StepSolidSummary): JsonNode =
  result = %*{
    "name": s.name,
    "face_count": s.faceCount,
    "surfaces": countMap(s.surfaces),
    "curves": countMap(s.curves),
    "color": newJNull(),
  }
  if s.color.isSome:
    result["color"] = toJson(s.color.get)

proc toJson*(s: StepDocumentSummary): JsonNode =
  var products = newJArray()
  for p in s.products:
    products.add(%p)
  var assembly = newJArray()
  for a in s.assembly:
    assembly.add(toJson(a))
  var colors = newJArray()
  for c in s.colors:
    colors.add(toJson(c))
  var solids = newJArray()
  for x in s.solids:
    solids.add(toJson(x))
  %*{
    "schema": s.schema,
    "unit": s.unit,
    "entity_count": s.entityCount,
    "products": products,
    "assembly": assembly,
    "colors": colors,
    "solids": solids,
    "total_surfaces": countMap(s.totalSurfaces),
    "total_curves": countMap(s.totalCurves),
  }

# ---------------------------------------------------------------------------
# Fits
# ---------------------------------------------------------------------------

proc toJson*(b: ToleranceBand): JsonNode =
  %*{
    "symbol": b.symbol,
    "is_hole": b.isHole,
    "it_grade": int(b.itGrade),
    "lower_um": b.lowerUm,
    "upper_um": b.upperUm,
    "min_mm": b.minMm,
    "max_mm": b.maxMm,
  }

proc toJson*(c: FitClass): JsonNode =
  %c.asStr

proc toJson*(r: IsoFitResult): JsonNode =
  %*{
    "nominal_mm": r.nominalMm,
    "fit_designation": r.fitDesignation,
    "hole": toJson(r.hole),
    "shaft": toJson(r.shaft),
    "min_clearance_um": r.minClearanceUm,
    "max_clearance_um": r.maxClearanceUm,
    "fit_class": toJson(r.fitClass),
  }

proc toJson*(m: MetricFastenerSpec): JsonNode =
  %*{
    "size": m.size,
    "nominal_mm": m.nominalMm,
    "pitch_mm": m.pitchMm,
    "tap_drill_mm": m.tapDrillMm,
    "clearance_close_mm": m.clearanceCloseMm,
    "clearance_normal_mm": m.clearanceNormalMm,
    "clearance_loose_mm": m.clearanceLooseMm,
    "shcs_head_dia_mm": m.shcsHeadDiaMm,
    "shcs_counterbore_dia_mm": m.shcsCounterboreDiaMm,
    "shcs_counterbore_depth_mm": m.shcsCounterboreDepthMm,
    "hex_nut_across_flats_mm": m.hexNutAcrossFlatsMm,
    "hex_nut_thickness_mm": m.hexNutThicknessMm,
  }

# ---------------------------------------------------------------------------
# Spatial
# ---------------------------------------------------------------------------

proc toJson*(k: ProbedSurfaceKind): JsonNode =
  case k.kind
  of pkPlane:
    %*{"kind": "plane", "normal": arr3(k.planeNormal)}
  of pkCylinder:
    %*{
      "kind": "cylinder",
      "diameter": k.cylDiameter,
      "radius": k.cylRadius,
      "axis": arr3(k.cylAxis),
      "origin": arr3(k.cylOrigin),
      "concave_bore": k.cylConcaveBore,
    }
  of pkCone:
    %*{
      "kind": "cone",
      "apex": arr3(k.coneApex),
      "axis": arr3(k.coneAxis),
      "half_angle_deg": k.coneHalfAngleDeg,
      "concave": k.coneConcave,
    }
  of pkSphere:
    %*{
      "kind": "sphere",
      "center": arr3(k.sphereCenter),
      "diameter": k.sphereDiameter,
      "radius": k.sphereRadius,
      "concave": k.sphereConcave,
    }
  of pkTorus:
    %*{
      "kind": "torus",
      "center": arr3(k.torusCenter),
      "axis": arr3(k.torusAxis),
      "major_diameter": k.torusMajorDiameter,
      "minor_diameter": k.torusMinorDiameter,
      "concave": k.torusConcave,
    }
  of pkFreeform:
    %*{"kind": "freeform", "normal": arr3(k.freeformNormal)}

proc toJson*(r: SurfaceProbeResult): JsonNode =
  result = newJObject()
  result["part"] = %r.part
  result["face_index"] = %r.faceIndex
  if r.faceTag.isSome:
    result["face_tag"] = %r.faceTag.get
  result["query_point"] = arr3(r.queryPoint)
  result["closest_point"] = arr3(r.closestPoint)
  result["distance"] = num(r.distance)
  result["normal"] = arr3(r.normal)
  result["surface"] = toJson(r.surface)

proc toJson*(a: NamedAnchor): JsonNode =
  %*{
    "name": a.name,
    "part": (if a.part.isSome: %a.part.get else: newJNull()),
    "point": arr3(a.point),
    "expected_normal": (
      if a.expectedNormal.isSome: arr3(a.expectedNormal.get) else: newJNull()),
  }

func jsonFloatArray(n: JsonNode, field: string): Option[array[3, float]] =
  if n.kind != JObject or not n.hasKey(field):
    return none(array[3, float])
  let v = n[field]
  if v.kind != JArray or v.len != 3:
    return none(array[3, float])
  var coords: array[3, float]
  for i in 0 .. 2:
    if v[i].kind notin {JInt, JFloat}:
      return none(array[3, float])
    coords[i] = v[i].getFloat
  some(coords)

## Parse a `NamedAnchor` from its MCP JSON shape.
proc namedAnchorFromJson*(n: JsonNode): NamedAnchor =
  if n.kind != JObject:
    raise newException(ValueError, "anchor must be an object")
  if not n.hasKey("name") or n["name"].kind != JString:
    raise newException(ValueError, "anchor 'name' must be a string")
  result.name = n["name"].getStr
  if n.hasKey("part") and n["part"].kind != JNull:
    if n["part"].kind != JString:
      raise newException(ValueError, "anchor 'part' must be a string")
    result.part = some(n["part"].getStr)
  let pt = jsonFloatArray(n, "point")
  if pt.isNone:
    raise newException(ValueError, "anchor 'point' must be [x, y, z]")
  result.point = pt.get
  if n.hasKey("expected_normal") and n["expected_normal"].kind != JNull:
    let en = jsonFloatArray(n, "expected_normal")
    if en.isNone:
      raise newException(ValueError, "anchor 'expected_normal' must be [x, y, z]")
    result.expectedNormal = en

proc toJson*(c: AnchorCheckResult): JsonNode =
  result = newJObject()
  result["name"] = %c.name
  result["status"] = %c.status.asStr
  result["part"] = (if c.part.isSome: %c.part.get else: newJNull())
  result["displacement"] = num(c.displacement)
  if c.normalAngleDeg.isSome:
    result["normal_angle_deg"] = %c.normalAngleDeg.get
  if c.closestPoint.isSome:
    result["closest_point"] = arr3(c.closestPoint.get)
  if c.surface.isSome:
    result["surface"] = toJson(c.surface.get)
  result["message"] = %c.message

# ---------------------------------------------------------------------------
# Params
# ---------------------------------------------------------------------------

proc toJson*(p: ParamSpec): JsonNode =
  result = newJObject()
  result["name"] = %p.name
  result["label"] = %p.label
  result["default"] = num(p.default)
  result["value"] = num(p.value)
  result["min"] = (if p.min.isSome: num(p.min.get) else: newJNull())
  result["max"] = (if p.max.isSome: num(p.max.get) else: newJNull())
  result["step"] = (if p.step.isSome: num(p.step.get) else: newJNull())
  if p.unit.isSome:
    result["unit"] = %p.unit.get
  if p.description.isSome:
    result["description"] = %p.description.get
  result["line"] = %p.line
  result["drifted"] = %p.drifted

proc toJson*(s: ParamSchema): JsonNode =
  var arr = newJArray()
  for p in s.params:
    arr.add(toJson(p))
  %*{"params": arr}

proc toJson*(d: ParamDelta): JsonNode =
  %*{
    "name": d.name,
    "baseline": num(d.baseline),
    "current": num(d.current),
    "delta": num(d.delta),
  }

# ---------------------------------------------------------------------------
# CNC
# ---------------------------------------------------------------------------

proc toJson*(c: CncCheck): JsonNode =
  %*{
    "id": c.id,
    "status": c.status.asStr,
    "summary": c.summary,
    "hint": (if c.hint.isSome: %c.hint.get else: newJNull()),
  }

proc toJson*(r: CncReport): JsonNode =
  var checks = newJArray()
  for c in r.checks:
    checks.add(toJson(c))
  %*{
    "part_name": r.partName,
    "machine": r.machine.asStr,
    "material": r.material.asStr,
    "overall": r.overall.asStr,
    "size_mm": arr3(r.sizeMm),
    "bore_count": r.boreCount,
    "estimated_setups": r.estimatedSetups,
    "checks": checks,
  }
