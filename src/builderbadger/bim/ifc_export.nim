## IFC4 export for drawingbadger BIM models.

import std/[options, strutils, tables]
import ../core/[mesh, units, vecmath]
import ./[guid, meta]

type
  IfcWriter = object
    text: string
    nextId: int

  PartInfo = object
    cls: string
    displayName: string
    seed: string
    predefined: string
    material: string
    loadBearing: Option[bool]
    isExternal: Option[bool]
    fireRating: Option[string]
    storeyIndex: int
    minZValue: float

proc allocId(w: var IfcWriter): int =
  result = w.nextId
  inc w.nextId

proc emitEntity(w: var IfcWriter, body: string): int =
  result = w.allocId()
  w.text.add "#" & $result & "=" & body & ";\n"

proc emitLocalPlacement(w: var IfcWriter, relTo, axisId: int): int =
  ## `relTo` = 0 emits `$` (no parent placement).
  let rel = if relTo == 0: "$" else: "#" & $relTo
  w.emitEntity("IFCLOCALPLACEMENT(" & rel & ",#" & $axisId & ")")

proc refId(id: int): string =
  "#" & $id

proc idList(ids: seq[int]): string =
  result = "("
  for i, id in ids:
    if i > 0:
      result.add ","
    result.add "#" & $id
  result.add ")"

proc quoted(s: string): string =
  "'" & ifcEscape(s) & "'"

proc boolToken(b: bool): string =
  if b: ".T." else: ".F."

proc realFmt(x: float): string =
  ## STEP real: trim trailing zeros but keep the decimal point (`1000.0`,
  ## `25.4`, `0.00001`). Coordinates are carried at 6 decimal places.
  if not x.isFinite:
    raise newException(ValueError, "non-finite coordinate cannot be exported to IFC")
  result = formatFloat(x, ffDecimal, 6)
  while result.len > 0 and result[^1] == '0':
    result.setLen(result.len - 1)
  if result.len > 0 and result[^1] == '.':
    result.add '0'
  if result == "-0.0":
    result = "0.0"

proc validEnumArg(part: BimPart, key: string, valid: openArray[string],
    defaultValue: string): string =
  if part.attrs.hasKey(key):
    let raw = part.attrs[key]
    let v = raw.strip().toUpperAscii()
    if v.len > 0:
      if v in valid:
        return "." & v & "."
      raise newException(
        ValueError,
        "invalid " & key & " '" & raw & "' (valid: " & valid.join(", ") & ")")
  "." & defaultValue & "."

proc predefinedArg(part: BimPart, cls: string): string =
  ## STEP text for the class PredefinedType argument.
  case cls
  of "IfcSlab":
    validEnumArg(part, "slab_type",
      ["FLOOR", "ROOF", "BASESLAB", "LANDING", "NOTDEFINED"], "FLOOR")
  of "IfcRoof":
    validEnumArg(part, "roof_type",
      ["FLAT_SLOPE", "GABLE", "HIP", "MONOPITCH", "NOTDEFINED"], "NOTDEFINED")
  of "IfcCovering":
    validEnumArg(part, "covering_type",
      ["CEILING", "FLOORING", "INSULATION", "MEMBRANE", "ROOFING",
        "SOLARDEVICE", "NOTDEFINED"], "ROOFING")
  of "IfcDoor":
    ".DOOR."
  of "IfcWindow":
    ".WINDOW."
  of "IfcBuildingElementProxy":
    "$"
  else:
    ".NOTDEFINED."

proc parseBoolAttr(part: BimPart, key: string): Option[bool] =
  if not part.attrs.hasKey(key):
    return none(bool)
  let raw = part.attrs[key]
  let v = raw.strip().toLowerAscii()
  if v.len == 0:
    return none(bool)
  case v
  of "true", "1":
    some(true)
  of "false", "0":
    some(false)
  else:
    raise newException(
      ValueError,
      "invalid boolean " & key & " '" & raw & "' (valid: true, false, 1, 0)")

proc fireRatingAttr(part: BimPart): Option[string] =
  if part.attrs.hasKey("fire_rating"):
    let v = part.attrs["fire_rating"]
    if v.strip().len > 0:
      return some(v)
  none(string)

proc meshMinZScaled(mesh: PolyMesh, scale: float): float =
  ## Min vertex Z scaled by `scale`; 0 for an empty mesh.
  if mesh.verts.len == 0:
    return 0.0
  var best = mesh.verts[0].z
  for v in mesh.verts:
    if v.z < best:
      best = v.z
  best * scale

proc cleanFaceVerts(face: Face, vertCount: int): seq[int] =
  ## Face vertex indices with consecutive repeats and a closing repeat
  ## removed; empty when degenerate (<3 corners, any repeated vertex, or
  ## an out-of-range index).
  if face.verts.len < 3:
    return @[]
  for vi in face.verts:
    if vi < 0 or vi >= vertCount:
      return @[]
    if result.len == 0 or result[^1] != vi:
      result.add vi
  if result.len > 1 and result[0] == result[^1]:
    discard result.pop()
  if result.len < 3:
    return @[]
  for i in 0..<result.len:
    for j in i + 1..<result.len:
      if result[i] == result[j]:
        return @[]
  result

proc psetName(cls: string): string =
  var shortCls = cls
  if shortCls.len > 3 and shortCls.startsWith("Ifc"):
    shortCls = shortCls[3..^1]
  case shortCls
  of "Wall", "Door", "Window", "Slab", "Column", "Beam", "Roof":
    "Pset_" & shortCls & "Common"
  else:
    "Pset_" & shortCls

proc displayNameOf(part: BimPart): string =
  if part.attrs.hasKey("name"):
    let v = part.attrs["name"]
    if v.len > 0:
      return v
  part.name

proc exportIfc*(parts: seq[BimPart], unit: Unit,
    projectName: string = "Drawingbadger Project"): string =
  ## Complete IFC4 physical file for `parts`. Coordinates are metres per
  ## `unit`, scaled to millimetres. Storey placements sit at the origin and
  ## element geometry is absolute, so no elevation is double-applied; the
  ## storey elevation (min Z of its parts, mm) is carried on the storey
  ## entity. Raises `ValueError` for an unknown IFC class, an invalid
  ## predefined-type or boolean attribute, or a non-finite coordinate.
  let scale = metersPerUnit(unit) * 1000.0

  # Validate everything up front and group parts by storey in
  # first-appearance order.
  var infos: seq[PartInfo] = newSeqOfCap[PartInfo](parts.len)
  var storeyNames: seq[string] = @[]
  var storeyIndexByName: Table[string, int]
  var storeyElemIds: seq[seq[int]] = @[]
  for part in parts:
    let cls = bimClass(part)
    let storey = bimStorey(part)
    let disp = displayNameOf(part)
    let seedName = if part.name.len > 0: part.name else: disp
    let seed = projectName & "/" & storey & "/" & cls & "/" & seedName
    var storeyIdx: int
    if storeyIndexByName.hasKey(storey):
      storeyIdx = storeyIndexByName[storey]
    else:
      storeyIdx = storeyNames.len
      storeyIndexByName[storey] = storeyIdx
      storeyNames.add storey
      storeyElemIds.add @[]
    var material = ""
    if part.attrs.hasKey("material") and part.attrs["material"].len > 0:
      material = part.attrs["material"]
    let partMinZ = meshMinZScaled(part.mesh, scale)
    infos.add PartInfo(
      cls: cls,
      displayName: disp,
      seed: seed,
      predefined: predefinedArg(part, cls),
      material: material,
      loadBearing: parseBoolAttr(part, "load_bearing"),
      isExternal: parseBoolAttr(part, "is_external"),
      fireRating: fireRatingAttr(part),
      storeyIndex: storeyIdx,
      minZValue: partMinZ,
    )

  var w = IfcWriter(text: "", nextId: 1)
  w.text.add """ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView_VSe]/'),'2;1');
FILE_NAME('drawingbadger.ifc','2026-01-01T00:00:00',('drawingbadger'),('drawingbadger'),'drawingbadger','drawingbadger','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
"""

  # Shared owner history stub.
  let personId = w.emitEntity("IFCPERSON($,'drawingbadger',$,$,$,$,$,$)")
  let orgId = w.emitEntity("IFCORGANIZATION($,'drawingbadger',$,$,$)")
  let personOrgId = w.emitEntity(
    "IFCPERSONANDORGANIZATION(" & refId(personId) & "," & refId(orgId) & ",$)")
  let appId = w.emitEntity(
    "IFCAPPLICATION(" & refId(orgId) & ",'1.0','drawingbadger','drawingbadger')")
  let ownerId = w.emitEntity(
    "IFCOWNERHISTORY(" & refId(personOrgId) & "," & refId(appId) &
      ",$,.READWRITE.,$,$,$,1767225600)")

  # Units: millimetres, square metres, radians.
  let lengthUnitId = w.emitEntity("IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.)")
  let areaUnitId = w.emitEntity("IFCSIUNIT(*,.AREAUNIT.,$,.SQ_M.)")
  let angleUnitId = w.emitEntity("IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.)")
  let unitAssignId = w.emitEntity("IFCUNITASSIGNMENT((" & refId(lengthUnitId) &
    "," & refId(areaUnitId) & "," & refId(angleUnitId) & "))")

  # Shared identity placement: origin, Z axis, X reference direction.
  let originPtId = w.emitEntity("IFCCARTESIANPOINT((0.0,0.0,0.0))")
  let dirZId = w.emitEntity("IFCDIRECTION((0.0,0.0,1.0))")
  let dirXId = w.emitEntity("IFCDIRECTION((1.0,0.0,0.0))")
  let axisId = w.emitEntity("IFCAXIS2PLACEMENT3D(" & refId(originPtId) & "," &
    refId(dirZId) & "," & refId(dirXId) & ")")
  let ctxId = w.emitEntity("IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3," &
    realFmt(1.0e-5) & "," & refId(axisId) & ",$)")

  let projectId = w.emitEntity("IFCPROJECT(" &
    quoted(ifcGuid(projectName & ":Project")) & "," & refId(ownerId) & "," &
    quoted(projectName) & ",$,$,$,$,(" & refId(ctxId) & ")," &
    refId(unitAssignId) & ")")

  let sitePlacementId = w.emitLocalPlacement(0, axisId)
  let siteId = w.emitEntity("IFCSITE(" &
    quoted(ifcGuid(projectName & ":Site")) & "," & refId(ownerId) &
    ",'Site',$," & refId(sitePlacementId) & ",$,$,$)")
  let buildingPlacementId = w.emitLocalPlacement(0, axisId)
  let buildingId = w.emitEntity("IFCBUILDING(" &
    quoted(ifcGuid(projectName & ":Building")) & "," & refId(ownerId) &
    ",'Building',$," & refId(buildingPlacementId) & ",$,$,.ELEMENT.,$)")

  var storeyPlacementIds: seq[int] = newSeqOfCap[int](storeyNames.len)
  var storeyIds: seq[int] = newSeqOfCap[int](storeyNames.len)
  for si, storeyName in storeyNames:
    let placementId = w.emitLocalPlacement(0, axisId)
    storeyPlacementIds.add placementId
    storeyIds.add w.emitEntity("IFCBUILDINGSTOREY(" &
      quoted(ifcGuid(projectName & "/" & storeyName & ":Storey")) & "," &
      refId(ownerId) & "," & quoted(storeyName) & ",$," & refId(placementId) &
      ",$,$,.ELEMENT.,$)")

  var materialsByName: Table[string, int]
  var elemIds = newSeq[int](infos.len)
  for pi, info in infos:
    let part = parts[pi]

    var pointIds: seq[int] = newSeqOfCap[int](part.mesh.verts.len)
    for v in part.mesh.verts:
      pointIds.add w.emitEntity("IFCCARTESIANPOINT((" &
        realFmt(v.x * scale) & "," & realFmt(v.y * scale) & "," &
        realFmt(v.z * scale) & "))")

    var faceIds: seq[int] = @[]
    for face in part.mesh.faces:
      let cleaned = cleanFaceVerts(face, part.mesh.verts.len)
      if cleaned.len < 3:
        continue
      var loopRefs = "("
      for j, vi in cleaned:
        if j > 0:
          loopRefs.add ","
        loopRefs.add refId(pointIds[vi])
      loopRefs.add ")"
      let loopId = w.emitEntity("IFCPOLYLOOP(" & loopRefs & ")")
      let boundId = w.emitEntity(
        "IFCFACEOUTERBOUND(" & refId(loopId) & ",.T.)")
      faceIds.add w.emitEntity("IFCFACE((" & refId(boundId) & "))")

    let shellId = w.emitEntity("IFCCLOSEDSHELL(" & idList(faceIds) & ")")
    let brepId = w.emitEntity("IFCFACETEDBREP(" & refId(shellId) & ")")
    let shapeRepId = w.emitEntity("IFCSHAPEREPRESENTATION(" & refId(ctxId) &
      ",'Body','Brep',(" & refId(brepId) & "))")
    let prodDefId = w.emitEntity(
      "IFCPRODUCTDEFINITIONSHAPE($,$,(" & refId(shapeRepId) & "))")
    let elemPlacementId = w.emitLocalPlacement(
      storeyPlacementIds[info.storeyIndex], axisId)

    var materialId = 0
    if info.material.len > 0:
      if materialsByName.hasKey(info.material):
        materialId = materialsByName[info.material]
      else:
        materialId = w.emitEntity("IFCMATERIAL(" & quoted(info.material) & ",$,$)")
        materialsByName[info.material] = materialId

    var psetId = 0
    if info.loadBearing.isSome or info.isExternal.isSome or
        info.fireRating.isSome:
      var propIds: seq[int] = @[]
      if info.loadBearing.isSome:
        propIds.add w.emitEntity("IFCPROPERTYSINGLEVALUE('LoadBearing',$,IFCBOOLEAN(" &
          boolToken(info.loadBearing.get) & "),$)")
      if info.isExternal.isSome:
        propIds.add w.emitEntity("IFCPROPERTYSINGLEVALUE('IsExternal',$,IFCBOOLEAN(" &
          boolToken(info.isExternal.get) & "),$)")
      if info.fireRating.isSome:
        propIds.add w.emitEntity("IFCPROPERTYSINGLEVALUE('FireRating',$,IFCLABEL(" &
          quoted(info.fireRating.get) & "),$)")
      psetId = w.emitEntity("IFCPROPERTYSET(" &
        quoted(ifcGuid(info.seed & ":Pset")) & "," & refId(ownerId) & "," &
        quoted(psetName(info.cls)) & ",$,$," & idList(propIds) & ")")

    # Slot 7 is Tag for building elements and LongName for IfcSpace; both
    # are emitted as `$` here.
    var body = info.cls.toUpperAscii() & "(" &
      quoted(ifcGuid(info.seed)) & "," & refId(ownerId) & "," &
      quoted(info.displayName) & ",$," & refId(elemPlacementId) & "," &
      refId(prodDefId) & ",$"
    case info.cls
    of "IfcSpace":
      body.add "," & info.predefined & "," & realFmt(info.minZValue) & ",.ELEMENT."
    of "IfcDoor", "IfcWindow":
      body.add "," & info.predefined & ",$"
    else:
      body.add "," & info.predefined
    body.add ")"
    let elemId = w.emitEntity(body)
    elemIds[pi] = elemId
    storeyElemIds[info.storeyIndex].add elemId

    if materialId != 0:
      discard w.emitEntity("IFCRELASSOCIATESMATERIAL(" &
        quoted(ifcGuid(info.seed & ":MaterialRel")) & "," & refId(ownerId) &
        ",$,$,(" & refId(elemId) & ")," & refId(materialId) & ")")
    if psetId != 0:
      discard w.emitEntity("IFCRELDEFINESBYPROPERTIES(" &
        quoted(ifcGuid(info.seed & ":PsetRel")) & "," & refId(ownerId) &
        ",$,$,(" & refId(elemId) & ")," & refId(psetId) & ")")

  proc aggregate(relSeed: string, relatingId: int, relatedIds: seq[int]) =
    discard w.emitEntity("IFCRELAGGREGATES(" &
      quoted(ifcGuid(projectName & ":" & relSeed)) & "," & refId(ownerId) &
      ",$,$," & refId(relatingId) & "," & idList(relatedIds) & ")")

  aggregate("RelProjectSite", projectId, @[siteId])
  aggregate("RelSiteBuilding", siteId, @[buildingId])
  if storeyIds.len > 0:
    aggregate("RelBuildingStoreys", buildingId, storeyIds)
  for si, storeyName in storeyNames:
    if storeyElemIds[si].len > 0:
      discard w.emitEntity("IFCRELCONTAINEDINSPATIALSTRUCTURE(" &
        quoted(ifcGuid(projectName & "/" & storeyName & ":Contained")) & "," &
        refId(ownerId) & ",$,$," & refId(storeyIds[si]) & "," &
        idList(storeyElemIds[si]) & ")")

  result = w.text & "ENDSEC;\nEND-ISO-10303-21;\n"
