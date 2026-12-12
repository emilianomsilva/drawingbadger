## 4-view diagnostic DFM heatmap material mapping and PNG rendering.
##
## Port of `drawingbadger-print/src/heatmap.rs`. Rendering delegates to the core
## `renderQuadPngBytes`; the 5-slot palette maps 1-to-1 from `FaceSeverity`.

import ../core/[mesh, render, vecmath]
import ./[dfm, errors, units]

const
  dfmOkName* = "dfm_ok"
  dfmBedContactName* = "dfm_bed_contact"
  dfmBridgeName* = "dfm_bridge"
  dfmWarningName* = "dfm_warning"
  dfmCriticalName* = "dfm_critical"

  okColor*: array[4, float32] = [0.52'f32, 0.76'f32, 0.56'f32, 1.0'f32]
  bedContactColor*: array[4, float32] =
    [0.18'f32, 0.66'f32, 0.92'f32, 1.0'f32]
  bridgeColor*: array[4, float32] =
    [0.95'f32, 0.82'f32, 0.18'f32, 1.0'f32]
  warningColor*: array[4, float32] =
    [0.96'f32, 0.50'f32, 0.10'f32, 1.0'f32]
  criticalColor*: array[4, float32] =
    [0.90'f32, 0.14'f32, 0.14'f32, 1.0'f32]

func colorFor*(severity: FaceSeverity): array[4, float32] =
  case severity
  of fsOk: okColor
  of fsBedContact: bedContactColor
  of fsBridge: bridgeColor
  of fsWarning: warningColor
  of fsCritical: criticalColor

func nameFor*(severity: FaceSeverity): string =
  case severity
  of fsOk: dfmOkName
  of fsBedContact: dfmBedContactName
  of fsBridge: dfmBridgeName
  of fsWarning: dfmWarningName
  of fsCritical: dfmCriticalName

proc heatmapMaterials*(): seq[Material] =
  let sevs: array[5, FaceSeverity] =
    [fsOk, fsBedContact, fsBridge, fsWarning, fsCritical]
  result = @[]
  for sev in sevs:
    result.add(Material(
      name: nameFor(sev),
      color: colorFor(sev),
      metallic: 0.05'f32,
      roughness: 0.65'f32,
      emissive: [0.0'f32, 0.0'f32, 0.0'f32],
      emissiveStrength: 1.0'f32,
      transmission: 0.0'f32,
      ior: 1.5'f32,
      doubleSided: false))

proc buildHeatmapMesh*(
    mesh: PolyMesh, faceSeverities: seq[FaceSeverity]
): PolyMesh =
  result = mesh
  result.materials = heatmapMaterials()
  for fi in 0..<result.faces.len:
    let sev =
      if fi < faceSeverities.len: faceSeverities[fi] else: fsOk
    result.faces[fi].matId = uint16(sev.ord)

proc mergeSceneForHeatmap*(parts: seq[PrintPart]): PolyMesh =
  ## Merge all placed parts in scene order (Rust `merge_scene_for_heatmap`).
  result = newPolyMesh()
  for part in parts:
    result.appendMesh(part.mesh)

proc buildHeatmapSceneMesh*(
    parts: seq[PrintPart], faceSeverities: seq[FaceSeverity]
): PolyMesh =
  buildHeatmapMesh(mergeSceneForHeatmap(parts), faceSeverities)

proc validateMeshForRender(mesh: PolyMesh) =
  if mesh.verts.len == 0 or mesh.faces.len == 0:
    invalidMesh("cannot render heatmap of empty mesh")
  for v in mesh.verts:
    if not v.isFinite:
      invalidMesh("mesh contains non-finite vertex coordinates")
  for f in mesh.faces:
    for vi in f.verts:
      if vi >= mesh.verts.len:
        invalidMesh("mesh contains out-of-bounds vertex index")

proc renderHeatmapPng*(
    mesh: PolyMesh, faceSeverities: seq[FaceSeverity], size: int
): seq[byte] =
  if size == 0:
    renderError("heatmap PNG size must be > 0")
  validateMeshForRender(mesh)
  if faceSeverities.len != mesh.faces.len:
    renderError("face_severities length (" & $faceSeverities.len &
      ") does not match mesh face count (" & $mesh.faces.len & ")")
  let diag = buildHeatmapMesh(mesh, faceSeverities)
  var png: seq[uint8]
  try:
    png = renderQuadPngBytes(diag, size)
  except CatchableError as e:
    renderError(e.msg)
  result = newSeq[byte](png.len)
  for i, b in png:
    result[i] = byte(b)

proc renderReportHeatmapPng*(
    mesh: PolyMesh, report: DfmReport, size: int
): seq[byte] =
  renderHeatmapPng(mesh, report.faceSeverities, size)

proc renderSceneHeatmapPng*(
    parts: seq[PrintPart], report: DfmReport, size: int
): seq[byte] =
  let merged = mergeSceneForHeatmap(parts)
  renderHeatmapPng(merged, report.faceSeverities, size)
