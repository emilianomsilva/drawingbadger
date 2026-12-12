## Tests for core/export_opts.nim: pivots, smoothing defaults, provenance,
## and multi-node GLB export.

import std/[json, math, options, unittest]
import builderbadger/core/[errors, export_opts, importers, mesh, primitives, units, vecmath]

proc glbJson(bytes: seq[byte]): JsonNode =
  var jsonLen = 0
  for i in 0..3:
    jsonLen = jsonLen or (int(bytes[12 + i]) shl (8 * i))
  var text = ""
  for i in 20..<20 + jsonLen:
    text.add char(bytes[i])
  parseJson(text)

suite "export_opts":
  test "default_settings":
    let s = defaultExportSettings()
    check s.pivot.kind == pkOrigin
    check s.smoothDeg.isNone

  test "effective_smoothing_respects_part_overrides":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    var settings = defaultExportSettings()
    let (a0, w0) = effectiveSmoothing(m, settings)
    check a0 == some(DefaultSmoothAngleDeg)
    check w0

    settings.smoothDeg = some(50.0)
    let (a1, w1) = effectiveSmoothing(m, settings)
    check a1 == some(50.0)
    check w1

    var flat = m
    flat.smoothAngleDeg = none(float)
    let (a2, w2) = effectiveSmoothing(flat, settings)
    check a2.isNone

    var custom = m
    custom.smoothAngleDeg = some(10.0)
    let (a3, _) = effectiveSmoothing(custom, settings)
    check a3 == some(10.0)

    # A zero scene default makes default parts flat.
    settings.smoothDeg = some(0.0)
    let (a4, _) = effectiveSmoothing(m, settings)
    check a4.isNone

  test "effective_pivot_part_wins_over_scene":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    var settings = defaultExportSettings()
    settings.pivot = parsePivot("center")
    check effectivePivot(m, settings) == vec3(0.0, 0.0, 0.0)
    var shifted = m
    shifted.translate(vec3(10.0, 0.0, 0.0))
    check effectivePivot(shifted, settings) == vec3(10.0, 0.0, 0.0)
    var own = shifted
    own.pivot = some(parsePivot("base"))
    check effectivePivot(own, settings) == vec3(10.0, 0.0, -1.0)

  test "prepare_mesh_moves_geometry_to_pivot":
    var m = makeBox(2.0, 2.0, 2.0, 1)
    m.translate(vec3(5.0, 0.0, 0.0))
    var settings = defaultExportSettings()
    settings.pivot = parsePivot("center")
    let prepared = prepareMesh(m, settings)
    check prepared.isSome
    check prepared.get[1] == vec3(5.0, 0.0, 0.0)
    # Geometry is now centered at the origin.
    check abs(prepared.get[0].aabb().center.x) < 1e-9

  test "glb_export_roundtrip_with_pivot":
    var m = makeBox(2.0, 1.0, 0.5, 1)
    m.translate(vec3(3.0, -2.0, 1.0))
    var opts = newGlbOptions(true, Unit.Meter)
    var settings = defaultExportSettings()
    settings.pivot = parsePivot("center")
    opts = opts.withSettings(settings)
    let glb = writeGlbBytesOptsNamed(m, opts, "part")
    let root = glbJson(glb)
    check root["nodes"][0]["name"].getStr == "part"
    # Node translation restores the pivot position (in glTF Y-up space).
    let tr = root["nodes"][0]["translation"]
    check abs(tr[0].getFloat - 3.0) < 1e-6
    check abs(tr[1].getFloat - 1.0) < 1e-6
    check abs(tr[2].getFloat - 2.0) < 1e-6
    # Roundtrip through the importer lands back at the original position.
    let back = readGlbBytes(glb)
    let bb = back.aabb()
    check abs(bb.center.x - 3.0) < 1e-5
    check abs(bb.center.y + 2.0) < 1e-5
    check abs(bb.center.z - 1.0) < 1e-5

  test "glb_provenance_is_written":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    let opts = newGlbOptions(true, Unit.Millimeter)
    let glb = writeGlbBytesOpts(m, opts)
    let root = glbJson(glb)
    check root["asset"]["generator"].getStr == "drawingbadger-core 0.1.0"
    check root["asset"]["extras"]["drawingbadger_unit"].getStr == "mm"
    check root["asset"]["extras"]["drawingbadger_version"].getStr == "0.1.0"

  test "glb_nodes_with_extras":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    var nodes: seq[GlbNode] = @[]
    var mr: ref PolyMesh
    new(mr)
    mr[] = m
    nodes.add(GlbNode(
      name: "alpha", mesh: mr, translation: [1.0, 2.0, 3.0],
      extras: some(%*{"role": "base"})))
    let opts = newGlbOptions(false, Unit.Meter)
    let glb = writeGlbNodes(nodes, opts)
    let root = glbJson(glb)
    check root["nodes"][0]["name"].getStr == "alpha"
    check root["nodes"][0]["extras"]["role"].getStr == "base"
    check abs(root["nodes"][0]["translation"][0].getFloat - 1.0) < 1e-6
    # Y-up conversion off: Z stays Z.
    let back = readGlbBytes(glb)
    check abs(back.aabb().center.z - 3.0) < 1e-5

  test "patch_glb_json_rejects_non_glb":
    var raised = false
    try:
      discard patchGlbJson(@[1'u8, 2, 3, 4], proc(root: var JsonNode) = discard)
    except ExportError:
      raised = true
    check raised

  test "export_by_extension_with_opts":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    let opts = newGlbOptions(true, Unit.Meter)
    let obj = exportMeshBytesOpts(m, ".obj", opts)
    check obj.len > 0
    let glb = exportMeshBytesOpts(m, ".glb", opts)
    check glb.len > 0
    let tmf = exportMeshBytesOpts(m, ".3mf", opts)
    check tmf.len > 0
    var raised = false
    try:
      discard exportMeshBytesOpts(m, ".xyz", opts)
    except ExportError:
      raised = true
    check raised
