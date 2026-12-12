## Tests for core/exporters.nim additions: multi-object OBJ and 3MF.

import std/[options, os, strutils, unittest]
import builderbadger/core/[errors, export_opts, exporters, mesh, primitives, units]

proc toString(bytes: seq[byte]): string =
  for b in bytes:
    result.add char(b)

proc strToBytes(s: string): seq[byte] =
  for ch in s:
    result.add byte(ch)

proc glbJson(bytes: seq[byte]): string =
  let jl = int(uint32(bytes[12]) or (uint32(bytes[13]) shl 8) or
    (uint32(bytes[14]) shl 16) or (uint32(bytes[15]) shl 24))
  toString(bytes[20..<20 + jl])

suite "export (extended)":
  test "scene_obj_lists_objects_and_offsets_indices":
    let a = makeBox(1.0, 1.0, 1.0, 1)
    let b = makeSphere(0.5, 8, 6, 2)
    let bytes = writeSceneObjBytes(@[("alpha", a), ("beta part", b)])
    let text = toString(bytes)
    check text.startsWith("# Exported by drawingbadger-core 0.1.0 (multi-object scene)\n")
    check "o alpha\n" in text
    # Whitespace in names becomes underscores.
    check "o beta_part\n" in text
    var vLines = 0
    var fLines = 0
    for line in text.splitLines():
      if line.startsWith("v "): inc vLines
      if line.startsWith("f "): inc fLines
    check vLines == a.verts.len + b.verts.len
    check fLines == a.faces.len + b.faces.len
    # The second object's indices are offset by the first object's vertex count.
    var inSecond = false
    var secondFirstIndex = 0
    for line in text.splitLines():
      if line == "o beta_part":
        inSecond = true
      elif inSecond and line.startsWith("f "):
        secondFirstIndex = parseInt(line.split()[1])
        break
    check secondFirstIndex > a.verts.len

  test "scene_obj_rejects_empty":
    var raised = false
    try:
      discard writeSceneObjBytes(@[])
    except ExportError:
      raised = true
    check raised
    raised = false
    try:
      discard writeSceneObjBytes(@[("empty", newPolyMesh())])
    except ExportError:
      raised = true
    check raised

  test "3mf_is_a_zip_with_model_unit_and_geometry":
    let m = makeBox(2.0, 1.0, 0.5, 1)
    let bytes = write3mfBytesWithUnit(m, Unit.Meter)
    check bytes.len > 0
    # Local file header magic.
    check bytes[0] == 0x50'u8 and bytes[1] == 0x4B
    let text = toString(bytes)
    check "[Content_Types].xml" in text
    check "_rels/.rels" in text
    check "3D/3dmodel.model" in text
    check "<model unit=\"meter\"" in text
    check "<vertex x=\"1.000000\"" in text
    check "<triangle v1=" in text
    check "<item objectid=\"1\"/>" in text
    # End-of-central-directory record is the last 22 bytes.
    let tail = bytes[bytes.len - 22..^1]
    check tail[0] == 0x50'u8 and tail[1] == 0x4B and tail[2] == 0x05 and tail[3] == 0x06

  test "3mf_units_are_declared":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    check "<model unit=\"millimeter\"" in toString(write3mfBytesWithUnit(m, Unit.Millimeter))
    check "<model unit=\"inch\"" in toString(write3mfBytesWithUnit(m, Unit.Inch))

  test "3mf_rejects_empty":
    var raised = false
    try:
      discard write3mfBytes(newPolyMesh())
    except ExportError:
      raised = true
    check raised

  test "scene_3mf_names_objects":
    let a = makeBox(1.0, 1.0, 1.0, 1)
    let b = makeSphere(0.5, 8, 6, 2)
    let text = toString(writeScene3mfBytesWithUnit(
      @[("body & <shell>", a), ("ball", b)], Unit.Meter))
    check "<object id=\"1\" name=\"body &amp; &lt;shell&gt;\" type=\"model\">" in text
    check "<object id=\"2\" name=\"ball\" type=\"model\">" in text
    check "<item objectid=\"1\"/><item objectid=\"2\"/>" in text

  test "scene_3mf_skips_empty_parts":
    let a = makeBox(1.0, 1.0, 1.0, 1)
    let text = toString(writeScene3mfBytesWithUnit(
      @[("empty", newPolyMesh()), ("body", a)], Unit.Meter))
    check "<object id=\"1\" name=\"body\"" in text
    check "empty" notin text

  test "step_box_has_analytic_brep":
    let m = makeBox(2.0, 1.0, 0.5, 1)
    let text = toString(writeStepBytes(m))
    check text.startsWith("ISO-10303-21;\n")
    check "ENDSEC;\nEND-ISO-10303-21;\n" in text
    check "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'))" in text
    check "MANIFOLD_SOLID_BREP" in text
    check "CLOSED_SHELL" in text
    check "ADVANCED_FACE" in text
    check "PLANE" in text
    check "EDGE_CURVE" in text
    check "ORIENTED_EDGE" in text
    check "ADVANCED_BREP_SHAPE_REPRESENTATION" in text

  test "step_uncertainty_exponent_not_padded":
    # Regression (cli differential): Rust `{:.6E}` writes `1.000000E-6`;
    # Nim ffScientific zero-pads the exponent (`E-06`).
    let m = makeBox(1.0, 1.0, 1.0, 1)
    let text = toString(writeStepBytes(m))
    check "LENGTH_MEASURE(1.000000E-6)" in text
    check "E-06" notin text
    check "E+00" notin text

  test "step_units_are_declared":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    check "SI_UNIT(.MILLI.,.METRE.)" in toString(writeStepBytesWithUnit(m, Unit.Millimeter))
    check "SI_UNIT($,.METRE.)" in toString(writeStepBytesWithUnit(m, Unit.Meter))
    check "CONVERSION_BASED_UNIT('INCH'" in toString(writeStepBytesWithUnit(m, Unit.Inch))
    check "CONVERSION_BASED_UNIT('FOOT'" in toString(writeStepBytesWithUnit(m, Unit.Foot))

  test "step_sphere_uses_full_sphere_solid":
    let m = makeSphere(1.0, 24, 16, 1)
    let text = toString(writeStepBytes(m))
    check "SPHERICAL_SURFACE" in text
    check "MANIFOLD_SOLID_BREP" in text
    check "CIRCLE" in text

  test "step_torus_uses_full_torus_solid":
    let m = makeTorus(2.0, 0.5, 24, 16, 1)
    let text = toString(writeStepBytes(m))
    check "TOROIDAL_SURFACE" in text
    check "MANIFOLD_SOLID_BREP" in text

  test "step_cylinder_has_cylindrical_surface":
    let m = makeCylinder(1.0, 2.0, 24, 1)
    let text = toString(writeStepBytes(m))
    check "CYLINDRICAL_SURFACE" in text
    check "MANIFOLD_SOLID_BREP" in text

  test "step_export_is_gc_safe":
    # Compile-time check: STEP export touches no shared globals (and
    # the forward declaration carries {.gcsafe.}), so it may run on
    # spawned threads.
    proc stepGcSafe(m: PolyMesh): seq[byte] {.gcsafe.} =
      writeStepBytesWithUnit(m, Unit.Meter)
    let m = makeBox(1.0, 1.0, 1.0, 1)
    check stepGcSafe(m).len > 8

  test "step_empty_is_an_error":
    var raised = false
    try:
      discard writeStepBytes(newPolyMesh())
    except ExportError:
      raised = true
    check raised

  test "glb_json_keys_sorted_after_provenance_patch":
    # Regression: serde_json sorts object keys (BTreeMap); the patched
    # GLB JSON must be byte-sorted at every level.
    let m = makeBox(40.0, 30.0, 5.0, 1)
    let opts = newGlbOptions(true, Unit.Meter)
    let text = glbJson(writeGlbBytesOptsNamed(m, opts, "b"))
    let keys = ["accessors", "asset", "bufferViews", "buffers", "meshes",
      "nodes", "scene", "scenes"]
    for i in 0..<keys.len - 1:
      check text.find("\"" & keys[i] & "\"") < text.find("\"" & keys[i + 1] & "\"")
    check text.find("drawingbadger_unit") < text.find("drawingbadger_version")
    check text.find("drawingbadger_version") < text.find("drawingbadger_yup")
    check "\"generator\":\"drawingbadger-core 0.1.0\"" in text

  test "glb_accessor_minmax_formatting_single_vs_scene":
    # Single writer formats f32 with Display (`20`); scene writer via
    # serde (`20.0`). Both must match the Rust bytes.
    let m = makeBox(40.0, 30.0, 5.0, 1)
    check "\"min\":[-20,-2.5,-15]" in glbJson(writeGlbBytes(m, true))
    var cref2: ref PolyMesh
    new(cref2)
    cref2[] = m
    let scene = writeSceneGlbBytes(@[("b", cref2, [0.0, 0.0, 0.0])], true)
    check "\"min\":[-20.0,-2.5,-15.0]" in glbJson(scene)

  test "export_with_options_named_takes_glb_opts_path":
    # Regression: dotted `.glb` extension compared against "glb" made
    # the opts branch unreachable (plain writer fallback: mesh name
    # "drawingbadger_mesh", generator "drawingbadger-core 0.1.0", no pivot handling).
    var m = makeBox(40.0, 30.0, 5.0, 1)
    m.pivot = some(Pivot(kind: pkPoint, point: [20.0, 15.0, 2.5],
      pointLabel: "corner"))
    let opts = newGlbOptions(true, Unit.Meter)
    let path = getTempDir() / "drawingbadger-export-opts-test.glb"
    defer: removeFile(path)
    exportMeshWithOptionsNamed(m, path, opts, "mypart")
    let text = glbJson(strToBytes(readFile(path)))
    check "\"name\":\"mypart\"" in text
    check "\"generator\":\"drawingbadger-core 0.1.0\"" in text
    # Pivot point (20, 15, 2.5) becomes the node translation (y-up:
    # x, z, -y), matching the Rust write_glb_nodes re-prepare path.
    check "\"translation\":[20.0,2.5,-15.0]" in text
    # Geometry is pivot-relative (y-up: min is -pivot with axes swapped).
    check "\"min\":[-40.0,-5.0,-0.0]" in text

  test "glb_material_emissive_uses_f32_powf":
    # Regression: srgb->linear must use f32 powf (Rust `powf(2.4)`),
    # not f64 pow rounded to f32 (1ulp diffs in emissiveFactor).
    var m = makeBox(40.0, 30.0, 5.0, 1)
    var mat = defaultMaterial()
    mat.name = "steel"
    mat.emissive = [0.1'f32, 0.2'f32, 0.3'f32]
    mat.emissiveStrength = 2.5'f32
    discard m.addMaterial(mat)
    for f in mitems(m.faces):
      f.matId = 0
    let text = glbJson(writeGlbBytes(m, true))
    check "0.010022825561463833" in text

  test "step_via_extension_dispatch":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    let bytes = exportMeshBytesWithUnit(m, ".step", Unit.Meter)
    check toString(bytes).startsWith("ISO-10303-21;")
    let bytes2 = exportMeshBytesWithUnit(m, ".stp", Unit.Meter)
    check toString(bytes2).startsWith("ISO-10303-21;")
