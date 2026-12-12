## Tests for bim/ifc_export.nim, bim/guid.nim and bim/meta.nim.

import std/[options, strutils, tables, unittest]
import builderbadger/bim/[guid, ifc_export, meta]
import builderbadger/core/[mesh, primitives, units, vecmath]

{.push warning[Deprecated]:off.}
import std/sha1
{.pop.}

const GuidCharset = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$"

proc boxMesh(sx, sy, sz: float, opId: uint32, dz: float = 0.0): PolyMesh =
  ## Box spanning 0..sx, 0..sy, dz..dz+sz.
  result = makeBox(sx, sy, sz, opId)
  result.translate(vec3(sx * 0.5, sy * 0.5, sz * 0.5 + dz))

proc partWith(name: string, mesh: PolyMesh,
    attrs: seq[(string, string)]): BimPart =
  result = BimPart(
    name: name, mesh: mesh, group: none(string),
    attrs: initTable[string, string]())
  for (k, v) in attrs:
    result.attrs[k] = v

proc lineWith(text, first, second: string): string =
  for line in text.splitLines():
    if first in line and second in line:
      return line
  ""

proc guidTokens(text: string): seq[string] =
  ## Quoted 22-char tokens (IFC GUIDs). Escaped strings contain no raw
  ## quotes, so quote pairing is unambiguous.
  var i = 0
  while i < text.len:
    if text[i] == '\'':
      var j = i + 1
      while j < text.len and text[j] != '\'':
        inc j
      if j >= text.len:
        break
      let tok = text[i + 1..<j]
      if tok.len == 22:
        result.add tok
      i = j + 1
    else:
      inc i

proc sampleParts(): seq[BimPart] =
  @[
    partWith("Wall-1", boxMesh(3.0, 0.3, 2.7, 1), @[
      ("ifc", "IfcWall"), ("storey", "Térreo"), ("material", "Concrete"),
      ("load_bearing", "true"), ("is_external", "false"),
      ("fire_rating", "60")]),
    partWith("Door-1", boxMesh(0.9, 0.05, 2.1, 2), @[
      ("ifc", "IfcDoor"), ("storey", "Térreo")]),
    partWith("Slab-1", boxMesh(4.0, 3.0, 0.2, 3), @[
      ("ifc", "IfcSlab")]),
    partWith("Roof-1", boxMesh(4.0, 3.0, 0.2, 4, dz = 3.0), @[
      ("ifc", "IfcRoof"), ("storey", "Level 2"), ("roof_type", "GABLE")]),
    partWith("Room-1", boxMesh(3.0, 2.5, 2.6, 5), @[
      ("ifc", "IfcSpace"), ("storey", "Térreo")]),
    partWith("Mystery-1", boxMesh(1.0, 1.0, 1.0, 6, dz = 3.0), @[
      ("storey", "Level 2")]),
  ]

suite "bim meta":
  test "class_defaults_to_proxy_and_storey_to_level_1":
    let part = partWith("p", newPolyMesh(), @[])
    check bimClass(part) == "IfcBuildingElementProxy"
    check bimStorey(part) == "Level 1"

  test "class_and_storey_from_attrs":
    let part = partWith("p", newPolyMesh(),
      @[("ifc", "IfcWall"), ("storey", "Attic")])
    check bimClass(part) == "IfcWall"
    check bimStorey(part) == "Attic"

  test "empty_class_attr_is_proxy":
    let part = partWith("p", newPolyMesh(), @[("ifc", "")])
    check bimClass(part) == "IfcBuildingElementProxy"

  test "unknown_class_raises_listing_valid_classes":
    let part = partWith("p", newPolyMesh(), @[("ifc", "IfcBanana")])
    var raised = false
    var message = ""
    try:
      discard bimClass(part)
    except ValueError as e:
      raised = true
      message = e.msg
    check raised
    check "IfcWall" in message
    check "IfcBuildingElementProxy" in message
    check "IfcBanana" in message

suite "bim guid":
  test "guid_is_22_chars_of_the_ifc_charset":
    for seed in ["", "a", "Drawingbadger Project/Térreo/IfcWall/Wall-1"]:
      let g = ifcGuid(seed)
      check g.len == 22
      for ch in g:
        check ch in GuidCharset

  test "guid_is_deterministic_and_seed_sensitive":
    check ifcGuid("seed") == ifcGuid("seed")
    check ifcGuid("seed-a") != ifcGuid("seed-b")
    check ifcGuid("seed") != ifcGuid("Seed")

  test "guid_encodes_first_16_bytes_of_sha1":
    let digest = cast[Sha1Digest](secureHash("contract vector"))
    let decoded = decodeIfcGuid(ifcGuid("contract vector"))
    check decoded.len == 16
    for i in 0..<16:
      check decoded[i] == digest[i]

  test "guid_roundtrips_for_several_seeds":
    for seed in ["x", "Wall-1", "Térreo/Level 2", "😀 emoji seed",
        "a much longer seed with spaces and / slashes"]:
      let g = ifcGuid(seed)
      check decodeIfcGuid(g).len == 16
      check guidTokens("'" & g & "'") == @[g]

  test "decode_rejects_bad_length_charset_and_head":
    var raised = 0
    try:
      discard decodeIfcGuid("short")
    except ValueError:
      inc raised
    try:
      discard decodeIfcGuid("0" & repeat("A", 20) & "!")
    except ValueError:
      inc raised
    try:
      discard decodeIfcGuid("9" & repeat("A", 21))
    except ValueError:
      inc raised
    check raised == 3

suite "bim escape":
  test "plain_ascii_passes_through":
    check ifcEscape("plain") == "plain"
    check ifcEscape("Drawingbadger Project 123") ==
      "Drawingbadger Project 123"

  test "quote_and_backslash_are_escaped":
    check ifcEscape("o'clock") == "o\\X\\27clock"
    check ifcEscape("back\\slash") == "back\\X\\5Cslash"

  test "non_ascii_runes_use_x2":
    check ifcEscape("Térreo") == "T\\X2\\00E9rreo"

  test "astral_runes_use_surrogate_pairs":
    check ifcEscape("😀") == "\\X2\\D83D\\X2\\DE00"

  test "control_runes_use_x2":
    check ifcEscape("a\nb") == "a\\X2\\000Ab"

suite "bim ifc export":
  test "skeleton_header_and_spatial_structure":
    let text = exportIfc(sampleParts(), Unit.Meter)
    check text.startsWith("ISO-10303-21;\nHEADER;\n")
    check "FILE_DESCRIPTION(('ViewDefinition [ReferenceView_VSe]/'),'2;1');" in text
    check "FILE_NAME('drawingbadger.ifc','2026-01-01T00:00:00'" in text
    check "FILE_SCHEMA(('IFC4'));" in text
    check text.endsWith("ENDSEC;\nEND-ISO-10303-21;\n")
    check "=IFCPROJECT(" in text
    check "=IFCSITE(" in text
    check "=IFCBUILDING(" in text
    check "=IFCBUILDINGSTOREY(" in text
    check "=IFCOWNERHISTORY(" in text
    check "IFCRELAGGREGATES(" in text
    check "IFCRELCONTAINEDINSPATIALSTRUCTURE(" in text

  test "element_classes_and_predefined_types":
    let text = exportIfc(sampleParts(), Unit.Meter)
    check "=IFCWALL(" in text
    check "=IFCSLAB(" in text
    check ".FLOOR." in text
    check "=IFCDOOR(" in text
    check ".DOOR." in text
    check "=IFCROOF(" in text
    check ".GABLE." in text
    check "=IFCSPACE(" in text
    check "=IFCBUILDINGELEMENTPROXY(" in text

  test "storeys_grouped_in_first_appearance_order_with_elevation":
    let text = exportIfc(sampleParts(), Unit.Meter)
    check "'T\\X2\\00E9rreo'" in text
    check "Térreo" notin text
    check "'Level 1'" in text
    check "'Level 2'" in text
    let terreoPos = text.find("'T\\X2\\00E9rreo'")
    let level1Pos = text.find("'Level 1'")
    let level2Pos = text.find("'Level 2'")
    check terreoPos >= 0 and terreoPos < level1Pos
    check level1Pos < level2Pos
    # IFC4.0 IfcBuildingStorey has no Elevation attribute (that is 4.3);
    # the entity ends at PredefinedType and geometry stays absolute.
    let level2Line = lineWith(text, "IFCBUILDINGSTOREY", "'Level 2'")
    check level2Line.len > 0
    check level2Line.endsWith(".ELEMENT.,$);")

  test "geometry_plumbing_and_mm_scaling":
    let text = exportIfc(sampleParts(), Unit.Meter)
    check "'Body','Brep'" in text
    check "=IFCSHAPEREPRESENTATION(" in text
    check "=IFCFACETEDBREP(" in text
    check "=IFCCLOSEDSHELL(" in text
    check "=IFCFACEOUTERBOUND(" in text
    check "=IFCPOLYLOOP(" in text
    check "=IFCPRODUCTDEFINITIONSHAPE(" in text
    # Wall spans x = 0..3 m -> 0..3000 mm.
    check "3000.0" in text
    # Same parts in millimetres: wall spans 0..3 mm, no scaling.
    let mmText = exportIfc(sampleParts(), Unit.Millimeter)
    check "IFCCARTESIANPOINT((3.0,0.3,2.7))" in mmText
    check "IFCCARTESIANPOINT((3.0,0.3,2.7))" notin text

  test "unit_metre_box_of_1_gives_1000mm":
    let part = partWith("Cube", boxMesh(1.0, 1.0, 1.0, 1),
      @[("ifc", "IfcColumn")])
    let text = exportIfc(@[part], Unit.Meter)
    check "1000.0" in text
    check "IFCCARTESIANPOINT((1000.0,1000.0,1000.0))" in text

  test "units_are_mm_sq_m_and_radian":
    let text = exportIfc(sampleParts(), Unit.Meter)
    check "IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.)" in text
    check "IFCSIUNIT(*,.AREAUNIT.,$,.SQ_M.)" in text
    check "IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.)" in text
    check "IFCUNITASSIGNMENT(" in text

  test "material_and_pset_plumbing":
    let text = exportIfc(sampleParts(), Unit.Meter)
    check "IFCMATERIAL('Concrete',$,$)" in text
    check "IFCRELASSOCIATESMATERIAL(" in text
    check "'Pset_WallCommon'" in text
    check "'LoadBearing'" in text
    check "IFCBOOLEAN(.T.)" in text
    check "IFCBOOLEAN(.F.)" in text
    check "'FireRating'" in text
    check "IFCLABEL('60')" in text
    check "IFCRELDEFINESBYPROPERTIES(" in text

  test "element_guids_follow_the_contract_seed_formula":
    let text = exportIfc(sampleParts(), Unit.Meter)
    let wallGuid = ifcGuid("Drawingbadger Project/Térreo/IfcWall/Wall-1")
    check ("'" & wallGuid & "'") in text
    let proxyGuid = ifcGuid("Drawingbadger Project/Level 2/IfcBuildingElementProxy/Mystery-1")
    check ("'" & proxyGuid & "'") in text
    let tokens = guidTokens(text)
    check tokens.len >= 10
    for tok in tokens:
      check tok.len == 22
      for ch in tok:
        check ch in GuidCharset

  test "display_name_override_wins_over_part_name":
    let part = partWith("internal", boxMesh(1.0, 1.0, 1.0, 1), @[
      ("ifc", "IfcWall"), ("name", "Front Wall")])
    let text = exportIfc(@[part], Unit.Meter)
    check "'Front Wall'" in text

  test "export_is_deterministic":
    let parts = sampleParts()
    check exportIfc(parts, Unit.Meter) == exportIfc(parts, Unit.Meter)
    check exportIfc(parts, Unit.Inch) == exportIfc(parts, Unit.Inch)

  test "empty_parts_still_emit_a_valid_skeleton":
    let text = exportIfc(@[], Unit.Meter)
    check "FILE_SCHEMA(('IFC4'));" in text
    check "=IFCPROJECT(" in text
    check "=IFCSITE(" in text
    check "=IFCBUILDING(" in text
    check "IFCBUILDINGSTOREY" notin text
    check "IFCWALL" notin text
    check text.endsWith("ENDSEC;\nEND-ISO-10303-21;\n")

  test "empty_mesh_part_still_emits_element_with_empty_shell":
    let part = partWith("Ghost", newPolyMesh(), @[("ifc", "IfcColumn")])
    let text = exportIfc(@[part], Unit.Meter)
    check "=IFCCOLUMN(" in text
    check "IFCCLOSEDSHELL(())" in text

  test "degenerate_faces_are_skipped":
    var mesh = newPolyMesh()
    discard mesh.addFace(@[mesh.addVert(vec3(0.0, 0.0, 0.0)),
      mesh.addVert(vec3(1.0, 0.0, 0.0)), mesh.addVert(vec3(0.0, 1.0, 0.0))], 1)
    discard mesh.addFace(@[0, 0, 1], 1)
    discard mesh.addFace(@[0, 1], 1)
    let part = partWith("Tri", mesh, @[("ifc", "IfcWall")])
    let text = exportIfc(@[part], Unit.Meter)
    check text.count("IFCPOLYLOOP(") == 1

  test "unknown_class_raises_with_valid_list":
    let part = partWith("p", boxMesh(1.0, 1.0, 1.0, 1), @[("ifc", "IfcBanana")])
    var raised = false
    var message = ""
    try:
      discard exportIfc(@[part], Unit.Meter)
    except ValueError as e:
      raised = true
      message = e.msg
    check raised
    check "IfcWall" in message
    check "IfcBuildingElementProxy" in message

  test "invalid_enums_raise_listing_valid_values":
    let roof = partWith("r", boxMesh(1.0, 1.0, 1.0, 1), @[
      ("ifc", "IfcRoof"), ("roof_type", "PYRAMID")])
    var message = ""
    try:
      discard exportIfc(@[roof], Unit.Meter)
    except ValueError as e:
      message = e.msg
    check "GABLE" in message
    let slab = partWith("s", boxMesh(1.0, 1.0, 1.0, 1), @[
      ("ifc", "IfcSlab"), ("slab_type", "CEILING")])
    message = ""
    try:
      discard exportIfc(@[slab], Unit.Meter)
    except ValueError as e:
      message = e.msg
    check "BASESLAB" in message

  test "custom_project_name_is_used_and_escaped":
    let text = exportIfc(@[], Unit.Meter, "O'Brien House")
    check "'O\\X\\27Brien House'" in text
