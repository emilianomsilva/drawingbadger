## Tests for core/import.nim: GLB/OBJ/STL roundtrips and parser edge cases.

import std/[math, options, unittest]
import builderbadger/core/[errors, exporters, importers, invariants, mesh, primitives, vecmath]

proc toBytes(s: string): seq[byte] =
  for ch in s:
    result.add(byte(ord(ch)))

suite "import":
  test "obj_roundtrip":
    let m = makeBox(2.0, 1.0, 0.5, 1)
    let bytes = writeObjBytes(m)
    let r = readObjBytes(bytes)
    check r.faces.len == m.faces.len
    check r.verts.len == m.verts.len
    check abs(r.signedVolume - m.signedVolume) < 1e-6

  test "stl_roundtrip_binary":
    let m = makeSphere(1.0, 16, 12, 1)
    let bytes = writeStlBinaryBytes(m)
    let r = readStlBytes(bytes)
    check r.faces.len > 0
    let a = m.aabb()
    let b = r.aabb()
    check abs(a.min.x - b.min.x) < 1e-5
    check abs(a.max.z - b.max.z) < 1e-5
    let inv = compute(r)
    check inv.watertight

  test "glb_roundtrip_yup":
    let m = makeBox(2.0, 1.0, 0.5, 1)
    let bytes = writeGlbBytes(m, true)
    let r = readGlbBytes(bytes)
    # GLB export triangulates, so the face count grows but the solid is identical.
    check r.faces.len == 12
    let a = m.aabb()
    let b = r.aabb()
    check abs(a.min.x - b.min.x) < 1e-5
    check abs(a.min.y - b.min.y) < 1e-5
    check abs(a.max.z - b.max.z) < 1e-5
    check abs(r.signedVolume - m.signedVolume) < 1e-5

  test "glb_roundtrip_zup":
    let m = makeBox(2.0, 1.0, 0.5, 1)
    let bytes = writeGlbBytes(m, false)
    let r = readGlbBytes(bytes)
    check r.faces.len == 12
    let a = m.aabb()
    let b = r.aabb()
    check abs(a.min.y - b.min.y) < 1e-5
    check abs(a.max.z - b.max.z) < 1e-5
    check abs(r.signedVolume - m.signedVolume) < 1e-5

  test "glb_parts_named":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    let bytes = writeGlbBytes(m, true)
    let parts = readGlbParts(bytes, none(bool))
    check parts.len == 1
    check parts[0][0] == "drawingbadger_mesh"

  test "obj_comments_and_negative_indices":
    let text = """
# a comment
v 0 0 0
v 1 0 0
v 0 1 0
f -3 -2 -1
"""
    let r = readObjBytes(toBytes(text))
    check r.faces.len == 1
    check r.verts.len == 3
    check r.faces[0].verts.len == 3
    check r.faces[0].hasTag("imported")

  test "obj_ngon_and_slash_tokens":
    let text = """
v 0 0 0
v 1 0 0
v 1 1 0
v 0 1 0
f 1/1/1 2/2/2 3/3/3 4/4/4
"""
    let r = readObjBytes(toBytes(text))
    check r.faces.len == 1
    check r.faces[0].verts.len == 4

  test "obj_errors":
    var raised = false
    try:
      discard readObjBytes(toBytes("v 0 0 0\n"))
    except DrawingbadgerError:
      raised = true
    check raised
    # Import failures carry the ImportError subtype (still a DrawingbadgerError,
    # so existing `except DrawingbadgerError` handlers keep working).
    raised = false
    try:
      discard readObjBytes(toBytes("v 0 0 0\n"))
    except ImportError:
      raised = true
    check raised
    raised = false
    try:
      discard readGlbBytes(toBytes("this is not a glb file at all!"))
    except ImportError:
      raised = true
    check raised
    raised = false
    try:
      discard readObjBytes(toBytes("v 0 0 0\nf 1 2 3\n"))
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard readObjBytes(toBytes("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2\n"))
    except DrawingbadgerError:
      raised = true
    check raised

  test "ascii_stl":
    let text = """
solid test
facet normal 0 0 1
  outer loop
    vertex 0 0 0
    vertex 1 0 0
    vertex 0 1 0
  endloop
endfacet
endsolid
"""
    let r = readStlBytes(toBytes(text))
    check r.faces.len == 1
    check r.verts.len == 3

  test "glb_invalid_magic":
    var raised = false
    try:
      discard readGlbBytes(toBytes("this is not a glb file at all!"))
    except DrawingbadgerError:
      raised = true
    check raised

  test "import_by_extension":
    let m = makeBox(1.0, 2.0, 3.0, 1)
    let obj = writeObjBytes(m)
    let r = importMeshBytes(obj, ".obj")
    check r.faces.len == m.faces.len
    var raised = false
    try:
      discard importMeshBytes(obj, ".xyz")
    except DrawingbadgerError:
      raised = true
    check raised
