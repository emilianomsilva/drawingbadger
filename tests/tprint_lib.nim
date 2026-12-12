## LoadedInput, loaders, GLB/OBJ pre-validators, stdin sniffing.
##
## Ported from `drawingbadger-print/src/lib.rs` tests and
## `tests/library_pipeline.rs::test_unit_bridge_and_input_formats_stl_obj_glb_drawingbadger`.

import std/[math, options, os, strutils, unittest]

import builderbadger/core/[exporters, mesh, primitives, units, vecmath]
import builderbadger/print/[errors, lib, units]

proc buildGlb(jsonStr: string, binData: seq[byte]): seq[byte] =
  var jsonBytes: seq[byte] = @[]
  for ch in jsonStr:
    jsonBytes.add(byte(ord(ch)))
  while jsonBytes.len mod 4 != 0:
    jsonBytes.add(byte(' '))
  var binBytes = binData
  while binBytes.len mod 4 != 0:
    binBytes.add(0'u8)
  let totalLen = 12 + 8 + jsonBytes.len + 8 + binBytes.len
  result = @[]
  for ch in "glTF":
    result.add(byte(ord(ch)))
  proc addU32(b: var seq[byte], v: uint32) =
    b.add(byte(v and 0xFF))
    b.add(byte((v shr 8) and 0xFF))
    b.add(byte((v shr 16) and 0xFF))
    b.add(byte((v shr 24) and 0xFF))
  addU32(result, 2)
  addU32(result, uint32(totalLen))
  addU32(result, uint32(jsonBytes.len))
  addU32(result, 0x4E4F534A'u32)
  for b in jsonBytes:
    result.add(b)
  addU32(result, uint32(binBytes.len))
  addU32(result, 0x004E4942'u32)
  for b in binBytes:
    result.add(b)

proc strBytes(s: string): seq[byte] =
  result = newSeq[byte](s.len)
  for i, ch in s:
    result[i] = byte(ord(ch))

suite "lib":
  test "export format output unit":
    check exportFormatOutputUnit("glb") == "m"
    check exportFormatOutputUnit(".GLTF") == "m"
    check exportFormatOutputUnit("3mf") == "mm"
    check exportFormatOutputUnit(".step") == "mm"
    check exportFormatOutputUnit("") == "mm"

  test "GLB overflow prevalidator rejects crafted offsets and counts":
    let binData = newSeq[byte](36)
    let badOffsetJson = """
      {"asset":{"version":"2.0"},
      "meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],
      "accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","byteOffset":18446744073709551610}],
      "bufferViews":[{"buffer":0,"byteOffset":10,"byteLength":36}]}
      """
    let glbOff = buildGlb(badOffsetJson, binData)
    expect InvalidMeshError:
      discard loadMeshBytes(glbOff, "glb", "bad_off")
    let badCountJson = """
      {"asset":{"version":"2.0"},
      "meshes":[{"primitives":[{"attributes":{"POSITION":0},"indices":1}]}],
      "accessors":[
        {"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"},
        {"bufferView":0,"componentType":5125,"count":4611686018427387904,"type":"SCALAR"}
      ],
      "bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":36}]}
      """
    let glbCnt = buildGlb(badCountJson, binData)
    expect InvalidMeshError:
      discard loadMeshBytes(glbCnt, "glb", "bad_cnt")

  test "stdin sniffing helpers":
    check looksLikeAsciiStl(
      "SOLID cube\n  FACET normal 0 0 1\n    outer loop\n" &
      "      vertex 0 0 0\n      vertex 1 0 0\n      vertex 0 1 0\n" &
      "    endloop\n  endfacet\nENDSOLID cube\n")
    check not looksLikeAsciiStl("solid = box(1,1,1)\nfacet = 1")
    check looksLikeObj(
      "v 0 0 0 # pt (0,0,0)\nv 10 0 0 # x=10\nv 0 10 0 # y=10\nf 1 2 3\n")
    check not looksLikeObj("v = box(0.02, 0.02, 0.02, z0=0)\nv")

  test "OBJ isize-min negative index rejected":
    let obj = strBytes(
      "v 0 0 0\nv 1 0 0\nv 0 1 0\nf -9223372036854775808 2 3\n")
    expect InvalidMeshError:
      discard loadMeshBytes(obj, "obj", "bad_obj")

  test "tryScaledToMm rejects overflow":
    var m = newPolyMesh()
    let v0 = m.addVert(Vec3Zero)
    let v1 = m.addVert(vec3(1e308, 0.0, 0.0))
    let v2 = m.addVert(vec3(0.0, 1e308, 0.0))
    discard m.addFace(@[v0, v1, v2], 0, none(string))
    let loaded = LoadedInput(
      sourceLabel: "huge", isDrawingbadgerSource: false,
      meshUnit: none(Unit), kind: lkMesh, mesh: m, parts: @[],
      sceneUnit: DefaultUnit)
    expect InvalidMeshError:
      discard loaded.tryScaledToMm(1000.0)
    expect InvalidMeshError:
      discard loaded.resolveUnitsAndScale(umMeters, none(float))

  test "mesh bytes roundtrip STL OBJ GLB":
    var boxMm = makeBox(40.0, 30.0, 20.0, 1)
    boxMm.translate(vec3(0.0, 0.0, 10.0))
    let stlBytes = writeStlBinaryBytes(boxMm)
    let objBytes = writeObjBytes(boxMm)
    let glbBytes = writeGlbBytesWithUnit(boxMm, true, Unit.Millimeter)
    for (label, loaded) in [
        ("stl", loadMeshBytes(stlBytes, "stl", "b")),
        ("obj", loadMeshBytes(objBytes, "obj", "b")),
        ("glb", loadMeshBytes(glbBytes, "glb", "b"))]:
      let unit = loaded.resolveUnitsAndScale(umAuto, none(float))
      let mm = loaded.scaledToMm(unit.scaleToMm)
      let sz = mm.loadedAabb().size()
      check abs(sz.x - 40.0) < 0.2 and abs(sz.y - 30.0) < 0.2 and
        abs(sz.z - 20.0) < 0.2

  test "inline script loading variants":
    let inline = loadInputOrInline("x = box(0.02, 0.02, 0.02, z0=0)")
    check inline.partCount() == 1
    let bare = loadInputOrInline("box(0.02, 0.02, 0.02, z0=0)")
    check bare.partCount() == 1
    let commentExt = loadInputOrInline(
      "box(0.02, 0.02, 0.02, z0=0) # save as part.stl")
    check commentExt.isDrawingbadgerSource
    check commentExt.partCount() == 1
    expect InvalidMeshError:
      discard loadInputOrInline("-")
    expect InvalidMeshError:
      discard loadInputOrInline("")

  test "missing file reports IO error":
    var caught = ""
    try:
      discard loadInputOrInline("/nonexistent/part.stl")
    except IoPrintError as e:
      caught = e.msg
    check caught.len > 0
    check caught.contains("I/O error")

  test "script units follow scene unit":
    let loaded = loadDrawingbadgerScript(
      "units(\"mm\")\np = box(10, 1, 1)", "mm_part")
    let unit = loaded.resolveUnitsAndScale(umAuto, none(float))
    check unit.sourceUnit == "mm"
    check unit.scaleToMm == 1.0
    let loadedCm = loadDrawingbadgerScript(
      "units(\"cm\")\np = box(10, 1, 1)", "cm_part")
    let unitCm = loadedCm.resolveUnitsAndScale(umAuto, none(float))
    check unitCm.sourceUnit == "cm"
    check abs(unitCm.scaleToMm - 10.0) < 1e-9
    let overridden = loadedCm.resolveUnitsAndScale(
      umMillimeters, some(2.0))
    check abs(overridden.scaleToMm - 2.0) < 1e-9

  test "instances survive as placed parts":
    let script =
      "body=box(10,10,10)\n_pin=box(2,2,2)\n" &
      "inst(_pin, at=[(20,0,0),(40,0,0)], name=\"pin\")"
    let loaded = loadDrawingbadgerScript(script, "assembly")
    check loaded.partCount() == 3
    let bb = loaded.loadedAabb()
    check abs(bb.size.x - 46.0) < 1e-6
    check abs(bb.size.y - 10.0) < 1e-6
    check abs(bb.size.z - 10.0) < 1e-6

  test "file loading .drawingbadger with scale composition":
    let dir = getTempDir() / ("tprint_lib_" & $getCurrentProcessId())
    createDir(dir)
    defer:
      removeDir(dir)
    writeFile(dir / "box_m.drawingbadger", "b = box(0.04, 0.03, 0.02, z0=0)")
    let loaded = loadInputPath(dir / "box_m.drawingbadger")
    let unit = loaded.resolveUnitsAndScale(umMeters, some(2.0))
    check abs(unit.scaleToMm - 2000.0) < 1e-9
    let mm = loaded.scaledToMm(unit.scaleToMm)
    let sz = mm.loadedAabb().size()
    check abs(sz.x - 80.0) < 0.1 and abs(sz.y - 60.0) < 0.1 and
      abs(sz.z - 40.0) < 0.1
    # Unsupported extension on existing file reports export error.
    writeFile(dir / "notes.txt", "hello")
    var caught = ""
    try:
      discard loadInputPath(dir / "notes.txt")
    except ExportPrintError as e:
      caught = e.msg
    check caught.contains("unsupported input format")
