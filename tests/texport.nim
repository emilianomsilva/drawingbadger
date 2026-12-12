import std/[json, math, strutils, unittest]
import builderbadger/core/[errors, exporters, mesh, primitives, units]

proc u32At(b: seq[byte], off: int): uint32 =
  uint32(b[off]) or (uint32(b[off + 1]) shl 8) or
    (uint32(b[off + 2]) shl 16) or (uint32(b[off + 3]) shl 24)

proc sliceStr(b: seq[byte], start, length: int): string =
  result = newString(length)
  for i in 0..<length:
    result[i] = char(b[start + i])

proc glbParts(bytes: seq[byte]): tuple[json: JsonNode, jsonLen, binLen: int] =
  check u32At(bytes, 0) == 0x46546C67'u32
  check u32At(bytes, 4) == 2'u32
  check int(u32At(bytes, 8)) == bytes.len
  let jsonLen = int(u32At(bytes, 12))
  check u32At(bytes, 16) == 0x4E4F534A'u32
  let json = parseJson(sliceStr(bytes, 20, jsonLen))
  let binOff = 20 + jsonLen
  let binLen = int(u32At(bytes, binOff))
  check u32At(bytes, binOff + 4) == 0x004E4942'u32
  (json, jsonLen, binLen)

suite "export":
  test "GLB box structure":
    let m = makeBox(2.0, 4.0, 6.0, 0)
    let bytes = writeGlbBytes(m, true)
    let (root, _, binLen) = glbParts(bytes)
    check root["asset"]["version"].getStr == "2.0"
    check root["asset"]["extras"]["drawingbadger_yup"].getBool
    check root["meshes"][0]["primitives"].len == 1
    check root["accessors"].len == 3
    check root["bufferViews"].len == 3
    check root["buffers"][0]["byteLength"].getInt == binLen

    let pos = root["accessors"][0]
    check pos["count"].getInt == 24
    check pos["type"].getStr == "VEC3"
    check pos["min"][0].getFloat == -1.0
    check pos["min"][1].getFloat == -3.0
    check pos["min"][2].getFloat == -2.0
    check pos["max"][0].getFloat == 1.0
    check pos["max"][1].getFloat == 3.0
    check pos["max"][2].getFloat == 2.0

    let indices = root["accessors"][2]
    check indices["count"].getInt == 36
    check indices["componentType"].getInt == 5123

  test "GLB scales from model units to metres":
    let m = makeBox(2000.0, 4000.0, 6000.0, 0) # mm
    let bytes = writeGlbBytesWithUnit(m, true, Unit.Millimeter)
    let (root, _, _) = glbParts(bytes)
    let pos = root["accessors"][0]
    check pos["min"][0].getFloat == -1.0
    check pos["min"][1].getFloat == -3.0
    check pos["min"][2].getFloat == -2.0
    check pos["max"][2].getFloat == 2.0

  test "GLB material groups":
    var m = makeBox(1.0, 1.0, 1.0, 0)
    let red = material("red", [1.0'f32, 0.0'f32, 0.0'f32, 1.0'f32])
    let blue = material("blue", [0.0'f32, 0.0'f32, 1.0'f32, 1.0'f32])
    let redId = m.addMaterial(red)
    let blueId = m.addMaterial(blue)
    for i in 0..<3:
      m.faces[i].matId = redId
    for i in 3..<6:
      m.faces[i].matId = blueId
    let bytes = writeGlbBytes(m, true)
    let (root, _, _) = glbParts(bytes)
    check root["meshes"][0]["primitives"].len == 2
    check root["materials"].len == 2
    check root["meshes"][0]["primitives"][0]["material"].getInt == 0
    check root["meshes"][0]["primitives"][1]["material"].getInt == 1

  test "OBJ bytes":
    let m = makeBox(1.0, 1.0, 1.0, 0)
    let raw = writeObjBytes(m)
    var s = newString(raw.len)
    for i, b in raw:
      s[i] = char(b)
    check s.startsWith("# Exported by drawingbadger-core 0.1.0\n")
    check s.count('v') >= 8
    var vLines = 0
    var fLines = 0
    for line in s.splitLines():
      if line.startsWith("v "):
        inc vLines
      elif line.startsWith("f "):
        inc fLines
    check vLines == 8
    check fLines == 6

  test "binary STL":
    let m = makeBox(1.0, 1.0, 1.0, 0)
    let bytes = writeStlBinaryBytes(m)
    check bytes.len == 84 + 12 * 50
    check u32At(bytes, 80) == 12'u32

  test "dispatch":
    let m = makeBox(1.0, 1.0, 1.0, 0)
    check exportMeshBytes(m, "glb").len > 0
    check exportMeshBytes(m, "obj").len > 0
    check exportMeshBytes(m, "stl").len > 0
    expect ExportError:
      discard exportMeshBytes(m, "nope")

  test "empty mesh cannot export GLB":
    expect ExportError:
      discard writeGlbBytes(newPolyMesh(), true)
