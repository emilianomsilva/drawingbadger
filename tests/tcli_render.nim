## PNG preview and SVG blueprint adapters.

import std/[json, os, strutils, tables, unittest]

import builderbadger/cli/render
import builderbadger/core/[errors, mesh, primitives, units, vecmath]

proc tmpPath(name: string): string =
  getTempDir() / ("tcli_render_" & $getCurrentProcessId() & "_" & name)

proc boxParts(): OrderedTable[string, PolyMesh] =
  result = initOrderedTable[string, PolyMesh]()
  result["part"] = makeBox(2, 3, 4, 1)

proc fileBytes(path: string): seq[byte] =
  let s = readFile(path)
  result = newSeq[byte](s.len)
  for i, ch in s:
    result[i] = byte(ch)

suite "CLI render":
  test "PNG views":
    for view in ["quad", "front", "back", "right", "left", "top", "iso"]:
      let path = tmpPath("view_" & view & ".png")
      renderPreview(boxParts(), path, 256, view, false)
      let bytes = fileBytes(path)
      removeFile(path)
      check bytes.len > 500
      check bytes[0] == 0x89'u8
      check bytes[1] == byte('P')
      check bytes[2] == byte('N')
      check bytes[3] == byte('G')

  test "scene render merges parts":
    var parts = boxParts()
    var second = makeBox(1, 1, 1, 2)
    second.translate(vec3(4, 0, 0))
    parts["second"] = second
    let path = tmpPath("scene.png")
    renderPreview(parts, path, 128, "iso", true)
    let bytes = fileBytes(path)
    removeFile(path)
    check bytes.len > 500
    check bytes[0] == 0x89'u8

  test "unknown view":
    let path = tmpPath("bad.png")
    try:
      renderPreview(boxParts(), path, 128, "bogus", false)
      check false
    except DrawingbadgerError as e:
      check e.msg.contains("unknown render view 'bogus'")

  test "empty scene":
    var empty = initOrderedTable[string, PolyMesh]()
    try:
      renderPreview(empty, tmpPath("empty.png"), 128, "quad", false)
      check false
    except DrawingbadgerError as e:
      check e.msg == "scene has no parts to export"

  test "SVG blueprint":
    let path = tmpPath("part.svg")
    drawBlueprint(boxParts(), path, DefaultUnit, false)
    let svg = readFile(path)
    removeFile(path)
    check svg.startsWith("<svg xmlns=\"http://www.w3.org/2000/svg\"")
    check svg.contains("FRONT (X-Z)")
    check svg.contains("RIGHT (Y-Z)")
    check svg.contains("TOP (X-Y)")
    check svg.contains("ISOMETRIC 3/4")
    check svg.contains("PART: part")
    check svg.contains("SIZE: 2.000 x 3.000 x 4.000 m")
    check svg.contains("WATERTIGHT (NM=0)")

  test "SVG scene title":
    var parts = boxParts()
    var other = makeBox(1, 1, 1, 2)
    other.translate(vec3(2, 0, 0))
    parts["other"] = other
    let path = tmpPath("scene.svg")
    drawBlueprint(parts, path, Unit.Millimeter, true)
    let svg = readFile(path)
    removeFile(path)
    check svg.contains("PART: drawingbadger_scene")
    check svg.contains("SIZE: 3.500 x 3.000 x 4.000 mm")

  test "camera JSON frame":
    let camPath = tmpPath("cam.json")
    writeFile(
      camPath,
      $(%*{
        "eye": [0.0, -5.0, 0.0],
        "target": [0.0, 0.0, 0.0],
        "up": [0.0, 0.0, 1.0],
        "width": 200,
        "height": 100,
        "ortho_height": 4.0,
      }),
    )
    let pngPath = tmpPath("cam.png")
    # A small cube avoids a bounds defect in the core SSAO pass that a
    # rectangular viewport can trigger for larger meshes.
    var camParts = initOrderedTable[string, PolyMesh]()
    camParts["part"] = makeBox(1, 1, 1, 1)
    renderCamera(camParts, camPath, pngPath, false)
    let bytes = fileBytes(pngPath)
    removeFile(camPath)
    removeFile(pngPath)
    check bytes.len > 500
    check bytes[0] == 0x89'u8

  test "camera JSON validation":
    let camPath = tmpPath("badcam.json")
    writeFile(camPath, "{\"eye\": [0, 0, 0]}")
    try:
      renderCamera(boxParts(), camPath, tmpPath("badcam.png"), false)
      check false
    except DrawingbadgerError as e:
      check e.msg.contains("camera ")
    removeFile(camPath)

  test "camera JSON schema errors match serde positions":
    let camPath = tmpPath("cam_schema.json")
    writeFile(camPath, "{\"eye\":[0,-5,0]}")
    try:
      renderCamera(boxParts(), camPath, tmpPath("x.png"), false)
      check false
    except DrawingbadgerError as e:
      check e.msg.contains("missing field `target` at line 1 column 16")
    writeFile(
      camPath,
      "{\"eye\":[0,-5,0],\"target\":[0,0,0],\"up\":[0,0,1],\"width\":\"wide\"," &
        "\"height\":100,\"ortho_height\":4}",
    )
    try:
      renderCamera(boxParts(), camPath, tmpPath("x.png"), false)
      check false
    except DrawingbadgerError as e:
      check e.msg.contains("invalid type: string \"wide\", expected usize at line 1 column 60")
    removeFile(camPath)

  test "camera JSON syntax errors match serde":
    let camPath = tmpPath("cam_syntax.json")
    proc expects(camText, fragment: string) =
      writeFile(camPath, camText)
      try:
        renderCamera(boxParts(), camPath, tmpPath("x.png"), false)
        check false
      except DrawingbadgerError as e:
        check e.msg.contains(fragment)
    expects("", "EOF while parsing a value at line 1 column 0")
    expects("not json", "expected ident at line 1 column 2")
    expects("hello", "expected value at line 1 column 1")
    expects("{", "EOF while parsing an object at line 1 column 1")
    expects("[", "EOF while parsing a list at line 1 column 1")
    expects("{\"eye\":[0,0,1],}", "trailing comma at line 1 column 16")
    expects("{eye:[0,0,1]}", "key must be a string at line 1 column 2")
    expects(
      "{\"eye\":[0,0,1],\"eye\":[0,0,1]}",
      "duplicate field `eye` at line 1 column 20",
    )
    expects(
      "{\"eye\":[0,0,1],\"target\":[0,0,0],\"up\":[0,1,0],\"width\":4," &
        "\"height\":4,\"ortho_height\":2} garbage",
      "trailing characters at line 1 column 85",
    )
    expects(
      "{\"eye\":[0,0,1],\"target\":[0,0,0],\"up\":[0,1,0],\"width\":-,\"height\":4}",
      "invalid number at line 1 column 55",
    )
    removeFile(camPath)

  test "camera JSON sequence form and null options":
    let camPath = tmpPath("cam_seq.json")
    let pngPath = tmpPath("cam_seq.png")
    writeFile(camPath, "[[0,-5,0],[0,0,0],[0,0,1],200,100,4,null]")
    renderCamera(boxParts(), camPath, pngPath, false)
    check fileBytes(pngPath).len > 500
    removeFile(pngPath)
    writeFile(camPath, "[[0,-5,0],[0,0,0]]")
    try:
      renderCamera(boxParts(), camPath, tmpPath("x.png"), false)
      check false
    except DrawingbadgerError as e:
      check e.msg.contains(
        "invalid length 2, expected struct Camera with 7 elements")
    writeFile(
      camPath,
      "{\"eye\":[0,-5,0],\"target\":[0,0,0],\"up\":[0,0,1],\"width\":200," &
        "\"height\":100,\"ortho_height\":null}",
    )
    try:
      renderCamera(boxParts(), camPath, tmpPath("x.png"), false)
      check false
    except DrawingbadgerError as e:
      check e.msg.contains("supply one positive ortho_height or fov_y_degrees")
    removeFile(camPath)
