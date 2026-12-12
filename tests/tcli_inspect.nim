## `drawingbadger inspect`: mesh import and CAD feature report.

import std/[json, options, os, strutils, unittest]

import builderbadger/cli/inspect
import builderbadger/core/[errors, exporters, primitives, units]

proc tmpPath(name: string): string =
  getTempDir() / ("tcli_inspect_" & $getCurrentProcessId() & "_" & name)

suite "CLI inspect":
  test "OBJ cube report":
    let path = tmpPath("cube.obj")
    writeFile(
      path,
      "v -0.5 -0.5 -0.5\nv 0.5 -0.5 -0.5\nv 0.5 0.5 -0.5\nv -0.5 0.5 -0.5\n" &
        "v -0.5 -0.5 0.5\nv 0.5 -0.5 0.5\nv 0.5 0.5 0.5\nv -0.5 0.5 0.5\n" &
        "f 5 6 7 8\nf 1 4 3 2\nf 1 2 6 5\nf 3 4 8 7\nf 4 1 5 8\nf 2 3 7 6\n",
    )
    let name = splitFile(path).name
    let report = inspectMesh(path, DefaultUnit, none(bool))
    removeFile(path)
    check report.text.startsWith("OK [")
    check report.text.contains("- " & name & ": V=8 F=6 WT=ok")
    check report.text.contains("features(" & name & "): size=[1.000,1.000,1.000]")
    check report.text.contains("sym=XYZ")
    check report.text.contains("planes(6):")
    check report.json["ok"].getBool
    check report.json["unit"].getStr == "m"
    check report.json["part"].getStr == name
    check report.json["invariants"]["volume"].getFloat == 1.0
    check report.json["features"]["size"][0].getFloat == 1.0

  test "STL import welds triangles":
    let mesh = makeBox(2, 3, 4, 1)
    let path = tmpPath("box.stl")
    var f = open(path, fmWrite)
    let bytes = writeStlBinaryBytes(mesh)
    for b in bytes:
      f.write char(b)
    f.close()
    let report = inspectMesh(path, DefaultUnit, none(bool))
    removeFile(path)
    check report.json["invariants"]["verts"].getInt == 8
    check report.json["invariants"]["faces"].getInt == 12
    check report.text.contains("size=[2.000,3.000,4.000]")

  test "GLB import respects yup and units":
    let mesh = makeBox(12, 10, 8, 1)
    let path = tmpPath("box.glb")
    var f = open(path, fmWrite)
    let bytes = writeGlbBytesWithUnit(mesh, true, Unit.Millimeter)
    for b in bytes:
      f.write char(b)
    f.close()
    let report = inspectMesh(path, Unit.Millimeter, none(bool))
    removeFile(path)
    # GLB stores metres; inspecting at mm scales back to millimetres.
    check report.json["unit"].getStr == "mm"
    check abs(report.json["features"]["size"][0].getFloat - 12.0) < 1e-6
    check abs(report.json["invariants"]["volume"].getFloat - 960.0) < 1e-3

  test "unsupported extension":
    let path = tmpPath("mesh.txt")
    writeFile(path, "hello")
    try:
      discard inspectMesh(path, DefaultUnit, none(bool))
      check false
    except DrawingbadgerError as e:
      check e.msg.contains("unsupported import extension '.txt'")
    removeFile(path)

  test "missing file":
    try:
      discard inspectMesh(tmpPath("missing.glb"), DefaultUnit, none(bool))
      check false
    except DrawingbadgerError as e:
      check e.msg.startsWith("read ")
      check e.msg.contains("No such file or directory (os error 2)")
