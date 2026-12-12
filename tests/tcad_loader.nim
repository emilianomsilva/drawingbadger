## Input loading (STEP/OBJ/scripts) and scene export.

import std/[math, options, os, strutils, unittest]
import builderbadger/cad/[errors, loader]
import builderbadger/core/[errors, exporters, fs_roots, importers, mesh, primitives, scene, units]

const FixturesDir =
  currentSourcePath().parentDir.parentDir / "src" / "builderbadger" / "cad" / "fixtures"

let tmpDir = getTempDir() / "bb_cad_loader_test"

proc prep(): string =
  createDir(tmpDir)
  tmpDir

suite "CAD loading":
  test "loads a STEP file into a scene":
    let loaded = loadCadPath(FixturesDir / "assembly.step")
    check loaded.kind == lkScene
    check loaded.scene.partNames() == @["base", "pin"]
    check loaded.scene.unit == Unit.Millimeter

  test "loads STEP bytes case-insensitively by extension":
    let bytes = readFile(FixturesDir / "assembly.step")
    check loadCadBytes(bytes, ".STEP").kind == lkScene
    check loadCadBytes(bytes, "step").kind == lkScene
    check loadCadBytes(bytes, ".stp").kind == lkScene

  test "loads an OBJ file into a mesh":
    let dir = prep()
    writeFile(dir / "tri.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
    let loaded = loadCadPath(dir / "tri.obj")
    check loaded.kind == lkMesh
    check loaded.mesh.verts.len == 3
    check loaded.mesh.faces.len == 1
    check loaded.mesh.faces[0].tags == @["imported"]

  test "OBJ negative indices, n-gons and welding":
    let dir = prep()
    writeFile(dir / "quad.obj", """
v 0 0 0
v 1 0 0
v 1 1 0
v 0 1 0
v 0 0 0
f 1 2 3 4
f -5 -4 -3 -2
""")
    let loaded = loadCadPath(dir / "quad.obj")
    check loaded.kind == lkMesh
    # The duplicated first vertex welds to one, and both quads share it.
    check loaded.mesh.verts.len == 4
    check loaded.mesh.faces.len == 2
    check loaded.mesh.faces[0].verts == loaded.mesh.faces[1].verts

  test "invalid OBJ is rejected":
    let dir = prep()
    writeFile(dir / "empty.obj", "# no geometry\n")
    expect DrawingbadgerError:
      discard loadCadPath(dir / "empty.obj")
    writeFile(dir / "bad.obj", "v 0 0 0\nf 1 2 3\n")
    expect DrawingbadgerError:
      discard loadCadPath(dir / "bad.obj")
    writeFile(dir / "zero.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2\n")
    expect DrawingbadgerError:
      discard loadCadPath(dir / "zero.obj")

  test "GLB and STL import round-trip through the core exporters":
    let dir = prep()
    let m = makeBox(2, 3, 4, 0'u32)
    writeGlb(m, dir / "box.glb", true)
    let glb = importMeshBytes(stringToBytes(readFile(dir / "box.glb")), "glb")
    check glb.verts.len == 8
    check glb.faces.len == 12 # GLB stores triangles
    writeStlBinary(m, dir / "box.stl")
    let stl = importMeshBytes(stringToBytes(readFile(dir / "box.stl")), "stl")
    check stl.faces.len > 0
    expect DrawingbadgerError:
      discard importMeshBytes(stringToBytes(""), "3mf")

  test "script loading evaluates through the lang layer":
    let dir = prep()
    writeFile(dir / "part.drawingbadger", "units(\"mm\")\np = box(1, 2, 3)\n")
    let loaded = loadCadPath(dir / "part.drawingbadger")
    check loaded.kind == lkScene
    check loaded.scene.partNames() == @["p"]
    check loaded.scene.unit == Unit.Millimeter

  test "unsupported extension names the formats":
    expect InvalidOptionError:
      discard loadCadBytes("", "dxf")

  test "unsupported extension is normalized in the error message":
    var msg = ""
    try:
      discard loadCadBytes("", ".DXF")
    except InvalidOptionError as e:
      msg = e.msg
    check msg ==
      "unsupported input extension '.dxf' " &
      "(supported: .drawingbadger, .step, .stp, .glb, .obj, .stl)"

  test "invalid mesh bytes surface as InvalidGeometryError":
    expect InvalidGeometryError:
      discard loadCadBytes("v 0 0 0\nf 1 2 3\n", "obj")

  test "script evaluation failures surface as LangError":
    var msg = ""
    try:
      discard loadCadBytes("p = box(1, 2, 3) | nosuchop()\n", "drawingbadger")
    except LangError as e:
      msg = e.msg
    check msg.contains("unknown pipeline op 'nosuchop'")

  test "non-UTF8 STEP and script bytes carry the Rust Utf8Error text":
    var stepMsg = ""
    try:
      discard loadCadBytes("\xff", "step")
    except StepParseError as e:
      stepMsg = e.msg
    check stepMsg ==
      "non-UTF8 STEP file: invalid utf-8 sequence of 1 bytes from index 0"
    var scriptMsg = ""
    try:
      discard loadCadBytes("\xe2\x82", "drawingbadger")
    except LangError as e:
      scriptMsg = e.msg
    check scriptMsg ==
      "non-UTF8 Drawingbadger script: incomplete utf-8 byte sequence from index 0"

  test "script loading preserves groups and instance sets":
    let loaded = loadCadPathOrInline(
      "p = box(1, 1, 1) | group(\"g1/sub\")\n" &
      "_b = box(1, 1, 1)\n" &
      "inst(_b, at=[(2, 0, 0), (4, 0, 0)], name=\"bars\")\n")
    check loaded.kind == lkScene
    check loaded.scene.partGroup("p") == some("g1/sub")
    check loaded.scene.totalInstanceCount() == 2

  test "inline input: empty, STEP and script":
    expect InvalidGeometryError:
      discard loadCadPathOrInline("   ")
    let stepText = readFile(FixturesDir / "cone.step")
    let loaded = loadCadPathOrInline(stepText)
    check loaded.kind == lkScene
    let scripted = loadCadPathOrInline("p = box(1, 2, 3)")
    check scripted.kind == lkScene
    check scripted.scene.partNames() == @["p"]

  test "inline script that produces no parts is rejected":
    expect InvalidGeometryError:
      discard loadCadPathOrInline("width = 5")

  test "root checking refuses paths outside the roots":
    let dir = prep()
    let root = dir / "root"
    createDir(root)
    let outside = dir / "outside"
    createDir(outside)
    writeFile(outside / "tet.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
    let roots = @[canonicalPath(root)]
    expect DrawingbadgerError:
      discard loadCadPathWithRoots(outside / "tet.obj", roots)
    expect DrawingbadgerError:
      checkInsideRoots(roots, root / "../outside/tet.obj", "input path")
    # Through the CAD loader the refusal is a `CadIoError` (`I/O error: ...`),
    # matching Rust's `Io(PermissionDenied, msg)` mapping in `check_root`.
    expect CadIoError:
      discard loadCadPathWithRoots(outside / "tet.obj", roots)

  test "exports a single-part scene to glb, obj and stl":
    let dir = prep()
    var s = newScene()
    discard s.setPart("box", makeBox(2, 3, 4, 0'u32))
    check exportSceneToPath(s, dir / "a.glb", "iso", 512) > 0
    check exportSceneToPath(s, dir / "a.obj", "iso", 512) > 0
    check exportSceneToPath(s, dir / "a.stl", "iso", 512) > 0
    check fileExists(dir / "a.glb")
    check fileExists(dir / "a.obj")
    check fileExists(dir / "a.stl")

  test "multi-part scenes export to glb, step and stl":
    let dir = prep()
    var s = newScene()
    discard s.setPart("a", makeBox(1, 1, 1, 0'u32))
    discard s.setPart("b", makeBox(1, 1, 1, 0'u32))
    check exportSceneToPath(s, dir / "multi.glb", "iso", 512) > 0
    check exportSceneToPath(s, dir / "multi.step", "iso", 512) > 0
    check exportSceneToPath(s, dir / "multi.stl", "iso", 512) > 0
    var single = newScene()
    discard single.setPart("a", makeBox(1, 1, 1, 0'u32))
    check exportSceneToPath(single, dir / "a.step", "iso", 512) > 0
    check exportSceneToPath(single, dir / "a.png", "iso", 128) > 0
    check exportSceneToPath(single, dir / "a.svg", "iso", 512) > 0
    expect CadExportError:
      discard exportSceneToPath(single, dir / "a.dxf", "iso", 512)

  test "dotfile names have no Rust Path extension":
    let dir = prep()
    var single = newScene()
    discard single.setPart("a", makeBox(1, 1, 1, 0'u32))
    var msg = ""
    try:
      discard exportSceneToPath(single, dir / ".dxf", "iso", 512)
    except CadExportError as e:
      msg = e.msg
    check msg ==
      "unsupported export extension '.' " &
      "(supported: .glb, .step, .stp, .3mf, .stl, .obj, .svg, .png)"
    # A `.obj` dotfile is treated as a script (empty extension), not a mesh.
    writeFile(dir / ".obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
    var caughtCad = false
    try:
      discard loadCadPath(dir / ".obj")
    except CadError:
      caughtCad = true
    check caughtCad

  test "failing supported exports surface as CadSceneError":
    let dir = prep()
    expect CadSceneError:
      discard exportSceneToPath(newScene(), dir / "empty.png", "iso", 128)
    var single = newScene()
    discard single.setPart("a", makeBox(1, 1, 1, 0'u32))
    var msg = ""
    try:
      discard exportSceneToPath(single, dir / "no-such-dir" / "a.glb", "iso", 512)
    except CadSceneError as e:
      msg = e.msg
    check msg == "operation failed: No such file or directory (os error 2)"
