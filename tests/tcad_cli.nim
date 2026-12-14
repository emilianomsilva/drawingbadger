## Command-line surface: subcommands, exit codes, and text/JSON rendering.
##
## Golden text captured from the Rust reference `drawingbadger-cad` binary; the
## outputs were diff-verified byte-for-byte during the port.

import std/[json, options, os, strutils, unittest]
import builderbadger/cad/cli
import builderbadger/core/[boolean, exporters, mesh, primitives]

const FixturesDir =
  currentSourcePath().parentDir.parentDir / "src" / "builderbadger" / "cad" / "fixtures"

let tmpDir = getTempDir() / "bb_cad_cli_test"

proc runCli(args: openArray[string]): (int, string, string) =
  let argsSeq = @args
  createDir(tmpDir)
  let outPath = tmpDir / "out.txt"
  let errPath = tmpDir / "err.txt"
  cliOut = open(outPath, fmWrite)
  cliErr = open(errPath, fmWrite)
  let code = mainCad(argsSeq)
  cliOut.close()
  cliErr.close()
  cliOut = stdout
  cliErr = stderr
  (code, readFile(outPath), readFile(errPath))

proc assemblyFixture(): string = FixturesDir / "assembly.step"
proc sphereFixture(): string = FixturesDir / "sphere.step"

proc plateObj(path: string): PolyMesh =
  let a = makeBox(60, 40, 10, 0'u32)
  let b = makeCylinder(5.0, 20, 32, 1'u32)
  result = booleanOp(a, b, boDifference, some("bore"), 1'u32)
  writeObj(result, path)

suite "CAD CLI":
  test "--version":
    let (code, text, _) = runCli(["--version"])
    check code == 0
    check text == "drawingbadger-cad 0.1.0\n"

  test "no arguments prints help":
    let (code, text, _) = runCli([])
    check code == 0
    check text.contains("USAGE:")
    check text.contains("inspect-step")

  test "fit text golden":
    let (code, text, _) = runCli(["fit", "20", "H7", "g6"])
    check code == 0
    check text ==
      "ISO 286 H7/g6 (20.000 mm): Clearance\n" &
      "  Hole  H7: +0.0 .. +21.0 um (20.0000 .. 20.0210 mm)\n" &
      "  Shaft g6: -20.0 .. -7.0 um (19.9800 .. 19.9930 mm)\n" &
      "  Clearance: min +7.0 um .. max +41.0 um\n"

  test "fit JSON golden":
    let (code, text, _) = runCli(["fit", "20", "H7", "g6", "--json"])
    check code == 0
    let j = parseJson(text)
    check j["fit_designation"].getStr == "H7/g6"
    check j["fit_class"].getStr == "clearance"
    check j["hole"]["upper_um"].getFloat == 21.0
    check j["shaft"]["lower_um"].getFloat == -20.0
    check j["min_clearance_um"].getFloat == 7.0
    check j["max_clearance_um"].getFloat == 41.0

  test "invalid fit exits with the usage code":
    let (code, _, err) = runCli(["fit", "0", "H7", "g6"])
    check code == 2
    check err.contains("error: ISO 286 fit error: nominal_mm must be in 1.0..=500.0 mm")

  test "hardware text golden":
    let (code, text, _) = runCli(["hardware", "M4"])
    check code == 0
    check text ==
      "M4 (pitch 0.70 mm): tap=3.30 mm, clearance(close/norm/loose)=4.3/4.5/4.8 mm, " &
      "SHCS cbore=O7.6x4.3 mm, hex nut AF=7.0x3.2 mm\n"

  test "hardware JSON golden":
    let (code, text, _) = runCli(["hardware", "M4", "--json"])
    check code == 0
    let j = parseJson(text)
    check j["size"].getStr == "M4"
    check j["tap_drill_mm"].getFloat == 3.3
    check j["hex_nut_thickness_mm"].getFloat == 3.2

  test "unknown hardware exits with the usage code":
    let (code, _, err) = runCli(["hardware", "M7"])
    check code == 2
    check err.contains("unknown metric fastener 'M7'")

  test "inspect-step text golden":
    let (code, text, _) = runCli(["inspect-step", assemblyFixture()])
    check code == 0
    check text ==
      "STEP AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }  unit=mm  entities=281  " &
      "solids=2  assembly_links=2  colors=2\n" &
      "  - base (faces=7 color=(0.55,0.65,0.78)): Cylinder=1, Plane=6\n" &
      "  - pin (faces=3 color=(0.85,0.72,0.30)): Cylinder=1, Plane=2\n"

  test "inspect-step on a missing file exits with the runtime code":
    let (code, _, err) = runCli(["inspect-step", "/no/such/file.step"])
    check code == 1
    check err.contains("error: read '/no/such/file.step'")

  test "import-step text golden":
    let (code, text, _) = runCli(["import-step", assemblyFixture()])
    check code == 0
    check text ==
      "Imported 2 part(s) from '" & assemblyFixture() &
      "' (unit=mm): base, pin\n"

  test "import-step exports a single-part scene":
    createDir(tmpDir)
    let outPath = tmpDir / "sphere.glb"
    removeFile(outPath)
    let (code, text, _) =
      runCli(["import-step", sphereFixture(), "--out", outPath, "--json"])
    check code == 0
    check fileExists(outPath)
    let j = parseJson(text)
    check j["exported"]["out"].getStr == outPath
    check j["exported"]["bytes"].getInt > 0
    check j["parts"][0].getStr == "sculta_solid"

  test "cnc-check text golden":
    createDir(tmpDir)
    let obj = tmpDir / "plate.obj"
    discard plateObj(obj)
    let (code, text, _) = runCli(["cnc-check", obj])
    check code == 0
    check text ==
      "CNC DFM [part | 3-axis VMC / Alu6061]  overall=Pass  setups=1  " &
      "size=[60.0 x 40.0 x 10.0 mm]\n" &
      "  [PASS] watertight_solid: closed manifold solid (V=72, F=144)\n" &
      "  [PASS] bore_depth_ratio: 1 bore(s), max L/D=1.00 (Ø10.00mm × 10.00mm deep (L/D=1.0))\n" &
      "  [PASS] internal_corner_radius: no tight or sharp internal pocket corners detected\n" &
      "  [PASS] thin_wall_chatter: wall_p01=10.00mm (med=10.00mm) >= Alu6061 floor 0.80mm\n" &
      "  [PASS] standard_drill_size: all 1 bore(s) match standard metric drill/ream sizes\n" &
      "  [PASS] setup_accessibility: 1 estimated setup(s) on 3-axis VMC (1 bore axis/axes)\n"

  test "cnc-check exits with the DFM code on failure":
    createDir(tmpDir)
    let a = makeBox(30, 30, 40, 0'u32)
    let b = makeCylinder(1.5, 50, 32, 1'u32)
    let deep = booleanOp(a, b, boDifference, some("bore"), 1'u32)
    let obj = tmpDir / "deep.obj"
    writeObj(deep, obj)
    let (code, _, _) = runCli(["cnc-check", obj])
    check code == 3

  test "probe text golden":
    let (code, text, _) =
      runCli(["probe", assemblyFixture(), "--point", "19.9,0,0"])
    check code == 0
    check text ==
      "part=base face=86 dist=0.1000 pt=(20.000,0.000,0.000) surface=Plane n=(1.00,0.00,0.00)\n"

  test "probe requires --point":
    let (code, _, err) = runCli(["probe", assemblyFixture()])
    check code == 2
    check err.contains("missing --point <x,y,z>")

  test "probe rejects a malformed --point with the full input named":
    let (code, _, err) =
      runCli(["probe", assemblyFixture(), "--point", "a,b,c"])
    check code == 2
    check err.contains("error: invalid --point 'a,b,c' (use x,y,z)")
    let (code2, _, err2) =
      runCli(["probe", assemblyFixture(), "--point", "1,2"])
    check code2 == 2
    check err2.contains("--point requires 3 comma-separated floats")

  test "numeric CLI arguments reject underscores like Rust":
    let (sizeCode, _, sizeErr) =
      runCli(["import-step", sphereFixture(), "--size", "5_12"])
    check sizeCode == 2
    check sizeErr.contains("invalid --size '5_12'")
    let (fitCode, _, fitErr) = runCli(["fit", "2_0", "H7", "g6"])
    check fitCode == 2
    check fitErr.contains("invalid nominal diameter '2_0'")
    createDir(tmpDir)
    let scriptPath = tmpDir / "setbad.dbadger"
    writeFile(scriptPath, "width = 50.0\npart = box(width, 10, 2)\n")
    let (setCode, _, setErr) =
      runCli(["params", scriptPath, "--set", "width=abc"])
    check setCode == 2
    check setErr.contains("error: invalid number 'abc' for 'width'\n")

  test "huge --size saturates like the main CLI parser":
    # Above i64::MAX the value saturates instead of erroring; the
    # renderer clamps its output size to 128..2048 either way.
    let (code, _, err) =
      runCli(["import-step", sphereFixture(), "--size", "18446744073709551615"])
    check code == 0
    check not err.contains("invalid --size")

  test "params schema text golden":
    createDir(tmpDir)
    let scriptPath = tmpDir / "flange.dbadger"
    writeFile(scriptPath, """
units("mm")
width = 50.0    # [20..120, step=1] mm: Outer flange width
bore_r = 6.0    # [2..20, step=0.5] mm: Center bore radius
thick = 8.0     # [4..25] mm: Plate thickness
holes = 4       # [2..12, step=1] Mounting bolt count
plain = 3.5
negative = -2
_zero = 99.0
def helper(x) = x * 2
x = helper(2)
flange = box(width, 30, thick) | cut(cyl(bore_r, thick * 2, segs=32))
""")
    let (code, text, _) = runCli(["params", scriptPath])
    check code == 0
    check text ==
      "  width            = 50       [20.0..120.0] mm\n" &
      "  bore_r           = 6        [2.0..20.0] mm\n" &
      "  thick            = 8        [4.0..25.0] mm\n" &
      "  holes            = 4        [2.0..12.0] \n" &
      "  plain            = 3.5      [0.9..10.5] \n" &
      "  negative         = -2       [-6.0..6.0] \n"

  test "params JSON schema golden":
    createDir(tmpDir)
    let scriptPath = tmpDir / "simple.dbadger"
    writeFile(scriptPath, "width = 50.0 # [20..120, step=1] mm: Outer width\n")
    let (code, text, _) = runCli(["params", scriptPath, "--json"])
    check code == 0
    let j = parseJson(text)
    check j["params"].len == 1
    check j["params"][0]["name"].getStr == "width"
    check j["params"][0]["min"].getFloat == 20.0
    check j["params"][0]["unit"].getStr == "mm"
    check j["params"][0]["description"].getStr == "Outer width"

  test "params out-of-bounds override is a usage error":
    createDir(tmpDir)
    let scriptPath = tmpDir / "simple.dbadger"
    writeFile(scriptPath, "width = 50.0 # [20..120, step=1] mm: Outer width\n")
    let (code, _, err) =
      runCli(["params", scriptPath, "--set", "width=250"])
    check code == 2
    check err.contains("parameter 'width' value 250 exceeds max 120")

  test "params with overrides evaluates and exports":
    createDir(tmpDir)
    let scriptPath = tmpDir / "eval.dbadger"
    writeFile(scriptPath, "width = 50.0 # [20..120, step=1] mm: Width\npart = box(width, 10, 2)\n")
    let outPath = tmpDir / "eval.glb"
    removeFile(outPath)
    let (code, text, _) = runCli([
      "params", scriptPath, "--set", "width=80", "--out", outPath, "--json"])
    check code == 0
    check fileExists(outPath)
    let j = parseJson(text)
    check j["schema"]["params"][0]["value"].getFloat == 80.0
    check j["schema"]["params"][0]["drifted"].getBool
    check j["deltas"][0]["name"].getStr == "width"
    check j["parts"][0].getStr == "part"
    check j["exported"]["bytes"].getInt > 0

  test "params --no-bounds accepts an out-of-range override":
    createDir(tmpDir)
    let scriptPath = tmpDir / "eval.dbadger"
    writeFile(scriptPath, "width = 50.0 # [20..120, step=1] mm: Width\npart = box(width, 10, 2)\n")
    let (code, _, _) = runCli([
      "params", scriptPath, "--set", "width=250", "--no-bounds"])
    check code == 0

  test "cnc-check on a evaluated .dbadger script":
    createDir(tmpDir)
    let scriptPath = tmpDir / "plate.dbadger"
    writeFile(scriptPath, "units(\"mm\")\nplate = box(60, 40, 10) | cut(cyl(5.0, 20, segs=32))\n")
    let (code, text, _) = runCli(["cnc-check", scriptPath])
    check code == 0
    check text.contains("CNC DFM [plate | 3-axis VMC / Alu6061]")

  test "cnc-check on an imported STEP scene":
    let (code, text, _) = runCli(["cnc-check", sphereFixture()])
    check code == 0
    check text.contains("CNC DFM [sculta_solid | 3-axis VMC / Alu6061]")

  test "unknown subcommand is a usage error":
    let (code, _, err) = runCli(["nope"])
    check code == 2
    check err.contains("unknown subcommand 'nope'")

  test "--mcp rejects mistyped root flags":
    let (code, _, err) = runCli(["--mcp", "--roots", tmpDir])
    check code == 2
    check err.contains("--mcp only accepts --root DIR (got '--roots')")
