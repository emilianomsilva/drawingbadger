## CLI argument parsing: flags, defaults, and exact usage-error messages.

import std/[options, unittest]

import builderbadger/cli/argv
import builderbadger/lang/specs
import builderbadger/core/[errors, invariants, mesh, units]

proc parseErrorMsg(args: seq[string], command: Command = cmdEval): string =
  try:
    discard parseCommon(args, command)
  except CliError as e:
    return e.msg
  except DrawingbadgerError as e:
    return e.msg
  ""

suite "classifyCommand":
  test "help forms":
    check classifyCommand(@[]) == cmdHelp
    check classifyCommand(@["-h"]) == cmdHelp
    check classifyCommand(@["--help"]) == cmdHelp
    check classifyCommand(@["help"]) == cmdHelp

  test "version forms":
    check classifyCommand(@["version"]) == cmdVersion
    check classifyCommand(@["--version"]) == cmdVersion
    check classifyCommand(@["-V"]) == cmdVersion

  test "subcommands":
    check classifyCommand(@["eval"]) == cmdEval
    check classifyCommand(@["lint"]) == cmdLint
    check classifyCommand(@["render"]) == cmdRender
    check classifyCommand(@["draw"]) == cmdDraw
    check classifyCommand(@["inspect"]) == cmdInspect
    check classifyCommand(@["spec"]) == cmdSpec

  test "unknown subcommand":
    try:
      discard classifyCommand(@["bogus"])
      check false
    except CliError as e:
      check e.msg == "unknown subcommand 'bogus'. Run `drawingbadger --help`."

suite "parseCommon":
  test "eval defaults":
    let o = parseCommon(@["eval"], cmdEval)
    check o.dialect == dkPipe
    check o.unit.isNone
    check o.strict
    check o.allowFsImport
    check not o.critique
    check o.lintProfile == lpGeneral
    check o.renderSize == 512
    check o.renderView == "quad"
    check o.pivot.kind == pkOrigin
    check o.smoothDeg.isNone
    check o.inFile.isNone

  test "lint implies critique":
    check parseCommon(@["lint"], cmdLint).critique

  test "every flag":
    let o = parseCommon(
      @[
        "eval", "--unit", "mm", "--json", "--scene", "--no-strict", "--no-fs",
        "--allow-import-dir", "/tmp/root", "--critique", "--profile", "print",
        "--raw-box", "--contact-tolerance", "0.5", "--report-disjoint",
        "--pivot", "base", "--smooth", "35", "--out", "a.glb", "--render",
        "p.png", "--draw", "d.svg", "--size", "256", "--view", "iso",
        "x.dbadger",
      ],
      cmdEval,
    )
    check o.unit == some(Unit.Millimeter)
    check o.asJson
    check o.exportScene
    check not o.strict
    check not o.allowFsImport
    check o.fsImportRoot == some("/tmp/root")
    check o.critique
    check o.lintProfile == lpPrint
    check o.includeRawBox
    check o.contactTolerance == some(0.5)
    check o.reportDisjoint
    check o.pivot.kind == pkBase
    check o.smoothDeg == some(35.0)
    check o.outPath == some("a.glb")
    check o.renderPath == some("p.png")
    check o.drawPath == some("d.svg")
    check o.renderSize == 256
    check o.renderView == "iso"
    check o.inFile == some("x.dbadger")

  test "assembly fix flags":
    let o = parseCommon(
      @["lint", "--fix-collisions", "--seat-gaps", "--fuse-touching",
        "--pinned", "a,b", "--pinned", "c", "--solve-clearance", "0.25"],
      cmdLint,
    )
    check o.fixCollisions
    check o.seatGaps
    check o.fuseTouching
    check o.pinned == @["a", "b", "c"]
    check o.solveClearance == 0.25
    let plain = parseCommon(@["eval"], cmdEval)
    check not plain.fixCollisions
    check not plain.fuseTouching
    check plain.pinned.len == 0
    check plain.solveClearance == 0.0
    check parseCommon(
      @["eval", "--solve-clearance", "0.0"], cmdEval).solveClearance == 0.0
    check parseErrorMsg(@["eval", "--pinned"]) ==
      "--pinned requires a comma-separated part list"
    check parseErrorMsg(@["eval", "--solve-clearance"]) ==
      "--solve-clearance requires a length in model units"
    check parseErrorMsg(@["eval", "--solve-clearance", "-1"]) ==
      "--solve-clearance must be a non-negative finite length (got '-1')"

  test "out routes by command":
    check parseCommon(@["render", "--out", "p.png"], cmdRender).renderPath == some("p.png")
    check parseCommon(@["draw", "--out", "d.svg"], cmdDraw).drawPath == some("d.svg")
    check parseCommon(@["eval", "--out", "m.glb"], cmdEval).outPath == some("m.glb")

  test "smooth clamps at 180":
    check parseCommon(@["eval", "--smooth", "200"], cmdEval).smoothDeg == some(180.0)

  test "dialect aliases":
    check parseCommon(@["eval", "--dialect", "DRAWINGBADGER-PIPE"], cmdEval).dialect == dkPipe
    check parseCommon(@["eval", "--dialect", "b"], cmdEval).dialect == dkCompact

  test "missing values":
    check parseErrorMsg(@["eval", "--unit"]) == "--unit requires value (m|cm|mm|um|in|ft)"
    check parseErrorMsg(@["eval", "--dialect"]) == "--dialect requires value (pipe|compact)"
    check parseErrorMsg(@["eval", "--out"]) == "--out requires path"
    check parseErrorMsg(@["eval", "--render"]) == "--render requires PNG path"
    check parseErrorMsg(@["eval", "--draw"]) == "--draw requires SVG path"
    check parseErrorMsg(@["eval", "--size"]) == "--size requires pixel integer"
    check parseErrorMsg(@["eval", "--view"]) ==
      "--view requires value (quad|front|back|right|left|top|iso)"
    check parseErrorMsg(@["eval", "--allow-import-dir"]) ==
      "--allow-import-dir requires a directory path"
    check parseErrorMsg(@["eval", "--profile"]) ==
      "--profile requires value (general|mechanical|print)"
    check parseErrorMsg(@["eval", "--contact-tolerance"]) ==
      "--contact-tolerance requires a length in model units"
    check parseErrorMsg(@["eval", "--pivot"]) == "--pivot requires value (origin|center|base)"
    check parseErrorMsg(@["eval", "--smooth"]) ==
      "--smooth requires an angle in degrees (e.g. 35; 0 = flat)"

  test "invalid values":
    check parseErrorMsg(@["eval", "--size", "0"]) ==
      "invalid --size '0': expected positive integer"
    check parseErrorMsg(@["eval", "--size", "-1"]) ==
      "invalid --size '-1': expected positive integer"
    check parseErrorMsg(@["eval", "--size", "abc"]) ==
      "invalid --size 'abc': expected positive integer"
    check parseErrorMsg(@["eval", "--contact-tolerance", "0"]) ==
      "--contact-tolerance must be a positive finite length (got '0')"
    check parseErrorMsg(@["eval", "--contact-tolerance", "nan"]) ==
      "--contact-tolerance must be a positive finite length (got 'nan')"
    check parseErrorMsg(@["eval", "--smooth", "-5"]) ==
      "--smooth requires an angle in degrees (e.g. 35; 0 = flat)"
    check parseErrorMsg(@["eval", "--pivot", "sideways"]) ==
      "unknown pivot 'sideways' (expected origin, center, base, or a point (x,y,z))"
    check parseErrorMsg(@["eval", "--unit", "parsec"]) ==
      "unknown unit 'parsec' (valid: m, cm, mm, um, in, ft)"
    check parseErrorMsg(@["eval", "--profile", "bogus"]) ==
      "unknown lint profile 'bogus' (valid: general, mechanical, print)"

  test "unknown flags and extra inputs":
    check parseErrorMsg(@["eval", "--bogus"]) ==
      "unknown flag '--bogus'. Run `drawingbadger --help`."
    check parseErrorMsg(@["eval", "a.dbadger", "b.dbadger"]) ==
      "unexpected extra input file 'b.dbadger' (only one script file is accepted)"
    check parseErrorMsg(@["eval", "--camera", "c.json"]) ==
      "unknown flag '--camera'. Run `drawingbadger --help`."

  test "render and draw requirements":
    check parseErrorMsg(@["render"], cmdRender) ==
      "`drawingbadger render` requires `--out preview.png`"
    check parseErrorMsg(@["draw"], cmdDraw) ==
      "`drawingbadger draw` requires `--out blueprint.svg`"
    check parseErrorMsg(@["render", "--camera", "c.json", "--size", "8", "--out", "x.png"], cmdRender) ==
      "--camera supplies both view and image dimensions"

  test "render/draw extension checks":
    check parseErrorMsg(@["eval", "--render", "shot.jpg"]) ==
      "--render expects a .png path (got 'shot.jpg')"
    check parseErrorMsg(@["eval", "--draw", "sheet.png"]) ==
      "--draw expects a .svg path (got 'sheet.png')"
    check parseErrorMsg(@["render", "--out", "r.jpg"], cmdRender) ==
      "--out expects a .png path (got 'r.jpg')"
    check parseErrorMsg(@["draw", "--out", "d.png"], cmdDraw) ==
      "--out expects a .svg path (got 'd.png')"
    # matching extension is case-insensitive
    discard parseCommon(@["eval", "--render", "ok.PNG", "--draw", "ok.Svg"], cmdEval)

suite "parseInspect":
  test "defaults and values":
    let o = parseInspect(@["inspect", "part.glb"])
    check o.unit == Unit.Meter
    check not o.asJson
    check o.yup.isNone
    check o.meshFile == some("part.glb")
    let y = parseInspect(@["inspect", "--unit", "mm", "--json", "--yup", "a.obj"])
    check y.unit == Unit.Millimeter
    check y.asJson
    check y.yup == some(true)
    check parseInspect(@["inspect", "--no-yup", "a.stl"]).yup == some(false)

  test "errors":
    try:
      discard parseInspect(@["inspect"])
      check false
    except CliError as e:
      check e.msg == "`drawingbadger inspect` requires a mesh file (.glb, .obj, or .stl)"
    try:
      discard parseInspect(@["inspect", "--bogus"])
      check false
    except CliError as e:
      check e.msg == "unknown flag '--bogus' for `drawingbadger inspect`. Run `drawingbadger --help`."
    try:
      discard parseInspect(@["inspect", "-"])
      check false
    except CliError as e:
      check e.msg == "unknown flag '-' for `drawingbadger inspect`. Run `drawingbadger --help`."
    try:
      discard parseInspect(@["inspect", "a.glb", "b.glb"])
      check false
    except CliError as e:
      check e.msg == "unexpected extra argument 'b.glb' for `drawingbadger inspect`"

suite "parseSpec":
  test "defaults and values":
    let o = parseSpec(@["spec"])
    check o.dialect == dkPipe
    check not o.gbnf
    check o.topic.isNone
    check parseSpec(@["spec", "--gbnf"]).gbnf
    check parseSpec(@["spec", "--dialect", "compact"]).dialect == dkCompact
    check parseSpec(@["spec", "deform"]).topic == some("deform")
    check parseSpec(@["spec", "--topic", "uv"]).topic == some("uv")

  test "errors":
    try:
      discard parseSpec(@["spec", "--topic"])
      check false
    except CliError as e:
      check e.msg == "--topic requires value (deform|curves|uv|remesh|scene|bim|assembly)"
    try:
      discard parseSpec(@["spec", "--bogus"])
      check false
    except CliError as e:
      check e.msg == "unknown flag '--bogus' for `drawingbadger spec`. Run `drawingbadger --help`."
    try:
      discard parseSpec(@["spec", "uv", "extra"])
      check false
    except CliError as e:
      check e.msg == "unexpected argument 'extra' for `drawingbadger spec`. Run `drawingbadger --help`."
