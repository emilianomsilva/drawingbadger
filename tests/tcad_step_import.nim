## STEP AP203/AP214/AP242 inspection and analytic import.
##
## Fixtures under `src/builderbadger/cad/fixtures/` were exported by the Rust
## reference `drawingbadger` CLI; expected summary values were captured from the Rust
## reference `drawingbadger-cad inspect-step --json`.

import std/[math, options, os, strutils, tables, unittest]
import builderbadger/cad/[errors, loader, rustfmt, script, step_import]
import builderbadger/core/[invariants, mesh, scene, units, vecmath]

const FixturesDir =
  currentSourcePath().parentDir.parentDir / "src" / "builderbadger" / "cad" / "fixtures"

proc fixture(name: string): string =
  readFile(FixturesDir / name)

suite "STEP inspection":
  test "assembly summary matches the reference":
    let s = inspectStepBytes(fixture("assembly.step"))
    check s.schema == "AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }"
    check s.unit == "mm"
    check s.entityCount == 281
    check s.products == @["sculta_scene", "base", "pin"]
    check s.assembly.len == 2
    check s.assembly[0].parent == "sculta_scene"
    check s.assembly[0].child == "base"
    check s.assembly[0].instanceName == "base"
    check s.assembly[1].child == "pin"
    check s.colors.len == 2
    check s.colors[0].name == "steel"
    check abs(s.colors[0].rgb[0] - 0.55) < 1e-12
    check s.solids.len == 2
    check s.solids[0].name == "base"
    check s.solids[0].faceCount == 7
    check s.solids[0].surfaces["Cylinder"] == 1
    check s.solids[0].surfaces["Plane"] == 6
    check s.solids[0].curves["Circle"] == 2
    check s.solids[0].curves["Line"] == 12
    check s.solids[0].color.get.name == "steel"
    check s.solids[1].name == "pin"
    check s.solids[1].faceCount == 3
    check s.solids[1].surfaces["Cylinder"] == 1
    check s.solids[1].surfaces["Plane"] == 2
    check s.solids[1].curves["Circle"] == 2
    check s.totalSurfaces["Cylinder"] == 2
    check s.totalSurfaces["Plane"] == 8
    check s.totalCurves["Circle"] == 4
    check s.totalCurves["Line"] == 12

  test "each analytic surface kind is counted":
    let cone = inspectStepBytes(fixture("cone.step"))
    check cone.solids[0].surfaces == {"Cone": 1, "Plane": 2}.toTable
    let sphere = inspectStepBytes(fixture("sphere.step"))
    check sphere.solids[0].surfaces == {"Sphere": 2}.toTable
    let torus = inspectStepBytes(fixture("torus.step"))
    check torus.solids[0].surfaces == {"Torus": 4}.toTable
    check torus.solids[0].curves == {"Circle": 8}.toTable

  test "inch units are detected":
    let s = inspectStepBytes(fixture("inch.step"))
    check s.unit == "in"
    check s.solids.len == 1
    check s.solids[0].surfaces == {"Plane": 6}.toTable

  test "comments and complex entities are parsed":
    let src = """
ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242'));
ENDSEC;
DATA;
/* a block comment with ; and #99 inside */
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=PRODUCT('part''s name','x','',());
#3=PRODUCT_DEFINITION_FORMATION('','',#2);
#4=PRODUCT_DEFINITION('design','',#3,#5);
#5=PRODUCT_DEFINITION_CONTEXT('part definition',#6,'design');
ENDSEC;
END-ISO-10303-21;
"""
    let s = inspectStepBytes(src)
    check s.schema == "AP242"
    check s.unit == "mm"
    check s.products == @["part's name"]

  test "missing header or DATA section is rejected":
    expect StepParseError:
      discard inspectStepBytes("not a step file")
    expect StepParseError:
      discard inspectStepBytes("ISO-10303-21;\nENDSEC;\n")

  test "empty DATA section is rejected":
    expect StepParseError:
      discard inspectStepBytes("ISO-10303-21;\nDATA;\nENDSEC;\n")

  test "invalid UTF-8 is rejected":
    expect StepParseError:
      discard inspectStepBytes("ISO-10303-21;\nDATA;\n#1=\xff;\nENDSEC;\n")

  test "invalid UTF-8 error carries the Rust Utf8Error text":
    let src = "ISO-10303-21;\nDATA;\n#1=\xff;\nENDSEC;\n"
    var msg = ""
    try:
      discard inspectStepBytes(src)
    except StepParseError as e:
      msg = e.msg
    check msg == "STEP input is not valid UTF-8: " &
      "invalid utf-8 sequence of 1 bytes from index " & $src.find('\xff')

  test "entity ids with a space after '#' are skipped":
    let src = """
ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242'));
ENDSEC;
DATA;
#1=PRODUCT('a','x','',());
# 2=PRODUCT('spaced','x','',());
#3=PRODUCT('b','x','',());
ENDSEC;
END-ISO-10303-21;
"""
    let s = inspectStepBytes(src)
    check s.products == @["a", "b"]
    check s.entityCount == 2

  test "Rust usize parsing spans the full u64 range":
    check parseRustUsize("9223372036854775807") == some(9223372036854775807'u64)
    check parseRustUsize("9223372036854775808") == some(9223372036854775808'u64)
    check parseRustUsize("18446744073709551615") == some(high(uint64))
    check parseRustUsize("18446744073709551616").isNone
    check parseRustUsize("+42") == some(42'u64)
    check parseRustUsize("1_000").isNone
    check parseRustUsize(" 42").isNone
    check parseRustUsize("42 ").isNone
    check parseRustUsize("").isNone
    check parseRustUsize("+").isNone
    check parseRustUsize("-1").isNone

  test "entity ids above i64max are stored and listed":
    let src = """
ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242'));
ENDSEC;
DATA;
#1=PRODUCT('a','x','',());
#9223372036854775808=PRODUCT('big','x','',());
ENDSEC;
END-ISO-10303-21;
"""
    let s = inspectStepBytes(src)
    check s.products == @["a", "big"]
    check s.entityCount == 2

  test "foot conversion-based units are detected":
    let src = """
ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242'));
ENDSEC;
DATA;
#1=(CONVERSION_BASED_UNIT('FOOT','FOOT',#2));
#2=LENGTH_MEASURE(1.0);
#3=PRODUCT('p','p','',());
ENDSEC;
END-ISO-10303-21;
"""
    let s = inspectStepBytes(src)
    check s.unit == "ft"

suite "STEP import":
  test "assembly imports both named parts with analytic surfaces":
    let imported = importStepBytes(fixture("assembly.step"))
    check imported.summary.solids.len == 2
    check imported.scene.partNames() == @["base", "pin"]
    check imported.scene.unit == Unit.Millimeter
    for name in imported.scene.partNames():
      let m = imported.scene.getPart(name)[]
      check m.faces.len >= 6
      check m.surfaces.len > 0
    let base = imported.scene.getPart("base")[]
    let bb = base.aabb()
    check abs(bb.min.x + 20.0) < 1e-6
    check abs(bb.max.y - 15.0) < 1e-6
    check abs(bb.max.z - 5.0) < 1e-6
    check base.materials.len == 1
    check base.materials[0].name == "steel"
    let pin = imported.scene.getPart("pin")[]
    check pin.materials[0].name == "brass"
    check abs(pin.aabb().max.z - 13.0) < 1e-6

  test "imported plane solid is watertight":
    let imported = importStepBytes(fixture("inch.step"))
    check imported.scene.unit == Unit.Inch
    let m = imported.scene.getPart("sculta_solid")[]
    check m.verts.len == 8
    check m.faces.len == 12
    let inv = compute(m)
    check inv.watertight

  test "cone, sphere and torus faces are tessellated":
    let cone = importStepBytes(fixture("cone.step"))
    let cm = cone.scene.getPart("sculta_solid")[]
    check cm.faces.len == 68
    check cm.surfaces.len == 3
    let sphere = importStepBytes(fixture("sphere.step"))
    let sm = sphere.scene.getPart("sculta_solid")[]
    check sm.verts.len == 362
    check sm.faces.len == 384
    let torus = importStepBytes(fixture("torus.step"))
    let tm = torus.scene.getPart("sculta_solid")[]
    check tm.verts.len == 384
    check tm.faces.len == 768

  test "NURBS surface fallback imports when no solids exist":
    let src = """
ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(0.,1.,0.));
#3=CARTESIAN_POINT('',(1.,0.,0.));
#4=CARTESIAN_POINT('',(1.,1.,2.));
#5=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#2),(#3,#4)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);
ENDSEC;
END-ISO-10303-21;
"""
    let imported = importStepBytes(src)
    check imported.scene.partNames() == @["nurbs_5"]
    let m = imported.scene.getPart("nurbs_5")[]
    check m.verts.len == 625
    check m.faces.len == 576
    check m.faces[0].tags == @["nurbs"]

  test "file with no importable geometry is rejected":
    let src = """
ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242'));
ENDSEC;
DATA;
#1=PRODUCT('p','p','',());
ENDSEC;
END-ISO-10303-21;
"""
    expect StepParseError:
      discard importStepBytes(src)

  test "NURBS fallback names parts with full-range entity ids":
    let src = """
ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(0.,1.,0.));
#3=CARTESIAN_POINT('',(1.,0.,0.));
#4=CARTESIAN_POINT('',(1.,1.,2.));
#9223372036854775808=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#2),(#3,#4)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);
ENDSEC;
END-ISO-10303-21;
"""
    let imported = importStepBytes(src)
    check imported.scene.partNames() == @["nurbs_9223372036854775808"]

  test "underscore coordinates are not valid STEP numbers":
    # Rust's `f64` parser rejects `1_0.0`; the point drops out of the
    # control net, the NURBS surface no longer parses, and import fails.
    let src = """
ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(1_0.,0.,0.));
#2=CARTESIAN_POINT('',(0.,1.,0.));
#3=CARTESIAN_POINT('',(1.,0.,0.));
#4=CARTESIAN_POINT('',(1.,1.,2.));
#5=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#2),(#3,#4)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);
ENDSEC;
END-ISO-10303-21;
"""
    expect StepParseError:
      discard importStepBytes(src)

  test "duplicate solid names get an id suffix":
    var text = fixture("inch.step")
    var solidLine = ""
    for line in text.splitLines():
      if line.contains("MANIFOLD_SOLID_BREP("):
        solidLine = line
        break
    check solidLine.len > 0
    let eq = solidLine.find('=')
    let id = parseInt(solidLine[1 ..< eq])
    let dupId = id + 10000
    let dupLine = "#" & $dupId & solidLine[eq .. ^1]
    let dataStart = text.find("DATA;")
    check dataStart > 0
    let endsec = text.find("ENDSEC;", dataStart)
    text = text[0 ..< endsec] & dupLine & "\n" & text[endsec .. ^1]
    let imported = importStepBytes(text)
    check imported.scene.partNames() == @["sculta_solid", "sculta_solid_" & $dupId]

  test "analytic STEP export/import roundtrip preserves colors and assembly (cad_pipeline)":
    let scriptText = """
units("mm")
base = box(40, 30, 10)
  | cut(cyl(5, 20, segs=32))
  | mat("steel", color=(0.55, 0.65, 0.78))
pin = cyl(4.5, 18, segs=32)
  | move(0, 0, 4)
  | mat("brass", color=(0.85, 0.72, 0.30))
"""
    let built = evalDrawingbadgerScene(scriptText)
    check built.partNames() == @["base", "pin"]
    let stepBytes = bytesToString(built.exportSceneBytes("step"))
    let summary = inspectStepBytes(stepBytes)
    check summary.unit == "mm"
    check summary.solids.len == 2
    check summary.assembly.len > 0
    check summary.totalSurfaces.getOrDefault("Plane", 0) >= 6
    check summary.totalSurfaces.getOrDefault("Cylinder", 0) >= 2
    check summary.colors.len >= 2

    let imported = importStepBytes(stepBytes)
    check imported.scene.partNames().len == 2
    for name in imported.scene.partNames():
      let m = imported.scene.getPart(name)[]
      check m.faces.len >= 6
      check m.surfaces.len > 0
