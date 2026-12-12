## Heatmap palette, PNG rendering, and error guards.
##
## Ported from `drawingbadger-print/src/heatmap.rs` tests.

import std/[options, sequtils, unittest]

import builderbadger/core/[mesh, primitives, selector, vecmath]
import builderbadger/print/[dfm, errors, heatmap, profiles, units]

proc parsePngIhdr(png: seq[byte]): (int, int, int, int) =
  doAssert png.len >= 33
  doAssert png[0] == byte(0x89) and png[1] == byte('P')
  let w = (int(png[16]) shl 24) or (int(png[17]) shl 16) or
    (int(png[18]) shl 8) or int(png[19])
  let h = (int(png[20]) shl 24) or (int(png[21]) shl 16) or
    (int(png[22]) shl 8) or int(png[23])
  (w, h, int(png[24]), int(png[25]))

suite "heatmap":
  test "5-slot palette materials":
    var b = makeBox(20.0, 20.0, 20.0, 1)
    b.assignMaterial(material("user_custom",
      [0.1'f32, 0.2'f32, 0.3'f32, 1.0'f32], 0.9'f32, 0.1'f32),
      none(string))
    let sevs: seq[FaceSeverity] = @[
      fsOk, fsBedContact, fsBridge, fsWarning, fsCritical, fsOk]
    let diag = buildHeatmapMesh(b, sevs)
    check diag.materials.len == 5
    check diag.materials[0].name == "dfm_ok"
    check diag.materials[1].name == "dfm_bed_contact"
    check diag.materials[2].name == "dfm_bridge"
    check diag.materials[3].name == "dfm_warning"
    check diag.materials[4].name == "dfm_critical"
    for i, sev in sevs:
      check diag.faces[i].matId == uint16(sev.ord)
    let okC = diag.materials[0].color
    check okC[1] > okC[0] and okC[1] > okC[2]
    let critC = diag.materials[4].color
    check critC[0] > 0.8 and critC[1] < 0.25 and critC[2] < 0.25

  test "render heatmap PNG valid":
    var boxMesh = makeBox(30.0, 30.0, 30.0, 1)
    boxMesh.translate(vec3(0.0, 0.0, 15.0))
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    let report = auditMesh(boxMesh, printer, mat, defaultDfmOptions())
    let png = renderReportHeatmapPng(boxMesh, report, 256)
    let (w, h, bitDepth, colorType) = parsePngIhdr(png)
    check (w, h) == (256, 256)
    check bitDepth == 8
    check colorType == 2
    check png.len > 500
    let allOk = newSeqWith(boxMesh.faces.len, fsOk)
    let allCrit = newSeqWith(boxMesh.faces.len, fsCritical)
    let pngOk = renderHeatmapPng(boxMesh, allOk, 128)
    let pngCrit = renderHeatmapPng(boxMesh, allCrit, 128)
    check pngOk != pngCrit

  test "render error guards":
    expect InvalidMeshError:
      discard renderHeatmapPng(newPolyMesh(), @[], 256)
    let boxMesh = makeBox(10.0, 10.0, 10.0, 1)
    let sevs = newSeqWith(boxMesh.faces.len, fsOk)
    expect RenderError:
      discard renderHeatmapPng(boxMesh, sevs, 0)
    expect RenderError:
      discard renderHeatmapPng(boxMesh, @[fsOk], 256)
    var nanMesh = boxMesh
    nanMesh.verts[0].x = NaN
    expect InvalidMeshError:
      discard renderHeatmapPng(nanMesh, sevs, 256)
    var oobMesh = boxMesh
    discard oobMesh.addFace(@[0, 1, 999], 2, none(string))
    let sevsOob = newSeqWith(oobMesh.faces.len, fsOk)
    expect InvalidMeshError:
      discard renderHeatmapPng(oobMesh, sevsOob, 256)

  test "scene heatmap":
    var a = makeBox(20.0, 20.0, 20.0, 1)
    a.translate(vec3(-20.0, 0.0, 10.0))
    var b = makeBox(20.0, 20.0, 20.0, 2)
    b.translate(vec3(20.0, 0.0, 10.0))
    let parts = @[
      PrintPart(name: "zeta", mesh: b, group: none(string)),
      PrintPart(name: "alpha", mesh: a, group: none(string)),
    ]
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    let report = auditScene(parts, printer, mat, defaultDfmOptions())
    let merged = mergeSceneForHeatmap(parts)
    check merged.faces.len == report.faceSeverities.len
    check merged.faces.len == 12
    let png = renderSceneHeatmapPng(parts, report, 256)
    let (w, h, _, _) = parsePngIhdr(png)
    check (w, h) == (256, 256)
