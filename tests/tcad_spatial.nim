## Spatial surface probing and Named Spot anchor verification.
##
## Ported from `drawingbadger-cad/tests/cad_pipeline.rs`
## (`spatial_surface_probe_and_named_anchor_verification`), building the test
## geometry directly from core primitives + CSG instead of a script.

import std/[math, options, unittest]
import builderbadger/cad/[errors, spatial]
import builderbadger/core/[boolean, mesh, primitives, scene, vecmath]

proc plateWithBore(sx, sy, sz, boreR, segs: float): PolyMesh =
  let plate = makeBox(sx, sy, sz, 0'u32)
  let bore = makeCylinder(boreR, sz * 2.0, int(segs), 1'u32)
  booleanOp(plate, bore, boDifference, some("bore"), 1'u32)

proc sceneOf(name: string, m: PolyMesh): Scene =
  result = newScene()
  discard result.setPart(name, m)

suite "Spatial surface probe":
  test "probes the bore wall of a plate with a hole":
    let m = plateWithBore(40, 40, 10, 8.0, 32)
    let hit = probeMeshSurface("plate", m, [7.9, 0.0, 0.0])
    check hit.part == "plate"
    check hit.surface.kind == pkCylinder
    check abs(hit.surface.cylDiameter - 16.0) < 1e-2
    check hit.surface.cylConcaveBore
    check hit.distance <= 0.2
    check hit.faceIndex >= 0 and hit.faceIndex < m.faces.len

  test "probes the top face as a plane":
    let m = plateWithBore(40, 40, 10, 8.0, 32)
    let hit = probeMeshSurface("plate", m, [15.0, 0.0, 5.1])
    check hit.surface.kind == pkPlane
    check abs(hit.surface.planeNormal[2]) > 0.9
    check abs(hit.distance - 0.1) < 1e-6

  test "empty mesh is rejected":
    expect InvalidGeometryError:
      discard probeMeshSurface("empty", newPolyMesh(), [0.0, 0.0, 0.0])

  test "scene probe picks the nearest part":
    var s = newScene()
    discard s.setPart("far", makeBox(10, 10, 10, 0'u32))
    var near = makeBox(10, 10, 10, 0'u32)
    near.translate(vec3(50, 0, 0))
    discard s.setPart("near", near)
    let hit = probeSceneSurface(s, [44.0, 0.0, 5.0], none(string))
    check hit.part == "near"
    check abs(hit.distance - 1.0) < 1e-9

  test "scene probe skips empty parts instead of aborting":
    var s = newScene()
    discard s.setPart("aempty", newPolyMesh())
    discard s.setPart("box", makeBox(10, 10, 10, 0'u32))
    let hit = probeSceneSurface(s, [0.0, 0.0, 5.0], none(string))
    check hit.part == "box"
    var msg = ""
    try:
      discard probeSceneSurface(s, [0.0, 0.0, 5.0], some("aempty"))
    except InvalidGeometryError as e:
      msg = e.msg
    check msg == "part 'aempty' not found or has no faces"

  test "scene probe honors the part filter":
    let s = sceneOf("only", makeBox(10, 10, 10, 0'u32))
    let hit = probeSceneSurface(s, [0.0, 0.0, 5.0], some("only"))
    check hit.part == "only"
    expect InvalidGeometryError:
      discard probeSceneSurface(s, [0.0, 0.0, 5.0], some("missing"))

suite "Named Spot anchors":
  test "anchors survive and detect drift/detachment across a rebuild":
    let v1 = sceneOf("plate", plateWithBore(40, 40, 10, 8.0, 32))
    let anchors = @[
      NamedAnchor(
        name: "top_datum",
        part: some("plate"),
        point: [15.0, 0.0, 5.0],
        expectedNormal: some([0.0, 0.0, 1.0]),
      ),
      NamedAnchor(
        name: "bore_wall",
        part: some("plate"),
        point: [8.0, 0.0, 0.0],
        expectedNormal: none(array[3, float]),
      ),
    ]
    let v1Checks = verifyAnchors(v1, anchors, 0.25, 4.0, 10.0)
    check v1Checks.len == 2
    check v1Checks[0].status == asOnSurface
    check v1Checks[1].status == asOnSurface
    check v1Checks[0].message == "anchor 'top_datum' remains attached to 'plate'"

    let v2 = sceneOf("plate", plateWithBore(20, 40, 10, 9.0, 32))
    let v2Checks = verifyAnchors(v2, anchors, 0.25, 4.5, 10.0)
    check v2Checks[0].status == asDetached
    check v2Checks[1].status == asDrifted

  test "missing part detaches the anchor":
    let s = newScene()
    let checks = verifyAnchors(
      s,
      @[NamedAnchor(
        name: "ghost",
        part: some("nope"),
        point: [0.0, 0.0, 0.0],
        expectedNormal: none(array[3, float]),
      )],
      0.25,
      4.0,
      10.0,
    )
    check checks[0].status == asDetached
    check checks[0].displacement == Inf
    check checks[0].message ==
      "anchor 'ghost' detached: invalid or empty geometry: " &
      "part 'nope' not found or has no faces"

  test "status names":
    check asOnSurface.asStr == "on_surface"
    check asDrifted.asStr == "drifted"
    check asDetached.asStr == "detached"
