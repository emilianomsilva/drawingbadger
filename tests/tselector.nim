import std/[options, unittest]
import builderbadger/core/[errors, mesh, selector, vecmath]

proc cube(): PolyMesh =
  result = newPolyMesh()
  discard result.addVert(vec3(-0.5, -0.5, -0.5)) # 0
  discard result.addVert(vec3(0.5, -0.5, -0.5))  # 1
  discard result.addVert(vec3(0.5, 0.5, -0.5))   # 2
  discard result.addVert(vec3(-0.5, 0.5, -0.5))  # 3
  discard result.addVert(vec3(-0.5, -0.5, 0.5))  # 4
  discard result.addVert(vec3(0.5, -0.5, 0.5))   # 5
  discard result.addVert(vec3(0.5, 0.5, 0.5))    # 6
  discard result.addVert(vec3(-0.5, 0.5, 0.5))   # 7
  discard result.addFace(@[0, 3, 2, 1], 0, some("bottom"))
  discard result.addFace(@[4, 5, 6, 7], 0, some("top"))
  discard result.addFace(@[0, 1, 5, 4], 0, some("front"))
  discard result.addFace(@[1, 2, 6, 5], 0, some("right"))
  discard result.addFace(@[2, 3, 7, 6], 0, some("back"))
  discard result.addFace(@[3, 0, 4, 7], 0, some("left"))

suite "FaceSelector":
  test "semantic selectors":
    let m = cube()
    check parseFaceSelector("top").select(m) == @[1]
    check parseFaceSelector("bottom").select(m) == @[0]
    check parseFaceSelector("sides").select(m).len == 4
    check parseFaceSelector("all").select(m).len == 6
    check parseFaceSelector("tag:top").select(m) == @[1]
    check parseFaceSelector("top").select(m) == @[1]

  test "coordinate selectors":
    let m = cube()
    check parseFaceSelector("z>0").select(m) == @[1]
    check parseFaceSelector("z<0").select(m) == @[0]
    check parseFaceSelector("max_z").select(m) == @[1]
    check parseFaceSelector("min_z").select(m) == @[0]
    check parseFaceSelector("x>0").select(m) == @[3]
    check parseFaceSelector("y<0").select(m) == @[2]

  test "combinators":
    let m = cube()
    let top = parseFaceSelector("top")
    let bottom = parseFaceSelector("bottom")
    check faceAnd(top, parseFaceSelector("tag:top")).select(m) == @[1]
    check faceOr(top, bottom).select(m).len == 2
    check faceNot(top).select(m).len == 5

  test "bare identifier is a tag":
    let m = cube()
    check parseFaceSelector("front").select(m) == @[2]

suite "EdgeSelector":
  test "rim and orientation selectors":
    let m = cube()
    check parseEdgeSelector("vertical").select(m).len == 4
    check parseEdgeSelector("horizontal").select(m).len == 8
    check parseEdgeSelector("top_rim").select(m).len == 4
    check parseEdgeSelector("bottom_rim").select(m).len == 4
    check parseEdgeSelector("outer_rim").select(m).len == 8
    check parseEdgeSelector("sharp").select(m).len == 12
    check parseEdgeSelector("boundary").select(m).len == 0

  test "on_faces and between":
    let m = cube()
    let topEdges = parseEdgeSelector("top_rim").select(m)
    for e in topEdges:
      check e[0] != e[1]
    let sel = EdgeSelector(kind: eskOnFaces, onFaces: parseFaceSelector("tag:top"))
    check sel.select(m).len == 4
    let between = EdgeSelector(
      kind: eskBetween,
      betweenA: parseFaceSelector("tag:top"),
      betweenB: parseFaceSelector("tag:front"),
    )
    check between.select(m).len == 1

  test "unknown selector raises":
    expect DrawingbadgerError:
      discard parseEdgeSelector("nope")

suite "Material assignment":
  test "by tag":
    var m = cube()
    let red = material("red", [1.0'f32, 0.0'f32, 0.0'f32, 1.0'f32])
    m.assignMaterial(red, some("tag:top"))
    check m.materials.len == 2 # default slot + red
    check m.faces[1].matId == 1
    for i in [0, 2, 3, 4, 5]:
      check m.faces[i].matId == 0

  test "all faces":
    var m = cube()
    let blue = material("blue", [0.0'f32, 0.0'f32, 1.0'f32, 1.0'f32])
    m.assignMaterial(blue)
    check m.materials.len == 1
    for f in m.faces:
      check f.matId == 0
