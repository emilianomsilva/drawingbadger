import std/[algorithm, options, tables, unittest]
import builderbadger/core/[invariants, mesh, vecmath]

proc quad(m: var PolyMesh, a, b, c, d: int, tag: string): int =
  m.addFace(@[a, b, c, d], 0, some(tag))

proc unitCube(): PolyMesh =
  result = newPolyMesh()
  discard result.addVert(vec3(0, 0, 0)) # 0
  discard result.addVert(vec3(1, 0, 0)) # 1
  discard result.addVert(vec3(1, 1, 0)) # 2
  discard result.addVert(vec3(0, 1, 0)) # 3
  discard result.addVert(vec3(0, 0, 1)) # 4
  discard result.addVert(vec3(1, 0, 1)) # 5
  discard result.addVert(vec3(1, 1, 1)) # 6
  discard result.addVert(vec3(0, 1, 1)) # 7
  discard result.quad(0, 3, 2, 1, "bottom")
  discard result.quad(4, 5, 6, 7, "top")
  discard result.quad(0, 1, 5, 4, "front")
  discard result.quad(1, 2, 6, 5, "right")
  discard result.quad(2, 3, 7, 6, "back")
  discard result.quad(3, 0, 4, 7, "left")

proc tetra(): PolyMesh =
  result = newPolyMesh()
  discard result.addVert(vec3(0, 0, 0))
  discard result.addVert(vec3(1, 0, 0))
  discard result.addVert(vec3(0, 1, 0))
  discard result.addVert(vec3(0, 0, 1))
  discard result.addFace(@[0, 2, 1], 0, none(string))
  discard result.addFace(@[0, 1, 3], 0, none(string))
  discard result.addFace(@[1, 2, 3], 0, none(string))
  discard result.addFace(@[2, 0, 3], 0, none(string))

suite "MeshInvariants":
  test "empty mesh":
    let inv = compute(newPolyMesh())
    check inv.verts == 0
    check inv.faces == 0
    check inv.edges == 0
    check not inv.watertight
    check inv.components == 0
    check inv.volume == 0.0

  test "single open triangle":
    var m = newPolyMesh()
    discard m.addVert(vec3(0, 0, 0))
    discard m.addVert(vec3(1, 0, 0))
    discard m.addVert(vec3(0, 1, 0))
    discard m.addFace(@[0, 1, 2], 0, none(string))
    let inv = compute(m)
    check inv.verts == 3
    check inv.edges == 3
    check inv.boundaryEdges == 3
    check inv.components == 1
    check not inv.watertight
    check inv.euler == 1

  test "unit cube is a closed manifold":
    let inv = compute(unitCube())
    check inv.verts == 8
    check inv.edges == 12
    check inv.faces == 6
    check inv.tris == 12
    check inv.euler == 2
    check inv.genus == 0
    check inv.watertight
    check inv.consistentWinding
    check inv.nonManifoldEdges == 0
    check inv.nonManifoldVerts == 0
    check inv.boundaryEdges == 0
    check inv.components == 1
    check abs(inv.volume - 1.0) < 1e-12
    check abs(inv.surfaceArea - 6.0) < 1e-12
    check inv.bboxMin == [0.0, 0.0, 0.0]
    check inv.bboxMax == [1.0, 1.0, 1.0]
    check inv.size == [1.0, 1.0, 1.0]
    check inv.tags["top"] == 1
    check inv.tags["bottom"] == 1
    check inv.isValidSolid

  test "tetrahedron volume":
    let inv = compute(tetra())
    check inv.watertight
    check inv.components == 1
    check inv.genus == 0
    check abs(inv.volume - 1.0 / 6.0) < 1e-12

  test "two disjoint shells":
    var m = tetra()
    let offset = m.verts.len
    for v in tetra().verts:
      discard m.addVert(v + vec3(10, 0, 0))
    for f in tetra().faces:
      var vs: seq[int] = @[]
      for vi in f.verts:
        vs.add(vi + offset)
      discard m.addFace(vs, 0, none(string))
    let inv = compute(m)
    check inv.watertight
    check inv.components == 2
    check inv.genus == 0

  test "pinched vertex is non-manifold":
    var m = newPolyMesh()
    discard m.addVert(vec3(0, 0, 0)) # 0 shared
    discard m.addVert(vec3(1, 0, 0))
    discard m.addVert(vec3(0, 1, 0))
    discard m.addVert(vec3(0, 0, 1))
    discard m.addVert(vec3(-1, 0, 0))
    discard m.addVert(vec3(0, -1, 0))
    discard m.addVert(vec3(0, 0, -1))
    for f in [@[0, 2, 1], @[0, 1, 3], @[1, 2, 3], @[2, 0, 3],
              @[0, 4, 5], @[0, 6, 4], @[4, 6, 5], @[5, 6, 0]]:
      discard m.addFace(f, 0, none(string))
    let inv = compute(m)
    check inv.verts == 7
    check inv.components == 2
    check inv.nonManifoldVerts == 1
    check not inv.watertight

  test "three faces on one edge are non-manifold":
    var m = newPolyMesh()
    discard m.addVert(vec3(0, 0, 0))
    discard m.addVert(vec3(1, 0, 0))
    discard m.addVert(vec3(0, 1, 0))
    discard m.addVert(vec3(0, 0, 1))
    discard m.addVert(vec3(0, -1, 0))
    discard m.addFace(@[0, 1, 2], 0, none(string))
    discard m.addFace(@[0, 1, 3], 0, none(string))
    discard m.addFace(@[0, 1, 4], 0, none(string))
    let inv = compute(m)
    check inv.nonManifoldEdges == 1
    check not inv.consistentWinding

  test "inconsistent winding":
    var m = unitCube()
    reverse(m.faces[0].verts)
    let inv = compute(m)
    check not inv.consistentWinding
    check not inv.watertight
    check inv.nonManifoldEdges == 0
    check inv.boundaryEdges == 0

  test "certified path matches the full pass":
    var m = unitCube()
    let full = compute(m)
    m.addCertificates(false, true)
    check m.manifoldCertified
    let certified = compute(m)
    check certified == full

  test "stale certificate is ignored":
    var m = unitCube()
    m.addCertificates(false, true)
    discard m.addVert(vec3(5, 5, 5))
    check not m.manifoldCertified
    check compute(m).watertight
