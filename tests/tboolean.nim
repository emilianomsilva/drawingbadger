import std/[math, options, unittest]
import builderbadger/core/[boolean, mesh, primitives, vecmath]

proc trisOf(m: PolyMesh): seq[Tri] =
  for fi in 0..<m.faces.len:
    for tri in m.triangulateFace(fi):
      let t = fromVerts(m.verts[tri[0]], m.verts[tri[1]], m.verts[tri[2]])
      if t.isSome:
        result.add t.get

proc cubeTris(): seq[Tri] =
  trisOf(makeBox(2.0, 2.0, 2.0, 0))

proc tetraMesh(): PolyMesh =
  result = newPolyMesh()
  discard result.addVert(vec3(0, 0, 0))
  discard result.addVert(vec3(1, 0, 0))
  discard result.addVert(vec3(0, 1, 0))
  discard result.addVert(vec3(0, 0, 1))
  discard result.addFace(@[0, 2, 1], 0, none(string))
  discard result.addFace(@[0, 1, 3], 0, none(string))
  discard result.addFace(@[1, 2, 3], 0, none(string))
  discard result.addFace(@[2, 0, 3], 0, none(string))

suite "boolean point classification":
  test "triangle builders":
    check fromVerts(vec3(0, 0, 0), vec3(1, 0, 0), vec3(0, 1, 0)).isSome
    check fromVerts(vec3(0, 0, 0), vec3(1, 0, 0), vec3(2, 0, 0)).isNone
    # Relative builder accepts a micro triangle that the absolute one drops.
    check fromVerts(vec3(0, 0, 0), vec3(1e-15, 0, 0), vec3(0, 1e-15, 0)).isNone
    check fromVertsRel(vec3(0, 0, 0), vec3(1e-15, 0, 0), vec3(0, 1e-15, 0)).isSome

  test "ray triangle predicate":
    let v0 = vec3(0, 0, 0)
    let v1 = vec3(1, 0, 0)
    let v2 = vec3(0, 1, 0)
    check rayTriIntersect(vec3(0.2, 0.2, -1.0), vec3(0, 0, 1), v0, v1, v2) == rhHit
    check rayTriIntersect(vec3(0.2, 0.2, 1.0), vec3(1, 0, 0), v0, v1, v2) == rhMiss
    check rayTriIntersect(vec3(0.2, 0.2, 0.0), vec3(1, 0, 0), v0, v1, v2) == rhGraze
    check rayTriIntersect(vec3(0.0, 0.0, -1.0), vec3(0, 0, 1), v0, v1, v2) == rhGraze
    check rayTriIntersect(vec3(5.0, 5.0, -1.0), vec3(0, 0, 1), v0, v1, v2) == rhMiss

  test "winding number":
    let tris = cubeTris()
    check abs(windingNumber(tris, vec3(0, 0, 0)) - 1.0) < 1e-9
    check abs(windingNumber(tris, vec3(5, 0, 0))) < 1e-9
    check abs(windingNumber(tris, vec3(0.9, 0.9, 0.9)) - 1.0) < 1e-6

  test "point inside cube":
    let tris = cubeTris()
    var bvh = build(tris)
    check bvh.pointInside(tris, vec3(0, 0, 0))
    check bvh.pointInside(tris, vec3(0.9, 0.9, 0.9))
    check not bvh.pointInside(tris, vec3(5, 0, 0))
    check not bvh.pointInside(tris, vec3(0, 0, -5))

  test "point inside tetrahedron":
    let tris = trisOf(tetraMesh())
    var bvh = build(tris)
    check bvh.pointInside(tris, vec3(0.2, 0.2, 0.2))
    check not bvh.pointInside(tris, vec3(1.0, 1.0, 1.0))

  test "query aabb":
    let tris = cubeTris()
    let bvh = build(tris)
    let query = Aabb(min: vec3(-0.1, -0.1, 0.9), max: vec3(0.1, 0.1, 1.1))
    var leafHits: seq[uint32] = @[]
    bvh.queryAabb(query, 1e-6, leafHits)
    check leafHits.len > 0
    for i, t in tris:
      if t.aabb.overlaps(query, 1e-6):
        var found = false
        for idx in leafHits:
          if int(idx) == i:
            found = true
            break
        check found

  test "partial bvh records fallback need instead of guessing":
    let tris = cubeTris()
    var bvh = build(tris).intoPartial(Aabb(min: vec3(-1, -1, -1), max: vec3(1, 1, 1)))
    check bvh.partial
    check bvh.pointInside(tris, vec3(0, 0, 0))
