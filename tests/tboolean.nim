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

proc polyArea(p: PolyVerts): float =
  if p.len < 3:
    return 0.0
  var acc = Vec3Zero
  for i in 1..<p.len - 1:
    acc = acc + (p[i] - p[0]).cross(p[i + 1] - p[0])
  acc.len() * 0.5

suite "boolean plane splitting":
  test "tri plane interval":
    let v = [vec3(0, 0, 0), vec3(1, 0, 0), vec3(0, 1, 0)]
    let allOn = triPlaneInterval(v, [0.0, 0.0, 0.0], vec3(1, 0, 0))
    check allOn == some((0.0, 1.0))
    let cross = triPlaneInterval(v, [-0.5, 0.5, -0.5], vec3(0, 1, 0))
    check cross.isSome
    check abs(cross.get[0]) < 1e-12
    check abs(cross.get[1] - 0.5) < 1e-12
    check triPlaneInterval(v, [-1.0, -1.0, -1.0], vec3(0, 0, 1)).isNone

  test "coplanar overlap":
    let a = fromVerts(vec3(0, 0, 0), vec3(2, 0, 0), vec3(0, 2, 0)).get
    let b = fromVerts(vec3(0.5, 0.5, 0), vec3(2.5, 0.5, 0), vec3(0.5, 2.5, 0)).get
    let c = fromVerts(vec3(5, 5, 0), vec3(6, 5, 0), vec3(5, 6, 0)).get
    check coplanarTrisOverlap(a, b)
    check not coplanarTrisOverlap(a, c)

  test "guarded polygon split":
    let square: PolyVerts = @[vec3(-1, -1, 0), vec3(1, -1, 0), vec3(1, 1, 0), vec3(-1, 1, 0)]
    let bb = Aabb(min: vec3(-1, -1, 0), max: vec3(1, 1, 0))
    var pieces: seq[(PolyVerts, Aabb)] = @[]
    splitPolyByPlaneGuarded(square, bb, vec3(1, 0, 0), 0.0, vec3(0, 1, 0), -10.0, 10.0,
      Aabb(min: vec3(-1, -1, -1), max: vec3(1, 1, 1)), pieces)
    check pieces.len == 2
    var total = 0.0
    for (p, _) in pieces:
      total += polyArea(p)
    check abs(total - 4.0) < 1e-12

    pieces.setLen(0)
    splitPolyByPlaneGuarded(square, bb, vec3(1, 0, 0), 0.0, vec3(0, 1, 0), -10.0, 10.0,
      Aabb(min: vec3(10, 10, 10), max: vec3(11, 11, 11)), pieces)
    check pieces.len == 1

  test "point in triangle 3d":
    let t = fromVerts(vec3(0, 0, 0), vec3(1, 0, 0), vec3(0, 1, 0)).get
    check pointInTri3d(vec3(0.2, 0.2, 0), t)
    check not pointInTri3d(vec3(2, 2, 0), t)
    check pointInTri3d(vec3(0.5, 0.0, 0), t)

  test "keep decision table":
    check keepDecision(boUnion, true, locOutside) == some(false)
    check keepDecision(boUnion, true, locCoplanarSame) == some(false)
    check keepDecision(boUnion, false, locOutside) == some(false)
    check keepDecision(boUnion, false, locInside).isNone
    check keepDecision(boDifference, true, locCoplanarOpp) == some(false)
    check keepDecision(boDifference, false, locInside) == some(true)
    check keepDecision(boIntersect, true, locInside) == some(false)
    check keepDecision(boIntersect, false, locInside) == some(false)
    check keepDecision(boIntersect, false, locOutside).isNone

  test "emit polygon triangles":
    let pent: PolyVerts = @[
      vec3(0, 0, 0), vec3(2, 0, 0), vec3(2.5, 1.5, 0), vec3(1, 2.5, 0), vec3(-0.5, 1.5, 0),
    ]
    var tris: seq[OutTri] = @[]
    emitPolyTris(pent, Vec3Z, false, 0, 0, 0, none(SurfaceRef), tris)
    check tris.len == 3
    var area = 0.0
    for t in tris:
      area += ((t.v[1] - t.v[0]).cross(t.v[2] - t.v[0])).len() * 0.5
      check (t.v[1] - t.v[0]).cross(t.v[2] - t.v[0]).dot(Vec3Z) > 0.0
    check abs(area - polyArea(pent)) < 1e-12

    tris.setLen(0)
    emitPolyTris(pent, Vec3Z, true, 0, 0, 0, none(SurfaceRef), tris)
    check tris.len == 3
    for t in tris:
      check (t.v[1] - t.v[0]).cross(t.v[2] - t.v[0]).dot(Vec3Z) < 0.0

    tris.setLen(0)
    emitPolyTris(@[vec3(0, 0, 0), vec3(1, 0, 0), vec3(2, 0, 0)], Vec3Z, false, 0, 0, 0,
      none(SurfaceRef), tris)
    check tris.len == 0

    tris.setLen(0)
    emitPolyTris(@[vec3(0, 0, 0), vec3(1, 0, 0), vec3(2, 0, 0), vec3(0, 2, 0)], Vec3Z, false,
      0, 0, 0, none(SurfaceRef), tris)
    check tris.len == 1

  test "subdivide triangle locally":
    let ta = fromVerts(vec3(0, 0, 0), vec3(2, 0, 0), vec3(0, 2, 0)).get
    let tb = fromVerts(vec3(0.5, -1, -1), vec3(0.5, 1, -1), vec3(0.5, 0, 1)).get
    var scratchA: seq[(PolyVerts, Aabb)] = @[]
    var scratchB: seq[(PolyVerts, Aabb)] = @[]
    var cuts: seq[CutPlane] = @[]
    var coplanar: seq[uint32] = @[]
    let didSplit = subdivideTriLocal(ta, [0'u32], @[tb], scratchA, scratchB, cuts, coplanar)
    check didSplit
    check cuts.len == 1
    check scratchA.len == 2
    var total = 0.0
    for (p, _) in scratchA:
      total += polyArea(p)
    check abs(total - 2.0) < 1e-12
