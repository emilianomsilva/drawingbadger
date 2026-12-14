import std/[algorithm, math, options, unittest]
import builderbadger/core/[analytic, boolean, bvh4, cdt, invariants, mesh, primitives, vecmath]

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

suite "boolean arrangement":
  test "plane meet extent and point":
    let v = [vec3(0, 0, 0), vec3(1, 0, 0), vec3(0, 1, 0)]
    let d = [-0.5, 0.5, -0.5]
    let pv = [0.0, 0.0, 1.0]
    let ext = planeMeetExtent(d, pv)
    check ext.isSome
    check ext.get[0] == 0.0
    check ext.get[1] == 3'u8
    check ext.get[2] == 0.5
    check ext.get[3] == 4'u8
    check planeMeetPoint(v, d, 3) == vec3(0.5, 0, 0)
    check planeMeetPoint(v, d, 4) == vec3(0.5, 0.5, 0)
    check planeMeetPoint(v, d, 1) == vec3(1, 0, 0)

  test "intern tags":
    var table: seq[seq[Tag]] = @[]
    let t1 = internTags(@["top"], none(string), table)
    let t2 = internTags(@["top"], none(string), table)
    check t1 == 0'u32
    check t2 == 0'u32
    let t3 = internTags(@["top"], some("bevel"), table)
    check t3 == 1'u32
    check table[1] == @["top", "bevel"]
    let t4 = internTags(@["top", "bevel"], some("bevel"), table)
    check t4 == 1'u32

  test "arrangement segments":
    let ta = fromVerts(vec3(0, 0, 0), vec3(2, 0, 0), vec3(0, 2, 0)).get
    let tb = fromVerts(vec3(0.5, -1, -1), vec3(0.5, 1, -1), vec3(0.5, 0, 1)).get
    var segs: seq[(Vec3, Vec3)] = @[]
    var coplanar: seq[uint32] = @[]
    check arrangementSegments(ta, [0'u32], @[tb], segs, coplanar)
    check segs.len == 1
    check coplanar.len == 0

    # Coplanar overlap is reported instead of a segment.
    let tc = fromVerts(vec3(0.5, 0.5, 0), vec3(1.5, 0.5, 0), vec3(0.5, 1.5, 0)).get
    segs.setLen(0)
    coplanar.setLen(0)
    check arrangementSegments(ta, [0'u32], @[tc], segs, coplanar)
    check segs.len == 0
    check coplanar == @[0'u32]

    # Nearly parallel planes meeting at a grazing angle: cannot prove.
    let td = fromVerts(vec3(1, 0, 0), vec3(0, 1, 0), vec3(0.2, 0.2, 0.002)).get
    segs.setLen(0)
    coplanar.setLen(0)
    check not arrangementSegments(ta, [0'u32], @[td], segs, coplanar)

  test "arrangement cdt":
    let ta = fromVerts(vec3(0, 0, 0), vec3(2, 0, 0), vec3(0, 2, 0)).get
    var scratch = CdtScratch.withCapacity(16, 16)
    check arrangementCdt(ta, @[], @[], scratch)
    # A chord between two boundary points is recoverable.
    check arrangementCdt(ta, @[(vec3(1, 0, 0), vec3(0, 1, 0))], @[], scratch)
    # A segment with both ends strictly inside is a dangling curve.
    check not arrangementCdt(ta, @[(vec3(0.2, 0.2, 0), vec3(0.5, 0.2, 0))], @[], scratch)

  test "split tri arrangement":
    let ta = fromVerts(vec3(0, 0, 0), vec3(2, 0, 0), vec3(0, 2, 0)).get
    let meta = TriMeta(tagIdx: 0, matId: 0, surface: none(SurfaceRef), lineage: 7)
    var segs: seq[(Vec3, Vec3)] = @[]
    var coplanar: seq[uint32] = @[]
    var outTris: seq[OutTri] = @[]
    var scratch = CdtScratch.withCapacity(16, 16)

    # No interaction: classified outside and kept for union on side A.
    var emptyBvh = build(@[])
    check splitTriArrangement(ta, meta, [], @[], emptyBvh, boUnion, true, @[], outTris,
      segs, coplanar, scratch)
    check outTris.len == 1

    # Crossing triangle whose intersection chord ends on two ta edges:
    # the exact split produces regions.
    let tb = fromVerts(vec3(0.5, -1, -1), vec3(0.5, 4, -1), vec3(0.5, 0, 1)).get
    var bvh = build(@[tb])
    outTris.setLen(0)
    check splitTriArrangement(ta, meta, [0'u32], @[tb], bvh, boUnion, true, @[], outTris,
      segs, coplanar, scratch)
    check outTris.len >= 1

suite "boolean repair scaffolding":
  test "norm frame round trip":
    let f = identityNormFrame()
    check f.toNorm(vec3(1, 2, 3)) == vec3(1, 2, 3)
    let g = NormFrame(center: vec3(10, -5, 2), scale: 4.0, invScale: 0.25, active: true)
    let p = vec3(3, 4, 5)
    let back = g.toWorld(g.toNorm(p))
    check abs(back.x - p.x) < 1e-12
    check abs(back.y - p.y) < 1e-12
    check abs(back.z - p.z) < 1e-12

  test "frozen mask and seam edges":
    let a = vec3(0, 0, 0)
    let b = vec3(1, 0, 0)
    let c = vec3(0, 1, 0)
    var keys = @[frozenKey(a), frozenKey(b)]
    keys.sort(cmpKey3)
    let pair = if cmpKey3(frozenKey(a), frozenKey(b)) <= 0:
      (frozenKey(a), frozenKey(b)) else: (frozenKey(b), frozenKey(a))
    let fz = Frozen(keys: keys, edges: @[pair])
    let verts = @[a, b, c]
    let mask = fz.mask(verts)
    check mask == @[true, true, false]
    let ek = (uint64(0) shl 32) or uint64(1)
    check fz.seamEdge(mask, verts, ek)
    check not fz.seamEdge(mask, verts, (uint64(0) shl 32) or uint64(2))
    let noneMask = noFrozen().mask(verts)
    check noneMask.len == 0

  test "edge key sorting matches a plain sort":
    # Small input: plain sort branch.
    var small = @[5'u64, 1'u64, 9'u64, 3'u64]
    sortEdgeKeys(small, 32)
    check small == @[1'u64, 3'u64, 5'u64, 9'u64]
    # Large input with few buckets: counting-sort branch.
    var large: seq[uint64] = @[]
    for i in 0..<400:
      large.add((uint64(i mod 4) shl 32) or uint64((i * 37) mod 400))
    var expected = large
    expected.sort()
    sortEdgeKeys(large, 32)
    check large == expected

  test "count bad edges":
    let cube = makeBox(1.0, 1.0, 1.0, 0)
    check countBadEdges(cube, noFrozen()) == 0
    var open = newPolyMesh()
    discard open.addVert(vec3(0, 0, 0))
    discard open.addVert(vec3(1, 0, 0))
    discard open.addVert(vec3(0, 1, 0))
    discard open.addFace(@[0, 1, 2], 0, none(string))
    check countBadEdges(open, noFrozen()) == 3
    check countBadEdges(newPolyMesh(), noFrozen()) == 1
    # One of the three edges is a seam: two remain bad.
    var keys = @[frozenKey(open.verts[0]), frozenKey(open.verts[1])]
    keys.sort(cmpKey3)
    let pair = if cmpKey3(keys[0], keys[1]) <= 0: (keys[0], keys[1]) else: (keys[1], keys[0])
    check countBadEdges(open, Frozen(keys: keys, edges: @[pair])) == 2

  test "long edge grading points":
    let t = fromVerts(vec3(0, 0, 0), vec3(2, 0, 0), vec3(0, 1, 0)).get
    var outp: seq[Vec3] = @[]
    longEdgePoints(t, 0.5, Aabb(min: vec3(-1, -1, -1), max: vec3(3, 2, 1)), noFrozen(), outp)
    # Edge lengths 2, sqrt(5), 1 -> 3 + 4 + 1 points.
    check outp.len == 8
    # First edge is emitted from its lexicographically smaller end.
    check abs(outp[0].x - 0.5) < 1e-12 and outp[0].y == 0.0
    check abs(outp[1].x - 1.0) < 1e-12
    check abs(outp[2].x - 1.5) < 1e-12
    longEdgePoints(t, 0.5, Aabb(min: vec3(10, 10, 10), max: vec3(11, 11, 11)), noFrozen(), outp)
    check outp.len == 0
    longEdgePoints(t, Inf, Aabb(min: vec3(-1, -1, -1), max: vec3(3, 2, 1)), noFrozen(), outp)
    check outp.len == 0

suite "boolean localization helpers":
  test "triangle vs aabb":
    let t = [vec3(0, 0, 0), vec3(1, 0, 0), vec3(0, 1, 0)]
    check triOverlapsAabb(t, Aabb(min: vec3(-0.1, -0.1, -0.1), max: vec3(0.2, 0.2, 0.1)))
    check triOverlapsAabb(t, Aabb(min: vec3(-1, -1, -1), max: vec3(2, 2, 1)))
    check not triOverlapsAabb(t, Aabb(min: vec3(5, 5, 5), max: vec3(6, 6, 6)))
    # Triangle passes through the box while its vertices are all outside it.
    let crossing = [vec3(-1, 0.5, 0.5), vec3(3, 0.5, 0.5), vec3(1, 0.5, -1)]
    check triOverlapsAabb(crossing, Aabb(min: vec3(0, 0, 0), max: vec3(1, 1, 1)))
    # Parallel and offset: separated along a face normal.
    let offset = [vec3(-1, 0.5, 5.0), vec3(3, 0.5, 5.0), vec3(1, 0.5, 4.0)]
    check not triOverlapsAabb(offset, Aabb(min: vec3(0, 0, 0), max: vec3(1, 1, 1)))

  test "connected face groups":
    let box = makeBox(1.0, 1.0, 1.0, 0)
    let one = connectedFaceGroups(box)
    check one.len == 1
    check one[0].len == 6
    var merged = makeBox(1.0, 1.0, 1.0, 0)
    var second = makeBox(1.0, 1.0, 1.0, 0)
    second.translate(vec3(10, 0, 0))
    merged.appendMesh(second)
    let two = connectedFaceGroups(merged)
    check two.len == 2
    check two[0].len + two[1].len == 12
    check connectedFaceGroups(newPolyMesh()).len == 0

suite "boolean operand preparation":
  test "extract tris from a whole mesh":
    let box = makeBox(1.0, 1.0, 1.0, 0)
    var tagTable: seq[seq[Tag]] = @[]
    let (tris, meta) = extractTris(box, identityNormFrame(), none(string), @[], 0'u32, tagTable)
    check tris.len == 12
    check meta.len == 12
    check tagTable.len == 6
    for tm in meta:
      check int(tm.tagIdx) < tagTable.len

  test "extract tris applies the norm frame":
    let box = makeBox(1.0, 1.0, 1.0, 0)
    let frame = NormFrame(center: vec3(1, 0, 0), scale: 2.0, invScale: 0.5, active: true)
    var tagTable: seq[seq[Tag]] = @[]
    let (tris, _) = extractTris(box, frame, none(string), @[], 0'u32, tagTable)
    let firstCorner = box.verts[box.triangulateFace(0)[0][0]]
    check tris[0].v[0] == frame.toNorm(firstCorner)

  test "extract selected faces and geometry only":
    let box = makeBox(1.0, 1.0, 1.0, 0)
    var tagTable: seq[seq[Tag]] = @[]
    var tris: seq[Tri]
    var meta: seq[TriMeta]
    (tris, meta) = extractTrisOf(box, [0], identityNormFrame(), tagTable)
    check tris.len == 2
    check meta.len == 2
    extractTrisGeomOnly(box, [1, 2], identityNormFrame(), tris)
    check tris.len == 6

  test "prepared csg a global":
    var meshA = makeBox(1.0, 1.0, 1.0, 0)
    let aRef = new(PolyMesh)
    aRef[] = meshA
    var meshB = makeBox(2.0, 2.0, 2.0, 0)
    let bMat = material("b", [0.1'f32, 0.2'f32, 0.3'f32, 1.0'f32])
    discard meshB.addMaterial(bMat)
    let p = withFaces(aRef, meshB, identityNormFrame(), none(LocalPatch))
    check p.nSrcA == p.trisA.len
    check p.frozen.keys.len == 0
    check not p.bvhA.bvh.isEmpty
    check p.mergedMats.len == 2
    check p.bMatRemap == @[1'u16]
    check not p.isLocal

  test "prepared csg a localized":
    var meshA = makeBox(1.0, 1.0, 1.0, 0)
    let aRef = new(PolyMesh)
    aRef[] = meshA
    let meshB = makeBox(2.0, 2.0, 2.0, 0)
    var seamKey = frozenKey(meshA.verts[0])
    let lp = LocalPatch(
      patch: @[0],
      keep: @[1, 2, 3, 4, 5],
      classify: @[1],
      seamKeys: @[(seamKey, 0)],
      seamEdges: @[],
      aBounds: meshA.aabb(),
    )
    let p = withFaces(aRef, meshB, identityNormFrame(), some(lp))
    check p.nSrcA == 2
    check p.trisA.len == 4
    check p.frozen.keys.len == 1
    check p.isLocal

suite "boolean local patch selection":
  test "rejects small A and empty B":
    let smallA = makeBox(1.0, 1.0, 1.0, 0)
    let b = makeBox(0.2, 0.2, 0.2, 0)
    check selectLocalPatch(smallA, b, identityNormFrame(), false).isNone
    let bigA = makeSphere(1.0, 32, 16, 0)
    check selectLocalPatch(bigA, newPolyMesh(), identityNormFrame(), false).isNone

  test "rejects B covering most of A":
    let a = makeSphere(1.0, 32, 16, 0)
    let b = makeBox(3.0, 3.0, 3.0, 0)
    check selectLocalPatch(a, b, identityNormFrame(), false).isNone

  test "selects a patch around B":
    let a = makeSphere(1.0, 32, 16, 0)
    var b = makeBox(0.4, 0.4, 0.4, 0)
    b.translate(vec3(0, 0, 1.0))
    let lp = selectLocalPatch(a, b, identityNormFrame(), false)
    check lp.isSome
    let patch = lp.get
    check patch.patch.len > 0
    check patch.patch.len + patch.keep.len == a.faces.len
    check patch.patch.len * 2 <= a.faces.len
    check patch.seamKeys.len > 0
    check patch.classify.len <= patch.keep.len
    check patch.aBounds.isValid
    # wide selection can only grow the patch
    let wide = selectLocalPatch(a, b, identityNormFrame(), true)
    check wide.isSome
    check wide.get.patch.len >= patch.patch.len

proc spliceCube(): PolyMesh =
  result = newPolyMesh()
  discard result.addVert(vec3(0, 0, 0)) # 0
  discard result.addVert(vec3(1, 0, 0)) # 1
  discard result.addVert(vec3(1, 1, 0)) # 2
  discard result.addVert(vec3(0, 1, 0)) # 3
  discard result.addVert(vec3(0, 0, 1)) # 4
  discard result.addVert(vec3(1, 0, 1)) # 5
  discard result.addVert(vec3(1, 1, 1)) # 6
  discard result.addVert(vec3(0, 1, 1)) # 7
  discard result.addFace(@[0, 3, 2, 1], 0, none(string)) # bottom
  discard result.addFace(@[4, 5, 6, 7], 0, none(string)) # top
  discard result.addFace(@[0, 1, 5, 4], 0, none(string)) # front
  discard result.addFace(@[1, 2, 6, 5], 0, none(string)) # right
  discard result.addFace(@[2, 3, 7, 6], 0, none(string)) # back
  discard result.addFace(@[3, 0, 4, 7], 0, none(string)) # left

proc topPatch(m: PolyMesh): LocalPatch =
  const Top = 1
  var keep: seq[int] = @[]
  for i in 0..<m.faces.len:
    if i != Top:
      keep.add i
  var usedPatch = newSeq[bool](m.verts.len)
  var usedKeep = newSeq[bool](m.verts.len)
  for vi in m.faces[Top].verts:
    usedPatch[vi] = true
  for fi in keep:
    for vi in m.faces[fi].verts:
      usedKeep[vi] = true
  var seamKeys: seq[(array[3, uint64], int)] = @[]
  var patchVkeys: seq[(array[3, uint64], int)] = @[]
  for v in 0..<m.verts.len:
    if usedPatch[v] and usedKeep[v]:
      seamKeys.add (frozenKey(m.verts[v]), v)
    if usedPatch[v]:
      patchVkeys.add (frozenKey(m.verts[v]), v)
  sort(seamKeys, proc(x, y: (array[3, uint64], int)): int = cmpKey3(x[0], y[0]))
  sort(patchVkeys, proc(x, y: (array[3, uint64], int)): int = cmpKey3(x[0], y[0]))
  var seamEdges: seq[(array[3, uint64], array[3, uint64])] = @[]
  for i in 0..<4:
    let u = m.faces[Top].verts[i]
    let v = m.faces[Top].verts[(i + 1) mod 4]
    let ku = frozenKey(m.verts[u])
    let kv = frozenKey(m.verts[v])
    seamEdges.add(if cmpKey3(ku, kv) <= 0: (ku, kv) else: (kv, ku))
  sort(seamEdges, proc(x, y: (array[3, uint64], array[3, uint64])): int = cmpKeyPair(x, y))
  var seamKeepPos: seq[int] = @[]
  for ki, fi in keep:
    for vi in m.faces[fi].verts:
      if usedPatch[vi] and usedKeep[vi]:
        seamKeepPos.add ki
        break
  LocalPatch(
    patch: @[Top],
    keep: keep,
    seamKeepPos: seamKeepPos,
    seamKeys: seamKeys,
    patchVkeys: patchVkeys,
    seamEdges: seamEdges,
    classify: @[],
    aBounds: m.aabb(),
  )

proc topPatchMesh(m: PolyMesh, reversed: bool): PolyMesh =
  result = newPolyMesh()
  for vi in [4, 5, 6, 7]:
    discard result.addVert(m.verts[vi])
  if reversed:
    discard result.addFace(@[0, 2, 1], 0, none(string))
    discard result.addFace(@[0, 3, 2], 0, none(string))
  else:
    discard result.addFace(@[0, 1, 2], 0, none(string))
    discard result.addFace(@[0, 2, 3], 0, none(string))

suite "boolean splice proof":
  test "pinched vertex counting":
    var bowtie = newPolyMesh()
    discard bowtie.addVert(vec3(0, 0, 0))
    discard bowtie.addVert(vec3(1, 0, 0))
    discard bowtie.addVert(vec3(0, 1, 0))
    discard bowtie.addVert(vec3(-1, 0, 0))
    discard bowtie.addVert(vec3(0, -1, 0))
    discard bowtie.addFace(@[0, 1, 2], 0, none(string))
    discard bowtie.addFace(@[0, 3, 4], 0, none(string))
    # On an open mesh every boundary vertex also fails the single-fan test.
    check pinchedVertexCount(bowtie, none(seq[bool])) == 5
    check pinchedVertexCount(spliceCube(), none(seq[bool])) == 0
    var onlyShared = newSeq[bool](bowtie.verts.len)
    onlyShared[0] = true
    check pinchedVertexCount(bowtie, some(onlyShared)) == 1
    var onlyNone = newSeq[bool](bowtie.verts.len)
    check pinchedVertexCount(bowtie, some(onlyNone)) == 0

  test "prepare and finish splice":
    let cube = spliceCube()
    let lp = topPatch(cube)
    let pm = topPatchMesh(cube, false)
    let prep = prepareSplice(lp, cube, pm, proc(p: Vec3): Vec3 = p)
    check prep.isSome
    check prep.get.newWorldVerts.len == 0
    check prep.get.patchFaces.len == 2
    let finished = finishSpliceBorrowed(lp, cube, prep.get, 99'u32)
    check finished.faces.len == 7
    check finished.verts.len == 8
    for i in 0..<5:
      check finished.faces[i].opId == 99'u32
      check finished.faces[i].uvs.len == 0

  test "splice rejects a lost seam vertex":
    let cube = spliceCube()
    let lp = topPatch(cube)
    var pm = newPolyMesh()
    for vi in [4, 5, 6]:
      discard pm.addVert(cube.verts[vi])
    discard pm.addFace(@[0, 1, 2], 0, none(string))
    check prepareSplice(lp, cube, pm, proc(p: Vec3): Vec3 = p).isNone

  test "splice rejects inconsistent seam orientation":
    let cube = spliceCube()
    let lp = topPatch(cube)
    let pm = topPatchMesh(cube, true)
    check prepareSplice(lp, cube, pm, proc(p: Vec3): Vec3 = p).isNone

suite "boolean owned splice":
  test "face signature is rotation invariant for triangles":
    var m = newPolyMesh()
    discard m.addVert(vec3(0, 0, 0))
    discard m.addVert(vec3(1, 0, 0))
    discard m.addVert(vec3(0, 1, 0))
    discard m.addFace(@[0, 1, 2], 0, none(string))
    let s012 = faceGeomSignature(m, 0)
    m.faces[0].verts = @[1, 2, 0]
    let s120 = faceGeomSignature(m, 0)
    m.faces[0].verts = @[0, 2, 1]
    let s021 = faceGeomSignature(m, 0)
    check s012 == s120
    check s012 != s021

  test "finish owned splice and reconstruct a":
    let orig = spliceCube()
    var cube = spliceCube()
    let lp = topPatch(cube)
    let prep = prepareSplice(lp, cube, topPatchMesh(cube, false), proc(p: Vec3): Vec3 = p).get
    let (outp, sigs, saved) = finishSpliceOwned(lp, cube, prep, 77'u32)
    check outp.faces.len == 7
    check outp.verts.len == 8
    check sigs.len == 1
    check cube.faces.len == 0
    check saved.origNv == 8
    check saved.origNf == 6
    check saved.keptLen == 5
    check saved.removedPatch.len == 1
    check saved.removedPatch[0][0] == 1
    check outp.faces[0].opId == 77'u32
    let restored = reconstructA(saved, outp)
    check restored.verts == orig.verts
    check restored.faces.len == 6
    check restored.faces[1].verts == orig.faces[1].verts

    # The borrowed finisher (production path) must produce the same
    # kept-face geometry/attributes as the owned one.
    let cube2 = spliceCube()
    let lp2 = topPatch(cube2)
    let prep2 = prepareSplice(lp2, cube2,
      topPatchMesh(cube2, false), proc(p: Vec3): Vec3 = p).get
    let borrowed = finishSpliceBorrowed(lp2, cube2, prep2, 77'u32)
    check borrowed.faces.len == outp.faces.len
    check borrowed.verts.len == outp.verts.len
    check borrowed.faces[0].verts == outp.faces[0].verts
    check borrowed.faces[0].opId == 77'u32
    check borrowed.faces[0].uvs.len == 0
    check borrowed.faces[0].colors.len == 0

suite "boolean per-side driver":
  test "empty other keeps by operation table":
    let ta = fromVerts(vec3(0, 0, 0), vec3(1, 0, 0), vec3(0, 1, 0)).get
    let meta = TriMeta(tagIdx: 3, matId: 1, surface: none(SurfaceRef), lineage: 42)
    var emptyBvh = build(@[])
    let unionA = processCsgSide(@[ta], @[meta], @[], emptyBvh, boUnion, true, Inf,
      noFrozen(), true)
    check unionA.len == 1
    check unionA[0].tagIdx == 3'u32
    check unionA[0].lineage == 42'u64
    let interA = processCsgSide(@[ta], @[meta], @[], emptyBvh, boIntersect, true, Inf,
      noFrozen(), true)
    check interA.len == 0
    let diffB = processCsgSide(@[ta], @[meta], @[], emptyBvh, boDifference, false, Inf,
      noFrozen(), true)
    check diffB.len == 0

  test "inside and outside classification against a solid":
    let otherTris = trisOf(tetraMesh())
    var bvh = build(otherTris)
    let insideTri = fromVerts(
      vec3(0.2, 0.2, 0.2), vec3(0.3, 0.2, 0.2), vec3(0.2, 0.3, 0.2)).get
    let outsideTri = fromVerts(
      vec3(5, 5, 5), vec3(6, 5, 5), vec3(5, 6, 5)).get
    let meta = TriMeta(tagIdx: 0, matId: 0, surface: none(SurfaceRef), lineage: 1)

    check processCsgSide(@[insideTri], @[meta], otherTris, bvh, boUnion, true, Inf,
      noFrozen(), true).len == 0
    check processCsgSide(@[insideTri], @[meta], otherTris, bvh, boDifference, true, Inf,
      noFrozen(), true).len == 0
    check processCsgSide(@[insideTri], @[meta], otherTris, bvh, boIntersect, true, Inf,
      noFrozen(), true).len == 1
    check processCsgSide(@[outsideTri], @[meta], otherTris, bvh, boUnion, true, Inf,
      noFrozen(), true).len == 1
    check processCsgSide(@[outsideTri], @[meta], otherTris, bvh, boIntersect, true, Inf,
      noFrozen(), true).len == 0

  test "crossing triangle is split into finite pieces":
    let otherTris = trisOf(tetraMesh())
    var bvh = build(otherTris)
    # Large z=0.2 triangle crossing the tetrahedron.
    let crossing = fromVerts(
      vec3(-1, -1, 0.2), vec3(2, -1, 0.2), vec3(-1, 2, 0.2)).get
    let meta = TriMeta(tagIdx: 0, matId: 0, surface: none(SurfaceRef), lineage: 1)
    let outp = processCsgSide(@[crossing], @[meta], otherTris, bvh, boUnion, true, 0.5,
      noFrozen(), true)
    check outp.len > 0
    for t in outp:
      for v in t.v:
        check v.isFinite

proc triMesh(faces: seq[seq[int]], tags: seq[string] = @[]): PolyMesh =
  result = newPolyMesh()
  for i in 0..<4:
    discard result.addVert(vec3(float(i), 0, 0))
  for i, f in faces:
    let tag = if i < tags.len: some(tags[i]) else: none(string)
    discard result.addFace(f, 0, tag)

suite "boolean assembly cleanup":
  test "canonical triangle":
    check canonicalTri(0, 1, 2) == ([0, 1, 2], 1)
    check canonicalTri(1, 2, 0) == ([0, 1, 2], 1)
    check canonicalTri(2, 0, 1) == ([0, 1, 2], 1)
    check canonicalTri(0, 2, 1) == ([0, 1, 2], -1)

  test "opposing triangles cancel":
    var m = triMesh(@[@[0, 1, 2], @[0, 2, 1]])
    m.cancelOpposingAndDupTris()
    check m.faces.len == 0

  test "duplicate triangles collapse to one":
    var m = triMesh(@[@[0, 1, 2], @[0, 1, 2]])
    m.cancelOpposingAndDupTris()
    check m.faces.len == 1
    check m.faces[0].verts == @[0, 1, 2]

  test "majority orientation wins":
    var m = triMesh(@[@[0, 1, 2], @[0, 1, 2], @[0, 2, 1]])
    m.cancelOpposingAndDupTris()
    check m.faces.len == 1
    check m.faces[0].verts == @[0, 1, 2]
    var m2 = triMesh(@[@[0, 1, 2], @[0, 2, 1], @[0, 2, 1]])
    m2.cancelOpposingAndDupTris()
    check m2.faces.len == 1
    check m2.faces[0].verts == @[0, 2, 1]

  test "representative metadata survives":
    var m = triMesh(@[@[0, 1, 2], @[0, 2, 1]], @["keep", "drop"])
    m.cancelOpposingAndDupTris()
    check m.faces.len == 0
    var m2 = triMesh(@[@[0, 1, 2], @[0, 1, 2]], @["first", "second"])
    m2.cancelOpposingAndDupTris()
    check m2.faces.len == 1
    check m2.faces[0].tags == @["first"]

  test "non-triangles and degenerates":
    # The pass runs on an all-triangle mesh: quads and degenerate triangles are dropped.
    var m = triMesh(@[@[0, 1, 2], @[0, 1, 2, 3], @[0, 0, 1]])
    m.cancelOpposingAndDupTris()
    check m.faces.len == 1
    check m.faces[0].verts == @[0, 1, 2]

suite "boolean edge accounting and point bvh":
  test "count bad or unoriented edges":
    let cube = makeBox(1.0, 1.0, 1.0, 0)
    check countBadOrUnorientedEdges(cube, noFrozen()) == 0
    check countBadOrUnorientedEdges(newPolyMesh(), noFrozen()) == 1
    var open = newPolyMesh()
    discard open.addVert(vec3(0, 0, 0))
    discard open.addVert(vec3(1, 0, 0))
    discard open.addVert(vec3(0, 1, 0))
    discard open.addFace(@[0, 1, 2], 0, none(string))
    check countBadOrUnorientedEdges(open, noFrozen()) == 3
    # Same direction on the shared edge: one unoriented pair + four boundary edges.
    var sameDir = newPolyMesh()
    for p in [vec3(0, 0, 0), vec3(1, 0, 0), vec3(0, 1, 0), vec3(0, -1, 0)]:
      discard sameDir.addVert(p)
    discard sameDir.addFace(@[0, 1, 2], 0, none(string))
    discard sameDir.addFace(@[0, 1, 3], 0, none(string))
    check countBadOrUnorientedEdges(sameDir, noFrozen()) == 5
    # A seam only excuses a single-use edge, not a same-direction pair.
    var keys = @[frozenKey(sameDir.verts[0]), frozenKey(sameDir.verts[1])]
    keys.sort(cmpKey3)
    check countBadOrUnorientedEdges(
      sameDir, Frozen(keys: keys, edges: @[(keys[0], keys[1])])) == 5
    var openKeys = @[frozenKey(open.verts[0]), frozenKey(open.verts[1])]
    openKeys.sort(cmpKey3)
    check countBadOrUnorientedEdges(
      open, Frozen(keys: openKeys, edges: @[(openKeys[0], openKeys[1])])) == 2

  test "point bvh query matches brute force":
    var positions: seq[Vec3] = @[]
    for i in 0..<200:
      positions.add(vec3(float(i mod 20), float((i div 20) mod 10), float(i mod 7) * 0.5))
    var indices: seq[int] = @[]
    for i in 0..<positions.len:
      indices.add i
    let pb = PointBvh.build(positions, indices)
    let q = Aabb(min: vec3(2, 2, 0), max: vec3(6, 5, 2))
    var hits = pb.queryAabb(q, 0.0)
    var expected: seq[int] = @[]
    for i, p in positions:
      if p.x >= q.min.x and p.x <= q.max.x and p.y >= q.min.y and p.y <= q.max.y and
          p.z >= q.min.z and p.z <= q.max.z:
        expected.add i
    # The point BVH returns a candidate superset (leaf granularity), like the Rust one.
    for e in expected:
      check e in hits
    let empty = PointBvh.build(@[], @[])
    check empty.queryAabb(q, 0.0).len == 0

proc tJunctionMesh(tipX, tipY: float): PolyMesh =
  result = newPolyMesh()
  discard result.addVert(vec3(0, 0, 0)) # 0
  discard result.addVert(vec3(2, 0, 0)) # 1
  discard result.addVert(vec3(0, 2, 0)) # 2
  discard result.addVert(vec3(tipX, tipY, 0)) # 3
  discard result.addVert(vec3(1, 1, 0)) # 4
  discard result.addFace(@[0, 1, 2], 0, none(string))
  discard result.addFace(@[3, 1, 4], 0, none(string))

suite "boolean T-junction elimination":
  test "splits a boundary edge through a vertex":
    var m = tJunctionMesh(1.0, 0.0)
    eliminateTJunctions(m, 1e-5, noFrozen())
    check m.faces.len >= 3
    for f in m.faces:
      let n = f.verts.len
      for i in 0..<n:
        let u = f.verts[i]
        let v = f.verts[(i + 1) mod n]
        check not ((u == 0 and v == 1) or (u == 1 and v == 0))
    var tipFaces = 0
    for f in m.faces:
      if 3 in f.verts:
        inc tipFaces
    check tipFaces >= 2

  test "closed mesh is unchanged":
    var cube = makeBox(1.0, 1.0, 1.0, 0)
    let before = cube.faces.len
    eliminateTJunctions(cube, 1e-5, noFrozen())
    check cube.faces.len == before

  test "does not split when the vertex is off the segment":
    var m = tJunctionMesh(1.0, 0.1)
    eliminateTJunctions(m, 1e-5, noFrozen())
    var tipFaces = 0
    for f in m.faces:
      if 3 in f.verts:
        inc tipFaces
    check tipFaces == 1

suite "boolean flap pruning":
  test "clean mesh is unchanged":
    var cube = makeBox(1.0, 1.0, 1.0, 0)
    pruneFoldedFlaps(cube, noFrozen())
    check cube.faces.len == 6

  test "sliver flap on a host edge is removed":
    var m = makeBox(1.0, 1.0, 1.0, 0)
    let a = m.verts[0]
    let b = m.verts[1]
    let c = (a + b) * 0.5 + vec3(0, 1e-5, 1e-5)
    let ci = m.addVert(c)
    discard m.addFace(@[0, 1, ci], 0, none(string))
    check m.faces.len == 7
    check countBadEdges(m, noFrozen()) > 0
    pruneFoldedFlaps(m, noFrozen())
    check m.faces.len == 6

  test "non-sliver flap is kept":
    var m = makeBox(1.0, 1.0, 1.0, 0)
    let ci = m.addVert(vec3(0, -2, 0))
    discard m.addFace(@[0, 1, ci], 0, none(string))
    check m.faces.len == 7
    pruneFoldedFlaps(m, noFrozen())
    check m.faces.len == 7

suite "boolean isolated flipped faces":
  test "flips an isolated reversed triangle":
    var m = tetraMesh()
    let vol = m.signedVolume()
    reverse(m.faces[2].verts)
    check abs(m.signedVolume() - vol) > 1e-6
    fixIsolatedFlippedFaces(m)
    check abs(m.signedVolume() - vol) < 1e-12

  test "leaves an oriented mesh unchanged":
    var m = tetraMesh()
    let before = m.faces
    fixIsolatedFlippedFaces(m)
    check m.faces == before
    var cube = makeBox(1.0, 1.0, 1.0, 0)
    let cubeBefore = cube.faces
    fixIsolatedFlippedFaces(cube)
    check cube.faces == cubeBefore

suite "boolean micro hole sealing":
  test "closed meshes are unchanged":
    var tetra = tetraMesh()
    check not sealMicroTriHoles(tetra, noFrozen())
    var cube = makeBox(1.0, 1.0, 1.0, 0)
    check not sealMicroTriHoles(cube, noFrozen())

  test "seals a micro sliver boundary cycle":
    var m = tetraMesh()
    let a = m.addVert(vec3(0, 0, 0))
    let b = m.addVert(vec3(1, 0, 0))
    let c = m.addVert(vec3(0.5, 1e-5, 0))
    discard m.addFace(@[a, b, c], 0, none(string))
    check m.faces.len == 5
    let changed = sealMicroTriHoles(m, noFrozen())
    check changed
    check m.faces.len == 6
    check m.faces[^1].verts.len == 3

suite "boolean coplanar sliver unfolding":
  test "unfolds a folded coplanar pair":
    var m = newPolyMesh()
    discard m.addVert(vec3(0, 0, 0)) # a
    discard m.addVert(vec3(1, 0, 0)) # b
    discard m.addVert(vec3(0.5, 2, 0)) # c
    discard m.addVert(vec3(0.6, 1, 0)) # d
    discard m.addFace(@[0, 1, 2], 0, none(string)) # a, b, c (+Z)
    discard m.addFace(@[1, 0, 3], 0, none(string)) # b, a, d (-Z)
    # Pad past the nf < 4 early return with disjoint triangles.
    discard m.addVert(vec3(10, 0, 0))
    discard m.addVert(vec3(11, 0, 0))
    discard m.addVert(vec3(10, 1, 0))
    discard m.addFace(@[4, 5, 6], 0, none(string))
    discard m.addVert(vec3(20, 0, 0))
    discard m.addVert(vec3(21, 0, 0))
    discard m.addVert(vec3(20, 1, 0))
    discard m.addFace(@[7, 8, 9], 0, none(string))
    var undo: FaceVertsUndo = @[]
    check unfoldCoplanarSlivers(m, undo, true)
    check m.faces[0].verts == @[0, 3, 2]
    check m.faces[1].verts == @[3, 1, 2]
    check undo.len == 2
    check undo[0][0] == 0
    check undo[0][1] == @[0, 1, 2]

  test "leaves a properly oriented pair alone":
    var m = newPolyMesh()
    discard m.addVert(vec3(0, 0, 0))
    discard m.addVert(vec3(1, 0, 0))
    discard m.addVert(vec3(0, 1, 0))
    discard m.addVert(vec3(0, -1, 0))
    discard m.addFace(@[0, 1, 2], 0, none(string))
    discard m.addFace(@[1, 0, 3], 0, none(string))
    discard m.addVert(vec3(10, 0, 0))
    discard m.addVert(vec3(11, 0, 0))
    discard m.addVert(vec3(10, 1, 0))
    discard m.addFace(@[4, 5, 6], 0, none(string))
    discard m.addVert(vec3(20, 0, 0))
    discard m.addVert(vec3(21, 0, 0))
    discard m.addVert(vec3(20, 1, 0))
    discard m.addFace(@[7, 8, 9], 0, none(string))
    var undo: FaceVertsUndo = @[]
    check not unfoldCoplanarSlivers(m, undo)
    check m.faces[0].verts == @[0, 1, 2]

proc padWithTriangles(m: var PolyMesh, bases: seq[Vec3]) =
  for base in bases:
    let i0 = m.addVert(base)
    let i1 = m.addVert(base + vec3(1, 0, 0))
    let i2 = m.addVert(base + vec3(0, 1, 0))
    discard m.addFace(@[i0, i1, i2], 0, none(string))

suite "boolean coplanar delaunay flips":
  test "flip predicate":
    check flipImprovesCoplanar(vec3(-1, 0, 0), vec3(1, 0, 0), vec3(0, -1, 0), vec3(0, 0.5, 0))
    check not flipImprovesCoplanar(vec3(-1, 0, 0), vec3(1, 0, 0), vec3(0, -1, 0), vec3(0, 2, 0))
    check not flipImprovesCoplanar(vec3(-1, 0, 0), vec3(1, 0, 0), vec3(0, -1, 0), vec3(0, 0.5, 1))

  test "flips a coplanar pair to the better diagonal":
    var m = newPolyMesh()
    for p in [vec3(-1, 0, 0), vec3(1, 0, 0), vec3(0, -1, 0), vec3(0, 0.5, 0)]:
      discard m.addVert(p)
    discard m.addFace(@[0, 1, 2], 0, none(string))
    discard m.addFace(@[1, 0, 3], 0, none(string))
    m.faces[0].lineage = 5
    m.faces[1].lineage = 5
    m.padWithTriangles(@[vec3(10, 0, 0), vec3(20, 0, 0)])
    check delaunayFlipCoplanar(m)
    var hasCd = false
    for f in m.faces:
      let n = f.verts.len
      for i in 0..<n:
        let (u, v) = (f.verts[i], f.verts[(i + 1) mod n])
        if (u == 2 and v == 3) or (u == 3 and v == 2):
          hasCd = true
    check hasCd

  test "does not flip when the quad is not Delaunay":
    var m = newPolyMesh()
    for p in [vec3(-1, 0, 0), vec3(1, 0, 0), vec3(0, -1, 0), vec3(0, 2, 0)]:
      discard m.addVert(p)
    discard m.addFace(@[0, 1, 2], 0, none(string))
    discard m.addFace(@[1, 0, 3], 0, none(string))
    m.faces[0].lineage = 5
    m.faces[1].lineage = 5
    m.padWithTriangles(@[vec3(10, 0, 0), vec3(20, 0, 0)])
    check not delaunayFlipCoplanar(m)

proc gridMesh(n: int): PolyMesh =
  result = newPolyMesh()
  for j in 0..n:
    for i in 0..n:
      discard result.addVert(vec3(float(i), float(j), 0))
  let w = n + 1
  for j in 0..<n:
    for i in 0..<n:
      let a = j * w + i
      let b = a + 1
      let c = a + w + 1
      let d = a + w
      discard result.addFace(@[a, b, c], 0, none(string))
      discard result.addFace(@[a, c, d], 0, none(string))

proc totalArea(m: PolyMesh): float =
  for fi in 0..<m.faces.len:
    result += m.faceArea(fi)

suite "boolean coplanar simplification":
  test "small meshes are rejected":
    var m = makeBox(1.0, 1.0, 1.0, 0)
    check not simplifyCoplanarMesh(m, noFrozen())

  test "collapses a coplanar grid without flipping faces":
    var m = gridMesh(4)
    check m.faces.len == 32
    let areaBefore = totalArea(m)
    check simplifyCoplanarMesh(m, noFrozen())
    check m.faces.len < 32
    let areaAfter = totalArea(m)
    check areaAfter > 0.0
    check areaAfter <= areaBefore + 1e-9
    for fi in 0..<m.faces.len:
      let n = m.faceNormal(fi)
      check n.z > 0.9
      check n.lenSq() > 0.5
    check compute(m).components == 1

  test "frozen vertices block every collapse":
    var m = gridMesh(4)
    var keys: seq[array[3, uint64]] = @[]
    for v in m.verts:
      keys.add frozenKey(v)
    keys.sort(cmpKey3)
    let before = m.faces.len
    check not simplifyCoplanarMesh(m, Frozen(keys: keys, edges: @[]))
    check m.faces.len == before

proc crackedPair(): PolyMesh =
  result = newPolyMesh()
  discard result.addVert(vec3(0, 0, 0)) # 0
  discard result.addVert(vec3(1, 0, 0)) # 1
  discard result.addVert(vec3(0, 1, 0)) # 2
  discard result.addVert(vec3(1 + 1e-6, 0, 0)) # 3
  discard result.addVert(vec3(1e-6, 0, 0)) # 4
  discard result.addVert(vec3(0, -1, 0)) # 5
  discard result.addFace(@[0, 1, 2], 0, none(string))
  discard result.addFace(@[3, 4, 5], 0, none(string))

suite "boolean seam micro-edge repair":
  test "closed mesh is unchanged":
    var cube = makeBox(1.0, 1.0, 1.0, 0)
    let before = cube.faces
    repairSeamMicroEdges(cube, noFrozen())
    check cube.faces == before

  test "merges near-coincident boundary vertices":
    var m = crackedPair()
    repairSeamMicroEdges(m, noFrozen())
    for f in m.faces:
      check 3 notin f.verts
      check 4 notin f.verts

  test "frozen vertices are not merged":
    var m = crackedPair()
    var keys: seq[array[3, uint64]] = @[]
    for v in m.verts:
      keys.add frozenKey(v)
    keys.sort(cmpKey3)
    repairSeamMicroEdges(m, Frozen(keys: keys, edges: @[]))
    var seen3 = false
    var seen4 = false
    for f in m.faces:
      if 3 in f.verts: seen3 = true
      if 4 in f.verts: seen4 = true
    check seen3
    check seen4

suite "boolean assembly":
  test "assembles a box from emitted triangles":
    let box = makeBox(1.0, 1.0, 1.0, 0)
    var outTris: seq[OutTri] = @[]
    for fi in 0..<box.faces.len:
      let f = box.faces[fi]
      for tri in box.triangulateFace(fi):
        outTris.add OutTri(
          v: [box.verts[tri[0]], box.verts[tri[1]], box.verts[tri[2]]],
          tagIdx: 0,
          lineage: f.lineage,
          matId: f.matId,
          surface: f.surface,
        )
    let tagTable = @[@["top"]]
    let (m, bad) = assembleCleanMesh(outTris, tagTable, 42'u32, noFrozen())
    check bad == 0
    check m.faces.len == 12
    check abs(m.signedVolume() - 1.0) < 1e-9
    for f in m.faces:
      check f.opId == 42'u32
      check f.tags == @["top"]

  test "opposing duplicates cancel":
    let outTris = @[
      OutTri(v: [vec3(0, 0, 0), vec3(1, 0, 0), vec3(0, 1, 0)], lineage: 1),
      OutTri(v: [vec3(0, 0, 0), vec3(0, 1, 0), vec3(1, 0, 0)], lineage: 2),
    ]
    let (m, _) = assembleCleanMesh(outTris, @[], 0'u32, noFrozen())
    check m.faces.len == 0

  test "an open triangle keeps a positive bad count":
    let outTris = @[
      OutTri(v: [vec3(0, 0, 0), vec3(1, 0, 0), vec3(0, 1, 0)], lineage: 1),
    ]
    let (m, bad) = assembleCleanMesh(outTris, @[], 0'u32, noFrozen())
    check bad > 0
    check m.faces.len == 1

suite "boolean tool perturbation":
  test "similarity transform of an analytic plane":
    let p = plane(vec3(0, 0, 1), Vec3Z)
    let t = p.similarityTransformed(vec3(0, 0, 0), 2.0, none(array[3, array[3, float]]),
      vec3(1, 0, 0))
    check t.isSome
    check t.get.planeOrigin == vec3(1, 0, 2)
    check t.get.planeNormal == Vec3Z

  test "perturbs vertices and surfaces together":
    let b = makeBox(1.0, 1.0, 1.0, 0)
    var bp = b
    perturbTool(b, 0, bp)
    let c = bp.aabb().center()
    check abs(c.x - 1.37e-5) < 1e-12
    check abs(c.y + 2.11e-5) < 1e-12
    check abs(c.z - 1.73e-5) < 1e-12
    let sz = bp.aabb().size()
    check abs(sz.x - (1.0 + 1.9e-5)) < 1e-12
    check bp.surfaces.len == b.surfaces.len
    check bp.surfaces[0].planeOrigin != b.surfaces[0].planeOrigin

proc booleanOnce(a, b: PolyMesh, op: BoolOp): (PolyMesh, int) =
  let aRef = new(PolyMesh)
  aRef[] = a
  var prep = withFaces(aRef, b, identityNormFrame(), none(LocalPatch))
  prep.run(b, op, none(string), 0'u32)

suite "boolean end to end":
  test "box union, difference and intersect":
    let a = makeBox(2.0, 2.0, 2.0, 0)
    let b = makeBox(1.0, 1.0, 1.0, 0)
    let (u, uBad) = booleanOnce(a, b, boUnion)
    check uBad == 0
    let ui = compute(u)
    check ui.watertight
    check abs(ui.volume - 8.0) < 1e-9

    let (d, dBad) = booleanOnce(a, b, boDifference)
    check dBad == 0
    let di = compute(d)
    check di.watertight
    check abs(di.volume - 7.0) < 1e-9

    let (x, xBad) = booleanOnce(a, b, boIntersect)
    check xBad == 0
    let xi = compute(x)
    check xi.watertight
    check abs(xi.volume - 1.0) < 1e-9

  test "disjoint union keeps two components":
    let a = makeBox(1.0, 1.0, 1.0, 0)
    var b = makeBox(1.0, 1.0, 1.0, 0)
    b.translate(vec3(10, 0, 0))
    let (u, uBad) = booleanOnce(a, b, boUnion)
    check uBad == 0
    let ui = compute(u)
    check ui.watertight
    check ui.components == 2
    check abs(ui.volume - 2.0) < 1e-9

suite "boolean public entry points":
  test "box union, difference and intersect":
    let a = makeBox(2.0, 2.0, 2.0, 0)
    let b = makeBox(1.0, 1.0, 1.0, 0)
    let ui = compute(booleanOp(a, b, boUnion))
    check ui.watertight
    check abs(ui.volume - 8.0) < 1e-9
    let di = compute(booleanOp(a, b, boDifference))
    check di.watertight
    check abs(di.volume - 7.0) < 1e-9
    let xi = compute(booleanOp(a, b, boIntersect))
    check xi.watertight
    check abs(xi.volume - 1.0) < 1e-9

  test "disjoint and empty operands":
    let a = makeBox(1.0, 1.0, 1.0, 0)
    var b = makeBox(1.0, 1.0, 1.0, 0)
    b.translate(vec3(10, 0, 0))
    let ui = compute(booleanOp(a, b, boUnion))
    check ui.components == 2
    check abs(ui.volume - 2.0) < 1e-9
    let empty = newPolyMesh()
    check abs(compute(booleanOp(empty, a, boUnion)).volume - 1.0) < 1e-9
    check booleanOp(empty, a, boDifference).faces.len == 0
    check booleanOp(empty, a, boIntersect).faces.len == 0
    check booleanOp(a, empty, boDifference).faces.len > 0

  test "touching union":
    let a = makeBox(1.0, 1.0, 1.0, 0)
    var b = makeBox(1.0, 1.0, 1.0, 0)
    b.translate(vec3(1, 0, 0))
    let ui = compute(booleanOp(a, b, boUnion))
    check ui.watertight
    check abs(ui.volume - 2.0) < 1e-9

  test "batch folds tools":
    let a = makeBox(4.0, 4.0, 4.0, 0)
    let t1 = makeBox(1.0, 1.0, 10.0, 0)
    var t2 = makeBox(1.0, 1.0, 10.0, 0)
    t2.translate(vec3(1, 1, 0))
    let inv = compute(booleanBatch(a, @[t1, t2], boDifference))
    check inv.watertight
    # Two through-holes of 1x1x4 each (reference: 55.99985); retries allow ~1e-4 drift.
    check abs(inv.volume - 56.0) < 1e-3
