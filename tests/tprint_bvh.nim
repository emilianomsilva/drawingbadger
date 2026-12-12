## Triangle BVH raycast / closest-point / AABB queries.
##
## Ported from `drawingbadger-print/src/bvh.rs` tests.

import std/[math, options, unittest]

import builderbadger/core/[mesh, primitives, vecmath]
import builderbadger/print/bvh

suite "bvh":
  test "raycast axes and skip face":
    let m = makeBox(20.0, 10.0, 6.0, 1)
    let tree = buildTriBvh(m)
    check tree.len == 12
    check not tree.isEmpty
    var topFi = -1
    for fi in 0..<m.faces.len:
      if m.faceNormal(fi).z > 0.9:
        topFi = fi
        break
    check topFi >= 0
    let hit = tree.raycast(vec3(0.0, 0.0, 2.999),
      vec3(0.0, 0.0, -1.0), some(topFi))
    check hit.isSome
    check abs(hit.get.t - 5.999) < 1e-6
    check hit.get.normal.z < -0.9
    let hx = tree.raycast(vec3(-9.99, 0.0, 0.0),
      vec3(1.0, 0.0, 0.0), none(int))
    check hx.isSome
    check abs(hx.get.t - 19.99) < 1e-6
    let hy = tree.raycast(vec3(0.0, 10.0, 0.0),
      vec3(0.0, -1.0, 0.0), none(int))
    check hy.isSome
    check abs(hy.get.t - 5.0) < 1e-6
    let hObl = tree.raycast(vec3(-20.0, -20.0, -20.0),
      vec3(1.0, 1.0, 1.0), none(int))
    check hObl.isSome
    check hObl.get.t > 0.0

  test "concave ngon and closest point":
    let outer: seq[(float, float)] = @[
      (0.0, 0.0), (20.0, 0.0), (20.0, 6.0),
      (6.0, 6.0), (6.0, 20.0), (0.0, 20.0)]
    let lMesh = makeExtrude2d(outer, 0.0, 10.0, 1)
    let tree = buildTriBvh(lMesh)
    check tree.len >= 16
    check tree.raycast(vec3(15.0, 15.0, 5.0),
      vec3(0.0, 0.0, 1.0), none(int)).isNone
    let hit = tree.raycast(vec3(3.0, 15.0, 10.1),
      vec3(0.0, 0.0, -1.0), none(int))
    check hit.isSome
    check abs(hit.get.t - 0.1) < 1e-6
    let dist = tree.surfaceDistance(vec3(10.0, 10.0, 5.0))
    check dist.isSome
    check abs(dist.get - 4.0) < 1e-6
    var hits: seq[int] = @[]
    tree.queryAabb(Aabb(min: vec3(0.0, 0.0, 0.0),
      max: vec3(7.0, 7.0, 10.0)), 1e-4, hits)
    check hits.len > 0

  test "query AABB negative eps and deep overflow":
    let m = makeBox(10.0, 10.0, 10.0, 1)
    let tree = buildTriBvh(m)
    let q = Aabb(min: vec3(-6.0, -6.0, -6.0),
      max: vec3(6.0, 6.0, 6.0))
    var hits: seq[int] = @[]
    tree.queryAabb(q, -0.5, hits)
    check hits.len == 12
    tree.queryAabb(q, -7.0, hits)
    check hits.len == 0
    tree.queryAabb(q, NaN, hits)
    check hits.len == 0
    var deep = newPolyMesh()
    for i in 0..<200:
      let x = -pow(2.0, float(200 - i))
      let v0 = deep.addVert(vec3(x, 0.0, 0.0))
      let v1 = deep.addVert(vec3(x, 1.0, 0.0))
      let v2 = deep.addVert(vec3(x, 0.0, 1.0))
      discard deep.addFace(@[v0, v1, v2], 1, none(string))
    let deepTree = buildTriBvh(deep)
    check deepTree.len == 200
    deepTree.queryAabb(deepTree.rootAabb, 1.0, hits)
    check hits.len == 200

  test "closest point on empty and invalid inputs":
    let emptyTree = buildTriBvh(newPolyMesh())
    check emptyTree.isEmpty
    check emptyTree.closestPoint(vec3(1.0, 2.0, 3.0)).isNone
    check emptyTree.raycast(vec3(0.0, 0.0, 0.0),
      vec3(0.0, 0.0, -1.0), none(int)).isNone
