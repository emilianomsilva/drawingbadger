import std/[math, unittest]
import builderbadger/core/[bvh4, vecmath]

func distSq(a, b: Aabb): float =
  let dx = max(max(a.min.x - b.max.x, b.min.x - a.max.x), 0.0)
  let dy = max(max(a.min.y - b.max.y, b.min.y - a.max.y), 0.0)
  let dz = max(max(a.min.z - b.max.z, b.min.z - a.max.z), 0.0)
  dx * dx + dy * dy + dz * dz

func rayBoxT(origin, dir: Vec3, bb: Aabb): float =
  var tmin = 0.0
  var tmax = Inf
  for (o, d, lo, hi) in [
    (origin.x, dir.x, bb.min.x, bb.max.x),
    (origin.y, dir.y, bb.min.y, bb.max.y),
    (origin.z, dir.z, bb.min.z, bb.max.z),
  ]:
    if abs(d) < 1e-15:
      if o < lo or o > hi:
        return Inf
    else:
      let inv = 1.0 / d
      var t0 = (lo - o) * inv
      var t1 = (hi - o) * inv
      if t0 > t1:
        swap(t0, t1)
      tmin = max(tmin, t0)
      tmax = min(tmax, t1)
      if tmin > tmax:
        return Inf
  tmin

proc sampleBoxes(n: int): seq[Aabb] =
  for i in 0..<n:
    let x = float((i * 37) mod 29) * 0.5 - 7.0
    let y = float((i * 53) mod 31) * 0.5 - 7.5
    let z = float((i * 71) mod 23) * 0.5 - 5.5
    result.add(Aabb(min: vec3(x, y, z), max: vec3(x + 0.45, y + 0.35, z + 0.55)))

suite "bvh4":
  test "outward f32 rounding encloses exact f64 across scales":
    let samples = [
      0.0, -0.0, 1.0e-300, -1.0e-300, 1.0e-45, -1.0e-45,
      1.0 / 3.0, -1.0 / 3.0, PI, -PI, 1.0e20, -1.0e20, 1.0e60, -1.0e60,
    ]
    for v in samples:
      let lo = float(f64ToF32Down(v))
      let hi = float(f64ToF32Up(v))
      check lo <= v
      check hi >= v

  test "overlap and closest match brute force":
    let boxes = sampleBoxes(97)
    let bvh = build(
      boxes.len,
      proc(i: int): Aabb = boxes[i],
      proc(i: int): Vec3 = boxes[i].min + boxes[i].max,
    )
    let q = Aabb(min: vec3(-2.1, -1.8, -3.0), max: vec3(3.2, 2.4, 1.7))
    var cands: seq[uint32] = @[]
    bvh.queryAabb(q, 1e-4, cands)
    for i, bb in boxes:
      if bb.overlaps(q, 1e-4):
        var found = false
        for c in cands:
          if c == uint32(i):
            found = true
            break
        check found

    let probe = Aabb(min: vec3(4.123, -3.456, 2.789), max: vec3(4.123, -3.456, 2.789))
    var exactBest = Inf
    for bb in boxes:
      exactBest = min(exactBest, distSq(probe, bb))
    var bvhBest = Inf
    discard bvh.traverseClosest(probe, bvhBest, false,
      proc(leaf: openArray[uint32], best: var float): bool =
        for idx in leaf:
          let d2 = distSq(probe, boxes[int(idx)])
          if d2 < best:
            best = d2
        false)
    check abs(bvhBest - exactBest) <= 1e-12

  test "ray traversal matches brute force":
    var boxes: seq[Aabb] = @[]
    for i in 0..<50:
      let x = float(i) * 2.0
      boxes.add(Aabb(min: vec3(x, -1, -1), max: vec3(x + 1, 1, 1)))
    let bvh = build(
      boxes.len,
      proc(i: int): Aabb = boxes[i],
      proc(i: int): Vec3 = boxes[i].min + boxes[i].max,
    )
    let origin = vec3(-5.0, 0.2, 0.1)
    let dir = vec3(1.0, 0.0, 0.0)
    var bestT = Inf
    bvh.traverseRayOrdered(origin, dir, 0.0, bestT,
      proc(leaf: openArray[uint32], best: var float) =
        for idx in leaf:
          let t = rayBoxT(origin, dir, boxes[int(idx)])
          if t < best:
            best = t)
    var exact = Inf
    for bb in boxes:
      exact = min(exact, rayBoxT(origin, dir, bb))
    check abs(bestT - exact) < 1e-12

  test "empty tree":
    let bvh = build(0, proc(i: int): Aabb = emptyAabb(), proc(i: int): Vec3 = Vec3Zero)
    check bvh.isEmpty
    var cands: seq[uint32] = @[]
    bvh.queryAabb(Aabb(min: Vec3Zero, max: Vec3Zero), 0.0, cands)
    check cands.len == 0
