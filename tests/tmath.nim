import std/unittest
import builderbadger/core/vecmath

suite "Vec3":
  test "dot and cross":
    let a = vec3(1, 2, 3)
    let b = vec3(4, 5, 6)
    check a.dot(b) == 32.0
    check a.cross(b) == vec3(-3, 6, -3)

  test "length and normalization":
    check vec3(3, 4, 0).len() == 5.0
    check vec3(3, 4, 0).normalized() == vec3(0.6, 0.8, 0.0)
    check vec3(0, 0, 0).normalized() == Vec3Zero

  test "rotation preserves length":
    let v = vec3(1, 2, 3)
    check abs(v.rotateX(0.7).len() - v.len()) < 1e-12
    check abs(v.rotateY(0.7).len() - v.len()) < 1e-12
    check abs(v.rotateZ(0.7).len() - v.len()) < 1e-12

  test "euler matrix matches chained rotations":
    let v = vec3(0.3, -1.2, 2.5)
    let chained = v.rotateEulerXyzDeg(10, 20, 30)
    let matrix = v.mulMat3(eulerXyzDegMatrix(10, 20, 30))
    check abs(chained.x - matrix.x) < 1e-12
    check abs(chained.y - matrix.y) < 1e-12
    check abs(chained.z - matrix.z) < 1e-12

  test "operators":
    check vec3(1, 2, 3) + vec3(1, 1, 1) == vec3(2, 3, 4)
    check vec3(1, 2, 3) - vec3(1, 1, 1) == vec3(0, 1, 2)
    check vec3(1, 2, 3) * 2.0 == vec3(2, 4, 6)
    check 2.0 * vec3(1, 2, 3) == vec3(2, 4, 6)
    check -vec3(1, 2, 3) == vec3(-1, -2, -3)

  test "fmin/fmax follow Rust NaN semantics":
    check fmin(NaN, 1.0) == 1.0
    check fmin(1.0, NaN) == 1.0
    check fmax(NaN, 1.0) == 1.0
    check fmax(1.0, NaN) == 1.0

suite "Aabb":
  test "empty is invalid":
    let a = emptyAabb()
    check not a.isValid
    check a.size() == Vec3Zero

  test "include computes bounds":
    var a = emptyAabb()
    a.includePoint(vec3(1, 2, 3))
    a.includePoint(vec3(-1, 5, 0))
    check a.isValid
    check a.min == vec3(-1, 2, 0)
    check a.max == vec3(1, 5, 3)
    check a.size() == vec3(2, 3, 3)
    check a.center() == vec3(0, 3.5, 1.5)

  test "overlaps with epsilon":
    let a = Aabb(min: vec3(0, 0, 0), max: vec3(1, 1, 1))
    let b = Aabb(min: vec3(1.05, 0, 0), max: vec3(2, 1, 1))
    check not a.overlaps(b, 0.0)
    check a.overlaps(b, 0.1)
