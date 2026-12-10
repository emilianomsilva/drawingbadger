## Minimal f64 3D vector & transform math (zero dependencies, deterministic).
##
## Port of `sculta-core/src/math.rs`.

import std/math

type
  Vec3* = object
    x*, y*, z*: float
  Aabb* = object
    min*, max*: Vec3

const
  Vec3Zero* = Vec3(x: 0.0, y: 0.0, z: 0.0)
  Vec3X* = Vec3(x: 1.0, y: 0.0, z: 0.0)
  Vec3Y* = Vec3(x: 0.0, y: 1.0, z: 0.0)
  Vec3Z* = Vec3(x: 0.0, y: 0.0, z: 1.0)

func vec3*(x, y, z: float): Vec3 =
  Vec3(x: x, y: y, z: z)

func fromArray*(a: array[3, float]): Vec3 =
  Vec3(x: a[0], y: a[1], z: a[2])

func toArray*(v: Vec3): array[3, float] =
  [v.x, v.y, v.z]

func toF32Array*(v: Vec3): array[3, float32] =
  [float32(v.x), float32(v.y), float32(v.z)]

# Rust's `f64::min`/`max` return the other operand when one is NaN.
# Nim's generic min/max do not have that symmetry, so keep the Rust behaviour.
func fmin*(a, b: float): float =
  if a.isNaN: b
  elif b.isNaN: a
  elif a < b: a
  else: b

func fmax*(a, b: float): float =
  if a.isNaN: b
  elif b.isNaN: a
  elif a > b: a
  else: b

func `+`*(a, b: Vec3): Vec3 =
  Vec3(x: a.x + b.x, y: a.y + b.y, z: a.z + b.z)

func `-`*(a, b: Vec3): Vec3 =
  Vec3(x: a.x - b.x, y: a.y - b.y, z: a.z - b.z)

func `*`*(v: Vec3, s: float): Vec3 =
  Vec3(x: v.x * s, y: v.y * s, z: v.z * s)

func `*`*(s: float, v: Vec3): Vec3 =
  v * s

func `/`*(v: Vec3, s: float): Vec3 =
  Vec3(x: v.x / s, y: v.y / s, z: v.z / s)

func `-`*(v: Vec3): Vec3 =
  Vec3(x: -v.x, y: -v.y, z: -v.z)

func dot*(a, b: Vec3): float =
  a.x * b.x + a.y * b.y + a.z * b.z

func cross*(a, b: Vec3): Vec3 =
  Vec3(
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  )

func lenSq*(v: Vec3): float =
  v.dot(v)

func len*(v: Vec3): float =
  sqrt(v.lenSq())

func normalized*(v: Vec3): Vec3 =
  let l = v.len()
  if l > 1e-15: v / l else: Vec3Zero

func lerp*(a, b: Vec3, t: float): Vec3 =
  a + (b - a) * t

func min*(a, b: Vec3): Vec3 =
  Vec3(x: fmin(a.x, b.x), y: fmin(a.y, b.y), z: fmin(a.z, b.z))

func max*(a, b: Vec3): Vec3 =
  Vec3(x: fmax(a.x, b.x), y: fmax(a.y, b.y), z: fmax(a.z, b.z))

func isFinite*(x: float): bool =
  not x.isNaN and x != Inf and x != NegInf

func isFinite*(v: Vec3): bool =
  v.x.isFinite and v.y.isFinite and v.z.isFinite

## IEEE total order, matching Rust's `f64::total_cmp`.
func totalKey*(x: float): uint64 =
  let bits = cast[uint64](x) # IEEE bit reinterpretation, not type punning.
  if (bits and (1'u64 shl 63)) != 0:
    not bits
  else:
    bits or (1'u64 shl 63)

func totalCmp*(a, b: float): int =
  let ka = totalKey(a)
  let kb = totalKey(b)
  if ka < kb: -1
  elif ka > kb: 1
  else: 0

# Rust's `f64::to_radians` is `self * (PI / 180.0)`; keep the same order.
func toRadians*(deg: float): float =
  deg * (PI / 180.0)

func rotateX*(v: Vec3, rad: float): Vec3 =
  let (s, c) = (sin(rad), cos(rad))
  Vec3(x: v.x, y: v.y * c - v.z * s, z: v.y * s + v.z * c)

func rotateY*(v: Vec3, rad: float): Vec3 =
  let (s, c) = (sin(rad), cos(rad))
  Vec3(x: v.x * c + v.z * s, y: v.y, z: -v.x * s + v.z * c)

func rotateZ*(v: Vec3, rad: float): Vec3 =
  let (s, c) = (sin(rad), cos(rad))
  Vec3(x: v.x * c - v.y * s, y: v.x * s + v.y * c, z: v.z)

func splat*(v: float): Vec3 =
  Vec3(x: v, y: v, z: v)

func rotateEulerXyzDeg*(v: Vec3, rx, ry, rz: float): Vec3 =
  v.rotateX(toRadians(rx)).rotateY(toRadians(ry)).rotateZ(toRadians(rz))

## Precompute the 3x3 rotation matrix equivalent to `rotateEulerXyzDeg`
## (`Rz * Ry * Rx`) so bulk vertex transforms compute `sin`/`cos` 3 times
## total instead of 3 times per vertex.
func eulerXyzDegMatrix*(rx, ry, rz: float): array[3, array[3, float]] =
  let (sx, cx) = (sin(toRadians(rx)), cos(toRadians(rx)))
  let (sy, cy) = (sin(toRadians(ry)), cos(toRadians(ry)))
  let (sz, cz) = (sin(toRadians(rz)), cos(toRadians(rz)))
  [
    [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
    [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
    [-sy, cy * sx, cy * cx],
  ]

func mulMat3*(v: Vec3, m: array[3, array[3, float]]): Vec3 =
  Vec3(
    x: m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
    y: m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
    z: m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
  )

# ---------------------------------------------------------------------------
# Aabb
# ---------------------------------------------------------------------------

func emptyAabb*(): Aabb =
  Aabb(
    min: Vec3(x: Inf, y: Inf, z: Inf),
    max: Vec3(x: NegInf, y: NegInf, z: NegInf),
  )

proc includePoint*(a: var Aabb, p: Vec3) =
  a.min = a.min.min(p)
  a.max = a.max.max(p)

func isValid*(a: Aabb): bool =
  a.min.x <= a.max.x and a.min.y <= a.max.y and a.min.z <= a.max.z

func size*(a: Aabb): Vec3 =
  if a.isValid: a.max - a.min else: Vec3Zero

func center*(a: Aabb): Vec3 =
  if a.isValid: (a.min + a.max) * 0.5 else: Vec3Zero

func overlaps*(a, b: Aabb, eps: float): bool =
  a.min.x <= b.max.x + eps and
    a.max.x >= b.min.x - eps and
    a.min.y <= b.max.y + eps and
    a.max.y >= b.min.y - eps and
    a.min.z <= b.max.z + eps and
    a.max.z >= b.min.z - eps
