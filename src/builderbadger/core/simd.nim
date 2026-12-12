## 4-lane `f32` SIMD abstraction (`F32x4` + `Mask32x4`).
##
## Port of `drawingbadger-core/src/simd.rs` using the aligned scalar fallback backend:
## results are bit-identical to the vector backends.

type
  F32x4* = object
    data*: array[4, float32]
  Mask32x4* = object
    mask*: array[4, bool]

func splat*(v: float32): F32x4 =
  F32x4(data: [v, v, v, v])

func newF32x4*(a, b, c, d: float32): F32x4 =
  F32x4(data: [a, b, c, d])

func loadSlice*(s: openArray[float32]): F32x4 =
  doAssert s.len >= 4
  F32x4(data: [s[0], s[1], s[2], s[3]])

func storeSlice*(self: F32x4, dst: var openArray[float32]) =
  doAssert dst.len >= 4
  dst[0] = self.data[0]
  dst[1] = self.data[1]
  dst[2] = self.data[2]
  dst[3] = self.data[3]

func toArray*(self: F32x4): array[4, float32] =
  self.data

func addV*(self, rhs: F32x4): F32x4 =
  F32x4(data: [
    self.data[0] + rhs.data[0], self.data[1] + rhs.data[1],
    self.data[2] + rhs.data[2], self.data[3] + rhs.data[3],
  ])

func subV*(self, rhs: F32x4): F32x4 =
  F32x4(data: [
    self.data[0] - rhs.data[0], self.data[1] - rhs.data[1],
    self.data[2] - rhs.data[2], self.data[3] - rhs.data[3],
  ])

func mulV*(self, rhs: F32x4): F32x4 =
  F32x4(data: [
    self.data[0] * rhs.data[0], self.data[1] * rhs.data[1],
    self.data[2] * rhs.data[2], self.data[3] * rhs.data[3],
  ])

## Rust `f32::min` lane semantics: a NaN operand yields the other lane.
func laneMin(a, b: float32): float32 =
  if a != a: b
  elif b != b: a
  elif a < b: a
  else: b

## Rust `f32::max` lane semantics: a NaN operand yields the other lane.
func laneMax(a, b: float32): float32 =
  if a != a: b
  elif b != b: a
  elif a > b: a
  else: b

func min*(self, rhs: F32x4): F32x4 =
  F32x4(data: [
    laneMin(self.data[0], rhs.data[0]),
    laneMin(self.data[1], rhs.data[1]),
    laneMin(self.data[2], rhs.data[2]),
    laneMin(self.data[3], rhs.data[3]),
  ])

func max*(self, rhs: F32x4): F32x4 =
  F32x4(data: [
    laneMax(self.data[0], rhs.data[0]),
    laneMax(self.data[1], rhs.data[1]),
    laneMax(self.data[2], rhs.data[2]),
    laneMax(self.data[3], rhs.data[3]),
  ])

func ge*(self, rhs: F32x4): Mask32x4 =
  Mask32x4(mask: [
    self.data[0] >= rhs.data[0], self.data[1] >= rhs.data[1],
    self.data[2] >= rhs.data[2], self.data[3] >= rhs.data[3],
  ])

func gt*(self, rhs: F32x4): Mask32x4 =
  Mask32x4(mask: [
    self.data[0] > rhs.data[0], self.data[1] > rhs.data[1],
    self.data[2] > rhs.data[2], self.data[3] > rhs.data[3],
  ])

func lt*(self, rhs: F32x4): Mask32x4 =
  Mask32x4(mask: [
    self.data[0] < rhs.data[0], self.data[1] < rhs.data[1],
    self.data[2] < rhs.data[2], self.data[3] < rhs.data[3],
  ])

func select*(mask: Mask32x4, ifTrue, ifFalse: F32x4): F32x4 =
  F32x4(data: [
    (if mask.mask[0]: ifTrue.data[0] else: ifFalse.data[0]),
    (if mask.mask[1]: ifTrue.data[1] else: ifFalse.data[1]),
    (if mask.mask[2]: ifTrue.data[2] else: ifFalse.data[2]),
    (if mask.mask[3]: ifTrue.data[3] else: ifFalse.data[3]),
  ])

func maskAnd*(self, rhs: Mask32x4): Mask32x4 =
  Mask32x4(mask: [
    self.mask[0] and rhs.mask[0], self.mask[1] and rhs.mask[1],
    self.mask[2] and rhs.mask[2], self.mask[3] and rhs.mask[3],
  ])

func maskOr*(self, rhs: Mask32x4): Mask32x4 =
  Mask32x4(mask: [
    self.mask[0] or rhs.mask[0], self.mask[1] or rhs.mask[1],
    self.mask[2] or rhs.mask[2], self.mask[3] or rhs.mask[3],
  ])

func any*(self: Mask32x4): bool =
  self.mask[0] or self.mask[1] or self.mask[2] or self.mask[3]

func bitmask*(self: Mask32x4): uint8 =
  (if self.mask[0]: 1'u8 else: 0'u8) or
    (if self.mask[1]: 2'u8 else: 0'u8) or
    (if self.mask[2]: 4'u8 else: 0'u8) or
    (if self.mask[3]: 8'u8 else: 0'u8)

## `[base, base + step, base + 2*step, base + 3*step]`.
func stepFrom*(base, step: float32): F32x4 =
  newF32x4(base, base + step, base + step * 2.0'f32, base + step * 3.0'f32)

func clamp*(self, lo, hi: F32x4): F32x4 =
  self.max(lo).min(hi)

func `+`*(a, b: F32x4): F32x4 = a.addV(b)
func `-`*(a, b: F32x4): F32x4 = a.subV(b)
func `*`*(a, b: F32x4): F32x4 = a.mulV(b)
