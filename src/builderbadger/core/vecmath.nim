## Minimal f64 3D vector & transform math (zero dependencies, deterministic).
##
## Port of `drawingbadger-core/src/math.rs`.

import std/[algorithm, math, strutils]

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

## Rust `Display` for `f64`: shortest round-trip digits in plain decimal
## notation (no exponent), integers without a trailing `.0`, and `inf`/`-inf`/
## `NaN` for non-finite values. Used so error text matches the Rust reference.
func rustFloat*(x: float): string =
  if x != x:
    return "NaN"
  if x == Inf:
    return "inf"
  if x == NegInf:
    return "-inf"
  var s = $x
  if 'e' in s or 'E' in s:
    let ePos = max(s.find('e'), s.find('E'))
    let mant = s[0..<ePos]
    var exp = 0
    try:
      exp = parseInt(s[ePos + 1..^1])
    except ValueError:
      return s
    var neg = false
    var m = mant
    if m.len > 0 and m[0] == '-':
      neg = true
      m = m[1..^1]
    var digits = ""
    var dotPos = -1
    for ch in m:
      if ch == '.':
        dotPos = digits.len
      else:
        digits.add ch
    if dotPos == -1:
      dotPos = digits.len
    let newDot = dotPos + exp
    var r = ""
    if newDot <= 0:
      r = "0." & repeat('0', -newDot) & digits
    elif newDot >= digits.len:
      r = digits & repeat('0', newDot - digits.len)
    else:
      r = digits[0..<newDot] & "." & digits[newDot..^1]
    if neg:
      r = "-" & r
    return r
  if s.endsWith(".0"):
    s = s[0..^3]
  s

## Rust `Display` for `f32`: shortest decimal that round-trips the `f32`,
## in plain notation without a trailing `.0` (`20`, `2.5`, `0.1`).
func rustF32*(x: float32): string =
  if x != x:
    return "NaN"
  if x == Inf:
    return "inf"
  if x == NegInf:
    return "-inf"
  if x == 0.0'f32:
    return if (cast[uint32](x) shr 31) == 0'u32: "0" else: "-0"
  var s = ""
  for prec in 1..9:
    s = formatFloat(float(x), ffScientific, prec - 1)
    if cast[uint32](float32(parseFloat(s))) == cast[uint32](x):
      break
  # Expand any exponent to plain decimal (as in `rustFloat`).
  let ePos = s.find('e')
  if ePos < 0:
    return s
  let mant = s[0..<ePos]
  var exp = 0
  try:
    exp = parseInt(s[ePos + 1..^1])
  except ValueError:
    return s
  var neg = false
  var m = mant
  if m.len > 0 and m[0] == '-':
    neg = true
    m = m[1..^1]
  var digits = ""
  var dotPos = -1
  for ch in m:
    if ch == '.':
      dotPos = digits.len
    else:
      digits.add ch
  if dotPos == -1:
    dotPos = digits.len
  let newDot = dotPos + exp
  var r = ""
  if newDot <= 0:
    r = "0." & repeat('0', -newDot) & digits
  elif newDot >= digits.len:
    r = digits & repeat('0', newDot - digits.len)
  else:
    r = digits[0..<newDot] & "." & digits[newDot..^1]
  if neg:
    r = "-" & r
  r

## Rust `LowerExp` formatting (`{:.prec$e}`): fixed-precision mantissa and a
## bare exponent (`1.000000e-6`, no `+`, no zero padding). Uppercase with
## `toUpperAscii` for Rust's `{:.prec$E}` form.
func rustExp*(x: float, prec: int): string =
  if x != x:
    return "NaN"
  if x == Inf:
    return "inf"
  if x == NegInf:
    return "-inf"
  let s = formatFloat(x, ffScientific, prec)
  let ePos = s.find('e')
  if ePos < 0:
    return s
  var exp = 0
  try:
    exp = parseInt(s[ePos + 1..^1])
  except ValueError:
    return s
  s[0..<ePos] & "e" & $exp

# ---------------------------------------------------------------------------
# Rust `slice::sort_unstable_by_key` (ipnsort) replica by u64 key
# ---------------------------------------------------------------------------
#
# Bit-exact parity for sort sites whose equal-key order feeds downstream
# floating-point sums or tie-breaking (ported from Rust 1.96
# `core::slice::sort::{unstable,shared}`): insertion sort up to 20
# elements, existing-run check, then ipn quicksort with
# small-sort-general at <= 32. Comparator outcomes depend only on the key
# sequence, so sorting decorated `(key, index)` items reproduces Rust's
# permutation exactly, ties included.

# Rust `slice::sort_unstable_by_key` (ipnsort) replica for half-edges
# ---------------------------------------------------------------------------
#
# The reference Catmull-Clark step sorts half-edges with
# `sort_unstable_by_key`. Within equal edge keys the resulting order feeds
# the edge-point FP sum, so bit-exact parity requires the same permutation
# Rust's ipnsort produces (insertion sort up to 20 elements, existing-run
# check, then ipn quicksort with small-sort-general at <= 32). Ported from
# Rust 1.96 `core::slice::sort::{unstable,shared}` (GPL-3.0-or-later /
# Apache-2.0, same license family as the oracle).

type
  U64KeyItem* = (uint64, uint32, uint32)

func ipnLess(a, b: U64KeyItem): bool =
  a[0] < b[0]

func ipnInsertTail(v: var seq[U64KeyItem], begin, tail: int) =
  if not ipnLess(v[tail], v[tail - 1]):
    return
  let tmp = v[tail]
  var sift = tail - 1
  var dst = tail
  while true:
    v[dst] = v[sift]
    dst = sift
    if sift == begin:
      break
    dec sift
    if not ipnLess(tmp, v[sift]):
      break
  v[dst] = tmp

func ipnInsertionSort(v: var seq[U64KeyItem], lo, hi, offset: int) =
  for tail in (lo + offset)..<hi:
    ipnInsertTail(v, lo, tail)

func ipnFindExistingRun(v: seq[U64KeyItem], lo, hi: int): (int, bool) =
  let len = hi - lo
  if len < 2:
    return (len, false)
  var runLen = 2
  let descending = ipnLess(v[lo + 1], v[lo])
  if descending:
    while runLen < len and ipnLess(v[lo + runLen], v[lo + runLen - 1]):
      inc runLen
  else:
    while runLen < len and not ipnLess(v[lo + runLen], v[lo + runLen - 1]):
      inc runLen
  (runLen, descending)

func ipnMedian3(v: seq[U64KeyItem], a, b, c: int): int =
  let x = ipnLess(v[a], v[b])
  let y = ipnLess(v[a], v[c])
  if x == y:
    let z = ipnLess(v[b], v[c])
    if z xor x: c else: b
  else:
    a

func ipnMedian3Rec(v: seq[U64KeyItem], a, b, c, n: int): int =
  var (a, b, c) = (a, b, c)
  if n * 8 >= 64:
    let n8 = n div 8
    a = ipnMedian3Rec(v, a, a + n8 * 4, a + n8 * 7, n8)
    b = ipnMedian3Rec(v, b, b + n8 * 4, b + n8 * 7, n8)
    c = ipnMedian3Rec(v, c, c + n8 * 4, c + n8 * 7, n8)
  ipnMedian3(v, a, b, c)

func ipnChoosePivot(v: seq[U64KeyItem], lo, hi: int): int =
  let len = hi - lo
  let lenDiv8 = len div 8
  let a = lo
  let b = lo + lenDiv8 * 4
  let c = lo + lenDiv8 * 7
  if len < 64:
    ipnMedian3(v, a, b, c)
  else:
    ipnMedian3Rec(v, a, b, c, lenDiv8)

## Lomuto branchless cyclic partition of the rest slice `v[s..<e]`
## against `pivot`; `rev` selects the `!is_less(b, a)` comparator the
## reference uses for the ancestor-equal path. Rest-frame port of Rust
## `partition_lomuto_branchless_cyclic` (gap value = first rest element).
func ipnPartitionLomutoCyclic(
    v: var seq[U64KeyItem], s, e: int, pivot: U64KeyItem, rev: bool): int =
  let len = e - s
  if len == 0:
    return 0
  var gapVal = v[s]
  var gapPos = s
  var right = s + 1
  var numLt = 0
  var rightIsGap = false
  template body() =
    let rightElem = if rightIsGap: gapVal else: v[right]
    let isLt = if rev: not ipnLess(pivot, rightElem) else: ipnLess(rightElem, pivot)
    let left = s + numLt
    v[gapPos] = v[left]
    v[left] = rightElem
    gapPos = if rightIsGap: -1 else: right
    numLt += int(isLt)
    if not rightIsGap:
      inc right
  let unrollEnd = s + len - 1
  while right < unrollEnd:
    body()
    body()
  while true:
    let isDone = right == s + len
    rightIsGap = isDone
    body()
    if isDone:
      break
  numLt

func ipnPartition(
    v: var seq[U64KeyItem], lo, hi, pivotPos: int, rev: bool): int =
  swap(v[lo], v[pivotPos])
  let pivot = v[lo]
  let numLt = ipnPartitionLomutoCyclic(v, lo + 1, hi, pivot, rev)
  swap(v[lo], v[lo + numLt])
  numLt

func ipnSiftDown(v: var seq[U64KeyItem], lo, hi, node: int) =
  let len = hi - lo
  var node = node
  while true:
    var child = 2 * (node - lo) + 1
    if child >= len:
      break
    if child + 1 < len and ipnLess(v[lo + child], v[lo + child + 1]):
      inc child
    if not ipnLess(v[node], v[lo + child]):
      break
    swap(v[node], v[lo + child])
    node = lo + child

func ipnHeapsort(v: var seq[U64KeyItem], lo, hi: int) =
  let len = hi - lo
  for i in countdown(len + len div 2 - 1, 0):
    let siftIdx =
      if i >= len:
        i - len
      else:
        swap(v[lo], v[lo + i])
        0
    ipnSiftDown(v, lo, lo + min(i, len), lo + siftIdx)

func ipnSort4Stable(
    src: seq[U64KeyItem], srcPos: int,
    dst: var seq[U64KeyItem], dstPos: int) =
  let c1 = ipnLess(src[srcPos + 1], src[srcPos])
  let c2 = ipnLess(src[srcPos + 3], src[srcPos + 2])
  let a = srcPos + int(c1)
  let b = srcPos + int(not c1)
  let c = srcPos + 2 + int(c2)
  let d = srcPos + 2 + int(not c2)
  let c3 = ipnLess(src[c], src[a])
  let c4 = ipnLess(src[d], src[b])
  let minI = if c3: c else: a
  let maxI = if c4: b else: d
  let unknownLeft = if c3: a elif c4: c else: b
  let unknownRight = if c4: d elif c3: b else: c
  let c5 = ipnLess(src[unknownRight], src[unknownLeft])
  let loI = if c5: unknownRight else: unknownLeft
  let hiI = if c5: unknownLeft else: unknownRight
  dst[dstPos] = src[minI]
  dst[dstPos + 1] = src[loI]
  dst[dstPos + 2] = src[hiI]
  dst[dstPos + 3] = src[maxI]

func ipnBidirectionalMerge(
    src: seq[U64KeyItem], srcPos, len: int,
    dst: var seq[U64KeyItem], dstPos: int) =
  let lenDiv2 = len div 2
  var left = srcPos
  var right = srcPos + lenDiv2
  var dstI = dstPos
  var leftRev = srcPos + lenDiv2 - 1
  var rightRev = srcPos + len - 1
  var dstRev = dstPos + len - 1
  template mergeUp() =
    let isL = not ipnLess(src[right], src[left])
    dst[dstI] = if isL: src[left] else: src[right]
    right += int(not isL)
    left += int(isL)
    inc dstI
  template mergeDown() =
    let isL2 = not ipnLess(src[rightRev], src[leftRev])
    dst[dstRev] = if isL2: src[rightRev] else: src[leftRev]
    rightRev -= int(isL2)
    leftRev -= int(not isL2)
    dec dstRev
  for _ in 0..<lenDiv2:
    mergeUp()
    mergeDown()
  if len mod 2 != 0:
    let leftNonempty = left < leftRev + 1
    dst[dstI] = if leftNonempty: src[left] else: src[right]

func ipnSort8Stable(
    src: seq[U64KeyItem], srcPos: int,
    dst: var seq[U64KeyItem], dstPos: int,
    scratch: var seq[U64KeyItem], scratchPos: int) =
  ipnSort4Stable(src, srcPos, scratch, scratchPos)
  ipnSort4Stable(src, srcPos + 4, scratch, scratchPos + 4)
  ipnBidirectionalMerge(scratch, scratchPos, 8, dst, dstPos)

func ipnSmallSortGeneral(v: var seq[U64KeyItem], lo, hi: int) =
  let len = hi - lo
  if len < 2:
    return
  var scratch = newSeq[U64KeyItem](len + 16)
  let lenDiv2 = len div 2
  let presortedLen =
    if len >= 16:
      ipnSort8Stable(v, lo, scratch, 0, scratch, len)
      ipnSort8Stable(v, lo + lenDiv2, scratch, lenDiv2, scratch, len + 8)
      8
    elif len >= 8:
      ipnSort4Stable(v, lo, scratch, 0)
      ipnSort4Stable(v, lo + lenDiv2, scratch, lenDiv2)
      4
    else:
      scratch[0] = v[lo]
      scratch[lenDiv2] = v[lo + lenDiv2]
      1
  for offset in [0, lenDiv2]:
    let desiredLen = if offset == 0: lenDiv2 else: len - lenDiv2
    for i in presortedLen..<desiredLen:
      scratch[offset + i] = v[lo + offset + i]
      ipnInsertTail(scratch, offset, offset + i)
  ipnBidirectionalMerge(scratch, 0, len, v, lo)

func ipnQuicksort(
    v: var seq[U64KeyItem], lo, hi: int,
    ancestor: U64KeyItem, hasAncestor: bool, limit: int) =
  var (lo, ancestor, hasAncestor, limit) = (lo, ancestor, hasAncestor, limit)
  while true:
    let len = hi - lo
    if len <= 32:
      ipnSmallSortGeneral(v, lo, hi)
      return
    if limit == 0:
      ipnHeapsort(v, lo, hi)
      return
    dec limit
    let pivotPos = ipnChoosePivot(v, lo, hi)
    if hasAncestor and not ipnLess(ancestor, v[pivotPos]):
      let numLt = ipnPartition(v, lo, hi, pivotPos, true)
      lo = lo + numLt + 1
      hasAncestor = false
      continue
    let numLt = ipnPartition(v, lo, hi, pivotPos, false)
    ipnQuicksort(v, lo, lo + numLt, ancestor, hasAncestor, limit)
    ancestor = v[lo + numLt]
    hasAncestor = true
    lo = lo + numLt + 1

func sortUnstableByU64Key*(v: var seq[U64KeyItem]) =
  let len = v.len
  if len < 2:
    return
  if len <= 20:
    ipnInsertionSort(v, 0, len, 1)
    return
  let (runLen, wasReversed) = ipnFindExistingRun(v, 0, len)
  if runLen == len:
    if wasReversed:
      v.reverse()
    return
  var ilog = 0
  var x = len or 1
  var n = x - 1
  while n > 0:
    n = n shr 1
    inc ilog
  ipnQuicksort(v, 0, len, v[0], false, 2 * ilog)

func sortByU64Key*[T](v: var seq[T], keyOf: proc(x: T): uint64 {.gcsafe, noSideEffect.}) =
  ## Sort `v` by `keyOf(x)` with Rust `sort_unstable_by_key` permutation
  ## (Schwartzian transform over the u64-key ipnsort core).
  if v.len < 2:
    return
  var decorated = newSeq[U64KeyItem](v.len)
  for i, x in v:
    decorated[i] = (keyOf(x), uint32(i), 0'u32)
  sortUnstableByU64Key(decorated)
  let orig = v
  for i, d in decorated:
    v[i] = orig[int(d[1])]

