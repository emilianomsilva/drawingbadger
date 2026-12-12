## Tests for core/vecmath.nim additions: Rust-compatible float display.

import std/[math, strutils, unittest]
import builderbadger/core/[simd, vecmath]

suite "vecmath":
  test "rust_float_matches_rust_display":
    check rustFloat(5.0) == "5"
    check rustFloat(1.0) == "1"
    check rustFloat(-1.0) == "-1"
    check rustFloat(0.5) == "0.5"
    check rustFloat(1.5) == "1.5"
    check rustFloat(0.1) == "0.1"
    check rustFloat(-3.25) == "-3.25"
    check rustFloat(123456789.0) == "123456789"
    check rustFloat(1e-7) == "0.0000001"
    check rustFloat(2.5e-10) == "0.00000000025"
    check rustFloat(1e20) == "100000000000000000000"
    check rustFloat(Inf) == "inf"
    check rustFloat(NegInf) == "-inf"
    check rustFloat(NaN) == "NaN"
    check rustFloat(0.0) == "0"

  test "rust_f32_matches_rust_display":
    check rustF32(20.0'f32) == "20"
    check rustF32(2.5'f32) == "2.5"
    check rustF32(0.1'f32) == "0.1"
    check rustF32(-0.0'f32) == "-0"
    check rustF32(0.0'f32) == "0"
    check rustF32(1e20'f32) == "100000000000000000000"
    check rustF32(1e-7'f32) == "0.0000001"
    check rustF32(float32(NaN)) == "NaN"

  test "ipnsort_tie_permutations_match_rust":
    # Regression: Rust `sort_unstable_by_key` (ipnsort) permutation for
    # equal keys must match exactly (remesh scanlines, spatial closest
    # order, render edge runs, subsurf half-edges all feed downstream
    # FP sums / tie-breaks). Expected orders captured from the Rust
    # reference (rustc 1.96 sort_unstable_by_key).
    type TieCase = enum tcA20, tcB100, tcC144, tcD50, tcE60, tcF33
    proc keysFor(c: TieCase): seq[uint64] =
      case c
      of tcA20:
        result = @[5'u64, 3, 5, 1, 3, 5, 1, 4, 2, 5, 3, 1, 4, 2, 5, 3, 2, 1, 4, 0]
      of tcB100:
        for i in 0..<100:
          result.add(uint64((i * 37) mod 7))
      of tcC144:
        for i in 0..<144:
          result.add(uint64(((i * 1103515245 + 12345) shr 16) mod 13))
      of tcD50:
        for i in 0..<50:
          result.add(uint64(49 - i))
      of tcE60:
        for i in 0..<60:
          result.add(uint64(i div 3))
      of tcF33:
        for i in 0..<33:
          result.add(uint64((i * 13) mod 4))
    proc payloads(c: TieCase): seq[int] =
      var v: seq[(uint64, uint32)] = @[]
      for i, k in keysFor(c):
        v.add((k, uint32(i)))
      sortByU64Key(v, proc(x: (uint64, uint32)): uint64 = x[0])
      for x in v:
        result.add(int(x[1]))
    check payloads(tcA20) == [19, 3, 6, 11, 17, 8, 13, 16, 1, 4, 10, 15, 7, 12, 18, 0, 2, 5, 9, 14]
    check payloads(tcB100) == [0, 98, 7, 14, 21, 28, 35, 42, 49, 56, 63, 70, 77, 84, 91, 4, 11, 18, 25, 32, 39, 46, 53, 60, 67, 74, 81, 88, 95, 85, 99, 36, 43, 15, 50, 57, 64, 8, 22, 71, 78, 1, 92, 29, 5, 33, 12, 40, 47, 54, 19, 61, 68, 75, 82, 26, 89, 96, 2, 37, 44, 65, 16, 72, 23, 51, 79, 9, 86, 93, 58, 30, 62, 20, 13, 69, 48, 34, 76, 83, 41, 27, 55, 90, 6, 97, 94, 87, 38, 80, 45, 10, 3, 52, 31, 66, 17, 24, 73, 59]
    check payloads(tcC144) == [0, 4, 8, 12, 55, 59, 63, 67, 71, 114, 118, 122, 126, 134, 16, 20, 24, 28, 32, 75, 79, 83, 87, 130, 138, 142, 36, 40, 44, 48, 91, 95, 99, 103, 107, 52, 5, 56, 60, 64, 9, 111, 115, 119, 123, 1, 139, 80, 84, 25, 21, 68, 13, 127, 72, 131, 135, 76, 143, 17, 33, 88, 92, 96, 37, 100, 41, 29, 45, 49, 53, 57, 104, 108, 61, 112, 116, 120, 2, 14, 6, 22, 10, 65, 69, 124, 128, 73, 132, 136, 77, 18, 81, 85, 34, 89, 93, 26, 97, 38, 30, 140, 50, 54, 58, 101, 105, 109, 113, 42, 46, 66, 15, 117, 11, 3, 121, 70, 125, 129, 74, 133, 62, 7, 23, 19, 90, 35, 86, 94, 31, 82, 137, 27, 78, 141, 98, 102, 43, 51, 39, 106, 110, 47]
    check payloads(tcD50) == [49, 48, 47, 46, 45, 44, 43, 42, 41, 40, 39, 38, 37, 36, 35, 34, 33, 32, 31, 30, 29, 28, 27, 26, 25, 24, 23, 22, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0]
    check payloads(tcE60) == [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59]
    check payloads(tcF33) == [16, 4, 8, 12, 0, 20, 24, 28, 32, 1, 5, 9, 13, 17, 21, 25, 29, 2, 6, 10, 14, 18, 22, 26, 30, 3, 7, 11, 15, 19, 23, 27, 31]

  test "rust_exp_matches_rust_lower_exp":
    check rustExp(1e-6, 6) == "1.000000e-6"
    check rustExp(1e-6, 6).toUpperAscii() == "1.000000E-6"
    check rustExp(0.0, 6) == "0.000000e0"
    check rustExp(12345.678, 2) == "1.23e4"
    check rustExp(-2.5e-11, 1) == "-2.5e-11"
    check rustExp(NaN, 3) == "NaN"
    check rustExp(Inf, 3) == "inf"
    check rustExp(NegInf, 3) == "-inf"

  test "f32x4_ops_and_masks_match_scalar":
    # Mirror of the Rust simd.rs unit test (scalar backend semantics).
    let a = newF32x4(1.5'f32, -2.0'f32, 4.0'f32, 0.25'f32)
    let b = newF32x4(0.5'f32, 3.0'f32, 4.0'f32, -1.0'f32)
    check (a + b).toArray() == [2.0'f32, 1.0'f32, 8.0'f32, -0.75'f32]
    check (a - b).toArray() == [1.0'f32, -5.0'f32, 0.0'f32, 1.25'f32]
    check (a * b).toArray() == [0.75'f32, -6.0'f32, 16.0'f32, -0.25'f32]
    check a.min(b).toArray() == [0.5'f32, -2.0'f32, 4.0'f32, -1.0'f32]
    check a.max(b).toArray() == [1.5'f32, 3.0'f32, 4.0'f32, 0.25'f32]
    check a.ge(b).bitmask() == 0b1101'u8
    check a.ge(b).any()
    check a.gt(b).bitmask() == 0b1001'u8
    check a.lt(b).bitmask() == 0b0010'u8
    let sel = select(a.gt(b), splat(10.0'f32), splat(-10.0'f32))
    check sel.toArray() == [10.0'f32, -10.0'f32, -10.0'f32, 10.0'f32]
    var buf: seq[float32] = @[0.0'f32, 0.0, 0.0, 0.0, 0.0, 0.0]
    stepFrom(2.0'f32, 1.5'f32).storeSlice(buf.toOpenArray(1, 4))
    check buf == @[0.0'f32, 2.0, 3.5, 5.0, 6.5, 0.0]
    check loadSlice(buf.toOpenArray(1, 4)).toArray() == [2.0'f32, 3.5, 5.0, 6.5]
    # Rust f32::min/max ignore NaN operands (either side).
    let nan = float32(NaN)
    let mn = newF32x4(nan, 1.0'f32, nan, 2.0'f32).min(
      newF32x4(3.0'f32, nan, nan, 4.0'f32)).toArray()
    check mn[0] == 3.0'f32
    check mn[1] == 1.0'f32
    check mn[2] != mn[2]
    check mn[3] == 2.0'f32
    let mx = newF32x4(nan, 1.0'f32, 5.0'f32, nan).max(
      newF32x4(3.0'f32, nan, nan, 4.0'f32)).toArray()
    check mx[0] == 3.0'f32
    check mx[1] == 1.0'f32
    check mx[2] == 5.0'f32
    check mx[3] == 4.0'f32
