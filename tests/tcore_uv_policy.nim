## Tests for core/uv_policy.nim (ported from `uv_policy.rs` tests).

import std/[math, unittest]
import builderbadger/core/[mesh, primitives, uv_policy]

suite "uv_policy":
  test "int4_policy_is_deterministic_and_routes_distinct_shapes":
    let b = makeBox(2.0, 1.5, 1.0, 1)
    let s = makeSphere(1.0, 24, 16, 2)
    let aBox1 = predictPolicyArm(b, 45.0, 0.01'f32)
    let aBox2 = predictPolicyArm(b, 45.0, 0.01'f32)
    let aSph = predictPolicyArm(s, 45.0, 0.01'f32)
    check aBox1 == aBox2
    check aBox1 < UvNumArms
    check aSph < UvNumArms
    check aBox1 != aSph

  test "int4_policy_handles_nan_and_empty_safely":
    let empty = newPolyMesh()
    check predictPolicyArm(empty, 45.0, float32(NaN)) < UvNumArms
    var nanFeatures: array[UvFeatureDim, float32]
    for i in 0..<UvFeatureDim:
      nanFeatures[i] = float32(NaN)
    let scores = scorePolicyArms(nanFeatures)
    check scores.len == UvNumArms
    var nanSplit: array[UvSplitFeatureDim, float32]
    for i in 0..<UvSplitFeatureDim:
      nanSplit[i] = float32(NaN)
    discard scoreSplitCut(nanSplit)

  test "int4_split_ranker_prefers_high_gain_neck_cut":
    let goodCut = [
      0.50'f32, 0.0'f32, 0.0'f32, 1.0'f32, 0.50'f32, 1.0'f32, 0.35'f32, 0.35'f32,
      0.30'f32, 0.85'f32, 0.85'f32, 0.04'f32, 0.15'f32, 0.05'f32, 0.55'f32, 0.0'f32,
    ]
    let badCut = [
      0.12'f32, 0.76'f32, 1.0'f32, 0.6'f32, 0.10'f32, 0.2'f32, 0.90'f32, 0.90'f32,
      -0.45'f32, 0.35'f32, 0.35'f32, 0.35'f32, 0.95'f32, 0.60'f32, 0.55'f32, 0.4'f32,
    ]
    check scoreSplitCut(goodCut) > scoreSplitCut(badCut)

  test "baseline_is_arm_zero":
    let b = baseline()
    check b == UvPolicyArms[0]
    check b.splitMinFaces == 6
    check b.primarySort == 0
