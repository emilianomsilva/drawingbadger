## Tests for core/uv.nim: unwrap invariants (no Rust unit tests exist in
## `uv.rs`; these pin the documented output contract).

import std/[math, unittest]
import builderbadger/core/[errors, mesh, primitives, uv, uv_policy]

suite "uv":
  test "box_unwraps_to_unit_square_without_inversions":
    var m = makeBox(2.0, 1.5, 1.0, 1)
    let stats = unwrapLscm(m, 45.0, 0.01'f32)
    check stats.charts >= 6
    check stats.invertedTris == 0
    check stats.utilization >= 0.0 and stats.utilization <= 1.0
    check stats.meanStretch >= 1.0
    check stats.maxStretch >= stats.meanStretch
    for f in m.faces:
      check f.uvs.len == f.verts.len
      for uv in f.uvs:
        check uv[0] >= -1e-6 and uv[0] <= 1.0 + 1e-6
        check uv[1] >= -1e-6 and uv[1] <= 1.0 + 1e-6

  test "unwrap_is_deterministic":
    var a = makeSphere(1.0, 16, 12, 2)
    var b = a
    let sa = unwrapLscm(a, 45.0, 0.01'f32)
    let sb = unwrapLscm(b, 45.0, 0.01'f32)
    check sa.charts == sb.charts
    check sa.utilization == sb.utilization
    check sa.texelCv == sb.texelCv
    check a.faces.len == b.faces.len
    for i in 0..<a.faces.len:
      check a.faces[i].uvs == b.faces[i].uvs

  test "unwrap_with_explicit_policy":
    var m = makeTorus(2.0, 0.5, 16, 12, 2)
    let stats = unwrapLscmWithPolicy(m, 60.0, 0.0'f32, baseline())
    check stats.charts >= 1
    check stats.invertedTris == 0
    for f in m.faces:
      check f.uvs.len == f.verts.len

  test "empty_mesh_is_an_error":
    var m = newPolyMesh()
    var raised = false
    try:
      discard unwrapLscm(m, 45.0, 0.0'f32)
    except DrawingbadgerError:
      raised = true
    check raised

  test "split_oracle_groups_have_candidates":
    let m = makeSphere(1.0, 16, 12, 2)
    let groups = collectSplitOracleGroups(m, 45.0, 0.01'f32, baseline())
    for g in groups:
      check g.candidates.len >= 4
