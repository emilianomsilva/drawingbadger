## Tests for core/remesh.nim.

import std/[math, unittest]
import builderbadger/core/[errors, invariants, mesh, primitives, remesh, vecmath]

suite "remesh":
  test "voxel_remesh_sphere_is_watertight":
    let m = makeSphere(1.0, 16, 12, 1)
    let r = remeshVoxel(m, 0.2, 2)
    check r.faces.len > 0
    let inv = compute(r)
    check inv.watertight
    check inv.consistentWinding
    check inv.nonManifoldEdges == 0
    check inv.boundaryEdges == 0
    # Volume is calibrated toward the input's.
    check abs(inv.volume - abs(m.signedVolume)) / abs(m.signedVolume) < 0.3

  test "voxel_remesh_rejects_empty":
    var raised = false
    try:
      discard remeshVoxel(newPolyMesh(), 0.1, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "voxel_remesh_is_deterministic":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    let a = remeshVoxel(m, 0.15, 2)
    let b = remeshVoxel(m, 0.15, 2)
    check a.verts == b.verts
    check a.faces.len == b.faces.len

  test "bisect_keeps_lower_half":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let b = bisectMesh(m, Vec3Z, 0.0, false, 2)
    check b.faces.len > 0
    let inv = compute(b)
    check inv.watertight
    check inv.consistentWinding
    let bb = b.aabb()
    check abs(bb.max.z - 0.0) < 1e-9
    check abs(bb.min.z + 1.0) < 1e-9

  test "bisect_clear_inner_keeps_upper_half":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let b = bisectMesh(m, Vec3Z, 0.0, true, 2)
    let bb = b.aabb()
    check abs(bb.min.z - 0.0) < 1e-9
    check abs(bb.max.z - 1.0) < 1e-9
    check compute(b).watertight

  test "bisect_off_axis_plane_is_watertight":
    let m = makeSphere(1.0, 16, 12, 1)
    let b = bisectMesh(m, vec3(1.0, 1.0, 0.0), 0.2, false, 2)
    check b.faces.len > 0
    let inv = compute(b)
    check inv.watertight
    check inv.consistentWinding

  test "bisect_whole_keeps_everything_or_nothing":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    let all = bisectMesh(m, Vec3Z, 5.0, false, 2)
    check all.faces.len == m.faces.len
    let noneMesh = bisectMesh(m, Vec3Z, -5.0, false, 2)
    check noneMesh.faces.len == 0

  test "bisect_rejects_zero_normal":
    let m = makeBox(2.0, 2.0, 2.0, 1)
    var raised = false
    try:
      discard bisectMesh(m, Vec3Zero, 0.0, false, 2)
    except DrawingbadgerError:
      raised = true
    check raised
