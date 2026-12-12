## Tests for core/instancing.nim (ported from `instancing.rs` tests).

import std/[math, options, unittest]
import builderbadger/core/[instancing, mesh, primitives, vecmath]

proc toRef(m: PolyMesh): ref PolyMesh =
  new(result)
  result[] = m

suite "instancing":
  test "trs_exact_recovery_for_translation_rotation_and_nonuniform_scale":
    let proto = toRef(makeBox(0.4, 0.2, 1.2, 1))

    # Copy 1: pure translation.
    var c1m = proto[]
    c1m.translate(vec3(3.5, -1.25, 0.8))
    let c1 = toRef(c1m)

    # Copy 2: non-uniform scale + arbitrary 3D Euler rotation + translation.
    var c2m = proto[]
    c2m.scale(vec3(1.5, 0.75, 2.0))
    c2m.rotateDeg(25.0, -40.0, 65.0)
    c2m.translate(vec3(-2.0, 4.0, 1.1))
    let c2 = toRef(c2m)

    let nodes = @[
      SceneExportNode(name: "bar_0", group: some("drum"), mesh: proto, trs: TrsIdentity),
      SceneExportNode(name: "bar_1", group: some("drum"), mesh: c1, trs: TrsIdentity),
      SceneExportNode(name: "bar_2", group: some("drum"), mesh: c2, trs: TrsIdentity),
    ]
    let dedup = deduplicateSceneNodes(nodes)
    check dedup.stats.uniqueMeshes == 1
    check dedup.stats.translationHits == 1
    check dedup.stats.rigidScaleHits == 1

    # Verify exact vertex reconstruction in both Z-up and glTF Y-up space.
    let origs = @[proto, c1, c2]
    for i in 0..<dedup.instances.len:
      let inst = dedup.instances[i]
      let orig = origs[i]
      let trsYup = inst.trs.toGltfSpace(true, 1.0)
      for k in 0..<proto[].verts.len:
        let vp = proto[].verts[k]
        let vo = orig[].verts[k]
        let rec = inst.trs.applyPoint(vp)
        check (rec - vo).len < 1e-6
        let vpYup = vec3(vp.x, vp.z, -vp.y)
        let voYup = vec3(vo.x, vo.z, -vo.y)
        let recYup = trsYup.applyPoint(vpYup)
        check (recYup - voYup).len < 1e-6

  test "trs_dedup_rejects_reflected_or_different_topology_safely":
    let proto = toRef(makeCylinder(0.3, 1.0, 16, 1))
    var mirroredM = proto[]
    for v in mitems(mirroredM.verts):
      v.x = -v.x
    let mirrored = toRef(mirroredM)
    let nodes = @[
      SceneExportNode(name: "a", group: none(string), mesh: proto, trs: TrsIdentity),
      SceneExportNode(name: "b", group: none(string), mesh: mirrored, trs: TrsIdentity),
    ]
    let dedup = deduplicateSceneNodes(nodes)
    check dedup.stats.uniqueMeshes == 2

  test "int4_scene_pack_policy_routes_all_four_regimes_deterministically":
    let base = ClusterPackFeatures(
      instanceCount: 1,
      facesPerInstance: 120,
      vertsPerInstance: 80,
      materialCount: 1,
      hasUvs: false,
      hasRotation: false,
      hasNonuniformScale: false,
      spatialSpreadRatio: 1.0,
      sameGroupFraction: 1.0,
      allowGpuInstancing: false,
      preserveNodeNames: false,
    )
    check chooseScenePackStrategy(base) == spsStandalone

    # Editable CAD/arch repeat (core glTF 2.0 default).
    var arch = base
    arch.instanceCount = 64
    check chooseScenePackStrategy(arch) == spsDataInstance

    # Compact dense grille with GPU instancing enabled.
    var grille = arch
    grille.allowGpuInstancing = true
    grille.spatialSpreadRatio = 3.0
    check chooseScenePackStrategy(grille) == spsGpuInstance

    # Wide spatially-spread forest/city cloud.
    var wide = grille
    wide.spatialSpreadRatio = 28.0
    check chooseScenePackStrategy(wide) == spsGpuInstanceSpatialCells

    # preserve_node_names forces DataInstance even when gpu_instancing is on.
    var named = wide
    named.preserveNodeNames = true
    check chooseScenePackStrategy(named) == spsDataInstance

  test "trs_roundtrip_through_matrix":
    let t = fromTranslationRotDegScale(
      vec3(1.0, 2.0, 3.0), vec3(10.0, 20.0, 30.0), vec3(2.0, 3.0, 4.0))
    let l = t.linearMat3
    let back = fromMat3Translation(l, vec3(1.0, 2.0, 3.0))
    check back.isSome
    check (back.get.applyPoint(vec3(1.0, 1.0, 1.0)) - t.applyPoint(vec3(1.0, 1.0, 1.0))).len < 1e-9

  test "compose_matches_sequential_application":
    let a = fromTranslationRotDegScale(vec3(1.0, 0.0, 0.0), vec3(0.0, 0.0, 90.0), vec3(1.0, 1.0, 1.0))
    let b = fromTranslationRotDegScale(vec3(0.0, 1.0, 0.0), vec3(0.0, 0.0, 0.0), vec3(2.0, 2.0, 2.0))
    let c = a.compose(b)
    check c.isSome
    let p = vec3(0.5, -0.25, 1.0)
    let seqApply = a.applyPoint(b.applyPoint(p))
    let composed = c.get.applyPoint(p)
    check (seqApply - composed).len < 1e-9

  test "compose_rejects_shear":
    # Non-uniform scale applied after a rotation shears: S * R.
    let a = fromTranslationRotDegScale(vec3(0.0, 0.0, 0.0), vec3(0.0, 0.0, 0.0), vec3(1.0, 2.0, 1.0))
    let b = fromTranslationRotDegScale(vec3(0.0, 0.0, 0.0), vec3(0.0, 0.0, 45.0), vec3(1.0, 1.0, 1.0))
    check a.compose(b).isNone

  test "partition_spatial_cells_splits_octants":
    var positions: seq[array[3, float]] = @[]
    for i in 0..<8:
      positions.add([float(i and 1), float((i shr 1) and 1), float((i shr 2) and 1)])
    let cells = partitionSpatialCells(positions, @[0, 1, 2, 3, 4, 5, 6, 7])
    check cells.len == 8
    for c in cells:
      check c.len == 1
    # Fewer than 8 instances stay in one cell.
    let one = partitionSpatialCells(positions, @[0, 1, 2])
    check one.len == 1
    check one[0].len == 3
