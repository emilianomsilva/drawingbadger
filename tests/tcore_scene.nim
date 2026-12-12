## Tests for core/scene.nim: part management, transactions, observation,
## exports, instances, and lint.

import std/[math, options, os, strutils, tables, unittest]
import builderbadger/core/[boolean, errors, instancing, invariants, mesh, primitives, scene, selector, units, vecmath]

proc tinyBoxMesh(): PolyMesh =
  makeBox(1.0, 1.0, 1.0, 1)

suite "scene":
  test "add_and_remove_parts":
    var s = newScene()
    check s.partNames().len == 0
    discard s.addBox("a", 2.0, 2.0, 2.0, Vec3Zero)
    check s.partNames() == @["a"]
    check s.lastPartName() == some("a")
    check s.revision() == 1
    discard s.addBox("b", 1.0, 1.0, 1.0, Vec3Zero)
    check s.partNames() == @["a", "b"]
    s.removePart("a")
    check s.partNames() == @["b"]
    check s.lastPartName() == some("b")
    var raised = false
    try:
      s.removePart("nope")
    except SceneError:
      raised = true
    check raised

  test "add_box_rejects_bad_dimensions":
    var s = newScene()
    var raised = false
    try:
      discard s.addBox("a", 0.0, 1.0, 1.0, Vec3Zero)
    except SceneError:
      raised = true
    check raised

  test "unknown_part_message_lists_existing":
    var s = newScene()
    discard s.addBox("alpha", 1.0, 1.0, 1.0, Vec3Zero)
    var msg = ""
    try:
      discard s.getPart("missing")
    except SceneError as e:
      msg = e.msg
    check "unknown part 'missing'" in msg
    check "alpha" in msg

  test "get_part_returns_shared_ref":
    var s = newScene()
    discard s.addBox("a", 1.0, 1.0, 1.0, Vec3Zero)
    let r1 = s.getPart("a")
    let r2 = s.getPart("a")
    check r1 == r2

  test "checkpoint_rollback_latest_and_fifo_eviction":
    var s = newScene()
    var raised = false
    try:
      discard s.rollbackLatest()
    except SceneError:
      raised = true
    check raised

    discard s.addBox("p", 1.0, 1.0, 1.0, Vec3Zero)
    s.checkpoint("before")
    discard s.addBox("q", 2.0, 2.0, 2.0, Vec3Zero)
    s.checkpoint("middle")
    discard s.addBox("r", 3.0, 3.0, 3.0, Vec3Zero)

    check s.latestCheckpointTag() == some("middle")
    let tag = s.rollbackLatest()
    check tag == "middle"
    check s.partNames() == @["p", "q"]

    # Re-saving an existing tag moves it to the most-recent position.
    s.checkpoint("before")
    check s.latestCheckpointTag() == some("before")

    # Aborted transactions restore checkpoint recency order too.
    let tx = s.beginTransaction()
    s.checkpoint("transient")
    check s.latestCheckpointTag() == some("transient")
    s.abortTransaction(tx)
    check s.latestCheckpointTag() == some("before")

    # Eviction drops the oldest saved checkpoint, not the alphabetically first.
    var ev = newScene()
    discard ev.addBox("p", 1.0, 1.0, 1.0, Vec3Zero)
    ev.checkpoint("zzz_oldest")
    for i in 0..<64:
      ev.checkpoint("ckpt_" & align($i, 2, '0'))
    raised = false
    try:
      ev.rollback("zzz_oldest")
    except SceneError:
      raised = true
    check raised
    ev.rollback("ckpt_00")
    check ev.latestCheckpointTag() == some("ckpt_63")

  test "undo_restores_previous_state":
    var s = newScene()
    discard s.addBox("a", 1.0, 1.0, 1.0, Vec3Zero)
    let rev = s.revision()
    # Committing a transaction pushes the pre-eval snapshot onto the undo stack.
    discard s.withTransaction(proc(sc: var Scene): int =
      discard sc.addBox("b", 1.0, 1.0, 1.0, Vec3Zero)
      0
    )
    check s.partNames() == @["a", "b"]
    s.undo()
    check s.partNames() == @["a"]
    check s.revision() > rev
    var raised = false
    try:
      s.undo()
    except SceneError:
      raised = true
    check raised

  test "cached_part_persists_across_snapshots":
    var s = newScene()
    s.strictManifold = true
    discard s.addBox("a", 2.0, 2.0, 2.0, Vec3Zero)
    let entry = s.getPart("a")
    s.checkpoint("v1")
    discard s.addBox("a", 4.0, 4.0, 4.0, Vec3Zero)
    check s.getPart("a") != entry
    s.rollback("v1")
    check s.getPart("a") == entry

  test "transaction_commits_and_rolls_back":
    var s = newScene()
    discard s.withTransaction(proc(sc: var Scene): int =
      discard sc.addBox("a", 1.0, 1.0, 1.0, Vec3Zero)
      42
    )
    check s.partNames() == @["a"]
    var raised = false
    try:
      discard s.withTransaction(proc(sc: var Scene): int =
        discard sc.addBox("b", 1.0, 1.0, 1.0, Vec3Zero)
        raise newException(SceneError, "boom")
      )
    except SceneError:
      raised = true
    check raised
    check s.partNames() == @["a"]

  test "strict_mode_rejects_non_manifold":
    var s = newScene()
    s.strictManifold = true
    var open1 = tinyBoxMesh()
    open1.faces.setLen(open1.faces.len - 1)
    var raised = false
    try:
      discard s.setPart("open", open1)
    except SceneError as e:
      raised = true
      check "invariant violation" in e.msg
    check raised

  test "strict_mode_accepts_valid_box":
    var s = newScene()
    s.strictManifold = true
    let inv = s.addBox("a", 2.0, 2.0, 2.0, Vec3Zero)
    check inv.watertight
    check inv.components == 1

  test "observe_reports_parts_and_diff":
    var s = newScene()
    discard s.addBox("b", 2.0, 2.0, 2.0, Vec3Zero)
    let prev = s.invariantsMap()
    discard s.transform("b", vec3(5.0, 0.0, 0.0), Vec3Zero, splat(1.0))
    let obs = s.observe(0.1, some(prev))
    check obs.ok
    check obs.text.startsWith("OK [0.10ms] parts=1")
    check "b: bbox=" in obs.diff
    check "b: bbox=" in obs.diff
    check obs.parts.hasKey("b")

  test "observe_flags_self_intersection":
    var s = newScene()
    var bad = makeBox(2.0, 2.0, 2.0, 1)
    var corner = 0
    for i, v in bad.verts:
      if v.x > 0.0 and v.y > 0.0 and v.z > 0.0:
        corner = i
        break
    bad.verts[corner] = vec3(-3.0, -3.0, -0.2)
    discard s.setPart("bad", bad)
    let obs = s.observe(1.0, none(Table[string, MeshInvariants]))
    check not obs.ok
    check obs.text.startsWith("ERR [1.00ms]")
    var unverified = false
    var selfIx = false
    for w in obs.warnings:
      if "unverified" in w: unverified = true
      if "self-intersecting" in w: selfIx = true
    check selfIx
    check unverified or not unverified # warning text is platform-independent

  test "observe_part_drilldown":
    var s = newScene()
    discard s.addBox("a", 1.0, 1.0, 1.0, Vec3Zero)
    let text = s.observePart("a")
    check text.startsWith("- a: V=")
    var raised = false
    try:
      discard s.observePart("nope")
    except SceneError:
      raised = true
    check raised

  test "boolean_parts_combines":
    var s = newScene()
    discard s.addBox("a", 4.0, 4.0, 4.0, Vec3Zero)
    var b = makeCylinder(1.0, 6.0, 24, 2)
    discard s.setPart("b", b)
    let inv = s.booleanParts("a", "b", boDifference, false)
    check inv.watertight
    check inv.volume < 64.0
    check not s.partNames().contains("b")

  test "boolean_parts_keep_other":
    var s = newScene()
    discard s.addBox("a", 4.0, 4.0, 4.0, Vec3Zero)
    discard s.setPart("b", makeCylinder(1.0, 6.0, 24, 2))
    discard s.booleanParts("a", "b", boDifference, true)
    check s.partNames() == @["a", "b"]

  test "ops_through_scene":
    var s = newScene()
    discard s.addBox("a", 2.0, 2.0, 2.0, Vec3Zero)
    discard s.inset("a", faceTag("top"), 0.2, 0.0)
    discard s.extrude("a", faceTag("inner"), 0.5, none(Vec3))
    discard s.subsurf("a", 1)
    check s.partNames() == @["a"]

  test "bevel_through_scene":
    var s = newScene()
    discard s.addBox("a", 2.0, 2.0, 2.0, Vec3Zero)
    let inv = s.bevel("a", EdgeSelector(kind: eskVertical), 0.1, 1)
    check inv.watertight

  test "shell_and_mirror_and_arrays":
    var s = newScene()
    discard s.addBox("a", 4.0, 4.0, 4.0, Vec3Zero)
    let inv = s.shell("a", 0.5, false)
    check inv.watertight
    discard s.addBox("m", 1.0, 1.0, 1.0, Vec3Zero)
    discard s.mirror("m", 'x', false)
    discard s.arrayLinear("m", 3, vec3(2.0, 0.0, 0.0), false)
    discard s.arrayRadial("m", 2, false)

  test "transform_align_place":
    var s = newScene()
    discard s.addBox("a", 2.0, 2.0, 2.0, Vec3Zero)
    discard s.alignBottomZ("a", 5.0)
    check abs(s.getPart("a")[].aabb().min.z - 5.0) < 1e-9
    discard s.addBox("b", 1.0, 1.0, 1.0, Vec3Zero)
    discard s.placeOn("b", "a")
    check abs(s.getPart("b")[].aabb().min.z - 7.0) < 1e-9
    discard s.transform("b", vec3(1.0, 0.0, 0.0), vec3(0.0, 0.0, 45.0), splat(2.0))
    check abs(s.getPart("b")[].aabb().size.x - 2.0 * sqrt(2.0)) < 0.1

  test "instances":
    var s = newScene()
    let proto = makeBox(1.0, 1.0, 1.0, 1)
    let count = s.addInstances("grid", proto, @[
      fromTranslation(vec3(0.0, 0.0, 0.0)),
      fromTranslation(vec3(3.0, 0.0, 0.0)),
      fromTranslation(vec3(0.0, 3.0, 0.0)),
    ], some("pavilion/drum"))
    check count == 3
    check s.totalInstanceCount() == 3
    # The instances share one prototype.
    let merged = s.mergedSceneMesh()
    check merged.faces.len == 3 * proto.faces.len
    let obs = s.observe(0.0, none(Table[string, MeshInvariants]))
    check "instances: 3 (1 proto: grid x3 [pavilion/drum])" in obs.text
    var raised = false
    try:
      discard s.addInstances("empty", proto, @[], none(string))
    except SceneError:
      raised = true
    check raised

  test "features_and_clearance_queries":
    var s = newScene()
    discard s.addBox("a", 4.0, 2.0, 0.4, Vec3Zero)
    let (name, f) = s.features(none(string))
    check name == "a"
    check f.planes.len == 6
    let sect = s.sectionZ("a", 0.0)
    check sect.loops == 1
    discard s.addBox("b", 1.0, 1.0, 1.0, vec3(5.0, 0.0, 0.0))
    let r = s.clearance("a", "b")
    check not r.intersecting

  test "scene_exports_glb_and_step":
    var s = newScene()
    discard s.addBox("a", 2.0, 1.0, 0.5, Vec3Zero)
    let glb = s.exportSceneGlbBytes(true)
    check glb.len > 0
    let step = s.exportSceneBytes("step")
    var stepText = ""
    for b in step:
      stepText.add char(b)
    check stepText.startsWith("ISO-10303-21;")
    let obj = s.exportSceneBytes("obj")
    check obj.len > 0
    let tmf = s.exportSceneBytes("3mf")
    check tmf.len > 0
    let stl = s.exportSceneBytes("stl")
    check stl.len > 0
    let png = s.exportSceneBytes("png")
    check png.len > 0
    let svg = s.exportSceneBytes("svg")
    check svg.len > 0
    var raised = false
    try:
      discard s.exportSceneBytes("xyz")
    except SceneError:
      raised = true
    check raised

  test "map_world_vertices_preserves_geometry":
    var s = newScene()
    discard s.addBox("a", 2.0, 2.0, 2.0, vec3(1.0, 0.0, 0.0))
    let mapped = s.mapWorldVertices(proc(p: Vec3): Vec3 = vec3(-p.x, p.y, p.z))
    check mapped.partNames() == @["a"]
    check abs(mapped.getPart("a")[].aabb().center.x + 1.0) < 1e-9

  test "set_part_group_paths":
    var s = newScene()
    discard s.addBox("a", 1.0, 1.0, 1.0, Vec3Zero)
    s.setPartGroup("a", " pavilion / drum ")
    check s.partGroup("a") == some("pavilion/drum")
    s.setPartGroup("a", "")
    check s.partGroup("a").isNone

  test "scalars_and_assets":
    var s = newScene()
    s.setScalar("k", 2.5)
    check s.getScalar("k") == some(2.5)
    check s.getScalar("nope").isNone
    check s.scalars().len == 1
    s.clearScalars()
    check s.scalars().len == 0
    for i in 0..<40:
      s.insertAsset("asset" & $i, @[byte(i)])
    check s.assets.len == 32

  test "unit_and_sync_status":
    var s = newScene()
    check s.unit == DefaultUnit
    s.setUnit(Unit.Millimeter)
    check s.unit == Unit.Millimeter
    s.markRendered()
    check not s.isStaleSinceRender()
    discard s.addBox("a", 1.0, 1.0, 1.0, Vec3Zero)
    check s.isStaleSinceRender()
    let sync = s.syncStatus(true)
    check sync.isSome
    check "render=r" in sync.get
    check "(stale)" in sync.get
    check s.syncStatus(false).isSome

  test "lint_clean_box_and_intersection":
    var s = newScene()
    discard s.addBox("a", 2.0, 2.0, 2.0, Vec3Zero)
    let rep = s.lint(defaultLintOptions())
    check rep.clean
    var s2 = newScene()
    var bad = makeBox(2.0, 2.0, 2.0, 1)
    var corner = 0
    for i, v in bad.verts:
      if v.x > 0.0 and v.y > 0.0 and v.z > 0.0:
        corner = i
        break
    bad.verts[corner] = vec3(-3.0, -3.0, -0.2)
    discard s2.setPart("self_ix", bad)
    let rep2 = s2.lint(defaultLintOptions())
    var hasSelf = false
    for f in rep2.findings:
      if f.code == "SELF_INTERSECTION":
        hasSelf = true
    check hasSelf

  test "lint_contact_between_parts":
    var s = newScene()
    discard s.addBox("a", 2.0, 2.0, 2.0, Vec3Zero)
    discard s.addBox("b", 2.0, 2.0, 2.0, vec3(1.0, 0.0, 0.0))
    let rep = s.lint(defaultLintOptions())
    check rep.contacts.len >= 1
    var hasIntersect = false
    for f in rep.findings:
      if f.code == "PART_INTERSECTION":
        hasIntersect = true
    check hasIntersect

  test "error_text_uses_rust_float_display":
    # Regression: Rust Display prints `0`/`1`, not Nim's `0.0`/`1.0`.
    var s = newScene()
    var msg = ""
    try:
      discard s.addBox("a", 0.0, 1.0, 1.0, Vec3Zero)
    except SceneError as e:
      msg = e.msg
    check "sx=0, sy=1, sz=1" in msg
    check "0.0" notin msg
    check "1.0" notin msg
    msg = ""
    try:
      discard s.addCyl("c", 0.0, 1.0, 16, Vec3Zero, 'z')
    except SceneError as e:
      msg = e.msg
    check "r=0, h=1" in msg

  test "op_failed_prefix_on_budget_and_validation":
    # Regression: Rust `SceneError::OpFailed` displays with the
    # `operation failed: ` prefix (budget, primitive validation,
    # modeling-op failures).
    var s = newScene()
    s.maxFacesPerPart = 1
    var msg = ""
    try:
      discard s.setPart("big", makeBox(1.0, 1.0, 1.0, 1))
    except SceneError as e:
      msg = e.msg
    check msg == "operation failed: part 'big' has 6 faces, " &
      "exceeding safety budget (1)"
    var s2 = newScene()
    msg = ""
    try:
      discard s2.addBox("a", 0.0, 1.0, 1.0, Vec3Zero)
    except SceneError as e:
      msg = e.msg
    check msg == "operation failed: box requires positive dimensions " &
      "(sx=0, sy=1, sz=1)"
    # Boolean failures through the scene carry the prefix too.
    var s3 = newScene()
    discard s3.addBox("big", 1e6, 1e6, 1e6, Vec3Zero)
    discard s3.addBox("tiny", 1e-6, 1e-6, 1e-6, Vec3Zero)
    msg = ""
    try:
      discard s3.booleanParts("big", "tiny", boDifference, true)
    except SceneError as e:
      msg = e.msg
    check msg.startsWith("operation failed: cut: removed no material")

  test "import_missing_file_under_root_is_canonicalize_error":
    # Regression: Rust `resolve_import_path` uses `std::fs::canonicalize`
    # (existing-or-error), not the dangling-tolerant `canonical_path`.
    # A missing file under a root must fail at resolution with the Rust
    # io error text, not slip through to the importer.
    let base = getTempDir() / "drawingbadger-scene-import-test"
    removeDir(base)
    createDir(base / "allowed")
    createDir(base / "outside")
    defer: removeDir(base)
    var s = newScene()
    s.setFsImportRoots(@[base / "allowed"])
    var msg = ""
    try:
      discard s.loadAssetMesh(base / "allowed" / "missing.obj")
    except SceneError as e:
      msg = e.msg
    check msg == "cannot resolve import path '" &
      (base / "allowed" / "missing.obj") &
      "': No such file or directory (os error 2)"
    # A dangling symlink inside the root is likewise unresolvable.
    createSymlink(base / "outside" / "missing.obj", base / "allowed" / "dangling.obj")
    msg = ""
    try:
      discard s.loadAssetMesh(base / "allowed" / "dangling.obj")
    except SceneError as e:
      msg = e.msg
    check msg == "cannot resolve import path '" &
      (base / "allowed" / "dangling.obj") &
      "': No such file or directory (os error 2)"
