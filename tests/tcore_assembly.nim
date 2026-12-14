## Tests for core/assembly.nim: rich contact info (MTV, contact area),
## the translation-only collision solver, and touching-parts fuse.

import std/[math, options, random, tables, unittest]

import builderbadger/core/[assembly, invariants, mesh, primitives, spatial, vecmath]

func unitBox(id: int, at: Vec3): PolyMesh =
  result = makeBox(1.0, 1.0, 1.0, uint32(id))
  result.translate(at)

func close(a, b: float, eps: float = 1e-6): bool =
  abs(a - b) <= eps

suite "assembly contact info":
  test "intersecting_boxes_report_exact_penetration_and_mtv":
    let a = unitBox(1, vec3(0.0, 0.0, 0.0))
    let b = unitBox(2, vec3(0.5, 0.0, 0.0))
    var opts = defaultContactOptions()
    opts.computeMtv = true
    let info = contactInfo("a", a, 0, "b", b, 1, opts)
    check info.kind == ckIntersecting
    check close(info.penetration, 0.5, 1e-5)
    check close(info.mtv.x, 0.5, 1e-5)
    check close(info.mtv.y, 0.0, 1e-5)
    check close(info.mtv.z, 0.0, 1e-5)

  test "contained_solid_exits_through_nearest_face":
    let a = makeBox(4.0, 4.0, 4.0, 1)
    let b = unitBox(2, vec3(0.5, 0.5, 0.5))
    var opts = defaultContactOptions()
    opts.computeMtv = true
    let info = contactInfo("a", a, 0, "b", b, 1, opts)
    check info.kind == ckIntersecting
    # Exit along +x: a.max.x (2) - b.min.x (0) = 2.
    check close(info.penetration, 2.0, 1e-5)
    check close(info.mtv.x, 2.0, 1e-5)

  test "surfaces_cross_below_contact_classifier_tolerance":
    let a = unitBox(1, vec3(0.0, 0.0, 0.0))
    proc poke(dx: float): PolyMesh =
      result = makeBox(0.1, 0.2, 0.2, 2)
      result.translate(vec3(0.55 + dx, 0.0, 0.0))
    # A 1e-5 protrusion is far below the 1e-4*scale flush tolerance, yet
    # the exact predicate must still see the crossing; exact flush and a
    # 1e-5 gap must not count.
    check surfacesCross(a, poke(-1e-5))
    check not surfacesCross(a, poke(0.0))
    check not surfacesCross(a, poke(1e-5))

  test "surfaces_cross_detects_coplanar_slab_overlap":
    let a = unitBox(1, vec3(0.0, 0.0, 0.0))
    # B overlaps A by 1e-9 with all side faces parallel/coincident: no edge
    # properly pierces a face, yet the solids share positive volume.
    proc slab(dx: float): PolyMesh =
      unitBox(2, vec3(1.0 + dx, 0.0, 0.0))
    check surfacesCross(a, slab(-1e-9))
    check not surfacesCross(a, slab(0.0))
    check not surfacesCross(a, slab(1e-9))

  test "surfaces_cross_prepared_matches_direct_predicate":
    let a = unitBox(1, vec3(0.0, 0.0, 0.0))
    proc poke(dx: float): PolyMesh =
      result = makeBox(0.1, 0.2, 0.2, 2)
      result.translate(vec3(0.55 + dx, 0.0, 0.0))
    let preparedA = prepareSurfaces(a)
    for dx in [-1e-5, 0.0, 1e-5]:
      check surfacesCrossPrepared(preparedA, prepareSurfaces(poke(dx))) ==
        surfacesCross(a, poke(dx))
    # Coplanar slab overlap, exact flush, and far-disjoint pairs.
    check surfacesCrossPrepared(preparedA,
      prepareSurfaces(unitBox(2, vec3(1.0 - 1e-9, 0.0, 0.0))))
    check not surfacesCrossPrepared(preparedA,
      prepareSurfaces(unitBox(2, vec3(1.0, 0.0, 0.0))))
    check not surfacesCrossPrepared(preparedA,
      prepareSurfaces(unitBox(2, vec3(3.0, 0.0, 0.0))))

  test "mtv_is_exact_to_float_precision_without_axis_direction":
    var a = makeBox(1.0, 1.0, 1.0, 1)
    var b = makeBox(1.0, 1.0, 1.0, 2)
    b.rotateDeg(0.0, 0.0, 20.0)
    b.translate(vec3(0.8, 0.3, 0.0))
    var opts = defaultContactOptions()
    opts.computeMtv = true
    let info = contactInfo("a", a, 0, "b", b, 1, opts)
    check info.kind == ckIntersecting
    # A genuine diagonal MTV (the old tolerance-biased search returned
    # an axis-aligned or short result here).
    check abs(info.mtv.y) > 1e-3
    var at = b
    at.translate(info.mtv + info.mtv.normalized * 1e-5)
    check not surfacesCross(a, at)
    var short = b
    short.translate(info.mtv - info.mtv.normalized * 1e-5)
    check surfacesCross(a, short)

  test "rotated_pair_uses_minimal_sat_axis_not_an_aabb_exit":
    var a = makeBox(1.0, 1.0, 1.0, 1)
    var b = makeBox(1.0, 1.0, 1.0, 2)
    b.rotateDeg(10.0, 15.0, 45.0)
    b.translate(vec3(0.8, 0.0, 0.0))
    var opts = defaultContactOptions()
    opts.computeMtv = true
    let info = contactInfo("a", a, 0, "b", b, 1, opts)
    check info.kind == ckIntersecting
    # AABB exits are 1.0 (z) and 1.5 (y); the SAT minimum is ~0.525.
    check info.penetration < 0.55
    var at = b
    at.translate(info.mtv + info.mtv.normalized * 1e-5)
    check not surfacesCross(a, at)
    var short = b
    short.translate(info.mtv - info.mtv.normalized * 1e-5)
    check surfacesCross(a, short)

  test "disjoint_pair_reports_closest_points":
    let a = unitBox(1, vec3(0.0, 0.0, 0.0))
    let b = unitBox(2, vec3(3.0, 0.0, 0.0))
    var opts = defaultContactOptions()
    opts.computeClosest = true
    let info = contactInfo("a", a, 0, "b", b, 1, opts)
    check info.kind == ckDisjoint
    check close(info.minDistance, 2.0, 1e-9)
    check close(info.closestA.x, 0.5, 1e-9)
    check close(info.closestB.x, 2.5, 1e-9)
    check info.penetration == 0.0

  test "flush_contact_area_full_partial_and_edge":
    var opts = defaultContactOptions()
    opts.computeContactArea = true
    let a = unitBox(1, vec3(0.0, 0.0, 0.0))
    let full = unitBox(2, vec3(1.0, 0.0, 0.0))
    let fullInfo = contactInfo("a", a, 0, "b", full, 1, opts)
    check fullInfo.kind == ckFlushContact
    check close(fullInfo.contactArea, 1.0, 1e-9)

    let partial = unitBox(3, vec3(1.0, 0.3, 0.0))
    let partialInfo = contactInfo("a", a, 0, "b", partial, 1, opts)
    check partialInfo.kind == ckFlushContact
    check close(partialInfo.contactArea, 0.7, 1e-9)

    let edge = unitBox(4, vec3(1.0, 1.0, 0.0))
    let edgeInfo = contactInfo("a", a, 0, "b", edge, 1, opts)
    check edgeInfo.kind == ckFlushContact
    check edgeInfo.contactArea < 1e-6

  test "graph_sweep_matches_classify_contact":
    let a = unitBox(1, vec3(0.0, 0.0, 0.0))
    let b = unitBox(2, vec3(0.5, 0.0, 0.0))
    let c = unitBox(3, vec3(10.0, 0.0, 0.0))
    let entries = @[
      assemblyEntry("a", a, 0),
      assemblyEntry("b", b, 1),
      assemblyEntry("c", c, 2),
    ]
    let graph = buildContactGraph(entries, defaultContactOptions())
    check graph.contacts.len == 1
    check graph.contacts[0].a == "a" and graph.contacts[0].b == "b"
    check graph.contacts[0].kind ==
      classifyContact(a, b, 3e-4, none(float))[0]
    check graph.contacts[0].kind == ckIntersecting
    check not graph.incomplete

suite "assembly solver":
  test "free_pair_splits_move_by_volume":
    var entries = @[
      assemblyEntry("a", unitBox(1, vec3(0.0, 0.0, 0.0)), 0),
      assemblyEntry("b", unitBox(2, vec3(0.5, 0.0, 0.0)), 1),
    ]
    let rep = solveCollisions(entries, defaultSolveOptions())
    check rep.converged
    check rep.residual.len == 0
    check rep.moves.len == 2
    # Equal 1x1x1 volumes: each side takes half of the 0.5 overlap.
    check close(rep.deltas[0].x, -0.25, 1e-5)
    check close(rep.deltas[1].x, 0.25, 1e-5)
    check classifyContact(
      entries[0].mesh, entries[1].mesh, 0.01, none(float))[0] != ckIntersecting

  test "pinned_entry_never_moves":
    var entries = @[
      assemblyEntry("a", unitBox(1, vec3(0.0, 0.0, 0.0)), 0),
      assemblyEntry("b", unitBox(2, vec3(0.5, 0.0, 0.0)), 1),
    ]
    var opts = defaultSolveOptions()
    opts.pinned = @["a"]
    let rep = solveCollisions(entries, opts)
    check rep.converged
    check rep.deltas[0].lenSq == 0.0
    check close(rep.deltas[1].x, 0.5, 1e-5)
    check close(entries[0].mesh.aabb().center().x, 0.0, 1e-12)

  test "both_pinned_reports_residual_not_success":
    var entries = @[
      assemblyEntry("a", unitBox(1, vec3(0.0, 0.0, 0.0)), 0),
      assemblyEntry("b", unitBox(2, vec3(0.5, 0.0, 0.0)), 1),
    ]
    var opts = defaultSolveOptions()
    opts.pinned = @["a", "b"]
    let rep = solveCollisions(entries, opts)
    check not rep.converged
    check rep.residual.len == 1
    check rep.residual[0] == ("a", "b")
    check rep.moves.len == 0

  test "axis_lock_can_block_resolution":
    var entries = @[
      assemblyEntry("a", unitBox(1, vec3(0.0, 0.0, 0.0)), 0),
      assemblyEntry("b", unitBox(2, vec3(0.5, 0.0, 0.0)), 1),
    ]
    var opts = defaultSolveOptions()
    opts.pinned = @["a"]
    opts.lockAxes = @['y', 'z']
    let rep = solveCollisions(entries, opts)
    check not rep.converged
    check rep.residual.len == 1
    check rep.deltas[1].lenSq == 0.0

  test "ignored_pair_is_left_alone":
    var entries = @[
      assemblyEntry("a", unitBox(1, vec3(0.0, 0.0, 0.0)), 0),
      assemblyEntry("b", unitBox(2, vec3(0.5, 0.0, 0.0)), 1),
    ]
    var opts = defaultSolveOptions()
    opts.ignorePairs = @[("a", "b")]
    let rep = solveCollisions(entries, opts)
    check rep.converged
    check rep.moves.len == 0

  test "clearance_target_adds_gap":
    var entries = @[
      assemblyEntry("a", unitBox(1, vec3(0.0, 0.0, 0.0)), 0),
      assemblyEntry("b", unitBox(2, vec3(0.5, 0.0, 0.0)), 1),
    ]
    var opts = defaultSolveOptions()
    opts.pinned = @["a"]
    opts.clearance = 0.1
    let rep = solveCollisions(entries, opts)
    check rep.converged
    check close(rep.deltas[1].x, 0.6, 1e-5)

  test "seat_gaps_closes_micro_gap_flush":
    var entries = @[
      assemblyEntry("a", unitBox(1, vec3(0.0, 0.0, 0.0)), 0),
      assemblyEntry("b", unitBox(2, vec3(1.02, 0.0, 0.0)), 1),
    ]
    var opts = defaultSolveOptions()
    opts.grazingRatio = 0.05
    opts.seatGaps = true
    opts.pinned = @["a"]
    let rep = solveCollisions(entries, opts)
    check rep.converged
    check classifyContact(
      entries[0].mesh, entries[1].mesh, 0.05, none(float))[0] == ckFlushContact

  test "solver_separates_contained_solid":
    var big = makeBox(4.0, 4.0, 4.0, 1)
    var entries = @[
      assemblyEntry("big", big, 0),
      assemblyEntry("small", unitBox(2, vec3(0.5, 0.5, 0.5)), 1),
    ]
    var opts = defaultSolveOptions()
    opts.pinned = @["big"]
    let rep = solveCollisions(entries, opts)
    check rep.converged
    check classifyContact(
      entries[0].mesh, entries[1].mesh, 0.01, none(float))[0] != ckIntersecting
    discard big

  test "fuzz_random_box_scenes_never_report_silent_success":
    # Deterministic pseudo-random scenes: whenever the solver claims
    # convergence, a brute-force pair check must agree (no proper
    # surface crossing and no classifier intersection); otherwise the
    # report must name residual pairs instead of succeeding silently.
    var rng = initRand(987654321)
    for sceneIdx in 0 ..< 10:
      var entries: seq[AssemblyEntry] = @[]
      let n = 5 + rng.rand(4)
      for i in 0 ..< n:
        var m = makeBox(
          0.5 + rng.rand(1.0), 0.5 + rng.rand(1.0), 0.5 + rng.rand(1.0),
          uint32(i + 1))
        m.translate(vec3(
          rng.rand(2.0) - 1.0, rng.rand(2.0) - 1.0, rng.rand(2.0) - 1.0))
        entries.add assemblyEntry("p" & $i, m, i)
      var opts = defaultSolveOptions()
      opts.pinned = @["p0"]
      let rep = solveCollisions(entries, opts)
      if rep.converged:
        check rep.residual.len == 0
        for i in 0 ..< entries.len:
          for j in i + 1 ..< entries.len:
            check not surfacesCross(entries[i].mesh, entries[j].mesh)
            check not clearance(entries[i].mesh, entries[j].mesh).intersecting
      else:
        check rep.residual.len > 0
      discard sceneIdx

suite "assembly fuse":
  test "flush_face_pair_fuses_to_one_solid":
    var parts = initOrderedTable[string, PolyMesh]()
    parts["a"] = unitBox(1, vec3(0.0, 0.0, 0.0))
    parts["b"] = unitBox(2, vec3(1.0, 0.0, 0.0))
    let (fused, rep) = fuseParts(parts, defaultFuseOptions(),
      proc(name: string): string {.closure.} = "")
    check fused.len == 1
    check rep.components.len == 1
    check rep.failures.len == 0
    let inv = compute(fused["a"])
    check inv.components == 1
    check inv.watertight
    check close(inv.volume, 2.0, 1e-6)

  test "partial_flush_and_intersecting_corner_fuse":
    var parts = initOrderedTable[string, PolyMesh]()
    parts["a"] = unitBox(1, vec3(0.0, 0.0, 0.0))
    parts["b"] = unitBox(2, vec3(1.0, 0.3, 0.0))
    let (fused, rep) = fuseParts(parts, defaultFuseOptions(),
      proc(name: string): string {.closure.} = "")
    check fused.len == 1
    check rep.components.len == 1

    var walls = initOrderedTable[string, PolyMesh]()
    var wf = makeBox(7.0, 0.2, 2.6, 3)
    wf.translate(vec3(0.0, 4.4, 2.1))
    var wl = makeBox(0.2, 9.0, 2.6, 4)
    wl.translate(vec3(-3.4, 0.0, 2.1))
    walls["fundos"] = wf
    walls["esquerda"] = wl
    let (fusedWalls, repWalls) = fuseParts(walls, defaultFuseOptions(),
      proc(name: string): string {.closure.} = "wall")
    check fusedWalls.len == 1
    check repWalls.components.len == 1
    let wallInv = compute(fusedWalls["esquerda"])
    check wallInv.components == 1
    # Corner overlap is 0.2 x 0.2 x 2.6 = 0.104 out of 3.64 + 4.68.
    check close(wallInv.volume, 3.64 + 4.68 - 0.104, 1e-4)

  test "edge_touch_never_fuses":
    var parts = initOrderedTable[string, PolyMesh]()
    parts["a"] = unitBox(1, vec3(0.0, 0.0, 0.0))
    parts["b"] = unitBox(2, vec3(1.0, 1.0, 0.0))
    let (fused, rep) = fuseParts(parts, defaultFuseOptions(),
      proc(name: string): string {.closure.} = "")
    check fused.len == 2
    check rep.components.len == 0
    check rep.failures.len == 0

  test "different_compatibility_keys_never_fuse":
    var parts = initOrderedTable[string, PolyMesh]()
    parts["a"] = unitBox(1, vec3(0.0, 0.0, 0.0))
    parts["b"] = unitBox(2, vec3(1.0, 0.0, 0.0))
    let (fused, rep) = fuseParts(parts, defaultFuseOptions(),
      proc(name: string): string {.closure.} =
        (if name == "a": "wall" else: "column"))
    check fused.len == 2
    check rep.components.len == 0
