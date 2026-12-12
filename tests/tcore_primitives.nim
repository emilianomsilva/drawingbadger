## Tests for the remaining core/primitives.nim generators: revolve, tube,
## arc tube, sweep, extrude2d, and pipe.

import std/[algorithm, math, strutils, unittest]
import builderbadger/core/[errors, invariants, mesh, primitives, vecmath]

suite "primitives (extended)":
  test "revolve_open_profile_closes_to_axis":
    let m = makeRevolve(@[(1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0)], 32, 1)
    let inv = compute(m)
    check inv.watertight
    check inv.consistentWinding
    check abs(inv.volume - 4.0 * PI) / (4.0 * PI) < 0.02
    check m.surfaces.len > 0

  test "revolve_closed_profile_makes_annulus":
    let m = makeRevolve(
      @[(1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (1.0, 0.0)], 32, 1)
    let inv = compute(m)
    check inv.watertight
    check inv.genus == 1
    check abs(inv.volume - 3.0 * PI) / (3.0 * PI) < 0.02

  test "revolve_rejects_bad_profiles":
    var raised = false
    try:
      discard makeRevolve(@[(-1.0, 0.0), (1.0, 0.0)], 16, 1)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard makeRevolve(@[(0.0, 0.0)], 16, 1)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard makeRevolve(@[(0.0, 0.0), (Inf, 1.0)], 16, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "pipe_is_watertight_genus_one":
    let m = makePipe(1.0, 0.75, 2.0, 32, 1)
    let inv = compute(m)
    check inv.watertight
    check inv.genus == 1
    let bb = m.aabb()
    check abs(bb.max.z - 1.0) < 1e-9
    check m.surfaces.len >= 2

  test "pipe_rejects_bad_radii":
    var raised = false
    try:
      discard makePipe(1.0, 1.0, 2.0, 16, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "extrude_2d_is_watertight":
    let m = makeExtrude2d(@[(0.0, 0.0), (2.0, 0.0), (2.0, 1.0), (0.0, 1.0)], 0.0, 1.0, 1)
    let inv = compute(m)
    check inv.watertight
    check abs(inv.volume - 2.0) < 1e-9
    # CW input is reoriented.
    let cw = makeExtrude2d(@[(0.0, 1.0), (2.0, 1.0), (2.0, 0.0), (0.0, 0.0)], 0.0, 1.0, 1)
    check compute(cw).watertight

  test "tube_along_straight_path":
    let m = makeTube(@[vec3(0.0, 0.0, 0.0), vec3(0.0, 0.0, 2.0)], 0.5, 12, false, 1)
    let inv = compute(m)
    check inv.watertight
    let bb = m.aabb()
    check abs(bb.max.x - 0.5) < 0.02
    check abs(bb.max.z - 2.0) < 1e-9
    # Tagged cylindrical wall + planar caps.
    check m.surfaces.len >= 3

  test "tube_along_polyline":
    let m = makeTube(@[vec3(0.0, 0.0, 0.0), vec3(1.0, 0.0, 1.0), vec3(2.0, 0.0, 2.0)],
      0.3, 10, false, 1)
    check compute(m).watertight

  test "tube_rejects_bad_paths":
    var raised = false
    try:
      discard makeTube(@[vec3(0.0, 0.0, 0.0)], 0.5, 12, false, 1)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard makeTube(@[vec3(0.0, 0.0, 0.0), vec3(0.0, 0.0, 0.0)], 0.5, 12, false, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "arc_tube_circular_and_elliptical":
    let circ = makeArcTube(Vec3Zero, 2.0, 2.0, 0.0, 180.0, 0.3, 24, 12, 1)
    check compute(circ).watertight
    # Half-arc spans +X..-X and positive Z.
    let bb = circ.aabb()
    check bb.max.z > 1.0
    check abs(bb.max.x - 2.0) < 0.5
    let ell = makeArcTube(Vec3Zero, 2.0, 1.0, 0.0, 120.0, 0.2, 24, 10, 1)
    check compute(ell).watertight

  test "sweep_square_profile":
    let prof = @[(-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2)]
    let path = @[vec3(0.0, 0.0, 0.0), vec3(0.0, 0.0, 1.0), vec3(1.0, 0.0, 2.0)]
    let m = makeSweep(prof, path, false, 1)
    let inv = compute(m)
    check inv.watertight
    check m.surfaces.len == 0
    let bb = m.aabb()
    check abs(bb.max.z - 2.0) < 0.3

  test "sweep_rejects_degenerate_profile":
    var raised = false
    try:
      discard makeSweep(@[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)],
        @[vec3(0.0, 0.0, 0.0), vec3(0.0, 0.0, 1.0)], false, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "loft_two_sections_is_watertight":
    let sq = @[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    let m = makeLoft(@[(0.0, sq), (1.0, sq)], 32, 1)
    let inv = compute(m)
    check inv.watertight
    check abs(inv.volume - 4.0) < 0.1

  test "loft_aligns_rings_and_rejects_bad_input":
    let sq = @[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    # Reversed second section still lofts via CCW reorientation + alignment.
    var rev = sq
    reverse(rev)
    let m = makeLoft(@[(0.0, sq), (1.0, rev)], 24, 1)
    check compute(m).watertight
    var raised = false
    try:
      discard makeLoft(@[(0.0, sq)], 24, 1)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard makeLoft(@[(0.0, sq), (0.0, sq)], 24, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "loft_thick_shell":
    let sq = @[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    let m = makeLoftExt(@[(0.0, sq), (1.0, sq)], 24, 0.1, true, 1)
    let inv = compute(m)
    check inv.watertight
    # Thin shell, not a solid: much less volume than the 4.0 solid.
    check inv.volume < 2.0

  test "sheet_open_and_wrapped":
    var grid: seq[seq[Vec3]] = @[]
    for r in 0..<3:
      var row: seq[Vec3] = @[]
      for c in 0..<3:
        row.add(vec3(float(c), float(r), 0.0))
      grid.add(row)
    let open = makeSheet(grid, 0.1, false, 1)
    let inv = compute(open)
    check inv.watertight
    check inv.genus == 0
    let wrapped = makeSheet(grid, 0.1, true, 1)
    check compute(wrapped).watertight

  test "sheet_rejects_bad_grid":
    var raised = false
    try:
      discard makeSheet(@[@[vec3(0.0, 0.0, 0.0)]], 0.1, false, 1)
    except DrawingbadgerError:
      raised = true
    check raised
    raised = false
    try:
      discard makeSheet(@[@[vec3(0.0, 0.0, 0.0), vec3(1.0, 0.0, 0.0)],
        @[vec3(0.0, 1.0, 0.0), vec3(1.0, 1.0, 0.0)]], 0.0, false, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "thread_is_watertight_and_bounded":
    let m = makeThread(0.4, 0.5, 0.2, 2.0, 24, 1)
    let inv = compute(m)
    check inv.watertight
    let bb = m.aabb()
    check abs(bb.max.z - 0.4) < 1e-9
    check abs(bb.max.x - 0.5) < 0.06
    check threadRingCount(1.0) == 8
    check threadRingCount(100.0) == 800

  test "thread_rejects_bad_dims":
    var raised = false
    try:
      discard makeThread(0.5, 0.4, 0.2, 2.0, 24, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "text3d_is_watertight":
    let m = makeText3d("AB-1", 1.0, 0.2, 1)
    check m.faces.len > 0
    let inv = compute(m)
    check inv.watertight
    for f in m.faces:
      check f.hasTag("text")

  test "text3d_rejects_unsupported_chars":
    var raised = false
    try:
      discard makeText3d("A?", 1.0, 0.2, 1)
    except DrawingbadgerError as e:
      raised = true
      check "'?'" in e.msg
    check raised
    raised = false
    try:
      discard makeText3d("   ", 1.0, 0.2, 1)
    except DrawingbadgerError:
      raised = true
    check raised

  test "text3d_utf8_reports_runes_not_bytes":
    # Regression: iterating UTF-8 bytes reported 'Ã' '§' for "Aç".
    var msg = ""
    try:
      discard makeText3d("Aç", 0.5, 0.1, 1)
    except DrawingbadgerError as e:
      msg = e.msg
    check msg ==
      "text3d: unsupported character(s) 'ç' (the built-in font has A-Z, 0-9, space and - . _ : only)"
    check "'Ã'" notin msg
    check "'§'" notin msg

  test "text3d_multi_byte_glyph_width_uses_runes":
    # "AA" and a 2-rune multi-byte string have the same rune count; only the
    # ASCII one renders. The error names each unsupported rune once.
    var msg = ""
    try:
      discard makeText3d("éé", 0.5, 0.1, 1)
    except DrawingbadgerError as e:
      msg = e.msg
    check "'é'" in msg
    check msg.count("'é'") == 1

  test "text3d_control_chars_use_rust_escape_default":
    var msg = ""
    try:
      discard makeText3d("A\tB", 0.5, 0.1, 1)
    except DrawingbadgerError as e:
      msg = e.msg
    check "'\\t'" in msg
    msg = ""
    try:
      discard makeText3d("A" & char(1), 0.5, 0.1, 1)
    except DrawingbadgerError as e:
      msg = e.msg
    check "'\\u{1}'" in msg
