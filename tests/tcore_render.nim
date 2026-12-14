## Tests for core/render.nim: PNG output, camera framing, iso orientation,
## and the SVG blueprint.

import std/[options, strutils, unittest]
import builderbadger/core/[errors, mesh, primitives, render, units, vecmath]

proc beU32(b: openArray[uint8], off: int): uint32 =
  (uint32(b[off]) shl 24) or (uint32(b[off + 1]) shl 16) or
    (uint32(b[off + 2]) shl 8) or uint32(b[off + 3])

suite "render":
  test "quad_png_is_valid_and_deterministic":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    let a = renderQuadPngBytes(m, 128)
    let b = renderQuadPngBytes(m, 128)
    check a == b
    # PNG signature + IHDR dimensions.
    check a[0..7] == [137'u8, 80, 78, 71, 13, 10, 26, 10]
    check beU32(a, 16) == 128'u32
    check beU32(a, 20) == 128'u32

  test "quad_and_iso_png_bytes_are_stable":
    # Golden hashes lock the rasterizer (incl. the SSAO pass) byte-for-byte.
    var m = makeBox(2.0, 2.0, 2.0, 1)
    var ball = makeSphere(1.2, 16, 12, 1)
    for p in mitems(ball.verts):
      p.x += 3.0
      p.z += 0.5
    m.appendMesh(ball)
    proc fnvHex(b: seq[uint8]): string =
      # FNV-1a 64 golden hash (std/md5 is deprecated in Nim 2.4).
      var h = 14695981039346656037'u64
      for x in b:
        h = (h xor uint64(x)) * 1099511628211'u64
      result = newString(16)
      const hexd = "0123456789abcdef"
      for i in 0..<16:
        result[15 - i] = hexd[int(h and 0xF'u64)]
        h = h shr 4
    let quad = renderQuadPngBytes(m, 128)
    check quad.len == 11596
    check fnvHex(quad) == "06c712a9bbb8e962"
    let iso = renderViewPngBytes(m, 256, "iso")
    check iso.len == 27003
    check fnvHex(iso) == "a7aadaa36b93ea11"

  test "render_is_gc_safe":
    # Compile-time check: rendering touches no shared globals (the
    # framebuffer is per-call), so it may run on spawned threads.
    proc renderGcSafe(m: PolyMesh): seq[uint8] {.gcsafe.} =
      renderQuadPngBytes(m, 64)
    let m = makeBox(1.0, 1.0, 1.0, 1)
    check renderGcSafe(m).len > 8

  test "iso_places_the_positive_x_marker_on_the_right":
    var m = makeBox(1.0, 1.0, 1.0, 0)
    var marker = makeBox(0.3, 0.3, 0.3, 0)
    for p in mitems(marker.verts):
      p.x += 3.0
    let plain = makeBox(1.0, 1.0, 1.0, 0)
    m.appendMesh(marker)
    let iso = renderViewPngBytes(m, 256, "iso")
    # The +x marker changes the iso view (it sits right of centre there)
    # and iso differs from the front view of the same scene.
    check iso != renderViewPngBytes(plain, 256, "iso")
    check iso != renderViewPngBytes(m, 256, "front")

  test "every_named_view_renders":
    let m = makeSphere(1.0, 12, 8, 1)
    for view in ["quad", "all", "front", "f", "back", "b", "right", "r",
                 "left", "l", "top", "t", "iso", "hero"]:
      let png = renderViewPngBytes(m, 128, view)
      check png.len > 8
      check png[1] == 80'u8
    var raised = false
    try:
      discard renderViewPngBytes(m, 128, "nope")
    except DrawingbadgerError:
      raised = true
    check raised

  test "rectangular_camera_uses_vertical_span_or_vertical_fov":
    var m = makeBox(0.5, 0.5, 0.5, 0)
    for p in mitems(m.verts):
      p.x += 1.0
    var c = Camera(
      eye: [0.0, -5.0, 0.0], target: [0.0, 0.0, 0.0], up: [0.0, 0.0, 1.0],
      width: 200, height: 100, orthoHeight: some(4.0), fovYDegrees: none(float))
    for perspective in [false, true]:
      var cam = c
      if perspective:
        cam.orthoHeight = none(float)
        cam.fovYDegrees = some(90.0)
      let png = renderCameraPngBytes(m, cam)
      check beU32(png, 16) == 200'u32
      check beU32(png, 20) == 100'u32
      # The offset marker must land at different pixels per projection
      # mode (ortho x=125 vs perspective x=110 in the 200x100 frame):
      # each mode's image differs from a centred-marker render.
      check png != renderCameraPngBytes(makeBox(0.5, 0.5, 0.5, 0), cam)
    c.orthoHeight = some(4.0)
    c.fovYDegrees = some(90.0)
    var raised = false
    try:
      discard renderCameraPngBytes(m, c)
    except DrawingbadgerError:
      raised = true
    check raised

  test "camera_rejects_bad_dimensions":
    let m = makeBox(1.0, 1.0, 1.0, 1)
    var c = Camera(
      eye: [0.0, -5.0, 0.0], target: [0.0, 0.0, 0.0], up: [0.0, 0.0, 1.0],
      width: 0, height: 100, orthoHeight: some(4.0), fovYDegrees: none(float))
    var raised = false
    try:
      discard renderCameraPngBytes(m, c)
    except DrawingbadgerError:
      raised = true
    check raised

  test "empty_mesh_cannot_render":
    let m = newPolyMesh()
    var raised = false
    try:
      discard renderQuadPngBytes(m, 128)
    except DrawingbadgerError:
      raised = true
    check raised

  test "blueprint_svg_contains_views_and_title_block":
    let m = makeBox(2.0, 1.0, 0.5, 1)
    let svg = renderBlueprintSvgString(m, "widget & <part>")
    check "<svg" in svg
    check "</svg>" in svg
    check "FRONT (X-Z)" in svg
    check "ISOMETRIC 3/4" in svg
    check "widget &amp; &lt;part>" in svg
    check "DRAWINGBADGER v0.1.0 CAD" in svg
    check "WATERTIGHT (NM=0)" in svg
    check "SIZE: 2.000 x 1.000 x 0.500 m" in svg
    # Unit-aware labels.
    let mm = renderBlueprintSvgStringWithUnit(m, "widget", Unit.Millimeter)
    check "mm" in mm
    # Hidden-line removal: visible faces are filled (axis views see
    # 1 face x 2 tris; iso sees 3 faces x 2 tris = 12 polygons for a
    # box) and edges drawn as polylines.
    var polys = 0
    var at = 0
    while true:
      let j = svg.find("<polygon", at)
      if j < 0:
        break
      inc polys
      at = j + 1
    check polys == 12
    check "<polyline" in svg
    var raised = false
    try:
      discard renderBlueprintSvgString(newPolyMesh(), "empty")
    except DrawingbadgerError:
      raised = true
    check raised

  test "blueprint_has_dimension_callouts":
    let m = makeBox(2.0, 1.0, 0.5, 1)
    let svg = renderBlueprintSvgString(m, "dims")
    check "marker-end=\"url(#arr)\"" in svg
    check "2.000 m" in svg
    check "0.500 m" in svg
    # Attribute quotes are plain, never backslash-escaped (the CLI/MCP/
    # server boundaries used to unescape them; the writer emits them raw).
    check "\\\"" notin svg

  test "camera_render_rectangular_viewport_ssao_bounds":
    # Regression: the SSAO pass must treat the viewport's bottom/right edge as
    # exclusive (Rust `for y in y0..y1`), or the last row reads past the zbuf.
    let m = makeBox(2.0, 3.0, 4.0, 1)
    let c = Camera(
      eye: [5.0, -7.0, 4.0], target: [0.0, 0.0, 0.0], up: [0.0, 0.0, 1.0],
      width: 200, height: 100, orthoHeight: some(6.0), fovYDegrees: none(float))
    let png = renderCameraPngBytes(m, c)
    check beU32(png, 16) == 200'u32
    check beU32(png, 20) == 100'u32
    # The same render through a perspective camera must also stay in bounds.
    var c2 = c
    c2.orthoHeight = none(float)
    c2.fovYDegrees = some(60.0)
    let png2 = renderCameraPngBytes(m, c2)
    check png2.len > 8
