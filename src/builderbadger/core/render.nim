## Software 3D preview renderer.
##
## Port of `drawingbadger-core/src/render.rs` and `render/camera.rs`: a 2x2 studio
## contact sheet (Front / Right / Top / Isometric) with Z-buffered
## hemisphere+key+rim shading, per-face PBR base colors, sharp feature-edge
## overlays, a pure-Nim PNG encoder, and an SVG engineering blueprint.

import std/[algorithm, math, options, strutils, tables]
import ./[errors, invariants, mesh, simd, units, vecmath]

type
  ## One frame of a camera path, in right-handed Z-up scene coordinates.
  Camera* = object
    eye*: array[3, float]
    target*: array[3, float]
    up*: array[3, float]
    width*: int
    height*: int
    orthoHeight*: Option[float]
    fovYDegrees*: Option[float]

  OrthoCam = object
    right: Vec3
    up: Vec3
    fwd: Vec3 ## pointing from camera toward scene

  Frame = object
    axes: OrthoCam
    eye: Vec3
    center: array[2, float]
    scale: float
    perspective: bool
    near: float
    depthMin: float
    depthSpan: float

  Framebuffer* = object
    w*: int
    h*: int
    rgb*: seq[uint8]
    zbuf*: seq[float32]

func fromDir(viewDir, worldUp: Vec3): OrthoCam =
  let fwd = viewDir.normalized
  let right = fwd.cross(worldUp).normalized
  let up = right.cross(fwd).normalized
  OrthoCam(right: right, up: up, fwd: fwd)

func newFrame(camera: Camera, m: PolyMesh): Frame =
  if not (camera.width >= 1 and camera.width <= 2048) or
      not (camera.height >= 1 and camera.height <= 2048):
    raise newException(DrawingbadgerError, "camera width and height must each be in 1..=2048")
  let eye = fromArray(camera.eye)
  let direction = fromArray(camera.target) - eye
  let axes = fromDir(direction, fromArray(camera.up).normalized)
  if axes.right.lenSq < 0.99 or not direction.len.isFinite:
    raise newException(DrawingbadgerError, "eye, target and up must define a finite camera frame")
  let height = float(camera.height)
  var scale = 1.0
  var perspective = false
  if camera.orthoHeight.isSome and camera.fovYDegrees.isNone and
      camera.orthoHeight.get.isFinite and camera.orthoHeight.get > 0.0:
    scale = height / camera.orthoHeight.get
  elif camera.orthoHeight.isNone and camera.fovYDegrees.isSome and
      camera.fovYDegrees.get > 0.0 and camera.fovYDegrees.get < 180.0:
    scale = height * 0.5 / tan(toRadians(camera.fovYDegrees.get) * 0.5)
    perspective = true
  else:
    raise newException(
      DrawingbadgerError, "supply one positive ortho_height or fov_y_degrees in (0, 180)")
  let near = direction.len * 1e-4
  var lo = Inf
  var hi = NegInf
  for p in m.verts:
    let d = fmax((p - eye).dot(axes.fwd), near)
    lo = fmin(lo, d)
    hi = fmax(hi, d)
  if perspective:
    # Negative reciprocal eye distance interpolates linearly on screen.
    lo = -1.0 / lo
    hi = -1.0 / hi
  Frame(
    axes: axes,
    eye: eye,
    center: [float(camera.width) * 0.5, height * 0.5],
    scale: scale,
    perspective: perspective,
    near: near,
    depthMin: lo,
    depthSpan: fmax(hi - lo, 1e-12),
  )

func distance(f: Frame, p: Vec3): float =
  (p - f.eye).dot(f.axes.fwd)

func bufferDepth(f: Frame, d: float): float =
  let z = if f.perspective: -1.0 / d else: d
  (z - f.depthMin) / f.depthSpan

func project(f: Frame, p: Vec3): array[3, float] =
  let offset = p - f.eye
  let d = offset.dot(f.axes.fwd)
  let s = if f.perspective: f.scale / d else: f.scale
  [
    f.center[0] + offset.dot(f.axes.right) * s,
    f.center[1] - offset.dot(f.axes.up) * s,
    d,
  ]

## Clip only when the mesh crosses the eye plane. Shared intersections stay
## indexed so the feature-edge pass does not outline triangle boundaries.
proc clip(f: Frame, m: PolyMesh): Option[PolyMesh] =
  var allFront = true
  for p in m.verts:
    if f.distance(p) < f.near:
      allFront = false
      break
  if allFront:
    return none(PolyMesh)
  var outp = newPolyMesh()
  outp.materials = m.materials
  outp.smoothAngleDeg = m.smoothAngleDeg
  outp.weightedNormals = m.weightedNormals
  outp.verts = m.verts
  var intersections: Table[(int, int), int]
  for i, face in m.faces:
    var faceAllFront = true
    for v in face.verts:
      if f.distance(m.verts[v]) < f.near:
        faceAllFront = false
        break
    if faceAllFront:
      outp.faces.add(face)
      continue
    for tri in m.triangulateFace(i):
      var clipped: seq[int] = @[]
      for k in 0..<3:
        let a = tri[k]
        let b = tri[(k + 1) mod 3]
        let (p, q) = (m.verts[a], m.verts[b])
        let (da, db) = (f.distance(p), f.distance(q))
        if da >= f.near:
          clipped.add(a)
        if (da < f.near and db > f.near) or (da > f.near and db < f.near):
          let key = edgeKey(a, b)
          if intersections.hasKey(key):
            clipped.add(intersections[key])
          else:
            let id = outp.addVert(p + (q - p) * ((f.near - da) / (db - da)))
            intersections[key] = id
            clipped.add(id)
      if clipped.len >= 3:
        let index = outp.addFace(clipped, face.opId, none(string))
        outp.faces[index].matId = face.matId
  outp.compactUnusedVerts()
  some(outp)

# ---------------------------------------------------------------------------
# Framebuffer
# ---------------------------------------------------------------------------

## Per-call render framebuffer (Rust keeps a thread-local pool; Nim
## allocates per call so rendering stays GC-safe/thread-safe).

func setPx(fb: var Framebuffer, x, y: int, r, g, b: uint8) =
  if x < 0 or y < 0 or x >= fb.w or y >= fb.h:
    return
  let idx = (y * fb.w + x) * 3
  fb.rgb[idx] = r
  fb.rgb[idx + 1] = g
  fb.rgb[idx + 2] = b

func prepInvEdx(edx: float32): (float32, int8) =
  if edx > 1e-12'f32: (1.0'f32 / edx, 1'i8)
  elif edx < -1e-12'f32: (1.0'f32 / edx, -1'i8)
  else: (0.0'f32, 0'i8)

func scanlineDxSpan(
    w0Row, w1Row, w2Row: float32,
    invE: array[3, (float32, int8)],
    maxDx: int,
): Option[(int, int)] =
  if maxDx < 8:
    return some((0, maxDx))
  var lo = 0.0'f32
  var hi = float32(maxDx)
  let ws = [w0Row, w1Row, w2Row]
  for k in 0..2:
    let w = ws[k]
    let (invEdx, dir) = invE[k]
    if dir > 0:
      lo = max(lo, (-1e-4'f32 - w) * invEdx)
    elif dir < 0:
      hi = min(hi, (-1e-4'f32 - w) * invEdx)
    elif w < -1e-4'f32:
      return none((int, int))
  if lo > hi + 1.0'f32 or hi < -1.0'f32 or lo > float32(maxDx) + 1.0'f32:
    return none((int, int))
  let s0 = max(int(floor(lo)) - 1, 0)
  let s1 = min(int(ceil(hi)) + 1, maxDx)
  if s0 <= s1: some((s0, s1)) else: none((int, int))

func reset(fb: var Framebuffer, w, h: int) =
  fb.w = w
  fb.h = h
  let rgbLen = w * h * 3
  if fb.rgb.len != rgbLen:
    fb.rgb.setLen(rgbLen)
  let invH = 1.0'f32 / float32(max(h, 1))
  # Subtle studio vertical gradient.
  for y in 0..<h:
    let t = float32(y) * invH
    let r = uint8(int(246.0'f32 - 12.0'f32 * t))
    let g = uint8(int(248.0'f32 - 11.0'f32 * t))
    let b = uint8(int(252.0'f32 - 8.0'f32 * t))
    let rowBase = y * w * 3
    for x in 0..<w:
      let o = rowBase + x * 3
      fb.rgb[o] = r
      fb.rgb[o + 1] = g
      fb.rgb[o + 2] = b
  let zLen = w * h
  if fb.zbuf.len != zLen:
    fb.zbuf.setLen(zLen)
  # 2.0 is the finite sentinel for "no geometry" (fast branchless SSAO).
  for i in 0..<zLen:
    fb.zbuf[i] = 2.0'f32

proc rasterTri(
    fb: var Framebuffer,
    p0, p1, p2: array[3, float32],
    color: array[3, uint8],
    vp: (int, int, int, int),
) =
  let area = (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p2[0] - p0[0]) * (p1[1] - p0[1])
  let absArea = abs(area)
  if absArea < 1e-4'f32:
    return
  let minX = int(floor(min(min(p0[0], p1[0]), p2[0])))
  let maxX = int(ceil(max(max(p0[0], p1[0]), p2[0])))
  let minY = int(floor(min(min(p0[1], p1[1]), p2[1])))
  let maxY = int(ceil(max(max(p0[1], p1[1]), p2[1])))
  let x0 = max(minX, vp[0])
  let x1 = min(maxX, vp[2] - 1)
  let y0 = max(minY, vp[1])
  let y1 = min(maxY, vp[3] - 1)
  if x0 > x1 or y0 > y1:
    return

  let sign = float32(sgn(area))
  let invAreaS = 1.0'f32 / absArea

  let e0Dx = (p1[1] - p2[1]) * sign
  let e0Dy = (p2[0] - p1[0]) * sign
  let e1Dx = (p2[1] - p0[1]) * sign
  let e1Dy = (p0[0] - p2[0]) * sign
  let e2Dx = (p0[1] - p1[1]) * sign
  let e2Dy = (p1[0] - p0[0]) * sign

  let z0s = p0[2]
  let dzDw1 = (p1[2] - p0[2]) * invAreaS
  let dzDw2 = (p2[2] - p0[2]) * invAreaS
  let dzDx = e1Dx * dzDw1 + e2Dx * dzDw2
  let dzDy = e1Dy * dzDw1 + e2Dy * dzDw2

  let px0 = float32(x0) + 0.5'f32
  let py0 = float32(y0) + 0.5'f32
  var w0Row = ((p1[0] - px0) * (p2[1] - py0) - (p2[0] - px0) * (p1[1] - py0)) * sign
  var w1Row = ((p2[0] - px0) * (p0[1] - py0) - (p0[0] - px0) * (p2[1] - py0)) * sign
  var w2Row = ((p0[0] - px0) * (p1[1] - py0) - (p1[0] - px0) * (p0[1] - py0)) * sign
  var zRow = z0s + w1Row * dzDw1 + w2Row * dzDw2

  let c0 = color[0]
  let c1 = color[1]
  let c2 = color[2]
  let negEps = splat(-1e-4'f32)
  let e0Dx4 = splat(e0Dx * 4.0'f32)
  let e1Dx4 = splat(e1Dx * 4.0'f32)
  let e2Dx4 = splat(e2Dx * 4.0'f32)
  let dzDx4 = splat(dzDx * 4.0'f32)

  let x0u = x0
  let x1u = x1
  let maxDx = x1u - x0u
  let invE = [prepInvEdx(e0Dx), prepInvEdx(e1Dx), prepInvEdx(e2Dx)]
  for y in y0..y1:
    let spanOpt = scanlineDxSpan(w0Row, w1Row, w2Row, invE, maxDx)
    if spanOpt.isSome:
      let (s0, s1) = spanOpt.get
      let row = y * fb.w
      let dxf = float32(s0)
      var dx = s0
      let endX = s1 + 1
      if dx + 4 <= endX:
        var w0v = stepFrom(w0Row + dxf * e0Dx, e0Dx)
        var w1v = stepFrom(w1Row + dxf * e1Dx, e1Dx)
        var w2v = stepFrom(w2Row + dxf * e2Dx, e2Dx)
        var zv = stepFrom(zRow + dxf * dzDx, dzDx)
        while dx + 4 <= endX:
          let inside = w0v.ge(negEps).maskAnd(w1v.ge(negEps)).maskAnd(w2v.ge(negEps))
          let zBase = row + x0u + dx
          let zcur = loadSlice(toOpenArray(fb.zbuf, zBase, zBase + 3))
          let pass = inside.maskAnd(zv.lt(zcur))
          let mask = pass.bitmask()
          if mask == 0x0F'u8:
            zv.storeSlice(toOpenArray(fb.zbuf, zBase, zBase + 3))
            let ci = (row + x0u + dx) * 3
            fb.rgb[ci] = c0
            fb.rgb[ci + 1] = c1
            fb.rgb[ci + 2] = c2
            fb.rgb[ci + 3] = c0
            fb.rgb[ci + 4] = c1
            fb.rgb[ci + 5] = c2
            fb.rgb[ci + 6] = c0
            fb.rgb[ci + 7] = c1
            fb.rgb[ci + 8] = c2
            fb.rgb[ci + 9] = c0
            fb.rgb[ci + 10] = c1
            fb.rgb[ci + 11] = c2
          elif mask != 0:
            select(pass, zv, zcur).storeSlice(toOpenArray(fb.zbuf, zBase, zBase + 3))
            for lane in 0..3:
              if (mask and (1'u8 shl lane)) != 0:
                let ci = (row + x0u + dx + lane) * 3
                fb.rgb[ci] = c0
                fb.rgb[ci + 1] = c1
                fb.rgb[ci + 2] = c2
          w0v = w0v + e0Dx4
          w1v = w1v + e1Dx4
          w2v = w2v + e2Dx4
          zv = zv + dzDx4
          dx += 4
      if dx < endX:
        let tf = float32(dx)
        var w0 = w0Row + tf * e0Dx
        var w1 = w1Row + tf * e1Dx
        var w2 = w2Row + tf * e2Dx
        var z = zRow + tf * dzDx
        while dx < endX:
          let zi = row + x0u + dx
          if w0 >= -1e-4'f32 and w1 >= -1e-4'f32 and w2 >= -1e-4'f32 and z < fb.zbuf[zi]:
            fb.zbuf[zi] = z
            let ci = zi * 3
            fb.rgb[ci] = c0
            fb.rgb[ci + 1] = c1
            fb.rgb[ci + 2] = c2
          w0 += e0Dx
          w1 += e1Dx
          w2 += e2Dx
          z += dzDx
          dx += 1
    w0Row += e0Dy
    w1Row += e1Dy
    w2Row += e2Dy
    zRow += dzDy

proc rasterTriGouraud(
    fb: var Framebuffer,
    p0, p1, p2: array[3, float32],
    c0, c1, c2: array[3, float32],
    vp: (int, int, int, int),
) =
  let area = (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p2[0] - p0[0]) * (p1[1] - p0[1])
  let absArea = abs(area)
  if absArea < 1e-4'f32:
    return
  let minX = int(floor(min(min(p0[0], p1[0]), p2[0])))
  let maxX = int(ceil(max(max(p0[0], p1[0]), p2[0])))
  let minY = int(floor(min(min(p0[1], p1[1]), p2[1])))
  let maxY = int(ceil(max(max(p0[1], p1[1]), p2[1])))
  let x0 = max(minX, vp[0])
  let x1 = min(maxX, vp[2] - 1)
  let y0 = max(minY, vp[1])
  let y1 = min(maxY, vp[3] - 1)
  if x0 > x1 or y0 > y1:
    return

  let sign = float32(sgn(area))
  let invAreaS = 1.0'f32 / absArea
  let e0Dx = (p1[1] - p2[1]) * sign
  let e0Dy = (p2[0] - p1[0]) * sign
  let e1Dx = (p2[1] - p0[1]) * sign
  let e1Dy = (p0[0] - p2[0]) * sign
  let e2Dx = (p0[1] - p1[1]) * sign
  let e2Dy = (p1[0] - p0[0]) * sign
  let dzDw1 = (p1[2] - p0[2]) * invAreaS
  let dzDw2 = (p2[2] - p0[2]) * invAreaS
  let dzDx = e1Dx * dzDw1 + e2Dx * dzDw2
  let dzDy = e1Dy * dzDw1 + e2Dy * dzDw2
  let drDw1 = (c1[0] - c0[0]) * invAreaS
  let drDw2 = (c2[0] - c0[0]) * invAreaS
  let drDx = e1Dx * drDw1 + e2Dx * drDw2
  let drDy = e1Dy * drDw1 + e2Dy * drDw2
  let dgDw1 = (c1[1] - c0[1]) * invAreaS
  let dgDw2 = (c2[1] - c0[1]) * invAreaS
  let dgDx = e1Dx * dgDw1 + e2Dx * dgDw2
  let dgDy = e1Dy * dgDw1 + e2Dy * dgDw2
  let dbDw1 = (c1[2] - c0[2]) * invAreaS
  let dbDw2 = (c2[2] - c0[2]) * invAreaS
  let dbDx = e1Dx * dbDw1 + e2Dx * dbDw2
  let dbDy = e1Dy * dbDw1 + e2Dy * dbDw2

  let px0 = float32(x0) + 0.5'f32
  let py0 = float32(y0) + 0.5'f32
  var w0Row = ((p1[0] - px0) * (p2[1] - py0) - (p2[0] - px0) * (p1[1] - py0)) * sign
  var w1Row = ((p2[0] - px0) * (p0[1] - py0) - (p0[0] - px0) * (p2[1] - py0)) * sign
  var w2Row = ((p0[0] - px0) * (p1[1] - py0) - (p1[0] - px0) * (p0[1] - py0)) * sign
  var zRow = p0[2] + w1Row * dzDw1 + w2Row * dzDw2
  var rRow = c0[0] + w1Row * drDw1 + w2Row * drDw2
  var gRow = c0[1] + w1Row * dgDw1 + w2Row * dgDw2
  var bRow = c0[2] + w1Row * dbDw1 + w2Row * dbDw2

  let negEps = splat(-1e-4'f32)
  let zero4 = splat(0.0'f32)
  let c2554 = splat(255.0'f32)
  let e0Dx4 = splat(e0Dx * 4.0'f32)
  let e1Dx4 = splat(e1Dx * 4.0'f32)
  let e2Dx4 = splat(e2Dx * 4.0'f32)
  let dzDx4 = splat(dzDx * 4.0'f32)
  let drDx4 = splat(drDx * 4.0'f32)
  let dgDx4 = splat(dgDx * 4.0'f32)
  let dbDx4 = splat(dbDx * 4.0'f32)

  let x0u = x0
  let x1u = x1
  let maxDx = x1u - x0u
  let invE = [prepInvEdx(e0Dx), prepInvEdx(e1Dx), prepInvEdx(e2Dx)]
  for y in y0..y1:
    let spanOpt = scanlineDxSpan(w0Row, w1Row, w2Row, invE, maxDx)
    if spanOpt.isSome:
      let (s0, s1) = spanOpt.get
      let row = y * fb.w
      let dxf = float32(s0)
      var dx = s0
      let endX = s1 + 1
      if dx + 4 <= endX:
        var w0v = stepFrom(w0Row + dxf * e0Dx, e0Dx)
        var w1v = stepFrom(w1Row + dxf * e1Dx, e1Dx)
        var w2v = stepFrom(w2Row + dxf * e2Dx, e2Dx)
        var zv = stepFrom(zRow + dxf * dzDx, dzDx)
        var rv = stepFrom(rRow + dxf * drDx, drDx)
        var gv = stepFrom(gRow + dxf * dgDx, dgDx)
        var bv = stepFrom(bRow + dxf * dbDx, dbDx)
        while dx + 4 <= endX:
          let inside = w0v.ge(negEps).maskAnd(w1v.ge(negEps)).maskAnd(w2v.ge(negEps))
          let zBase = row + x0u + dx
          let zcur = loadSlice(toOpenArray(fb.zbuf, zBase, zBase + 3))
          let pass = inside.maskAnd(zv.lt(zcur))
          let mask = pass.bitmask()
          if mask != 0:
            if mask == 0x0F'u8:
              zv.storeSlice(toOpenArray(fb.zbuf, zBase, zBase + 3))
            else:
              select(pass, zv, zcur).storeSlice(toOpenArray(fb.zbuf, zBase, zBase + 3))
            let ra = rv.clamp(zero4, c2554).toArray()
            let ga = gv.clamp(zero4, c2554).toArray()
            let ba = bv.clamp(zero4, c2554).toArray()
            let ci = zBase * 3
            if mask == 0x0F'u8:
              fb.rgb[ci] = uint8(ra[0])
              fb.rgb[ci + 1] = uint8(ga[0])
              fb.rgb[ci + 2] = uint8(ba[0])
              fb.rgb[ci + 3] = uint8(ra[1])
              fb.rgb[ci + 4] = uint8(ga[1])
              fb.rgb[ci + 5] = uint8(ba[1])
              fb.rgb[ci + 6] = uint8(ra[2])
              fb.rgb[ci + 7] = uint8(ga[2])
              fb.rgb[ci + 8] = uint8(ba[2])
              fb.rgb[ci + 9] = uint8(ra[3])
              fb.rgb[ci + 10] = uint8(ga[3])
              fb.rgb[ci + 11] = uint8(ba[3])
            else:
              for lane in 0..3:
                if (mask and (1'u8 shl lane)) != 0:
                  let lci = ci + lane * 3
                  fb.rgb[lci] = uint8(ra[lane])
                  fb.rgb[lci + 1] = uint8(ga[lane])
                  fb.rgb[lci + 2] = uint8(ba[lane])
          w0v = w0v + e0Dx4
          w1v = w1v + e1Dx4
          w2v = w2v + e2Dx4
          zv = zv + dzDx4
          rv = rv + drDx4
          gv = gv + dgDx4
          bv = bv + dbDx4
          dx += 4
      if dx < endX:
        let tf = float32(dx)
        var w0 = w0Row + tf * e0Dx
        var w1 = w1Row + tf * e1Dx
        var w2 = w2Row + tf * e2Dx
        var z = zRow + tf * dzDx
        var r = rRow + tf * drDx
        var g = gRow + tf * dgDx
        var b = bRow + tf * dbDx
        while dx < endX:
          let zi = row + x0u + dx
          if w0 >= -1e-4'f32 and w1 >= -1e-4'f32 and w2 >= -1e-4'f32 and z < fb.zbuf[zi]:
            fb.zbuf[zi] = z
            let ci = zi * 3
            fb.rgb[ci] = uint8(clamp(r, 0.0'f32, 255.0'f32))
            fb.rgb[ci + 1] = uint8(clamp(g, 0.0'f32, 255.0'f32))
            fb.rgb[ci + 2] = uint8(clamp(b, 0.0'f32, 255.0'f32))
          w0 += e0Dx
          w1 += e1Dx
          w2 += e2Dx
          z += dzDx
          r += drDx
          g += dgDx
          b += dbDx
          dx += 1
    w0Row += e0Dy
    w1Row += e1Dy
    w2Row += e2Dy
    zRow += dzDy
    rRow += drDy
    gRow += dgDy
    bRow += dbDy

proc rasterTriBlend(
    fb: var Framebuffer,
    p0, p1, p2: array[3, float32],
    c0, c1, c2: array[3, float32],
    alphaIn: float32,
    vp: (int, int, int, int),
) =
  let a = clamp(alphaIn, 0.0'f32, 1.0'f32)
  if a <= 1e-4'f32:
    return
  let invA = 1.0'f32 - a
  let area = (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p2[0] - p0[0]) * (p1[1] - p0[1])
  let absArea = abs(area)
  if absArea < 1e-4'f32:
    return
  let minX = int(floor(min(min(p0[0], p1[0]), p2[0])))
  let maxX = int(ceil(max(max(p0[0], p1[0]), p2[0])))
  let minY = int(floor(min(min(p0[1], p1[1]), p2[1])))
  let maxY = int(ceil(max(max(p0[1], p1[1]), p2[1])))
  let x0 = max(minX, vp[0])
  let x1 = min(maxX, vp[2] - 1)
  let y0 = max(minY, vp[1])
  let y1 = min(maxY, vp[3] - 1)
  if x0 > x1 or y0 > y1:
    return

  let sign = float32(sgn(area))
  let invAreaS = 1.0'f32 / absArea
  let e0Dx = (p1[1] - p2[1]) * sign
  let e0Dy = (p2[0] - p1[0]) * sign
  let e1Dx = (p2[1] - p0[1]) * sign
  let e1Dy = (p0[0] - p2[0]) * sign
  let e2Dx = (p0[1] - p1[1]) * sign
  let e2Dy = (p1[0] - p0[0]) * sign
  let dzDw1 = (p1[2] - p0[2]) * invAreaS
  let dzDw2 = (p2[2] - p0[2]) * invAreaS
  let dzDx = e1Dx * dzDw1 + e2Dx * dzDw2
  let dzDy = e1Dy * dzDw1 + e2Dy * dzDw2
  let drDw1 = (c1[0] - c0[0]) * invAreaS
  let drDw2 = (c2[0] - c0[0]) * invAreaS
  let drDx = e1Dx * drDw1 + e2Dx * drDw2
  let drDy = e1Dy * drDw1 + e2Dy * drDw2
  let dgDw1 = (c1[1] - c0[1]) * invAreaS
  let dgDw2 = (c2[1] - c0[1]) * invAreaS
  let dgDx = e1Dx * dgDw1 + e2Dx * dgDw2
  let dgDy = e1Dy * dgDw1 + e2Dy * dgDw2
  let dbDw1 = (c1[2] - c0[2]) * invAreaS
  let dbDw2 = (c2[2] - c0[2]) * invAreaS
  let dbDx = e1Dx * dbDw1 + e2Dx * dbDw2
  let dbDy = e1Dy * dbDw1 + e2Dy * dbDw2

  let px0 = float32(x0) + 0.5'f32
  let py0 = float32(y0) + 0.5'f32
  var w0Row = ((p1[0] - px0) * (p2[1] - py0) - (p2[0] - px0) * (p1[1] - py0)) * sign
  var w1Row = ((p2[0] - px0) * (p0[1] - py0) - (p0[0] - px0) * (p2[1] - py0)) * sign
  var w2Row = ((p0[0] - px0) * (p1[1] - py0) - (p1[0] - px0) * (p0[1] - py0)) * sign
  var zRow = p0[2] + w1Row * dzDw1 + w2Row * dzDw2
  var rRow = c0[0] + w1Row * drDw1 + w2Row * drDw2
  var gRow = c0[1] + w1Row * dgDw1 + w2Row * dgDw2
  var bRow = c0[2] + w1Row * dbDw1 + w2Row * dbDw2

  let negEps = splat(-1e-4'f32)
  let zero4 = splat(0.0'f32)
  let c2554 = splat(255.0'f32)
  let e0Dx4 = splat(e0Dx * 4.0'f32)
  let e1Dx4 = splat(e1Dx * 4.0'f32)
  let e2Dx4 = splat(e2Dx * 4.0'f32)
  let dzDx4 = splat(dzDx * 4.0'f32)
  let drDx4 = splat(drDx * 4.0'f32)
  let dgDx4 = splat(dgDx * 4.0'f32)
  let dbDx4 = splat(dbDx * 4.0'f32)

  let x0u = x0
  let x1u = x1
  let maxDx = x1u - x0u
  let invE = [prepInvEdx(e0Dx), prepInvEdx(e1Dx), prepInvEdx(e2Dx)]
  for y in y0..y1:
    let spanOpt = scanlineDxSpan(w0Row, w1Row, w2Row, invE, maxDx)
    if spanOpt.isSome:
      let (s0, s1) = spanOpt.get
      let row = y * fb.w
      let dxf = float32(s0)
      var dx = s0
      let endX = s1 + 1
      if dx + 4 <= endX:
        var w0v = stepFrom(w0Row + dxf * e0Dx, e0Dx)
        var w1v = stepFrom(w1Row + dxf * e1Dx, e1Dx)
        var w2v = stepFrom(w2Row + dxf * e2Dx, e2Dx)
        var zv = stepFrom(zRow + dxf * dzDx, dzDx)
        var rv = stepFrom(rRow + dxf * drDx, drDx)
        var gv = stepFrom(gRow + dxf * dgDx, dgDx)
        var bv = stepFrom(bRow + dxf * dbDx, dbDx)
        while dx + 4 <= endX:
          let inside = w0v.ge(negEps).maskAnd(w1v.ge(negEps)).maskAnd(w2v.ge(negEps))
          let zBase = row + x0u + dx
          let zcur = loadSlice(toOpenArray(fb.zbuf, zBase, zBase + 3))
          let mask = inside.maskAnd(zv.lt(zcur)).bitmask()
          if mask != 0:
            let ra = rv.clamp(zero4, c2554).toArray()
            let ga = gv.clamp(zero4, c2554).toArray()
            let ba = bv.clamp(zero4, c2554).toArray()
            for lane in 0..3:
              if (mask and (1'u8 shl lane)) != 0:
                let ci = (zBase + lane) * 3
                let dr = float32(fb.rgb[ci])
                let dg = float32(fb.rgb[ci + 1])
                let db = float32(fb.rgb[ci + 2])
                fb.rgb[ci] = uint8(clamp(ra[lane] * a + dr * invA, 0.0'f32, 255.0'f32))
                fb.rgb[ci + 1] = uint8(clamp(ga[lane] * a + dg * invA, 0.0'f32, 255.0'f32))
                fb.rgb[ci + 2] = uint8(clamp(ba[lane] * a + db * invA, 0.0'f32, 255.0'f32))
          w0v = w0v + e0Dx4
          w1v = w1v + e1Dx4
          w2v = w2v + e2Dx4
          zv = zv + dzDx4
          rv = rv + drDx4
          gv = gv + dgDx4
          bv = bv + dbDx4
          dx += 4
      if dx < endX:
        let tf = float32(dx)
        var w0 = w0Row + tf * e0Dx
        var w1 = w1Row + tf * e1Dx
        var w2 = w2Row + tf * e2Dx
        var z = zRow + tf * dzDx
        var r = rRow + tf * drDx
        var g = gRow + tf * dgDx
        var b = bRow + tf * dbDx
        while dx < endX:
          let zi = row + x0u + dx
          if w0 >= -1e-4'f32 and w1 >= -1e-4'f32 and w2 >= -1e-4'f32 and z < fb.zbuf[zi]:
            let ci = zi * 3
            let dr = float32(fb.rgb[ci])
            let dg = float32(fb.rgb[ci + 1])
            let db = float32(fb.rgb[ci + 2])
            fb.rgb[ci] = uint8(clamp(clamp(r, 0.0'f32, 255.0'f32) * a + dr * invA, 0.0'f32, 255.0'f32))
            fb.rgb[ci + 1] = uint8(clamp(clamp(g, 0.0'f32, 255.0'f32) * a + dg * invA, 0.0'f32, 255.0'f32))
            fb.rgb[ci + 2] = uint8(clamp(clamp(b, 0.0'f32, 255.0'f32) * a + db * invA, 0.0'f32, 255.0'f32))
          w0 += e0Dx
          w1 += e1Dx
          w2 += e2Dx
          z += dzDx
          r += drDx
          g += dgDx
          b += dbDx
          dx += 1
    w0Row += e0Dy
    w1Row += e1Dy
    w2Row += e2Dy
    zRow += dzDy
    rRow += drDy
    gRow += dgDy
    bRow += dbDy

proc drawLineZ(
    fb: var Framebuffer,
    p0, p1: array[3, float32],
    color: array[3, uint8],
    vp: (int, int, int, int),
) =
  let dx = p1[0] - p0[0]
  let dy = p1[1] - p0[1]
  let steps = int(ceil(max(abs(dx), abs(dy))))
  let maxSteps = max(max(fb.w, fb.h) * 2, 2048)
  if steps <= 0 or steps > maxSteps:
    return
  let inv = 1.0'f32 / float32(steps)
  for s in 0..steps:
    let t = float32(s) * inv
    let x = int(round(p0[0] + dx * t))
    let y = int(round(p0[1] + dy * t))
    if x < vp[0] or x >= vp[2] or y < vp[1] or y >= vp[3]:
      continue
    let z = p0[2] + (p1[2] - p0[2]) * t - 0.0025'f32
    let pi = y * fb.w + x
    if z <= fb.zbuf[pi] + 0.001'f32:
      let ci = pi * 3
      # Crisp dark blend.
      fb.rgb[ci] = uint8((uint16(fb.rgb[ci]) * 3'u16 + uint16(color[0]) * 5'u16) div 8'u16)
      fb.rgb[ci + 1] = uint8((uint16(fb.rgb[ci + 1]) * 3'u16 + uint16(color[1]) * 5'u16) div 8'u16)
      fb.rgb[ci + 2] = uint8((uint16(fb.rgb[ci + 2]) * 3'u16 + uint16(color[2]) * 5'u16) div 8'u16)

func glyphFor(ch: char): array[5, uint8] =
  case ch
  of 'A': [0b010'u8, 0b101, 0b111, 0b101, 0b101]
  of 'B': [0b110'u8, 0b101, 0b110, 0b101, 0b110]
  of 'C': [0b011'u8, 0b100, 0b100, 0b100, 0b011]
  of 'E': [0b111'u8, 0b100, 0b110, 0b100, 0b111]
  of 'F': [0b111'u8, 0b100, 0b110, 0b100, 0b100]
  of 'G': [0b011'u8, 0b100, 0b101, 0b101, 0b011]
  of 'H': [0b101'u8, 0b101, 0b111, 0b101, 0b101]
  of 'I': [0b111'u8, 0b010, 0b010, 0b010, 0b111]
  of 'K': [0b101'u8, 0b101, 0b110, 0b101, 0b101]
  of 'L': [0b100'u8, 0b100, 0b100, 0b100, 0b111]
  of 'N': [0b101'u8, 0b111, 0b111, 0b101, 0b101]
  of 'O': [0b111'u8, 0b101, 0b101, 0b101, 0b111]
  of 'P': [0b110'u8, 0b101, 0b110, 0b100, 0b100]
  of 'R': [0b110'u8, 0b101, 0b110, 0b101, 0b101]
  of 'S': [0b011'u8, 0b100, 0b010, 0b001, 0b110]
  of 'T': [0b111'u8, 0b010, 0b010, 0b010, 0b010]
  else: [0'u8, 0, 0, 0, 0]

proc drawLabel(fb: var Framebuffer, xIn, y: int, text: string) =
  var x = xIn
  for ch in text:
    let bits = glyphFor(ch)
    for row, b in bits:
      for col in 0..2:
        if ((b shr (2 - col)) and 1) != 0:
          for dy in 0..1:
            for dx in 0..1:
              fb.setPx(x + col * 2 + dx, y + row * 2 + dy, 70, 82, 102)
    x += 8

## Fast 4-wide screen-space ambient occlusion + depth silhouette pass.
proc applySsaoAndSilhouettes(fb: var Framebuffer, vp: (int, int, int, int)) =
  let x0 = max(vp[0] + 1, 1)
  let x1 = min(vp[2] - 1, fb.w - 1)
  let y0 = max(vp[1] + 1, 1)
  let y1 = min(vp[3] - 1, fb.h - 1)
  if x0 >= x1 or y0 >= y1:
    return
  let w = fb.w

  # Scalar per-lane pass (same arithmetic as the scalar tail below): the
  # branchy NaN-aware vector min/max/select in `simd.nim` cost several
  # times more per quad than plain float32 comparisons here, where the
  # z-buffer only ever holds finite depths (0..1 geometry, 2.0 sentinel).
  for y in y0..<y1:
    var x = x0
    while x + 4 <= x1:
      let rowBase = y * w + x
      var zs: array[4, float32]
      var anyFg = false
      for lane in 0..3:
        zs[lane] = fb.zbuf[rowBase + lane]
        if zs[lane] <= 1.5'f32:
          anyFg = true
      if not anyFg:
        x += 4
        continue
      for lane in 0..3:
        let z = zs[lane]
        if z > 1.5'f32:
          continue
        let n0 = fb.zbuf[rowBase - 1 + lane]
        let n1 = fb.zbuf[rowBase + 1 + lane]
        let n2 = fb.zbuf[rowBase - w + lane]
        let n3 = fb.zbuf[rowBase + w + lane]
        let n4 = fb.zbuf[rowBase - w - 1 + lane]
        let n5 = fb.zbuf[rowBase - w + 1 + lane]
        let n6 = fb.zbuf[rowBase + w - 1 + lane]
        let n7 = fb.zbuf[rowBase + w + 1 + lane]
        let mx01 = if n1 > n0: n1 else: n0
        let mx23 = if n3 > n2: n3 else: n2
        let mx45 = if n5 > n4: n5 else: n4
        let mx67 = if n7 > n6: n7 else: n6
        let mxLo = if mx23 > mx01: mx23 else: mx01
        let mxHi = if mx67 > mx45: mx67 else: mx45
        let maxN = if mxHi > mxLo: mxHi else: mxLo
        let mn01 = if n1 < n0: n1 else: n0
        let mn23 = if n3 < n2: n3 else: n2
        let mn45 = if n5 < n4: n5 else: n4
        let mn67 = if n7 < n6: n7 else: n6
        let mnLo = if mn23 < mn01: mn23 else: mn01
        let mnHi = if mn67 < mn45: mn67 else: mn45
        let minN = if mnHi < mnLo: mnHi else: mnLo
        let maxDz = z - minN
        let ci = (rowBase + lane) * 3
        if maxN > 1.5'f32 or maxDz > 0.045'f32:
          fb.rgb[ci] = uint8((uint16(fb.rgb[ci]) * 3'u16 + 150'u16) shr 3)
          fb.rgb[ci + 1] = uint8((uint16(fb.rgb[ci + 1]) * 3'u16 + 190'u16) shr 3)
          fb.rgb[ci + 2] = uint8((uint16(fb.rgb[ci + 2]) * 3'u16 + 260'u16) shr 3)
        elif maxDz > 0.0025'f32:
          var occl = 0.0'f32
          let dz0 = z - n0
          if dz0 > 0.0025'f32: occl += dz0
          let dz1 = z - n1
          if dz1 > 0.0025'f32: occl += dz1
          let dz2 = z - n2
          if dz2 > 0.0025'f32: occl += dz2
          let dz3 = z - n3
          if dz3 > 0.0025'f32: occl += dz3
          let dz4 = z - n4
          if dz4 > 0.0025'f32: occl += dz4
          let dz5 = z - n5
          if dz5 > 0.0025'f32: occl += dz5
          let dz6 = z - n6
          if dz6 > 0.0025'f32: occl += dz6
          let dz7 = z - n7
          if dz7 > 0.0025'f32: occl += dz7
          let factor = 1.0'f32 - min(occl * 2.8'f32, 0.32'f32)
          fb.rgb[ci] = uint8(float32(fb.rgb[ci]) * factor)
          fb.rgb[ci + 1] = uint8(float32(fb.rgb[ci + 1]) * factor)
          fb.rgb[ci + 2] = uint8(float32(fb.rgb[ci + 2]) * factor)
      x += 4
    while x < x1:
      let z = fb.zbuf[y * w + x]
      if z > 1.5'f32:
        x += 1
        continue
      let n0 = fb.zbuf[y * w + x - 1]
      let n1 = fb.zbuf[y * w + x + 1]
      let n2 = fb.zbuf[(y - 1) * w + x]
      let n3 = fb.zbuf[(y + 1) * w + x]
      let n4 = fb.zbuf[(y - 1) * w + x - 1]
      let n5 = fb.zbuf[(y - 1) * w + x + 1]
      let n6 = fb.zbuf[(y + 1) * w + x - 1]
      let n7 = fb.zbuf[(y + 1) * w + x + 1]
      let maxN = max(max(max(n0, n1), max(n2, n3)), max(max(n4, n5), max(n6, n7)))
      let minN = min(min(min(n0, n1), min(n2, n3)), min(min(n4, n5), min(n6, n7)))
      let maxDz = z - minN
      let ci = (y * w + x) * 3
      if maxN > 1.5'f32 or maxDz > 0.045'f32:
        fb.rgb[ci] = uint8((uint16(fb.rgb[ci]) * 3'u16 + 150'u16) shr 3)
        fb.rgb[ci + 1] = uint8((uint16(fb.rgb[ci + 1]) * 3'u16 + 190'u16) shr 3)
        fb.rgb[ci + 2] = uint8((uint16(fb.rgb[ci + 2]) * 3'u16 + 260'u16) shr 3)
      elif maxDz > 0.0025'f32:
        var occl = 0.0'f32
        for nz in [n0, n1, n2, n3, n4, n5, n6, n7]:
          let dz = z - nz
          if dz > 0.0025'f32:
            occl += dz
        let factor = 1.0'f32 - min(occl * 2.8'f32, 0.32'f32)
        fb.rgb[ci] = uint8(float32(fb.rgb[ci]) * factor)
        fb.rgb[ci + 1] = uint8(float32(fb.rgb[ci + 1]) * factor)
        fb.rgb[ci + 2] = uint8(float32(fb.rgb[ci + 2]) * factor)
      x += 1

func projectViewBounds(verts: seq[Vec3], cam: OrthoCam): (float, float, float, float, float, float) =
  var uMin = Inf
  var uMax = NegInf
  var vMin = Inf
  var vMax = NegInf
  var dMin = Inf
  var dMax = NegInf
  for p in verts:
    let u = p.dot(cam.right)
    let v = p.dot(cam.up)
    let d = p.dot(cam.fwd)
    uMin = fmin(uMin, u)
    uMax = fmax(uMax, u)
    vMin = fmin(vMin, v)
    vMax = fmax(vMax, v)
    dMin = fmin(dMin, d)
    dMax = fmax(dMax, d)
  (uMin, uMax, vMin, vMax, dMin, dMax)

# ---------------------------------------------------------------------------
# Render pipeline
# ---------------------------------------------------------------------------

type
  ViewSpec = (string, OrthoCam, (int, int, int, int))

  RenderTri = object
    verts: array[3, int]
    faceN: Vec3
    cornerN: array[3, Vec3]
    isSmooth: bool
    base: array[3, float32]
    emissive: array[3, float32]
    alpha: float32
    doubleSided: bool

proc renderFramebuffer(
    m: PolyMesh, width, height: int, views: seq[ViewSpec],
    drawCrosshairs: bool, frame: Option[Frame]): seq[uint8] {.gcsafe.}
proc encodePngRgb(w, h: uint32, rgb: seq[uint8]): seq[uint8] {.gcsafe.}

proc renderViewsToPng(
    m: PolyMesh, size: int, views: seq[ViewSpec], drawCrosshairs: bool): seq[uint8] =
  renderFramebuffer(m, size, size, views, drawCrosshairs, none(Frame))

## Render one explicitly framed view. The camera's vertical span or field of
## view stays fixed when the aspect ratio changes.
proc renderCameraPngBytes*(m: PolyMesh, camera: Camera): seq[uint8] =
  let frame = newFrame(camera, m)
  let clipped = frame.clip(m)
  let vp = (0, 0, camera.width, camera.height)
  let target = if clipped.isSome: clipped.get else: m
  renderFramebuffer(target, camera.width, camera.height,
    @[("", frame.axes, vp)], false, some(frame))

proc renderFramebuffer(
    m: PolyMesh,
    width, height: int,
    views: seq[ViewSpec],
    drawCrosshairs: bool,
    frame: Option[Frame],
): seq[uint8] {.gcsafe.} =
  if frame.isNone and (m.faces.len == 0 or m.verts.len == 0):
    raise newException(DrawingbadgerError, "cannot render empty mesh")

  # Pre-extract indexed triangles with face + corner normals & base colors.
  var cornerNormals = none((seq[Vec3], seq[int]))
  if m.smoothAngleDeg.isSome:
    cornerNormals = some(m.computeCornerNormalsFlat())

  var tris: seq[RenderTri] = @[]
  var faceNormals: seq[Vec3] = @[]
  var edgeRuns: seq[(uint64, uint32)] = @[]
  for fi, f in m.faces:
    let n = m.faceNormal(fi)
    faceNormals.add(n)
    var baseRgb: array[3, float32]
    var emissiveRgb: array[3, float32]
    var alpha: float32
    var doubleSided: bool
    if int(f.matId) < m.materials.len:
      let mat = m.materials[int(f.matId)]
      let rawA = clamp(mat.color[3], 0.0'f32, 1.0'f32)
      let trans = clamp(mat.transmission, 0.0'f32, 1.0'f32)
      # Show transmissive glass/water as translucent in the preview too.
      let effA =
        if trans > 1e-4'f32 and rawA >= 0.995'f32:
          clamp(1.0'f32 - 0.72'f32 * trans, 0.12'f32, 0.95'f32)
        else:
          rawA
      let emS = if mat.emissiveStrength > 0.0'f32: mat.emissiveStrength else: 0.0'f32
      baseRgb = [mat.color[0], mat.color[1], mat.color[2]]
      emissiveRgb = [mat.emissive[0] * emS, mat.emissive[1] * emS, mat.emissive[2] * emS]
      alpha = effA
      doubleSided = mat.doubleSided
    else:
      baseRgb = [0.66'f32, 0.75'f32, 0.86'f32]
      emissiveRgb = [0.0'f32, 0.0'f32, 0.0'f32]
      alpha = 1.0'f32
      doubleSided = false
    if f.colors.len > 0 and f.colors.len == f.verts.len:
      let invN = 1.0'f32 / float32(f.colors.len)
      var avg: array[4, float32]
      for c in f.colors:
        for k in 0..3:
          avg[k] += clamp(c[k], 0.0'f32, 1.0'f32) * invN
      if int(f.matId) < m.materials.len:
        baseRgb = [baseRgb[0] * avg[0], baseRgb[1] * avg[1], baseRgb[2] * avg[2]]
        alpha = clamp(alpha * avg[3], 0.0'f32, 1.0'f32)
      else:
        baseRgb = [avg[0], avg[1], avg[2]]
        alpha = clamp(avg[3], 0.0'f32, 1.0'f32)
    let isTrans = alpha < 0.995'f32
    let nvF = f.verts.len
    if not isTrans:
      for i in 0..<nvF:
        let u = f.verts[i]
        let v = f.verts[(i + 1) mod nvF]
        if u != v:
          let (lo, hi) = if u < v: (uint64(u), uint64(v)) else: (uint64(v), uint64(u))
          edgeRuns.add(((lo shl 32) or hi, uint32(fi)))
    if n.lenSq <= 1e-18:
      continue
    if cornerNormals.isSome:
      let (allCn, cnOffs) = cornerNormals.get
      for tri in m.triangulateFaceCorners(fi):
        let n0 = allCn[cnOffs[fi] + tri[0]]
        let n1 = allCn[cnOffs[fi] + tri[1]]
        let n2 = allCn[cnOffs[fi] + tri[2]]
        let isSmooth = (n0 - n1).lenSq > 1e-6 or
          (n0 - n2).lenSq > 1e-6 or (n0 - n).lenSq > 1e-6
        tris.add(RenderTri(
          verts: [f.verts[tri[0]], f.verts[tri[1]], f.verts[tri[2]]],
          faceN: n, cornerN: [n0, n1, n2], isSmooth: isSmooth,
          base: baseRgb, emissive: emissiveRgb, alpha: alpha, doubleSided: doubleSided))
    else:
      for tri in m.triangulateFace(fi):
        tris.add(RenderTri(
          verts: [tri[0], tri[1], tri[2]],
          faceN: n, cornerN: [n, n, n], isSmooth: false,
          base: baseRgb, emissive: emissiveRgb, alpha: alpha, doubleSided: doubleSided))

  # Collect crisp feature edges (respecting smooth_angle_deg).
  sortByU64Key(edgeRuns, proc(x: (uint64, uint32)): uint64 = x[0])
  let edgeAngleDeg =
    if m.smoothAngleDeg.isSome: clamp(m.smoothAngleDeg.get, 22.0, 89.0)
    else: 22.0
  let cosThresh = cos(toRadians(edgeAngleDeg))
  var featureEdges: seq[(int, int)] = @[]
  var ei = 0
  while ei < edgeRuns.len:
    let key = edgeRuns[ei][0]
    var ej = ei + 1
    while ej < edgeRuns.len and edgeRuns[ej][0] == key:
      inc ej
    var isSharp: bool
    if ej - ei != 2:
      isSharp = true
    else:
      let n0 = faceNormals[int(edgeRuns[ei][1])]
      let n1 = faceNormals[int(edgeRuns[ei + 1][1])]
      isSharp = n0.lenSq > 1e-18 and n1.lenSq > 1e-18 and n0.dot(n1) < cosThresh
    if isSharp:
      featureEdges.add((int(key shr 32), int(key and 0xFFFF_FFFF'u64)))
    ei = ej

  # Reusable per-view projected vertex buffer.
  var projVerts = newSeq[array[3, float32]](m.verts.len)

  var renderPool: Framebuffer
  renderPool.reset(width, height)

  for view in views:
    let (label, cam, vp) = view
    var ssaoVp: (int, int, int, int)
    if frame.isSome:
      let fr = frame.get
      for i, p in m.verts:
        let pr = fr.project(p)
        projVerts[i] = [float32(pr[0]), float32(pr[1]), float32(fr.bufferDepth(pr[2]))]
      ssaoVp = vp
    else:
      let vpw = float(vp[2] - vp[0])
      let vph = float(vp[3] - vp[1])
      let (uMin, uMax, vMin, vMax, dMin, dMax) = projectViewBounds(m.verts, cam)
      let uMid = 0.5 * (uMin + uMax)
      let vMid = 0.5 * (vMin + vMax)
      let uSpan = fmax(uMax - uMin, 1e-4)
      let vSpan = fmax(vMax - vMin, 1e-4)
      let dSpan = fmax(dMax - dMin, 1e-4)
      let invDSpan = 1.0 / dSpan
      let labelPad = fmin(22.0, vph * 0.12)
      let scale = fmin(0.86 * vpw / uSpan, 0.86 * (vph - labelPad) / vSpan)
      let cx = float(vp[0]) + 0.5 * vpw
      let cy = float(vp[1]) + 0.5 * labelPad + 0.5 * vph
      for i, p in m.verts:
        let sx = cx + (p.dot(cam.right) - uMid) * scale
        let sy = cy - (p.dot(cam.up) - vMid) * scale
        let sz = (p.dot(cam.fwd) - dMin) * invDSpan
        projVerts[i] = [float32(sx), float32(sy), float32(sz)]
      # Tight screen bounds derived directly from projected extents.
      let halfU = 0.5 * (uMax - uMin) * scale
      let halfV = 0.5 * (vMax - vMin) * scale
      ssaoVp = (
        max(int(floor(cx - halfU)) - 2, vp[0]),
        max(int(floor(cy - halfV)) - 2, vp[1]),
        min(int(ceil(cx + halfU)) + 2, vp[2]),
        min(int(ceil(cy + halfV)) + 2, vp[3]),
      )
    let keyDir = (cam.right * 0.45 + cam.up * 0.65 - cam.fwd * 0.62).normalized
    let fillDir = (-cam.right * 0.6 + cam.up * 0.3 - cam.fwd * 0.5).normalized

    var translucentIndices: seq[(float32, int, bool)] = @[]
    for ti, t in tris:
      # Backface cull on outward-wound solids unless double-sided.
      let viewDir =
        if frame.isSome and frame.get.perspective:
          (m.verts[t.verts[0]] - frame.get.eye).normalized
        else:
          cam.fwd
      let backFacing = t.faceN.dot(viewDir) > 0.05
      if backFacing and not t.doubleSided:
        continue
      let p0 = projVerts[t.verts[0]]
      let p1 = projVerts[t.verts[1]]
      let p2 = projVerts[t.verts[2]]
      if t.alpha < 0.995'f32:
        let avgZ = (p0[2] + p1[2] + p2[2]) * (1.0'f32 / 3.0'f32)
        translucentIndices.add((avgZ, ti, backFacing))
        continue
      let flip = if backFacing: -1.0 else: 1.0
      if t.isSmooth:
        let shade = proc(nv0: Vec3): array[3, float32] =
          let nv = nv0 * flip
          let ndotk = fmax(nv.dot(keyDir), 0.0)
          let ndotf = fmax(nv.dot(fillDir), 0.0)
          let hemi = 0.5 + 0.5 * nv.z
          let lum = float32(0.24 + 0.16 * hemi + 0.52 * ndotk + 0.18 * ndotf)
          [
            clamp((t.base[0] * lum + t.emissive[0]) * 255.0'f32, 0.0'f32, 255.0'f32),
            clamp((t.base[1] * lum + t.emissive[1]) * 255.0'f32, 0.0'f32, 255.0'f32),
            clamp((t.base[2] * lum + t.emissive[2]) * 255.0'f32, 0.0'f32, 255.0'f32),
          ]
        renderPool.rasterTriGouraud(p0, p1, p2,
          shade(t.cornerN[0]), shade(t.cornerN[1]), shade(t.cornerN[2]), vp)
      else:
        let n = t.faceN * flip
        let ndotk = abs(n.dot(keyDir))
        let ndotf = fmax(n.dot(fillDir), 0.0)
        let hemi = 0.5 + 0.5 * n.z
        let lum = float32(0.24 + 0.16 * hemi + 0.52 * ndotk + 0.18 * ndotf)
        let col = [
          uint8(clamp((t.base[0] * lum + t.emissive[0]) * 255.0'f32, 0.0'f32, 255.0'f32)),
          uint8(clamp((t.base[1] * lum + t.emissive[1]) * 255.0'f32, 0.0'f32, 255.0'f32)),
          uint8(clamp((t.base[2] * lum + t.emissive[2]) * 255.0'f32, 0.0'f32, 255.0'f32)),
        ]
        renderPool.rasterTri(p0, p1, p2, col, vp)

    # Crisp dark feature edges on opaque geometry.
    for ab in featureEdges:
      renderPool.drawLineZ(projVerts[ab[0]], projVerts[ab[1]], [32'u8, 42, 58], vp)

    # Depth-discontinuity silhouette & screen-space cavity AO pass.
    renderPool.applySsaoAndSilhouettes(ssaoVp)

    # Back-to-front alpha-blended translucent pass.
    if translucentIndices.len > 0:
      translucentIndices.sort(proc(a, b: (float32, int, bool)): int =
        let c = totalCmp(b[0], a[0])
        if c != 0: c
        elif a[1] != b[1]: cmp(a[1], b[1])
        else: cmp(ord(a[2]), ord(b[2]))
      )
      for item in translucentIndices:
        let (_, ti, backFacing) = item
        let t = tris[ti]
        let flip = if backFacing: -1.0 else: 1.0
        let p0 = projVerts[t.verts[0]]
        let p1 = projVerts[t.verts[1]]
        let p2 = projVerts[t.verts[2]]
        let shade = proc(nv0: Vec3): array[3, float32] =
          let nv = nv0 * flip
          let ndotk = fmax(nv.dot(keyDir), 0.0)
          let ndotf = fmax(nv.dot(fillDir), 0.0)
          let hemi = 0.5 + 0.5 * nv.z
          let lum = float32(0.28 + 0.16 * hemi + 0.48 * ndotk + 0.18 * ndotf)
          [
            clamp((t.base[0] * lum + t.emissive[0]) * 255.0'f32, 0.0'f32, 255.0'f32),
            clamp((t.base[1] * lum + t.emissive[1]) * 255.0'f32, 0.0'f32, 255.0'f32),
            clamp((t.base[2] * lum + t.emissive[2]) * 255.0'f32, 0.0'f32, 255.0'f32),
          ]
        var c0, c1, c2: array[3, float32]
        if t.isSmooth:
          c0 = shade(t.cornerN[0])
          c1 = shade(t.cornerN[1])
          c2 = shade(t.cornerN[2])
        else:
          let c = shade(t.faceN)
          c0 = c
          c1 = c
          c2 = c
        renderPool.rasterTriBlend(p0, p1, p2, c0, c1, c2, t.alpha, vp)

    renderPool.drawLabel(vp[0] + 8, vp[1] + 8, label)

  if drawCrosshairs:
    for x in 0..<width:
      renderPool.setPx(x, height div 2, 196, 204, 218)
    for y in 0..<height:
      renderPool.setPx(width div 2, y, 196, 204, 218)

  encodePngRgb(uint32(width), uint32(height), renderPool.rgb)

# ---------------------------------------------------------------------------
# PNG encoder (Sub filter + fixed-Huffman deflate)
# ---------------------------------------------------------------------------

proc writePngChunk(outp: var seq[uint8], tag: array[4, uint8], data: openArray[uint8]) {.gcsafe.}
func bytesToString(bytes: seq[uint8]): string
proc renderQuadPngBytes*(m: PolyMesh, sizeIn: int): seq[uint8]

func revBits(val: uint32, n: uint8): uint16 =
  var rev: uint32 = 0
  var i: uint8 = 0
  while i < n:
    if ((val shr (n - 1 - i)) and 1) != 0:
      rev = rev or (1'u32 shl i)
    inc i
  uint16(rev)

type
  BitWriter = object
    data: seq[uint8]
    bitbuf: uint64
    bitcnt: uint8

func newBitWriter(cap: int): BitWriter =
  BitWriter(data: newSeqOfCap[uint8](cap), bitbuf: 0, bitcnt: 0)

func writeBitsLsb(bw: var BitWriter, val: uint32, n: uint8) =
  bw.bitbuf = bw.bitbuf or (uint64(val) shl bw.bitcnt)
  bw.bitcnt += n
  if bw.bitcnt >= 32:
    let word = uint32(bw.bitbuf and 0xFFFF_FFFF'u64)
    bw.data.add uint8(word and 0xFF)
    bw.data.add uint8((word shr 8) and 0xFF)
    bw.data.add uint8((word shr 16) and 0xFF)
    bw.data.add uint8((word shr 24) and 0xFF)
    bw.bitbuf = bw.bitbuf shr 32
    bw.bitcnt -= 32

func writeBitsMsb(bw: var BitWriter, val: uint32, n: uint8) =
  bw.writeBitsLsb(uint32(revBits(val, n)), n)

func writeFixedLit(bw: var BitWriter, sym: uint16) =
  # RFC 1951 fixed Huffman literal/length code.
  var code: uint32
  var bits: uint8
  if sym <= 143:
    code = 0x30'u32 + uint32(sym)
    bits = 8
  elif sym <= 255:
    code = 0x190'u32 + uint32(sym - 144)
    bits = 9
  elif sym <= 279:
    code = uint32(sym - 256)
    bits = 7
  else:
    code = 0xC0'u32 + uint32(sym - 280)
    bits = 8
  bw.writeBitsLsb(uint32(revBits(code, bits)), bits)

const
  LenBase: array[29, uint16] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67,
    83, 99, 115, 131, 163, 195, 227, 258,
  ]
  LenExtra: array[29, uint8] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5,
    5, 5, 0,
  ]

func writeMatch(bw: var BitWriter, len, dist: int) =
  var li = 0
  while li + 1 < 29 and int(LenBase[li + 1]) <= len:
    inc li
  bw.writeFixedLit(uint16(257 + li))
  let lExtra = LenExtra[li]
  if lExtra > 0:
    bw.writeBitsLsb(uint32(len - int(LenBase[li])), lExtra)
  # Exact O(1) RFC 1951 distance code.
  let d = uint32(dist - 1)
  var di: uint32
  var dExtra: uint8
  var dRem: uint32
  if d < 4:
    di = d
    dExtra = 0
    dRem = 0
  else:
    var msb = 0
    var t = d
    while t > 1:
      t = t shr 1
      inc msb
    dExtra = uint8(msb - 1)
    di = uint32((msb shl 1) + int((d shr dExtra) and 1))
    dRem = d and ((1'u32 shl dExtra) - 1)
  bw.writeBitsMsb(di, 5)
  if dExtra > 0:
    bw.writeBitsLsb(dRem, dExtra)

func finish(bw0: BitWriter): seq[uint8] =
  var bw = bw0
  while bw.bitcnt >= 8:
    bw.data.add uint8(bw.bitbuf and 0xFF)
    bw.bitbuf = bw.bitbuf shr 8
    bw.bitcnt -= 8
  if bw.bitcnt > 0:
    bw.data.add uint8(bw.bitbuf and 0xFF)
  bw.data

## Length of the match at `i` against `dist` bytes back, starting at 3.
func matchLenWord(raw: seq[uint8], i, dist, maxLen: int): int =
  let src = i - dist
  var l = 3
  while l + 8 <= maxLen:
    var eq = true
    for k in 0..<8:
      if raw[i + l + k] != raw[src + l + k]:
        eq = false
        break
    if not eq:
      var matched = 0
      while matched < 8 and raw[i + l + matched] == raw[src + l + matched]:
        inc matched
      return l + matched
    l += 8
  while l < maxLen and raw[i + l] == raw[src + l]:
    inc l
  l

## Zero-dependency L1-streaming PNG encoder (Sub filter + fixed-Huffman
## LZ77/RLE + incremental Adler-32).
proc encodePngRgb(w, h: uint32, rgb: seq[uint8]): seq[uint8] =
  let rowLen = int(w) * 3
  let stride = 1 + rowLen
  let rawLen = int(h) * stride
  let checkStride = stride <= 32768

  var curRow = newSeq[uint8](stride)
  var prevRow = newSeq[uint8](stride)

  var bw = newBitWriter(rawLen div 6 + 64)
  bw.data.add 0x78'u8 # zlib CMF
  bw.data.add 0x01'u8 # zlib FLG
  bw.writeBitsLsb(1, 1) # BFINAL = 1
  bw.writeBitsLsb(1, 2) # BTYPE = 01 (Fixed Huffman)

  const AdlerMod = 65521'u32
  var s1 = 1'u32
  var s2 = 0'u32

  for y in 0..<int(h):
    # 1. Sub-filter scanline.
    curRow[0] = 1'u8
    let off = y * rowLen
    curRow[1] = rgb[off]
    curRow[2] = rgb[off + 1]
    curRow[3] = rgb[off + 2]
    for k in 4..<stride:
      curRow[k] = rgb[off + k - 1] - rgb[off + k - 4]

    # 2. Incremental 8x-unrolled Adler-32.
    var start = 0
    while start < stride:
      let chunkEnd = min(start + 5552, stride)
      var c = start
      while c + 8 <= chunkEnd:
        let b0 = uint32(curRow[c])
        let b1 = uint32(curRow[c + 1])
        let b2 = uint32(curRow[c + 2])
        let b3 = uint32(curRow[c + 3])
        let b4 = uint32(curRow[c + 4])
        let b5 = uint32(curRow[c + 5])
        let b6 = uint32(curRow[c + 6])
        let b7 = uint32(curRow[c + 7])
        s2 += s1 * 8 + b0 * 8 + b1 * 7 + b2 * 6 + b3 * 5 + b4 * 4 + b5 * 3 + b6 * 2 + b7
        s1 += b0 + b1 + b2 + b3 + b4 + b5 + b6 + b7
        c += 8
      while c < chunkEnd:
        s1 += uint32(curRow[c])
        s2 += s1
        inc c
      s1 = s1 mod AdlerMod
      s2 = s2 mod AdlerMod
      start = chunkEnd

    # 3. Deflate curRow (RLE dist=1 + prev-scanline dist=stride).
    let hasPrev = y > 0 and checkStride
    var i = 0
    while i < stride:
      let b0 = curRow[i]
      if b0 == 0 and i >= 1 and curRow[i - 1] == 0 and i + 3 <= stride and
          curRow[i + 1] == 0 and curRow[i + 2] == 0:
        var endIdx = i + 3
        while endIdx + 8 <= stride:
          var allZero = true
          for k in 0..<8:
            if curRow[endIdx + k] != 0:
              allZero = false
              break
          if not allZero:
            break
          endIdx += 8
        while endIdx < stride and curRow[endIdx] == 0:
          inc endIdx
        var rem = endIdx - i
        while rem >= 258:
          bw.writeMatch(258, 1)
          rem -= 258
        if rem >= 3:
          bw.writeMatch(rem, 1)
        else:
          for _ in 0..<rem:
            bw.writeFixedLit(0)
        i = endIdx
        continue
      let maxLen = min(stride - i, 258)
      if maxLen >= 3:
        let b1 = curRow[i + 1]
        let b2 = curRow[i + 2]
        if i >= 1 and b0 == curRow[i - 1] and b0 == b1 and b0 == b2:
          let l = matchLenWord(curRow, i, 1, maxLen)
          bw.writeMatch(l, 1)
          i += l
          continue
        if hasPrev and prevRow[i] == b0 and prevRow[i + 1] == b1 and prevRow[i + 2] == b2:
          var l = 3
          while l + 8 <= maxLen:
            var eq = true
            for k in 0..<8:
              if curRow[i + l + k] != prevRow[i + l + k]:
                eq = false
                break
            if not eq:
              var matched = 0
              while matched < 8 and curRow[i + l + matched] == prevRow[i + l + matched]:
                inc matched
              l += matched
              break
            l += 8
          while l < maxLen and curRow[i + l] == prevRow[i + l]:
            inc l
          bw.writeMatch(l, stride)
          i += l
          continue
      bw.writeFixedLit(uint16(b0))
      inc i
    swap(prevRow, curRow)

  bw.writeFixedLit(256) # End of block
  var zlib = bw.finish()
  let adler = (s2 shl 16) or s1
  zlib.add uint8((adler shr 24) and 0xFF)
  zlib.add uint8((adler shr 16) and 0xFF)
  zlib.add uint8((adler shr 8) and 0xFF)
  zlib.add uint8(adler and 0xFF)

  var png: seq[uint8] = @[]
  for b in [137'u8, 80, 78, 71, 13, 10, 26, 10]:
    png.add b

  var ihdr: array[13, uint8]
  ihdr[0] = uint8((w shr 24) and 0xFF)
  ihdr[1] = uint8((w shr 16) and 0xFF)
  ihdr[2] = uint8((w shr 8) and 0xFF)
  ihdr[3] = uint8(w and 0xFF)
  ihdr[4] = uint8((h shr 24) and 0xFF)
  ihdr[5] = uint8((h shr 16) and 0xFF)
  ihdr[6] = uint8((h shr 8) and 0xFF)
  ihdr[7] = uint8(h and 0xFF)
  ihdr[8] = 8  # bit depth
  ihdr[9] = 2  # color type 2 = truecolor RGB
  ihdr[10] = 0 # compression
  ihdr[11] = 0 # filter
  ihdr[12] = 0 # interlace
  writePngChunk(png, [73'u8, 72, 68, 82], ihdr) # IHDR
  writePngChunk(png, [73'u8, 68, 65, 84], zlib) # IDAT
  writePngChunk(png, [73'u8, 69, 78, 68], @[]) # IEND
  png

const Crc32Table = block:
  var table: array[256, uint32]
  var i = 0
  while i < 256:
    var c = uint32(i)
    for k in 0..<8:
      if (c and 1) != 0: c = 0xEDB88320'u32 xor (c shr 1)
      else: c = c shr 1
    table[i] = c
    inc i
  table

func crc32(tag: array[4, uint8], data: openArray[uint8]): uint32 =
  var crc = 0xFFFF_FFFF'u32
  for b in tag:
    crc = Crc32Table[int((crc xor uint32(b)) and 0xFF)] xor (crc shr 8)
  for b in data:
    crc = Crc32Table[int((crc xor uint32(b)) and 0xFF)] xor (crc shr 8)
  not crc

proc writePngChunk(outp: var seq[uint8], tag: array[4, uint8], data: openArray[uint8]) =
  let n = uint32(data.len)
  outp.add uint8((n shr 24) and 0xFF)
  outp.add uint8((n shr 16) and 0xFF)
  outp.add uint8((n shr 8) and 0xFF)
  outp.add uint8(n and 0xFF)
  for t in tag:
    outp.add t
  for b in data:
    outp.add b
  let crc = crc32(tag, data)
  outp.add uint8((crc shr 24) and 0xFF)
  outp.add uint8((crc shr 16) and 0xFF)
  outp.add uint8((crc shr 8) and 0xFF)
  outp.add uint8(crc and 0xFF)

# ---------------------------------------------------------------------------
# Public render entry points
# ---------------------------------------------------------------------------

## Render a 2x2 multi-view contact sheet of `m` into a PNG file.
proc renderQuadPng*(m: PolyMesh, path: string, sizeIn: int) =
  let bytes = renderQuadPngBytes(m, sizeIn)
  writeFile(path, bytesToString(bytes))

## Render a 2x2 studio contact sheet directly to PNG bytes in memory.
proc renderQuadPngBytes*(m: PolyMesh, sizeIn: int): seq[uint8] =
  let size = clamp(sizeIn, 128, 2048)
  let half = size div 2
  let views: seq[ViewSpec] = @[
    ("F", fromDir(vec3(0.0, 1.0, 0.0), Vec3Z), (0, 0, half, half)),
    ("R", fromDir(vec3(-1.0, 0.0, 0.0), Vec3Z), (half, 0, size, half)),
    ("T", fromDir(vec3(0.0, 0.0, -1.0), Vec3Y), (0, half, half, size)),
    ("ISO", fromDir(vec3(-1.0, 1.0, -0.78), Vec3Z), (half, half, size, size)),
  ]
  renderViewsToPng(m, size, views, true)

## Render a named view (`quad`, `front`, `back`, `right`, `left`, `top`,
## `iso`) directly to PNG bytes.
proc renderViewPngBytes*(m: PolyMesh, sizeIn: int, view: string): seq[uint8] =
  let size = clamp(sizeIn, 128, 2048)
  let vp = (0, 0, size, size)
  case view.toLowerAscii
  of "quad", "all":
    renderQuadPngBytes(m, size)
  of "front", "f":
    renderViewsToPng(m, size, @[("FRONT", fromDir(vec3(0.0, 1.0, 0.0), Vec3Z), vp)], false)
  of "back", "b":
    renderViewsToPng(m, size, @[("BACK", fromDir(vec3(0.0, -1.0, 0.0), Vec3Z), vp)], false)
  of "right", "r":
    renderViewsToPng(m, size, @[("RIGHT", fromDir(vec3(-1.0, 0.0, 0.0), Vec3Z), vp)], false)
  of "left", "l":
    renderViewsToPng(m, size, @[("LEFT", fromDir(vec3(1.0, 0.0, 0.0), Vec3Z), vp)], false)
  of "top", "t":
    renderViewsToPng(m, size, @[("TOP", fromDir(vec3(0.0, 0.0, -1.0), Vec3Y), vp)], false)
  of "iso", "hero":
    renderViewsToPng(m, size, @[("ISO", fromDir(vec3(-1.0, 1.0, -0.78), Vec3Z), vp)], false)
  else:
    raise newException(
      DrawingbadgerError,
      "unknown render view '" & view & "' (expected quad|front|back|right|left|top|iso)")

## Render a named view to a PNG file.
proc renderViewPng*(m: PolyMesh, path: string, size: int, view: string) =
  let bytes = renderViewPngBytes(m, size, view)
  writeFile(path, bytesToString(bytes))

func bytesToString(bytes: seq[uint8]): string =
  result = newString(bytes.len)
  for i, b in bytes:
    result[i] = char(b)

# ---------------------------------------------------------------------------
# SVG engineering blueprint
# ---------------------------------------------------------------------------

func ff(x: float, decimals: int): string =
  formatFloat(x, ffDecimal, decimals)

func renderBlueprintSvgStringWithUnit*(m: PolyMesh, title: string, unit: Unit): string

## Render a crisp vector 1200x900 orthographic + isometric SVG technical
## blueprint into a string (using metres for dimension labels).
func renderBlueprintSvgString*(m: PolyMesh, title: string): string =
  renderBlueprintSvgStringWithUnit(m, title, Unit.Meter)

## Render a 1200x900 SVG blueprint labeling dimensions and volume with `unit`.
func renderBlueprintSvgStringWithUnit*(m: PolyMesh, title: string, unit: Unit): string =
  let unitSym = unit.symbol
  if m.faces.len == 0 or m.verts.len == 0:
    raise newException(DrawingbadgerError, "cannot draw blueprint of empty mesh")
  let inv = compute(m)
  let bb = m.aabb()
  let sz = bb.size

  # Crisp feature edges in deterministic lexicographic order.
  var faceNormals = newSeq[Vec3](m.faces.len)
  for fi in 0..<m.faces.len:
    faceNormals[fi] = m.faceNormal(fi)
  var edgeRuns: seq[(uint64, uint32)] = @[]
  for fi, f in m.faces:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      if u != v:
        let (lo, hi) = if u < v: (uint64(u), uint64(v)) else: (uint64(v), uint64(u))
        edgeRuns.add(((lo shl 32) or hi, uint32(fi)))
  sortByU64Key(edgeRuns, proc(x: (uint64, uint32)): uint64 = x[0])
  let cosThresh = cos(toRadians(22.0))
  var featureEdges: seq[(int, int, seq[int])] = @[]
  # Smooth manifold edges with their two adjacent faces: drawn per view
  # where they form the outline so spheres and cylinder sides show.
  var smoothEdges: seq[(int, int, int, int)] = @[]
  var ei = 0
  while ei < edgeRuns.len:
    let key = edgeRuns[ei][0]
    var ej = ei + 1
    while ej < edgeRuns.len and edgeRuns[ej][0] == key:
      inc ej
    let u = int(key shr 32)
    let v = int(key and 0xFFFF_FFFF'u64)
    if ej - ei != 2 or faceNormals[int(edgeRuns[ei][1])].dot(
        faceNormals[int(edgeRuns[ei + 1][1])]) < cosThresh:
      var adj: seq[int] = @[]
      for k in ei ..< ej:
        adj.add int(edgeRuns[k][1])
      featureEdges.add((u, v, adj))
    else:
      smoothEdges.add((u, v, int(edgeRuns[ei][1]), int(edgeRuns[ei + 1][1])))
    ei = ej

  # Triangles for hidden-line removal: filled visible faces plus the
  # occluders edge samples are depth-tested against.
  type ViewTri = object
    p: array[3, Vec3]
    face: int
  var viewTris: seq[ViewTri] = @[]
  for fi in 0 ..< m.faces.len:
    for tri in m.triangulateFace(fi):
      viewTris.add ViewTri(
        p: [m.verts[tri[0]], m.verts[tri[1]], m.verts[tri[2]]], face: fi)

  var svg = ""
  svg.add("""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 900" width="1200" height="900">
<rect width="1200" height="900" fill="#f8fafc"/>
<rect x="20" y="20" width="1160" height="860" fill="none" stroke="#1e293b" stroke-width="2"/>
<line x1="600" y1="20" x2="600" y2="880" stroke="#cbd5e1" stroke-width="1" stroke-dasharray="6,4"/>
<line x1="20" y1="450" x2="1180" y2="450" stroke="#cbd5e1" stroke-width="1" stroke-dasharray="6,4"/>
<defs><marker id="arr" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#2563eb"/></marker></defs>
""")

  type BlueprintView = (string, OrthoCam, (float, float, float, float), Option[(float, float)])
  let views: array[4, BlueprintView] = [
    ("FRONT (X-Z)", fromDir(vec3(0.0, 1.0, 0.0), Vec3Z), (20.0, 20.0, 580.0, 430.0), some((sz.x, sz.z))),
    ("RIGHT (Y-Z)", fromDir(vec3(-1.0, 0.0, 0.0), Vec3Z), (600.0, 20.0, 580.0, 430.0), some((sz.y, sz.z))),
    ("TOP (X-Y)", fromDir(vec3(0.0, 0.0, -1.0), Vec3Y), (20.0, 450.0, 580.0, 430.0), some((sz.x, sz.y))),
    ("ISOMETRIC 3/4", fromDir(vec3(-1.0, 1.0, -0.78), Vec3Z), (600.0, 450.0, 580.0, 340.0), none((float, float))),
  ]

  for view in views:
    let (label, cam, vp, dims) = view
    let (vx, vy, vw, vh) = vp
    let bounds = projectViewBounds(m.verts, cam)
    let (uMin, uMax, vMin, vMax) = (bounds[0], bounds[1], bounds[2], bounds[3])
    let uMid = 0.5 * (uMin + uMax)
    let vMid = 0.5 * (vMin + vMax)
    let uSpan = fmax(uMax - uMin, 1e-4)
    let vSpan = fmax(vMax - vMin, 1e-4)
    let availW = if dims.isSome: vw - 120.0 else: vw - 50.0
    let availH = if dims.isSome: vh - 105.0 else: vh - 60.0
    let scale = fmin(fmax(availW, 40.0) / uSpan, fmax(availH, 40.0) / vSpan)
    let cx = vx + (if dims.isSome: 0.46 * vw else: 0.5 * vw)
    let cy = vy + (if dims.isSome: 0.48 * vh else: 0.52 * vh)

    svg.add("""<text x="""" & ff(vx + 16.0, 1) & """" y="""" & ff(vy + 26.0, 1) &
      """" font-family="ui-monospace, Menlo, monospace" font-size="13" font-weight="700" fill="#475569">""" &
      label & "</text>")
    svg.add('\n')

    # Dimensions span the whole projected model, not only the drawn lines.
    let minX = cx + (uMin - uMid) * scale
    let maxX = cx + (uMax - uMid) * scale
    let minY = cy - (vMax - vMid) * scale
    let maxY = cy - (vMin - vMid) * scale

    # Hidden-line removal (Revit-style shaded views): keep only edges
    # with a front-facing adjacent face, depth-test sampled points
    # against the visible triangles, and fill visible faces painter-
    # sorted far-to-near so occluded lines disappear.
    var faceVis = newSeq[bool](m.faces.len)
    for fi in 0 ..< faceNormals.len:
      faceVis[fi] = faceNormals[fi].dot(cam.fwd) < -1e-9
    type ProjTri = object
      uv: array[3, array[3, float]]
      face: int
      depth: float
    var ptris: seq[ProjTri] = @[]
    for t in viewTris:
      if not faceVis[t.face]:
        continue
      var pt: ProjTri
      pt.face = t.face
      for k in 0..2:
        pt.uv[k] = [t.p[k].dot(cam.right), t.p[k].dot(cam.up),
          t.p[k].dot(cam.fwd)]
      pt.depth = (pt.uv[0][2] + pt.uv[1][2] + pt.uv[2][2]) / 3.0
      ptris.add pt
    # Painter order far-to-near via the order-preserving key sort.
    var order: seq[(uint64, int)] = @[]
    for i, pt in ptris:
      let bits = cast[uint64](pt.depth)
      let ordKey =
        if (bits shr 63) == 1'u64: not bits else: bits or (1'u64 shl 63)
      order.add(((not ordKey), i))
    sortByU64Key(order, proc(x: (uint64, int)): uint64 = x[0])
    let depthSpan = bounds[5] - bounds[4]
    let depthEps = max(depthSpan * 1e-6, 1e-9)
    let lightDir = (-cam.fwd * 0.62 + cam.up * 0.65 -
      cam.right * 0.45).normalized
    svg.add("<g stroke=\"none\">\n")
    for (_, idx) in order:
      let pt = ptris[idx]
      let inten = 0.58 + 0.42 * fmax(0.0, faceNormals[pt.face].dot(lightDir))
      let hex = "#" & toHex(int(198.0 * inten), 2).toLowerAscii() &
        toHex(int(208.0 * inten), 2).toLowerAscii() &
        toHex(int(224.0 * inten), 2).toLowerAscii()
      var pts = ""
      for k in 0..2:
        if k > 0:
          pts.add " "
        pts.add ff(cx + (pt.uv[k][0] - uMid) * scale, 2)
        pts.add ","
        pts.add ff(cy - (pt.uv[k][1] - vMid) * scale, 2)
      svg.add("<polygon points=\"" & pts & "\" fill=\"" & hex & "\"/>\n")
    svg.add("</g>\n")

    type VisEdge = object
      a, b: Vec3
      adj: seq[int]
    var viewEdges: seq[VisEdge] = @[]
    for (u, v, adj) in featureEdges:
      var anyVis = false
      for fi in adj:
        if faceVis[fi]:
          anyVis = true
          break
      if anyVis:
        viewEdges.add VisEdge(a: m.verts[u], b: m.verts[v], adj: adj)
    for (u, v, f1, f2) in smoothEdges:
      let (s1, s2) = (faceNormals[f1].dot(cam.fwd),
        faceNormals[f2].dot(cam.fwd))
      if (s1 > 1e-9 and s2 <= 1e-9) or (s2 > 1e-9 and s1 <= 1e-9) or
          (s1 < -1e-9 and s2 >= -1e-9) or (s2 < -1e-9 and s1 >= -1e-9):
        viewEdges.add VisEdge(a: m.verts[u], b: m.verts[v], adj: @[f1, f2])

    svg.add("""<g stroke="#0f172a" stroke-width="1.35" stroke-linecap="round">""")
    let useOcclusion = ptris.len <= 30000
    for e in viewEdges:
      let (au, av, ad) = (e.a.dot(cam.right), e.a.dot(cam.up),
        e.a.dot(cam.fwd))
      let (bu, bv, bd) = (e.b.dot(cam.right), e.b.dot(cam.up),
        e.b.dot(cam.fwd))
      let x0 = cx + (au - uMid) * scale
      let y0 = cy - (av - vMid) * scale
      let x1 = cx + (bu - uMid) * scale
      let y1 = cy - (bv - vMid) * scale
      let projLen = hypot(x1 - x0, y1 - y0)
      if projLen <= 0.3:
        continue
      let samples =
        if useOcclusion: clamp(int(projLen / 6.0), 2, 48) else: 1
      var runPts: seq[(float, float)] = @[]
      for k in 0..samples:
        let t = float(k) / float(samples)
        let (pu, pv, pd) = (au + (bu - au) * t, av + (bv - av) * t,
          ad + (bd - ad) * t)
        var occluded = false
        if useOcclusion:
          for pt in ptris:
            if pt.face in e.adj:
              continue
            let u0 = min(pt.uv[0][0], min(pt.uv[1][0], pt.uv[2][0]))
            let u1 = max(pt.uv[0][0], max(pt.uv[1][0], pt.uv[2][0]))
            if pu < u0 or pu > u1:
              continue
            let v0 = min(pt.uv[0][1], min(pt.uv[1][1], pt.uv[2][1]))
            let v1 = max(pt.uv[0][1], max(pt.uv[1][1], pt.uv[2][1]))
            if pv < v0 or pv > v1:
              continue
            let denom = (pt.uv[1][1] - pt.uv[2][1]) *
                (pt.uv[0][0] - pt.uv[2][0]) +
              (pt.uv[2][0] - pt.uv[1][0]) * (pt.uv[0][1] - pt.uv[2][1])
            if abs(denom) < 1e-18:
              continue
            let w0 = ((pt.uv[1][1] - pt.uv[2][1]) * (pu - pt.uv[2][0]) +
              (pt.uv[2][0] - pt.uv[1][0]) * (pv - pt.uv[2][1])) / denom
            let w1 = ((pt.uv[2][1] - pt.uv[0][1]) * (pu - pt.uv[2][0]) +
              (pt.uv[0][0] - pt.uv[2][0]) * (pv - pt.uv[2][1])) / denom
            let w2 = 1.0 - w0 - w1
            if w0 < -1e-9 or w1 < -1e-9 or w2 < -1e-9:
              continue
            let depthAt = w0 * pt.uv[0][2] + w1 * pt.uv[1][2] +
              w2 * pt.uv[2][2]
            if depthAt < pd - depthEps:
              occluded = true
              break
        let sx = cx + (pu - uMid) * scale
        let sy = cy - (pv - vMid) * scale
        if occluded:
          if runPts.len >= 2:
            var pts = ""
            for (px, py) in runPts:
              if pts.len > 0:
                pts.add " "
              pts.add ff(px, 2) & "," & ff(py, 2)
            svg.add("<polyline points=\"" & pts & "\" fill=\"none\"/>\n")
          runPts = @[]
        else:
          runPts.add (sx, sy)
      if runPts.len >= 2:
        var pts = ""
        for (px, py) in runPts:
          if pts.len > 0:
            pts.add " "
          pts.add ff(px, 2) & "," & ff(py, 2)
        svg.add("<polyline points=\"" & pts & "\" fill=\"none\"/>\n")
    svg.add("</g>\n")

    # Automatic engineering dimension callouts on orthographic views.
    if dims.isSome:
      let (dimH, dimV) = dims.get
      if minX.isFinite:
        let dy = maxY + 24.0
        svg.add("""<g stroke="#2563eb" stroke-width="1.1" fill="#2563eb" font-family="ui-monospace, Menlo, monospace" font-size="12">
<line x1="""" & ff(minX, 1) & """" y1="""" & ff(maxY, 1) & """" x2="""" & ff(minX, 1) &
          """" y2="""" & ff(dy + 5.0, 1) & """" stroke-opacity="0.45"/>
<line x1="""" & ff(maxX, 1) & """" y1="""" & ff(maxY, 1) & """" x2="""" & ff(maxX, 1) &
          """" y2="""" & ff(dy + 5.0, 1) & """" stroke-opacity="0.45"/>
<line x1="""" & ff(minX, 1) & """" y1="""" & ff(dy, 1) & """" x2="""" & ff(maxX, 1) &
          """" y2="""" & ff(dy, 1) & """" marker-start="url(#arr)" marker-end="url(#arr)"/>
<text x="""" & ff(0.5 * (minX + maxX), 1) & """" y="""" & ff(dy + 16.0, 1) &
          """" text-anchor="middle" stroke="none">""" & ff(dimH, 3) & " " & unitSym & """</text>
""")
        let dx = maxX + 24.0
        svg.add("""<line x1="""" & ff(maxX, 1) & """" y1="""" & ff(minY, 1) & """" x2="""" &
          ff(dx + 5.0, 1) & """" y2="""" & ff(minY, 1) & """" stroke-opacity="0.45"/>
<line x1="""" & ff(maxX, 1) & """" y1="""" & ff(maxY, 1) & """" x2="""" &
          ff(dx + 5.0, 1) & """" y2="""" & ff(maxY, 1) & """" stroke-opacity="0.45"/>
<line x1="""" & ff(dx, 1) & """" y1="""" & ff(minY, 1) & """" x2="""" & ff(dx, 1) &
          """" y2="""" & ff(maxY, 1) & """" marker-start="url(#arr)" marker-end="url(#arr)"/>
<text x="""" & ff(dx + 8.0, 1) & """" y="""" & ff(0.5 * (minY + maxY) + 4.0, 1) &
          """" stroke="none">""" & ff(dimV, 3) & " " & unitSym & """</text>
</g>
""")

  # ISO engineering title block.
  let wtStr =
    if inv.watertight and inv.nonManifoldEdges == 0: "WATERTIGHT (NM=0)"
    else: "NON-MANIFOLD"
  let escTitle = title.replace("&", "&amp;").replace("<", "&lt;")
  const Version = "0.1.0"
  svg.add("""<g font-family="ui-monospace, Menlo, monospace">
<rect x="615" y="795" width="555" height="75" fill="#ffffff" stroke="#1e293b" stroke-width="1.5"/>
<line x1="615" y1="825" x2="1170" y2="825" stroke="#1e293b" stroke-width="1"/>
<line x1="900" y1="825" x2="900" y2="870" stroke="#1e293b" stroke-width="1"/>
<text x="628" y="815" font-size="14" font-weight="700" fill="#0f172a">PART: """ & escTitle & """</text>
<text x="1158" y="815" text-anchor="end" font-size="12" font-weight="700" fill="#2563eb">DRAWINGBADGER v""" & Version & """ CAD</text>
<text x="628" y="844" font-size="11" fill="#334155">SIZE: """ & ff(sz.x, 3) & " x " & ff(sz.y, 3) & " x " & ff(sz.z, 3) &
    " " & unitSym & """</text>
<text x="628" y="861" font-size="11" fill="#334155">VOL:  """ & ff(inv.volume, 4) & " " & unitSym &
    "^3  |  GENUS: " & $inv.genus & """</text>
<text x="912" y="844" font-size="11" fill="#334155">MESH: V=""" & $inv.verts & " F=" & $inv.faces & """</text>
<text x="912" y="861" font-size="11" font-weight="700" fill="#059669">""" & wtStr & """</text>
</g>
</svg>
""")
  svg

proc writeBlueprintSvgWithUnit*(m: PolyMesh, title, path: string, unit: Unit)

## Export a vector SVG technical blueprint to disk (in metres).
proc writeBlueprintSvg*(m: PolyMesh, title, path: string) =
  writeBlueprintSvgWithUnit(m, title, path, Unit.Meter)

## Export a vector SVG technical blueprint to disk, labeled with `unit`.
proc writeBlueprintSvgWithUnit*(m: PolyMesh, title, path: string, unit: Unit) =
  let svg = renderBlueprintSvgStringWithUnit(m, title, unit)
  writeFile(path, svg)
