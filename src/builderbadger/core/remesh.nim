## Surface Nets Voxel Remesher + exact watertight plane bisect.
##
## Port of `drawingbadger-core/src/remesh.rs`.

import std/[algorithm, bitops, math, options, tables]
import ./[boolean, curves, errors, invariants, mesh, vecmath]

func trailingZeros8(x: uint8): int =
  if x == 0:
    return 8
  var v = x
  while (v and 1) == 0:
    v = v shr 1
    inc result

func sortedKeys[K, V](t: Table[K, V]): seq[K] =
  for k in t.keys:
    result.add(k)
  result.sort()

## Fast exact X-scanline Jordan-curve ray-triangle parity voxelizer + Surface
## Nets dual contourer. Computes exact triangle crossings per `(y, z)`
## scanline in O(T * tri_bbox_yz + N^3), staying watertight and deterministic.
proc remeshVoxel*(m: PolyMesh, voxelSize: float, opId: uint32): PolyMesh =
  if m.faces.len == 0 or m.verts.len == 0:
    raise newException(DrawingbadgerError, "remesh: empty mesh")
  let bb = m.aabb()
  let sz = bb.size
  let diag = fmax(sz.len, 1e-4)
  var h = if voxelSize.isFinite and voxelSize > 1e-5: voxelSize else: diag / 28.0
  let maxAxis = fmax(fmax(sz.x, sz.y), sz.z)
  if maxAxis / h > 128.0:
    h = maxAxis / 128.0
  let maxH = diag * 2.0
  if not h.isFinite or h > maxH:
    h = maxH

  let c = bb.center
  let invH = 1.0 / h
  let axisGrid = proc(center, span: float): (float, int) =
    let halfCells = 0.5 * span * invH
    let dInt = abs(halfCells - round(halfCells))
    let dHalf = abs(halfCells - 0.5 - round(halfCells - 0.5))
    let shift = if span < h or dHalf < dInt: 0.0 else: 0.5
    let halfN = int(ceil((0.5 * span + 2.0 * h) * invH)) + 1
    let orig = center - (float(halfN) + shift) * h
    let count = 2 * halfN + (if shift > 0.0: 2 else: 1)
    (orig, count)
  let (ox, nx) = axisGrid(c.x, sz.x)
  let (oy, ny) = axisGrid(c.y, sz.y)
  let (oz, nz) = axisGrid(c.z, sz.z)
  let origin = vec3(ox, oy, oz)

  # Collect triangles projected onto (y,z), (x,z), and (x,y) scanlines with tiny
  # deterministic jitter so rays never graze exact vertices or edges.
  var scanlines = newSeq[seq[(float, int32)]](ny * nz)
  var scanY = newSeq[seq[float]](nx * nz)
  var scanZ = newSeq[seq[float]](nx * ny)
  let epsX = 1.793e-7 * h
  let epsY = 1.137e-7 * h
  let epsZ = 2.713e-7 * h

  proc projectTriScanlines(
      r0, p0, q0, r1, p1, q1, r2, p2, q2: float,
      op, oq: float, np, nq: int,
      epsP, epsQ, hh, invHh: float,
      pushHit: proc(ip, iq: int, rHit: float, delta: int),
  ) =
    let minP = fmin(fmin(p0, p1), p2)
    let maxP = fmax(fmax(p0, p1), p2)
    let minQ = fmin(fmin(q0, q1), q2)
    let maxQ = fmax(fmax(q0, q1), q2)
    let pLo = int(clamp(int(floor((minP - op) * invHh)), 0, np - 1))
    let pHi = int(clamp(int(ceil((maxP - op) * invHh)), 0, np - 1))
    let qLo = int(clamp(int(floor((minQ - oq) * invHh)), 0, nq - 1))
    let qHi = int(clamp(int(ceil((maxQ - oq) * invHh)), 0, nq - 1))

    let d1p = p1 - p0
    let d1q = q1 - q0
    let d2p = p2 - p0
    let d2q = q2 - q0
    let det = d1p * d2q - d1q * d2p
    if abs(det) < 1e-18:
      return
    let invDet = 1.0 / det
    let d1r = r1 - r0
    let d2r = r2 - r0
    let delta = if det < 0.0: 1 else: -1

    let aU = d2q * invDet
    let bU = -d2p * invDet
    let aV = -d1q * invDet
    let bV = d1p * invDet
    let duDp = aU * hh
    let dvDp = aV * hh
    let rp0 = (op + epsP - p0) + float(pLo) * hh
    let rqBase = oq + epsQ - q0
    let uBase = rp0 * aU
    let vBase = rp0 * aV

    for iq in qLo..qHi:
      let rq = rqBase + float(iq) * hh
      var u = uBase + rq * bU
      var v = vBase + rq * bV
      for ip in pLo..pHi:
        if u >= 0.0 and v >= 0.0 and u + v <= 1.0:
          let rHit = r0 + u * d1r + v * d2r
          pushHit(ip, iq, rHit, delta)
        u += duDp
        v += dvDp

  for fi in 0..<m.faces.len:
    for tri in m.triangulateFace(fi):
      let (ia, ib, ic) = (tri[0], tri[1], tri[2])
      let v0 = m.verts[ia]
      let v1 = m.verts[ib]
      let v2 = m.verts[ic]

      projectTriScanlines(
        v0.x, v0.y, v0.z, v1.x, v1.y, v1.z, v2.x, v2.y, v2.z,
        origin.y, origin.z, ny, nz, epsY, epsZ, h, invH,
        proc(iy, iz: int, xHit: float, delta: int) =
          scanlines[iz * ny + iy].add((xHit, int32(delta))))
      projectTriScanlines(
        v0.y, v0.x, v0.z, v1.y, v1.x, v1.z, v2.y, v2.x, v2.z,
        origin.x, origin.z, nx, nz, epsX, epsZ, h, invH,
        proc(ix, iz: int, yHit: float, delta: int) =
          scanY[iz * nx + ix].add(yHit))
      projectTriScanlines(
        v0.z, v0.x, v0.y, v1.z, v1.x, v1.y, v2.z, v2.x, v2.y,
        origin.x, origin.y, nx, ny, epsX, epsY, h, invH,
        proc(ix, iy: int, zHit: float, delta: int) =
          scanZ[iy * nx + ix].add(zHit))

  let idx3 = proc(x, y, z: int): int = (z * ny + y) * nx + x
  var inside = newSeq[bool](nx * ny * nz)
  for iz in 1..<nz - 1:
    let rowOff = iz * ny
    for iy in 1..<ny - 1:
      let xi = rowOff + iy
      if scanlines[xi].len < 2:
        continue
      sortByU64Key(scanlines[xi], proc(x: (float, int32)): uint64 = totalKey(x[0]))
      let base = (iz * ny + iy) * nx
      var winding = 0'i32
      for k in 0..<scanlines[xi].len - 1:
        winding += scanlines[xi][k][1]
        if winding != 0:
          let xIn = scanlines[xi][k][0]
          let xOut = scanlines[xi][k + 1][0]
          let ix0 = int(clamp(int(ceil((xIn - origin.x) * invH)), 1, nx - 2))
          let ix1 = int(clamp(int(floor((xOut - origin.x) * invH)), 1, nx - 2))
          if ix0 <= ix1:
            for ix in ix0..ix1:
              inside[base + ix] = true

  # Eliminate non-manifold 2x2 edge-pinch checkerboards and 2x2x2 vertex
  # pinches: a Surface Nets cell is manifold iff both the inside corners and
  # the outside corners are 6-connected in Q_3.
  func isConnectedQ3(sub: uint8): bool =
    if sub == 0:
      return true
    let start = uint8(trailingZeros8(sub))
    var vis = 1'u8 shl start
    var frontier = vis
    while frontier != 0:
      var next = 0'u8
      var f = frontier
      while f != 0:
        let cc = uint8(trailingZeros8(f))
        f = f and (f - 1)
        next = next or (1'u8 shl (cc xor 1)) or (1'u8 shl (cc xor 2)) or
          (1'u8 shl (cc xor 4))
      frontier = next and sub and not vis
      vis = vis or frontier
    vis == sub

  var manifoldMask: array[256, bool]
  for mi in 0..<256:
    let b = uint8(mi)
    manifoldMask[mi] = b == 0 or b == 255 or (isConnectedQ3(b) and isConnectedQ3(not b))

  # Monotone interior-only (false -> true) repair keeps the outer padding
  # layer strictly false (preserving B=0).
  let maxPasses = max(max(nx, max(ny, nz)), 64)
  for passIdx in 0..<maxPasses:
    var changed = false
    for z in 0..<nz - 1:
      let z0In = z >= 1 and z <= nz - 2
      let z1In = z < nz - 2
      for y in 0..<ny - 1:
        let y0In = y >= 1 and y <= ny - 2
        let y1In = y < ny - 2
        for x in 0..<nx - 1:
          var mask = 0'u8
          if inside[idx3(x, y, z)]: mask = mask or 1
          if inside[idx3(x + 1, y, z)]: mask = mask or 2
          if inside[idx3(x, y + 1, z)]: mask = mask or 4
          if inside[idx3(x + 1, y + 1, z)]: mask = mask or 8
          if inside[idx3(x, y, z + 1)]: mask = mask or 16
          if inside[idx3(x + 1, y, z + 1)]: mask = mask or 32
          if inside[idx3(x, y + 1, z + 1)]: mask = mask or 64
          if inside[idx3(x + 1, y + 1, z + 1)]: mask = mask or 128
          if manifoldMask[int(mask)]:
            continue
          let x0In = x >= 1 and x <= nx - 2
          let x1In = x < nx - 2
          var interior = 0'u8
          if x0In and y0In and z0In: interior = interior or 1
          if x1In and y0In and z0In: interior = interior or 2
          if x0In and y1In and z0In: interior = interior or 4
          if x1In and y1In and z0In: interior = interior or 8
          if x0In and y0In and z1In: interior = interior or 16
          if x1In and y0In and z1In: interior = interior or 32
          if x0In and y1In and z1In: interior = interior or 64
          if x1In and y1In and z1In: interior = interior or 128
          let avail = interior and not mask
          var bestAdd = avail
          var bestCnt = countSetBits(avail) + 1
          var sub = avail
          while sub != 0:
            let cnt = countSetBits(sub)
            if cnt <= bestCnt and manifoldMask[int(mask or sub)] and
                (cnt < bestCnt or sub < bestAdd):
              bestCnt = cnt
              bestAdd = sub
            sub = (sub - 1) and avail
          if bestAdd != 0:
            if (bestAdd and 1) != 0: inside[idx3(x, y, z)] = true
            if (bestAdd and 2) != 0: inside[idx3(x + 1, y, z)] = true
            if (bestAdd and 4) != 0: inside[idx3(x, y + 1, z)] = true
            if (bestAdd and 8) != 0: inside[idx3(x + 1, y + 1, z)] = true
            if (bestAdd and 16) != 0: inside[idx3(x, y, z + 1)] = true
            if (bestAdd and 32) != 0: inside[idx3(x + 1, y, z + 1)] = true
            if (bestAdd and 64) != 0: inside[idx3(x, y + 1, z + 1)] = true
            if (bestAdd and 128) != 0: inside[idx3(x + 1, y + 1, z + 1)] = true
            changed = true
    if not changed:
      break

  var outp = newPolyMesh()
  outp.materials = m.materials
  outp.smoothAngleDeg = m.smoothAngleDeg
  outp.weightedNormals = m.weightedNormals

  # Flat O(1) cell-to-vertex table.
  var cellVert = newSeq[uint32](nx * ny * nz)
  for i in 0..<cellVert.len:
    cellVert[i] = high(uint32)
  const CubeEdges: array[12, (int, int)] = [
    (0, 1), (2, 3), (4, 5), (6, 7),
    (0, 2), (1, 3), (4, 6), (5, 7),
    (0, 4), (1, 5), (2, 6), (3, 7),
  ]

  for z in 0..<nz - 1:
    let pz0 = origin.z + float(z) * h
    for y in 0..<ny - 1:
      let py0 = origin.y + float(y) * h
      for x in 0..<nx - 1:
        var mask = 0'u8
        let c0 = inside[idx3(x, y, z)]
        let c1 = inside[idx3(x + 1, y, z)]
        let c2 = inside[idx3(x, y + 1, z)]
        let c3 = inside[idx3(x + 1, y + 1, z)]
        let c4 = inside[idx3(x, y, z + 1)]
        let c5 = inside[idx3(x + 1, y, z + 1)]
        let c6 = inside[idx3(x, y + 1, z + 1)]
        let c7 = inside[idx3(x + 1, y + 1, z + 1)]
        if c0: mask = mask or 1
        if c1: mask = mask or 2
        if c2: mask = mask or 4
        if c3: mask = mask or 8
        if c4: mask = mask or 16
        if c5: mask = mask or 32
        if c6: mask = mask or 64
        if c7: mask = mask or 128
        if mask == 0 or mask == 255:
          continue
        let px0 = origin.x + float(x) * h
        let corners = [
          vec3(px0, py0, pz0),
          vec3(px0 + h, py0, pz0),
          vec3(px0, py0 + h, pz0),
          vec3(px0 + h, py0 + h, pz0),
          vec3(px0, py0, pz0 + h),
          vec3(px0 + h, py0, pz0 + h),
          vec3(px0, py0 + h, pz0 + h),
          vec3(px0 + h, py0 + h, pz0 + h),
        ]
        # Sub-voxel exact crossing placement along X, Y, Z edges.
        var sum = Vec3Zero
        var cnt = 0
        for ab in CubeEdges:
          let (a, b) = ab
          if ((mask shr a) and 1) != ((mask shr b) and 1):
            var mid = (corners[a] + corners[b]) * 0.5
            let snap = proc(hits: seq[float], lo, hi, def: float): float =
              var best = def
              var bestD = h * 0.6
              for xh in hits:
                if xh >= lo - 1e-9 and xh <= hi + 1e-9:
                  let d = abs(xh - def)
                  if d < bestD:
                    bestD = d
                    best = xh
              best
            case a xor b
            of 1:
              let dy = (a shr 1) and 1
              let dz = (a shr 2) and 1
              let xs = scanlines[(z + dz) * ny + (y + dy)]
              var best = mid.x
              var bestD = h * 0.6
              for xh in xs:
                if xh[0] >= px0 - 1e-9 and xh[0] <= px0 + h + 1e-9:
                  let d = abs(xh[0] - mid.x)
                  if d < bestD:
                    bestD = d
                    best = xh[0]
              mid.x = best
            of 2:
              let dx = a and 1
              let dz = (a shr 2) and 1
              mid.y = snap(scanY[(z + dz) * nx + (x + dx)], py0, py0 + h, mid.y)
            of 4:
              let dx = a and 1
              let dy = (a shr 1) and 1
              mid.z = snap(scanZ[(y + dy) * nx + (x + dx)], pz0, pz0 + h, mid.z)
            else:
              discard
            sum = sum + mid
            inc cnt
        if cnt > 0:
          let vi = outp.addVert(sum / float(cnt))
          cellVert[idx3(x, y, z)] = uint32(vi)

  for z in 1..<nz - 1:
    for y in 1..<ny - 1:
      for x in 1..<nx - 1:
        let s0 = inside[idx3(x, y, z)]
        if x + 1 < nx and s0 != inside[idx3(x + 1, y, z)]:
          let v00 = cellVert[idx3(x, y - 1, z - 1)]
          let v10 = cellVert[idx3(x, y, z - 1)]
          let v11 = cellVert[idx3(x, y, z)]
          let v01 = cellVert[idx3(x, y - 1, z)]
          if v00 != high(uint32) and v10 != high(uint32) and v11 != high(uint32) and
              v01 != high(uint32):
            let q =
              if s0: @[int(v00), int(v10), int(v11), int(v01)]
              else: @[int(v00), int(v01), int(v11), int(v10)]
            discard outp.addFace(q, opId, some("remesh"))
        if y + 1 < ny and s0 != inside[idx3(x, y + 1, z)]:
          let v00 = cellVert[idx3(x - 1, y, z - 1)]
          let v01 = cellVert[idx3(x - 1, y, z)]
          let v11 = cellVert[idx3(x, y, z)]
          let v10 = cellVert[idx3(x, y, z - 1)]
          if v00 != high(uint32) and v10 != high(uint32) and v11 != high(uint32) and
              v01 != high(uint32):
            let q =
              if s0: @[int(v00), int(v01), int(v11), int(v10)]
              else: @[int(v00), int(v10), int(v11), int(v01)]
            discard outp.addFace(q, opId, some("remesh"))
        if z + 1 < nz and s0 != inside[idx3(x, y, z + 1)]:
          let v00 = cellVert[idx3(x - 1, y - 1, z)]
          let v10 = cellVert[idx3(x, y - 1, z)]
          let v11 = cellVert[idx3(x, y, z)]
          let v01 = cellVert[idx3(x - 1, y, z)]
          if v00 != high(uint32) and v10 != high(uint32) and v11 != high(uint32) and
              v01 != high(uint32):
            let q =
              if s0: @[int(v00), int(v10), int(v11), int(v01)]
              else: @[int(v00), int(v01), int(v11), int(v10)]
            discard outp.addFace(q, opId, some("remesh"))

  if outp.faces.len == 0:
    raise newException(
      DrawingbadgerError, "remesh produced empty surface (voxel_size may be too large)")

  # Taubin smoothing passes (volume-preserving).
  const
    TaubinLambda = 0.2863
    TaubinMu = -0.3008
    TaubinPasses = 2
  let nv = outp.verts.len
  var nbrs = newSeq[seq[int]](nv)
  for f in outp.faces:
    let k = f.verts.len
    for i in 0..<k:
      let a = f.verts[i]
      let b = f.verts[(i + 1) mod k]
      if b notin nbrs[a]: nbrs[a].add(b)
      if a notin nbrs[b]: nbrs[b].add(a)
  var prev = newSeq[Vec3](nv)
  for _ in 0..<TaubinPasses:
    for factor in [TaubinLambda, TaubinMu]:
      for vi in 0..<nv:
        prev[vi] = outp.verts[vi]
      for vi in 0..<nv:
        let nb = nbrs[vi]
        if nb.len == 0:
          continue
        var avg = Vec3Zero
        for ni in nb:
          avg = avg + prev[ni]
        avg = avg / float(nb.len)
        outp.verts[vi] = prev[vi] + (avg - prev[vi]) * factor

  discard outp.ensureOutwardWinding()
  # Two-pass damped surface-normal volume calibration to match input volume.
  let targetVol = abs(m.signedVolume)
  const VolCalGain = 0.9641
  const VolCalGain2 = 0.9641
  if targetVol > 1e-6:
    var vNorm = newSeq[Vec3](outp.verts.len)
    for gain in [VolCalGain, VolCalGain2]:
      let curVol = abs(outp.signedVolume)
      if curVol < 1e-6 or abs(targetVol - curVol) / targetVol < 1e-4:
        break
      for i in 0..<vNorm.len:
        vNorm[i] = Vec3Zero
      var areaSum = 0.0
      for fi in 0..<outp.faces.len:
        let fa = outp.faceArea(fi)
        let fn0 = outp.faceNormal(fi) * fa
        areaSum += fa
        for vi in outp.faces[fi].verts:
          vNorm[vi] = vNorm[vi] + fn0
      if areaSum > 1e-6:
        let delta = clamp((targetVol - curVol) / areaSum * gain, -h * 0.45, h * 0.45)
        for vi, v in outp.verts:
          let l = vNorm[vi].len
          if l > 1e-12:
            outp.verts[vi] = v + (vNorm[vi] / l) * delta
  outp

# ---------------------------------------------------------------------------
# Exact watertight plane bisect
# ---------------------------------------------------------------------------

## Direct exact half-space plane clipping + 2D planar cap triangulation.
proc bisectPlaneDirect(m: PolyMesh, dir: Vec3, dPlane: float, opId: uint32): Option[PolyMesh] =
  if m.verts.len == 0 or m.faces.len == 0:
    return none(PolyMesh)
  let bb = m.aabb()
  let scale = fmax(bb.size.len, 1e-6)
  let eps = 1e-9 * scale

  # Signed distance along `dir`: keep `sd <= eps`, cut `sd > eps`.
  var sd = newSeq[float](m.verts.len)
  for i, v in m.verts:
    sd[i] = v.dot(dir) - dPlane
  var anyCut = false
  var anyKeep = false
  for d in sd:
    if d > eps: anyCut = true
    if d < -eps: anyKeep = true
  if not anyCut:
    return some(m)
  if not anyKeep:
    return some(newPolyMesh())

  var outp = newPolyMesh()
  outp.materials = m.materials
  var vertMap = newSeq[Option[int]](m.verts.len)
  var edgeCut: Table[(int, int), int]

  proc getKeptV(vi: int): int =
    if vertMap[vi].isSome:
      return vertMap[vi].get
    let p =
      if abs(sd[vi]) <= eps:
        # Project on-plane vertices onto the exact mathematical plane.
        m.verts[vi] - dir * sd[vi]
      else:
        m.verts[vi]
    let idx = outp.addVert(p)
    vertMap[vi] = some(idx)
    idx
  proc getCutV(u, v: int): int =
    if abs(sd[u]) <= eps:
      return getKeptV(u)
    if abs(sd[v]) <= eps:
      return getKeptV(v)
    let key = if u < v: (u, v) else: (v, u)
    if edgeCut.hasKey(key):
      return edgeCut[key]
    let (a, b) = key
    let t = clamp(-sd[a] / (sd[b] - sd[a]), 0.0, 1.0)
    let p = m.verts[a] + (m.verts[b] - m.verts[a]) * t
    let idx = outp.addVert(p)
    edgeCut[key] = idx
    idx

  # Clip every triangulated face, preserving material & face tag.
  for fi in 0..<m.faces.len:
    let matId = m.faces[fi].matId
    let tags = m.faces[fi].tags
    let faceOp = m.faces[fi].opId
    let emit = proc(a, b, c: int) =
      if a != b and b != c and c != a:
        let id = outp.addFace(@[a, b, c], faceOp, none(string))
        outp.faces[id].matId = matId
        outp.faces[id].tags = tags
    for tri in m.triangulateFace(fi):
      let kept = [sd[tri[0]] <= eps, sd[tri[1]] <= eps, sd[tri[2]] <= eps]
      var nKept = 0
      for k in kept:
        if k:
          inc nKept
      case nKept
      of 0:
        discard
      of 3:
        # Drop faces lying entirely on the cut plane.
        if sd[tri[0]] < -eps or sd[tri[1]] < -eps or sd[tri[2]] < -eps:
          let a = getKeptV(tri[0])
          let b = getKeptV(tri[1])
          let c = getKeptV(tri[2])
          emit(a, b, c)
      of 1:
        let k = if kept[0]: 0 elif kept[1]: 1 else: 2
        let aOrig = tri[k]
        let bOrig = tri[(k + 1) mod 3]
        let cOrig = tri[(k + 2) mod 3]
        if sd[aOrig] < -eps:
          let a = getKeptV(aOrig)
          let pAb = getCutV(aOrig, bOrig)
          let pAc = getCutV(aOrig, cOrig)
          emit(a, pAb, pAc)
      of 2:
        let cPos = if not kept[0]: 0 elif not kept[1]: 1 else: 2
        let aOrig = tri[(cPos + 1) mod 3]
        let bOrig = tri[(cPos + 2) mod 3]
        let cOrig = tri[cPos]
        let aOn = abs(sd[aOrig]) <= eps
        let bOn = abs(sd[bOrig]) <= eps
        if aOn and bOn:
          continue
        let a = getKeptV(aOrig)
        let b = getKeptV(bOrig)
        let pBc = getCutV(bOrig, cOrig)
        let pAc = getCutV(aOrig, cOrig)
        emit(a, b, pBc)
        emit(a, pBc, pAc)
      else:
        discard

  if outp.faces.len == 0:
    return some(newPolyMesh())

  # Extract open directed boundary half-edges: every unpaired (u -> v) needs a
  # matching cap half-edge (v -> u) so the cap seals the cut plane.
  var directed: Table[(int, int), int]
  for f in outp.faces:
    let n = f.verts.len
    for i in 0..<n:
      let u = f.verts[i]
      let v = f.verts[(i + 1) mod n]
      directed[(u, v)] = directed.getOrDefault((u, v), 0) + 1
  var nextMap: Table[int, seq[int]]
  var boundaryCount = 0
  for uv in sortedKeys(directed):
    let (u, v) = uv
    let cnt = directed[uv]
    let revCnt = directed.getOrDefault((v, u), 0)
    if cnt > revCnt:
      if cnt - revCnt != 1:
        return none(PolyMesh)
      # Cap uses reversed direction (v -> u) so cap normal aligns with +dir.
      nextMap.mgetOrPut(v, @[]).add(u)
      inc boundaryCount
  if boundaryCount == 0:
    let inv = compute(outp)
    if inv.watertight and inv.nonManifoldEdges == 0:
      return some(outp)
    return none(PolyMesh)

  # Orthonormal 2D basis (bu, bv) on the cut plane with bu x bv = +dir.
  let up = if abs(dir.z) < 0.9: Vec3Z else: Vec3X
  let bu = up.cross(dir).normalized
  let bv = dir.cross(bu).normalized
  let origin = dir * dPlane
  let proj2d = proc(vi: int): (float, float) =
    let d = outp.verts[vi] - origin
    (d.dot(bu), d.dot(bv))

  # Stitch boundary half-edges into closed loops (sharpest-right on branches).
  var loops: seq[seq[int]] = @[]
  while true:
    var startKey = -1
    for k in sortedKeys(nextMap):
      if nextMap[k].len > 0:
        startKey = k
        break
    if startKey == -1:
      break
    let start = startKey
    let firstNext = nextMap[start][0]
    var loopV = @[start]
    nextMap[start].delete(0)
    var prev = start
    var cur = firstNext
    var guard = boundaryCount + 2
    while cur != start and guard > 0:
      dec guard
      loopV.add(cur)
      if not nextMap.hasKey(cur):
        return none(PolyMesh)
      if nextMap[cur].len == 0:
        return none(PolyMesh)
      var pick = 0
      if nextMap[cur].len > 1:
        # Choose outgoing edge making the smallest CCW turn.
        let pPrev = proj2d(prev)
        let pCur = proj2d(cur)
        let inDx = pCur[0] - pPrev[0]
        let inDy = pCur[1] - pPrev[1]
        let inAng = arctan2(-inDy, -inDx)
        var bestI = 0
        var bestAng = Inf
        for ci, nv in nextMap[cur]:
          let pn = proj2d(nv)
          let ang = arctan2(pn[1] - pCur[1], pn[0] - pCur[0])
          var diff = ang - inAng
          while diff <= 0.0:
            diff += TAU
          if diff < bestAng:
            bestAng = diff
            bestI = ci
        pick = bestI
      let nxt = nextMap[cur][pick]
      nextMap[cur].delete(pick)
      prev = cur
      cur = nxt
    if cur != start or loopV.len < 3:
      return none(PolyMesh)
    loops.add(loopV)

  # Partition loops by signed 2D area: positive => CCW outer, negative => CW hole.
  type OuterLoop2d = (seq[(float, float)], seq[int], float)
  var outers: seq[OuterLoop2d] = @[]
  var holes: seq[HoleLoop2d] = @[]
  for lv in loops:
    var pts: seq[(float, float)] = @[]
    for vi in lv:
      pts.add(proj2d(vi))
    let area = polyArea2d(pts)
    if area > 1e-12:
      outers.add((pts, lv, area))
    elif area < -1e-12:
      holes.add((pts, lv))
  if outers.len == 0:
    return none(PolyMesh)

  # Assign each hole to its smallest enclosing outer loop.
  var assignedHoles = newSeq[seq[HoleLoop2d]](outers.len)
  for h in holes:
    let (hPts, hIdx) = h
    let probe = hPts[0]
    var bestOuter = -1
    var bestArea = 0.0
    for oi, outerLoop in outers:
      if ptInPoly2d(probe, outerLoop[0]) and (bestOuter == -1 or outerLoop[2] < bestArea):
        bestOuter = oi
        bestArea = outerLoop[2]
    if bestOuter == -1:
      return none(PolyMesh)
    assignedHoles[bestOuter].add((hPts, hIdx))

  for oi, outerLoop in outers:
    let capTris = triangulatePolygonWithHoles2d(outerLoop[0], outerLoop[1], assignedHoles[oi])
    if capTris.len == 0:
      return none(PolyMesh)
    for tri in capTris:
      discard outp.addFace(@[tri[0], tri[1], tri[2]], opId, some("bisect_cap"))

  let inv = compute(outp)
  if inv.watertight and inv.consistentWinding and inv.nonManifoldEdges == 0 and
      inv.boundaryEdges == 0:
    some(outp)
  else:
    none(PolyMesh)

## Exact watertight plane bisect: cuts `m` along plane `n . x = offset`,
## keeping the `n . x <= offset` side (or `>=` when `clearInner`).
proc bisectMesh*(
    m: PolyMesh,
    normal: Vec3,
    offset: float,
    clearInner: bool,
    opId: uint32,
): PolyMesh =
  let n = normal.normalized
  if n.lenSq < 1e-12:
    raise newException(DrawingbadgerError, "bisect plane normal cannot be zero")
  let dir = if clearInner: -n else: n
  let dPlane = if clearInner: -offset else: offset

  # Fast, exact direct half-space clip + 2D planar cap.
  let direct = bisectPlaneDirect(m, dir, dPlane, opId)
  if direct.isSome:
    return direct.get

  # Fallback to half-space CSG box for non-watertight or unusual inputs.
  let bb = m.aabb()
  let span = fmax(bb.size.len, 1.0) * 4.0
  let up = if abs(dir.z) < 0.9: Vec3Z else: Vec3X
  let u = up.cross(dir).normalized
  let v = dir.cross(u).normalized

  # Oriented half-space cutting box starting on plane n . x = offset, extending +dir.
  let pPlane = n * offset
  let centerProj = bb.center - n * (bb.center.dot(n) - offset)
  let baseC = if centerProj.isFinite: centerProj else: pPlane
  var cutter = newPolyMesh()
  let hs = span * 0.5
  let c0 = [
    baseC - u * hs - v * hs,
    baseC + u * hs - v * hs,
    baseC + u * hs + v * hs,
    baseC - u * hs + v * hs,
  ]
  let c1 = [
    c0[0] + dir * span,
    c0[1] + dir * span,
    c0[2] + dir * span,
    c0[3] + dir * span,
  ]
  var bIdx: array[4, int]
  var tIdx: array[4, int]
  for i in 0..<4:
    bIdx[i] = cutter.addVert(c0[i])
    tIdx[i] = cutter.addVert(c1[i])
  discard cutter.addFace(@[bIdx[0], bIdx[3], bIdx[2], bIdx[1]], opId, some("bisect_cap"))
  discard cutter.addFace(@[tIdx[0], tIdx[1], tIdx[2], tIdx[3]], opId, some("cutter"))
  for i in 0..<4:
    let ni = (i + 1) mod 4
    discard cutter.addFace(@[bIdx[i], bIdx[ni], tIdx[ni], tIdx[i]], opId, some("cutter"))
  discard cutter.ensureOutwardWinding()

  booleanOp(m, cutter, boDifference, some("bisect"), opId)
