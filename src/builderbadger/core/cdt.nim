## Small constrained Delaunay triangulation of one triangle with interior
## points and segments, used by the boolean split step.
##
## Port of `drawingbadger-core/src/cdt.rs`. Every routine reports failure instead of
## guessing: the caller falls back to the plane splitter.

import std/[deques, math, options]
import ./vecmath

const NoneIdx = high(uint32)

func orient(a, b, c: array[2, float]): float =
  (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

func incircle(a, b, c, d: array[2, float]): float =
  let (adx, ady) = (a[0] - d[0], a[1] - d[1])
  let (bdx, bdy) = (b[0] - d[0], b[1] - d[1])
  let (cdx, cdy) = (c[0] - d[0], c[1] - d[1])
  let ad = adx * adx + ady * ady
  let bd = bdx * bdx + bdy * bdy
  let cd = cdx * cdx + cdy * cdy
  adx * (bdy * cd - bd * cdy) - ady * (bdx * cd - bd * cdx) + ad * (bdx * cdy - bdy * cdx)

type
  ## Counter-clockwise triangles over `p`; `nb[t][i]` is the triangle across
  ## the edge opposite vertex `i` of `t`; `fixed[t][i]` marks that edge as a
  ## constraint (or the outer boundary).
  Cdt* = object
    p*: seq[array[2, float]]
    t*: seq[array[3, uint32]]
    nb*: seq[array[3, uint32]]
    fixed*: seq[array[3, bool]]
    ## One currently valid incident triangle index per vertex.
    vTri: seq[uint32]
    legalizeStack: seq[(uint32, int)]
    ## Distance below which a point counts as on a line.
    tol: float
    last: int

  ## Reusable working memory for `Cdt` and the boolean arrangement split stage.
  CdtScratch* = object
    cdt*: Cdt
    pts3*: seq[Vec3]
    deg*: seq[uint32]
    label*: seq[uint32]
    rep*: seq[(float, int)]
    keep*: seq[Option[bool]]
    regionStack: seq[int]
    constrainQueue: Deque[(uint32, uint32)]

func withCapacity*(T: typedesc[Cdt], points, tris: int): Cdt =
  Cdt(
    p: newSeqOfCap[array[2, float]](points),
    t: newSeqOfCap[array[3, uint32]](tris),
    nb: newSeqOfCap[array[3, uint32]](tris),
    fixed: newSeqOfCap[array[3, bool]](tris),
    vTri: newSeqOfCap[uint32](points),
    legalizeStack: newSeqOfCap[(uint32, int)](32),
    tol: 0.0,
    last: 0,
  )

func withCapacity*(T: typedesc[CdtScratch], points, tris: int): CdtScratch =
  CdtScratch(
    cdt: Cdt.withCapacity(points, tris),
    pts3: newSeqOfCap[Vec3](points),
    deg: newSeqOfCap[uint32](points),
    label: newSeqOfCap[uint32](tris),
    rep: newSeqOfCap[(float, int)](16),
    keep: newSeqOfCap[Option[bool]](16),
    regionStack: newSeqOfCap[int](tris),
    constrainQueue: initDeque[(uint32, uint32)](32),
  )

# ---------------------------------------------------------------------------
# Cdt
# ---------------------------------------------------------------------------

## Reset in-place from one counter-clockwise triangle; its edges are the fixed
## outer boundary.
func reset*(c: var Cdt, corners: array[3, array[2, float]], tol: float): bool =
  let o = orient(corners[0], corners[1], corners[2])
  if o <= 0.0 or o.isNaN:
    return false
  c.p.setLen(0)
  for x in corners:
    c.p.add x
  c.t.setLen(0)
  c.t.add([0'u32, 1'u32, 2'u32])
  c.nb.setLen(0)
  c.nb.add([NoneIdx, NoneIdx, NoneIdx])
  c.fixed.setLen(0)
  c.fixed.add([true, true, true])
  c.vTri.setLen(0)
  c.vTri.add([0'u32, 0'u32, 0'u32])
  c.legalizeStack.setLen(0)
  c.tol = tol
  c.last = 0
  true

func pt(c: Cdt, v: uint32): array[2, float] =
  c.p[int(v)]

## Signed distance of `q` from the edge opposite vertex `i` of `t` (positive inside).
func edgeDist(c: Cdt, t, i: int, q: array[2, float]): float =
  let tri = c.t[t]
  let a = c.pt(tri[(i + 1) mod 3])
  let b = c.pt(tri[(i + 2) mod 3])
  let dx = b[0] - a[0]
  let dy = b[1] - a[1]
  let lenSq = dx * dx + dy * dy
  if lenSq <= 0.0:
    return NaN
  orient(a, b, q) / sqrt(lenSq)

## Fast test for `edgeDist(t, i, q) < -tol`; none on NaN / zero-length edge.
func edgeOutside(c: Cdt, t, i: int, q: array[2, float]): Option[bool] =
  let tri = c.t[t]
  let a = c.pt(tri[(i + 1) mod 3])
  let b = c.pt(tri[(i + 2) mod 3])
  let dx = b[0] - a[0]
  let dy = b[1] - a[1]
  let lenSq = dx * dx + dy * dy
  let o = orient(a, b, q)
  if lenSq <= 0.0 or o.isNaN:
    return none(bool)
  if o >= 0.0:
    return some(false)
  some(o / sqrt(lenSq) < -c.tol)

func locate(c: var Cdt, q: array[2, float]): Option[int] =
  var t = min(c.last, c.t.len - 1)
  for _ in 0..<(4 * c.t.len + 8):
    var advanced = false
    for i in 0..<3:
      let outside = c.edgeOutside(t, i, q)
      if outside.isNone:
        return none(int)
      if outside.get:
        let n = c.nb[t][i]
        if n == NoneIdx:
          return none(int)
        t = int(n)
        advanced = true
        break
    if not advanced:
      c.last = t
      return some(t)
  # A walk can cycle on near-degenerate input: scan instead.
  for t2 in 0..<c.t.len:
    var allInside = true
    for i in 0..<3:
      if c.edgeDist(t2, i, q) < -c.tol:
        allInside = false
        break
    if allInside:
      c.last = t2
      return some(t2)
  none(int)

func replaceNb(c: var Cdt, t: uint32, old, newNb: uint32) =
  if t == NoneIdx:
    return
  for k in 0..<3:
    if c.nb[int(t)][k] == old:
      c.nb[int(t)][k] = newNb
      return

proc legalize(c: var Cdt)

proc splitTri(c: var Cdt, t: int, v: uint32) =
  let tri = c.t[t]
  let (a, b, cc) = (tri[0], tri[1], tri[2])
  let nbr = c.nb[t]
  let (na, nbb, nc) = (nbr[0], nbr[1], nbr[2])
  let fx = c.fixed[t]
  let (fa, fb, fc) = (fx[0], fx[1], fx[2])
  let t0 = uint32(t)
  let t1 = uint32(c.t.len)
  let t2 = t1 + 1
  c.t[t] = [a, b, v]
  c.nb[t] = [t1, t2, nc]
  c.fixed[t] = [false, false, fc]
  c.t.add([b, cc, v])
  c.nb.add([t2, t0, na])
  c.fixed.add([false, false, fa])
  c.t.add([cc, a, v])
  c.nb.add([t0, t1, nbb])
  c.fixed.add([false, false, fb])
  c.replaceNb(na, t0, t1)
  c.replaceNb(nbb, t0, t2)
  c.vTri[int(a)] = t0
  c.vTri[int(b)] = t0
  c.vTri[int(cc)] = t1
  c.vTri.add(t0)
  c.legalizeStack.setLen(0)
  c.legalizeStack.add((t0, 2))
  c.legalizeStack.add((t1, 2))
  c.legalizeStack.add((t2, 2))
  c.legalize()

proc splitEdge(c: var Cdt, t: int, i: int, v: uint32): bool =
  let tri = c.t[t]
  let (a, b, cc) = (tri[i], tri[(i + 1) mod 3], tri[(i + 2) mod 3])
  let u = c.nb[t][i]
  var uInfo: Option[(uint32, int)] = none((uint32, int))
  if u != NoneIdx:
    let ut = c.t[int(u)]
    var jFound = -1
    for j in 0..<3:
      if ut[j] != b and ut[j] != cc:
        jFound = j
        break
    if jFound < 0:
      return false
    if ut[(jFound + 1) mod 3] != cc or ut[(jFound + 2) mod 3] != b:
      return false
    uInfo = some((ut[jFound], jFound))
  let f = c.fixed[t][i]
  let nAb = c.nb[t][(i + 2) mod 3]
  let fAb = c.fixed[t][(i + 2) mod 3]
  let nCa = c.nb[t][(i + 1) mod 3]
  let fCa = c.fixed[t][(i + 1) mod 3]
  let t0 = uint32(t)
  let t1 = uint32(c.t.len)
  var u0 = NoneIdx
  var u1 = NoneIdx
  if u != NoneIdx:
    u0 = u
    u1 = t1 + 1
  # T0 = [a, b, v], T1 = [a, v, c]
  c.t[t] = [a, b, v]
  c.nb[t] = [u1, t1, nAb]
  c.fixed[t] = [f, false, fAb]
  c.t.add([a, v, cc])
  c.nb.add([u0, nCa, t0])
  c.fixed.add([f, fCa, false])
  c.replaceNb(nCa, t0, t1)
  c.vTri[int(a)] = t0
  c.vTri[int(b)] = t0
  c.vTri[int(cc)] = t1
  c.vTri.add(t0)
  c.legalizeStack.setLen(0)
  c.legalizeStack.add((t0, 2))
  c.legalizeStack.add((t1, 1))
  if uInfo.isSome:
    let (d, j) = uInfo.get
    let nDc = c.nb[int(u)][(j + 2) mod 3]
    let fDc = c.fixed[int(u)][(j + 2) mod 3]
    let nBd = c.nb[int(u)][(j + 1) mod 3]
    let fBd = c.fixed[int(u)][(j + 1) mod 3]
    # U0 = [d, c, v], U1 = [d, v, b]
    c.t[int(u)] = [d, cc, v]
    c.nb[int(u)] = [t1, u1, nDc]
    c.fixed[int(u)] = [f, false, fDc]
    c.t.add([d, v, b])
    c.nb.add([t0, nBd, u0])
    c.fixed.add([f, fBd, false])
    c.replaceNb(nBd, u0, u1)
    c.vTri[int(d)] = u0
    c.legalizeStack.add((u0, 2))
    c.legalizeStack.add((u1, 1))
  c.legalize()
  true

## Insert `q`; returns its vertex index (an existing one if `q` coincides).
proc insert*(c: var Cdt, q: array[2, float]): Option[uint32] =
  let tOpt = c.locate(q)
  if tOpt.isNone:
    return none(uint32)
  let t = tOpt.get
  let d = [c.edgeDist(t, 0, q), c.edgeDist(t, 1, q), c.edgeDist(t, 2, q)]
  var on: array[3, int]
  var nOn = 0
  for i, di in d:
    if di <= c.tol:
      on[nOn] = i
      inc nOn
  let v = uint32(c.p.len)
  case nOn
  of 0:
    c.p.add q
    c.splitTri(t, v)
  of 1:
    c.p.add q
    if not c.splitEdge(t, on[0], v):
      return none(uint32)
  else:
    # On two edges: the shared corner.
    for k in 0..<3:
      var listed = false
      for j in 0..<nOn:
        if on[j] == k:
          listed = true
      if not listed:
        return some(c.t[t][k])
    return none(uint32)
  some(v)

## Flip the edge opposite vertex `k` of `t`; returns the neighbour index.
proc flip(c: var Cdt, t, k: int): Option[int] =
  let tri = c.t[t]
  let (w, b, cc) = (tri[k], tri[(k + 1) mod 3], tri[(k + 2) mod 3])
  let u = c.nb[t][k]
  if u == NoneIdx:
    return none(int)
  let ui = int(u)
  let ut = c.t[ui]
  var jFound = -1
  for j in 0..<3:
    if ut[j] != b and ut[j] != cc:
      jFound = j
      break
  if jFound < 0:
    return none(int)
  let d = ut[jFound]
  let (x1, fx1) = (c.nb[t][(k + 1) mod 3], c.fixed[t][(k + 1) mod 3])
  let (x2, fx2) = (c.nb[t][(k + 2) mod 3], c.fixed[t][(k + 2) mod 3])
  let (y1, fy1) = (c.nb[ui][(jFound + 1) mod 3], c.fixed[ui][(jFound + 1) mod 3])
  let (y2, fy2) = (c.nb[ui][(jFound + 2) mod 3], c.fixed[ui][(jFound + 2) mod 3])
  c.t[t] = [w, b, d]
  c.nb[t] = [y1, u, x2]
  c.fixed[t] = [fy1, false, fx2]
  c.t[ui] = [w, d, cc]
  c.nb[ui] = [y2, x1, uint32(t)]
  c.fixed[ui] = [fy2, fx1, false]
  c.replaceNb(x1, uint32(t), u)
  c.replaceNb(y1, u, uint32(t))
  c.vTri[int(w)] = uint32(t)
  c.vTri[int(b)] = uint32(t)
  c.vTri[int(d)] = uint32(t)
  c.vTri[int(cc)] = u
  some(ui)

proc legalize(c: var Cdt) =
  var guard = 0
  while c.legalizeStack.len > 0:
    let (t32, k) = c.legalizeStack.pop()
    inc guard
    if guard > 64 * c.t.len + 64:
      c.legalizeStack.setLen(0)
      return
    let t = int(t32)
    if c.fixed[t][k]:
      continue
    let u = c.nb[t][k]
    if u == NoneIdx:
      continue
    let tri = c.t[t]
    let (b, cc) = (tri[(k + 1) mod 3], tri[(k + 2) mod 3])
    let ut = c.t[int(u)]
    var jFound = -1
    for j in 0..<3:
      if ut[j] != b and ut[j] != cc:
        jFound = j
        break
    if jFound < 0:
      continue
    let d = c.pt(ut[jFound])
    let pw = c.pt(tri[k])
    let pb = c.pt(b)
    let pc = c.pt(cc)
    # Flip only into two strictly positive triangles.
    if incircle(pw, pb, pc, d) > 0.0 and orient(pw, pb, d) > 0.0 and
        orient(pw, d, pc) > 0.0:
      let ui = c.flip(t, k)
      if ui.isSome:
        c.legalizeStack.add((uint32(t), 0))
        c.legalizeStack.add((uint32(ui.get), 0))

func cornerOf(c: Cdt, t: int, v: uint32): Option[int] =
  let tri = c.t[t]
  if tri[0] == v: some(0)
  elif tri[1] == v: some(1)
  elif tri[2] == v: some(2)
  else: none(int)

## Locate undirected edge `(a, b)` in O(degree(a)) by walking a's fan.
func findEdgeScan(c: Cdt, a, b: uint32): Option[(int, int)]

func findEdge(c: Cdt, a, b: uint32): Option[(int, int)] =
  if int(a) < c.vTri.len:
    let t0 = int(c.vTri[int(a)])
    if t0 < c.t.len:
      let pos0 = c.cornerOf(t0, a)
      if pos0.isSome:
        let cap = c.t.len
        var cur = t0
        var pos = pos0.get
        var hitBoundary = false
        var cleanWalk = true
        var step = 0
        while step <= cap:
          if step > 0 and cur == t0:
            return none((int, int))
          if step == cap:
            cleanWalk = false
            break
          let tri = c.t[cur]
          let n1 = (pos + 1) mod 3
          let n2 = (pos + 2) mod 3
          if tri[n1] == b:
            return some((cur, n2))
          if tri[n2] == b:
            return some((cur, n1))
          let nextT = c.nb[cur][n2]
          if nextT == NoneIdx:
            hitBoundary = true
            break
          cur = int(nextT)
          let np = c.cornerOf(cur, a)
          if np.isNone:
            cleanWalk = false
            break
          pos = np.get
          inc step
        if cleanWalk and hitBoundary:
          var cur2 = c.nb[t0][(pos0.get + 1) mod 3]
          var steps = 0
          while cur2 != NoneIdx:
            if int(cur2) == t0 or steps >= cap:
              cleanWalk = false
              break
            inc steps
            let ci = int(cur2)
            let cpos = c.cornerOf(ci, a)
            if cpos.isNone:
              cleanWalk = false
              break
            let tri = c.t[ci]
            let n1 = (cpos.get + 1) mod 3
            let n2 = (cpos.get + 2) mod 3
            if tri[n1] == b:
              return some((ci, n2))
            if tri[n2] == b:
              return some((ci, n1))
            cur2 = c.nb[ci][n1]
          if cleanWalk:
            return none((int, int))
  c.findEdgeScan(a, b)

func findEdgeScan(c: Cdt, a, b: uint32): Option[(int, int)] =
  for ti, tri in c.t:
    for k in 0..<3:
      let u = tri[(k + 1) mod 3]
      let v = tri[(k + 2) mod 3]
      if (u == a and v == b) or (u == b and v == a):
        return some((ti, k))
  none((int, int))

proc markFixed(c: var Cdt, t, k: int) =
  c.fixed[t][k] = true
  let u = c.nb[t][k]
  if u != NoneIdx:
    let tri = c.t[t]
    let (b, cc) = (tri[(k + 1) mod 3], tri[(k + 2) mod 3])
    let ut = c.t[int(u)]
    for j in 0..<3:
      if ut[j] != b and ut[j] != cc:
        c.fixed[int(u)][j] = true
        break

## Strict crossing of segments a-b and u-v (no shared/touching endpoints).
func crosses(c: Cdt, a, b, u, v: uint32): bool =
  if u == a or u == b or v == a or v == b:
    return false
  let (pa, pb, pu, pv) = (c.pt(a), c.pt(b), c.pt(u), c.pt(v))
  let o1 = orient(pa, pb, pu)
  let o2 = orient(pa, pb, pv)
  let o3 = orient(pu, pv, pa)
  let o4 = orient(pu, pv, pb)
  ((o1 > 0.0 and o2 < 0.0) or (o1 < 0.0 and o2 > 0.0)) and
    ((o3 > 0.0 and o4 < 0.0) or (o3 < 0.0 and o4 > 0.0))

## Collect crossing edges along a -> b by walking the triangle strip.
## Returns some(false) on a fixed crossing edge, some(true) when the walk
## reached b, or none when degenerate geometry needs a full scan.
func collectCrossingsWalk(
    c: Cdt, a, b: uint32, queue: var Deque[(uint32, uint32)]): Option[bool] =
  if int(a) >= c.vTri.len:
    return none(bool)
  let t0 = int(c.vTri[int(a)])
  if t0 >= c.t.len:
    return none(bool)
  let pos0Opt = c.cornerOf(t0, a)
  if pos0Opt.isNone:
    return none(bool)
  let pos0 = pos0Opt.get
  let cap = c.t.len

  # Find the unique triangle in a's fan whose opposite edge crosses a -> b.
  var startHit: Option[(int, int)] = none((int, int))
  var cur = t0
  var pos = pos0
  var hitBoundary = false
  var step = 0
  while step <= cap:
    if step > 0 and cur == t0:
      break
    if step == cap:
      return none(bool)
    let tri = c.t[cur]
    let (u, v) = (tri[(pos + 1) mod 3], tri[(pos + 2) mod 3])
    if c.crosses(a, b, u, v):
      startHit = some((cur, pos))
      break
    let nextT = c.nb[cur][(pos + 2) mod 3]
    if nextT == NoneIdx:
      hitBoundary = true
      break
    cur = int(nextT)
    let np = c.cornerOf(cur, a)
    if np.isNone:
      return none(bool)
    pos = np.get
    inc step
  if startHit.isNone and hitBoundary:
    var cc = c.nb[t0][(pos0 + 1) mod 3]
    var steps = 0
    while cc != NoneIdx:
      if int(cc) == t0 or steps >= cap:
        return none(bool)
      inc steps
      let ci = int(cc)
      let cposOpt = c.cornerOf(ci, a)
      if cposOpt.isNone:
        return none(bool)
      let cpos = cposOpt.get
      let tri = c.t[ci]
      let (u, v) = (tri[(cpos + 1) mod 3], tri[(cpos + 2) mod 3])
      if c.crosses(a, b, u, v):
        startHit = some((ci, cpos))
        break
      cc = c.nb[ci][(cpos + 1) mod 3]
  if startHit.isNone:
    return none(bool)
  var triIdx = startHit.get[0]
  var exitK = startHit.get[1]
  queue.clear()
  var iter = 0
  while iter <= cap:
    inc iter
    if c.fixed[triIdx][exitK]:
      return some(false)
    let tri = c.t[triIdx]
    let (u, v) = (tri[(exitK + 1) mod 3], tri[(exitK + 2) mod 3])
    queue.addLast((u, v))
    let nextU32 = c.nb[triIdx][exitK]
    if nextU32 == NoneIdx:
      queue.clear()
      return none(bool)
    let nextIdx = int(nextU32)
    let ntri = c.t[nextIdx]
    var enterK = -1
    for j in 0..<3:
      if ntri[j] != u and ntri[j] != v:
        enterK = j
        break
    if enterK < 0:
      queue.clear()
      return none(bool)
    let oppV = ntri[enterK]
    if oppV == b:
      return some(true)
    let k1 = (enterK + 1) mod 3
    let k2 = (enterK + 2) mod 3
    let c1 = c.crosses(a, b, ntri[(k1 + 1) mod 3], ntri[(k1 + 2) mod 3])
    let c2 = c.crosses(a, b, ntri[(k2 + 1) mod 3], ntri[(k2 + 2) mod 3])
    if c1 and not c2:
      triIdx = nextIdx
      exitK = k1
    elif not c1 and c2:
      triIdx = nextIdx
      exitK = k2
    else:
      queue.clear()
      return none(bool)
  queue.clear()
  none(bool)

## Make a-b an edge of the triangulation by edge flips (no new vertices) and fix it.
proc constrainWithQueue(
    c: var Cdt, a, b: uint32, queue: var Deque[(uint32, uint32)]): bool =
  if a == b:
    return true
  let (pa, pb) = (c.pt(a), c.pt(b))
  let dx = pb[0] - pa[0]
  let dy = pb[1] - pa[1]
  let lenSq = dx * dx + dy * dy
  let length = sqrt(lenSq)
  if length <= c.tol:
    return false
  let tolCross = c.tol * length
  let invLenSq = 1.0 / lenSq
  let sEps = c.tol / length
  # A vertex lying on the segment splits it.
  var onSeg: Option[(float, uint32)] = none((float, uint32))
  for wi in 0..<c.p.len:
    let w = uint32(wi)
    if w == a or w == b:
      continue
    let pw = c.pt(w)
    if abs(orient(pa, pb, pw)) > tolCross:
      continue
    let s = ((pw[0] - pa[0]) * dx + (pw[1] - pa[1]) * dy) * invLenSq
    if s > sEps and (1.0 - s) > sEps and (onSeg.isNone or s < onSeg.get[0]):
      onSeg = some((s, w))
  if onSeg.isSome:
    let w = onSeg.get[1]
    if not c.constrainWithQueue(a, w, queue):
      return false
    return c.constrainWithQueue(w, b, queue)
  let existing = c.findEdge(a, b)
  if existing.isSome:
    c.markFixed(existing.get[0], existing.get[1])
    return true
  let walk = c.collectCrossingsWalk(a, b, queue)
  if walk.isSome:
    if not walk.get:
      return false
  else:
    queue.clear()
    for ti, tri in c.t:
      for k in 0..<3:
        let n = c.nb[ti][k]
        if n != NoneIdx and int(n) < ti:
          continue
        let (u, v) = (tri[(k + 1) mod 3], tri[(k + 2) mod 3])
        if c.crosses(a, b, u, v):
          if c.fixed[ti][k]:
            return false
          queue.addLast((u, v))
  var stall = 0
  let cap = 64 * (c.t.len + 4)
  var steps = 0
  while queue.len > 0:
    let (u, v) = queue.popFirst()
    inc steps
    if steps > cap or stall > queue.len + 1:
      return false
    let edge = c.findEdge(u, v)
    if edge.isNone:
      return false
    let (t, k) = edge.get
    let tri = c.t[t]
    let n = c.nb[t][k]
    if n == NoneIdx:
      return false
    let w = tri[k]
    let eb = tri[(k + 1) mod 3]
    let ec = tri[(k + 2) mod 3]
    let ut = c.t[int(n)]
    var jFound = -1
    for j in 0..<3:
      if ut[j] != eb and ut[j] != ec:
        jFound = j
        break
    if jFound < 0:
      return false
    let d = ut[jFound]
    let pw = c.pt(w)
    let peb = c.pt(eb)
    let pec = c.pt(ec)
    let pd = c.pt(d)
    if not (orient(pw, peb, pd) > 0.0 and orient(pw, pd, pec) > 0.0):
      queue.addLast((u, v))
      inc stall
      continue
    stall = 0
    if c.flip(t, k).isNone:
      return false
    if c.crosses(a, b, w, d):
      queue.addLast((w, d))
  let finalEdge = c.findEdge(a, b)
  if finalEdge.isNone:
    return false
  c.markFixed(finalEdge.get[0], finalEdge.get[1])
  true

## Twice the area of the starting triangle (corners are points 0, 1, 2).
func area2OfCorners*(c: Cdt): float =
  orient(c.p[0], c.p[1], c.p[2])

## Twice the area of triangle `t` (positive for a valid triangulation).
func area2*(c: Cdt, t: int): float =
  let tri = c.t[t]
  orient(c.pt(tri[0]), c.pt(tri[1]), c.pt(tri[2]))

# ---------------------------------------------------------------------------
# CdtScratch
# ---------------------------------------------------------------------------

## Label connected triangle regions separated by `fixed` edges into `label`,
## returning the number of distinct regions.
proc computeRegions*(s: var CdtScratch): int =
  let nt = s.cdt.t.len
  s.label.setLen(0)
  s.label.setLen(nt)
  for i in 0..<nt:
    s.label[i] = NoneIdx
  s.regionStack.setLen(0)
  var next = 0'u32
  for start in 0..<nt:
    if s.label[start] != NoneIdx:
      continue
    s.label[start] = next
    s.regionStack.add start
    while s.regionStack.len > 0:
      let t = s.regionStack.pop()
      let nbr = s.cdt.nb[t]
      let fx = s.cdt.fixed[t]
      for k in 0..<3:
        let n = nbr[k]
        if n != NoneIdx and not fx[k] and s.label[int(n)] == NoneIdx:
          s.label[int(n)] = next
          s.regionStack.add int(n)
    inc next
  int(next)

## Constrain edge a-b, reusing the scratch crossing queue.
proc constrain*(s: var CdtScratch, a, b: uint32): bool =
  s.cdt.constrainWithQueue(a, b, s.constrainQueue)
