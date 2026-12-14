## Assembly contact graph, collision solver and touching-parts fuse.
##
## This module builds on the pairwise contact classification in
## `spatial.nim` (`classifyContact` / `clearance`) and adds the pieces the
## linters deliberately do not do: penetration depth with a minimum
## translation vector (MTV), an iterative translation-only collision
## solver, and boolean-union fusion of parts that touch or interpenetrate.
##
## Semantics (all opt-in; nothing here runs during plain evaluation):
## - The solver only translates entries. Pinned entries never move; when
##   both entries of a pair are free the move is split in inverse
##   proportion to their volumes (the larger part moves less).
## - The fuse merges a connected component of touching/interpenetrating
##   parts only when every member shares the caller's compatibility key
##   (the language/CLI layers pass BIM attributes + group), and only
##   through `booleanBatch` union verified to a single solid. A component
##   whose union fails is left untouched and reported in `failures`.
##   Flush contact counts only with a real coplanar contact area, so
##   edge/corner touches (which union into two shells) never fuse.

import std/[algorithm, json, options, strutils, tables]

import ./[boolean, errors, invariants, mesh, spatial, vecmath]

type
  ## One named mesh taking part in contact queries. `index` is the
  ## entry's position in the caller's sequence (set by the graph builder
  ## and solver); reports refer to entries through it.
  AssemblyEntry* = object
    name*: string
    mesh*: PolyMesh
    bounds*: Aabb
    index*: int

  ## Options for contact graph construction. Mirrors the lint sweep:
  ## pairs come from an x-sorted sweep bounded by `maxPairs` (0 = no
  ## budget), and kinds/distances come from `classifyContact`.
  ContactOptions* = object
    grazingRatio*: float
    contactTolerance*: Option[float]
    reportDisjoint*: bool
    maxPairs*: int
    ignorePairs*: seq[(string, string)]
    ignoreNames*: seq[string]
    computeMtv*: bool
    computeClosest*: bool
    computeContactArea*: bool

  ## Rich pairwise contact result. `mtv` is the translation to apply to
  ## the second mesh to separate it from the first (zero unless the pair
  ## intersects and MTV computation was requested); `penetration` is its
  ## magnitude. `contactArea` is the coplanar overlap area for flush
  ## pairs (0 for other kinds or when not computed).
  ContactInfo* = object
    a*: string
    b*: string
    aIndex*: int
    bIndex*: int
    kind*: ContactKind
    minDistance*: float
    closestA*: Vec3
    closestB*: Vec3
    penetration*: float
    mtv*: Vec3
    contactArea*: float

  ## Deterministic pairwise contact graph over a set of entries.
  ## Contacts are sorted by (a, b) with a <= b by name; `incomplete` is
  ## set when the pair budget ran out before every candidate pair was
  ## checked.
  ContactGraph* = object
    contacts*: seq[ContactInfo]
    incomplete*: bool
    checkedPairs*: int

  ## Solver knobs. `clearance` adds a gap along the MTV direction after
  ## separation; `seatGaps` also closes NEAR_GAP pairs flush; `lockAxes`
  ## restricts movement to the listed axes (empty = all axes).
  SolveOptions* = object
    pinned*: seq[string]
    clearance*: float
    maxIterations*: int
    seatGaps*: bool
    lockAxes*: seq[char]
    grazingRatio*: float
    contactTolerance*: Option[float]
    maxPairs*: int
    ignorePairs*: seq[(string, string)]
    ignoreNames*: seq[string]

  ## One entry's accumulated solver translation.
  MoveRecord* = object
    part*: string
    entryIndex*: int
    delta*: Vec3

  ## Solver outcome. `deltas` is aligned with the input entries;
  ## `residual` lists intersecting pairs that remain (empty iff
  ## `converged`, budget permitting).
  SolveReport* = object
    converged*: bool
    iterations*: int
    deltas*: seq[Vec3]
    moves*: seq[MoveRecord]
    residual*: seq[(string, string)]
    incomplete*: bool

  ## Fuse knobs. `minContactArea` is an absolute floor for flush-contact
  ## area; the effective floor is `max(minContactArea, 1e-7 * diag^2)`.
  FuseOptions* = object
    grazingRatio*: float
    contactTolerance*: Option[float]
    minContactArea*: float
    maxPairs*: int
    ignorePairs*: seq[(string, string)]
    ignoreNames*: seq[string]

  ## One successfully fused component: `name` is the merged part,
  ## `members` the sorted parts it came from.
  FusedComponent* = object
    name*: string
    members*: seq[string]

  FuseFailure* = object
    members*: seq[string]
    message*: string

  FuseReport* = object
    components*: seq[FusedComponent]
    failures*: seq[FuseFailure]
    incomplete*: bool

func defaultContactOptions*(): ContactOptions =
  ContactOptions(
    grazingRatio: 3e-4,
    contactTolerance: none(float),
    reportDisjoint: false,
    maxPairs: 4096,
    ignorePairs: @[],
    ignoreNames: @[],
    computeMtv: false,
    computeClosest: false,
    computeContactArea: false,
  )

func defaultSolveOptions*(): SolveOptions =
  SolveOptions(
    pinned: @[],
    clearance: 0.0,
    maxIterations: 64,
    seatGaps: false,
    lockAxes: @[],
    grazingRatio: 3e-4,
    contactTolerance: none(float),
    maxPairs: 4096,
    ignorePairs: @[],
    ignoreNames: @[],
  )

func defaultFuseOptions*(): FuseOptions =
  FuseOptions(
    grazingRatio: 3e-4,
    contactTolerance: none(float),
    minContactArea: 0.0,
    maxPairs: 4096,
    ignorePairs: @[],
    ignoreNames: @[],
  )

proc assemblyEntry*(name: string, mesh: PolyMesh,
    index: int = 0): AssemblyEntry =
  result = AssemblyEntry(name: name, mesh: mesh, index: index)
  result.bounds = if mesh.faces.len > 0: mesh.aabb() else: emptyAabb()

# ---------------------------------------------------------------------------
# Ignore rules
# ---------------------------------------------------------------------------

func pairIgnored(opts: ContactOptions, a, b: string): bool =
  if a in opts.ignoreNames or b in opts.ignoreNames:
    return true
  for (x, y) in opts.ignorePairs:
    if (x == a and y == b) or (x == b and y == a):
      return true
  false

func pairIgnored(opts: SolveOptions, a, b: string): bool =
  if a in opts.ignoreNames or b in opts.ignoreNames:
    return true
  for (x, y) in opts.ignorePairs:
    if (x == a and y == b) or (x == b and y == a):
      return true
  false

func pairIgnored(opts: FuseOptions, a, b: string): bool =
  if a in opts.ignoreNames or b in opts.ignoreNames:
    return true
  for (x, y) in opts.ignorePairs:
    if (x == a and y == b) or (x == b and y == a):
      return true
  false

# ---------------------------------------------------------------------------
# MTV computation
# ---------------------------------------------------------------------------

proc separatedBy(a, b: PolyMesh, delta: Vec3): bool =
  ## Exact separation predicate: no proper surface crossing (which catches
  ## arbitrarily shallow overlap without a scale tolerance) and no
  ## containment/coincidence (the contact classifier's only job here).
  var bt = b
  bt.translate(delta)
  if surfacesCross(a, bt):
    return false
  not clearance(a, bt).intersecting

proc meshTris(m: PolyMesh): seq[array[3, Vec3]]

## Upper bound on the separating-axis candidates examined per contact.
## Typical parts (boxes, extrusions, walls) need 15 axes; the budget only
## caps pathological meshes so a solve stays interactive.
const maxMtvAxes = 4096

func addAxis(axes: var seq[Vec3], d: Vec3) =
  ## Add `d` unless its line is already covered (sign-insensitive).
  if d.lenSq <= 1e-30:
    return
  let u = d.normalized
  for a in axes:
    if abs(a.dot(u)) >= 1.0 - 1e-9:
      return
  axes.add u

func triNormal(t: array[3, Vec3]): Vec3 =
  (t[1] - t[0]).cross(t[2] - t[0])

proc mtvAxes(a, b: PolyMesh): seq[Vec3] =
  ## Separating-axis candidates for two triangle meshes: world axes (AABB
  ## exits), triangle face normals of both meshes, and cross products of
  ## their edge directions. For convex parts this contains the axis of the
  ## true minimum translation; the world axes and face normals also give
  ## valid candidates for concave meshes.
  var edgeA: seq[Vec3] = @[]
  var edgeB: seq[Vec3] = @[]
  for t in meshTris(a):
    addAxis(result, triNormal(t))
    for i in 0 .. 2:
      addAxis(edgeA, t[(i + 1) mod 3] - t[i])
  for t in meshTris(b):
    addAxis(result, triNormal(t))
    for i in 0 .. 2:
      addAxis(edgeB, t[(i + 1) mod 3] - t[i])
  addAxis(result, vec3(1.0, 0.0, 0.0))
  addAxis(result, vec3(0.0, 1.0, 0.0))
  addAxis(result, vec3(0.0, 0.0, 1.0))
  for ea in edgeA:
    if result.len >= maxMtvAxes:
      break
    for eb in edgeB:
      if result.len >= maxMtvAxes:
        break
      addAxis(result, ea.cross(eb))

func projectRange(m: PolyMesh, dir: Vec3): (float, float) =
  result = (Inf, NegInf)
  for v in m.verts:
    let p = v.dot(dir)
    result[0] = min(result[0], p)
    result[1] = max(result[1], p)

type MtvCandidate = object
  dir: Vec3
  t: float

## Minimum translation separating `b` from `a`. Projection overlap along
## each separating axis is a valid translation; for convex parts the
## smallest overlap over the SAT axis set is the exact MTV. Candidates are
## tried shortest first and each is refined by bisection against the
## tolerance-free separation predicate to the adjacent-double boundary.
proc computeMtv(a, b: PolyMesh): (float, Vec3) =
  let rep0 = clearance(a, b)
  let bba = a.aabb()
  let bbb = b.aabb()
  if not bba.isValid or not bbb.isValid:
    return (0.0, Vec3Zero)
  let diagSum = bba.size.len + bbb.size.len
  var axes = mtvAxes(a, b)
  # Closest-pair and centre directions help concave parts, where the
  # projection minimum may not be reachable.
  addAxis(axes, vec3(
    rep0.closestB[0] - rep0.closestA[0],
    rep0.closestB[1] - rep0.closestA[1],
    rep0.closestB[2] - rep0.closestA[2]))
  addAxis(axes, bbb.center() - bba.center())

  var cands: seq[MtvCandidate] = @[]
  for dir in axes:
    let (aMin, aMax) = projectRange(a, dir)
    let (bMin, bMax) = projectRange(b, dir)
    let posT = aMax - bMin
    if posT > 0.0:
      cands.add MtvCandidate(dir: dir, t: posT)
    let negT = bMax - aMin
    if negT > 0.0:
      cands.add MtvCandidate(dir: -dir, t: negT)
  # Deterministic tie-break: prefer canonical world directions in +x, +y,
  # +z order so symmetric contacts always move the same way.
  func dirRank(d: Vec3): int =
    if d.x == 1.0 and d.y == 0.0 and d.z == 0.0: 0
    elif d.x == 0.0 and d.y == 1.0 and d.z == 0.0: 1
    elif d.x == 0.0 and d.y == 0.0 and d.z == 1.0: 2
    else: 3
  cands.sort(proc(x, y: MtvCandidate): int =
    result = cmp(x.t, y.t)
    if result == 0:
      result = cmp(dirRank(x.dir), dirRank(y.dir)))

  var bestT = Inf
  var bestDelta = Vec3Zero
  for cand in cands:
    # For convex parts the first verified candidate is the global minimum,
    # so every later (longer) candidate can be skipped.
    if cand.t >= bestT:
      break
    var hi = cand.t
    if not separatedBy(a, b, cand.dir * hi):
      # Touch/numeric under-shoot, or a concave mesh: grow until the
      # verified predicate separates, then bisect back to the boundary.
      while hi < diagSum and not separatedBy(a, b, cand.dir * hi):
        hi = hi * 2.0 + 1e-12
      if not separatedBy(a, b, cand.dir * hi):
        continue
    var lo = 0.0
    while true:
      let mid = 0.5 * (lo + hi)
      if mid == lo or mid == hi:
        break
      if separatedBy(a, b, cand.dir * mid):
        hi = mid
      else:
        lo = mid
    if hi < bestT:
      bestT = hi
      bestDelta = cand.dir * hi
  if bestT == Inf:
    (0.0, Vec3Zero)
  else:
    (bestT, bestDelta)

# ---------------------------------------------------------------------------
# Coplanar contact area (flush pairs)
# ---------------------------------------------------------------------------

type Pt2 = array[2, float]

func triAabb(tris: array[3, Vec3]): Aabb =
  result.min = tris[0].min(tris[1]).min(tris[2])
  result.max = tris[0].max(tris[1]).max(tris[2])

proc meshTris(m: PolyMesh): seq[array[3, Vec3]] =
  for fi in 0 ..< m.faces.len:
    for tri in m.triangulateFace(fi):
      result.add [m.verts[tri[0]], m.verts[tri[1]], m.verts[tri[2]]]

func clipPolygon(subject: seq[Pt2], clipTri: array[3, Pt2]): seq[Pt2] =
  ## Sutherland–Hodgman clip of `subject` against the 3 half-planes of
  ## `clipTri` (winding-aware). Returns the clipped polygon.
  let signed = (clipTri[1][0] - clipTri[0][0]) * (clipTri[2][1] - clipTri[0][1]) -
    (clipTri[2][0] - clipTri[0][0]) * (clipTri[1][1] - clipTri[0][1])
  let orient = if signed >= 0.0: 1.0 else: -1.0
  var poly = subject
  for ei in 0 .. 2:
    if poly.len == 0:
      break
    let p0 = clipTri[ei]
    let p1 = clipTri[(ei + 1) mod 3]
    let ex = p1[0] - p0[0]
    let ey = p1[1] - p0[1]
    let inside = proc(pt: Pt2): bool =
      orient * (ex * (pt[1] - p0[1]) - ey * (pt[0] - p0[0])) >= -1e-12
    var next: seq[Pt2] = @[]
    var prev = poly[^1]
    var prevIn = inside(prev)
    for cur in poly:
      let curIn = inside(cur)
      if curIn != prevIn:
        let cPrev = orient * (ex * (prev[1] - p0[1]) - ey * (prev[0] - p0[0]))
        let cCur = orient * (ex * (cur[1] - p0[1]) - ey * (cur[0] - p0[0]))
        let t = cPrev / (cPrev - cCur)
        next.add [prev[0] + (cur[0] - prev[0]) * t,
          prev[1] + (cur[1] - prev[1]) * t]
      if curIn:
        next.add cur
      prev = cur
      prevIn = curIn
    poly = next
  poly

func polygonArea(poly: seq[Pt2]): float =
  if poly.len < 3:
    return 0.0
  var acc = 0.0
  for i in 0 ..< poly.len:
    let p = poly[i]
    let q = poly[(i + 1) mod poly.len]
    acc += p[0] * q[1] - q[0] * p[1]
  abs(acc) * 0.5

## Total area where triangles of `a` and `b` are coplanar (parallel
## planes within `eps`) and overlap. Approximates the shared face area
## of flush-touching solids; edge/corner touches contribute ~0.
proc coplanarContactArea(a, b: PolyMesh, eps: float): float =
  let trisA = meshTris(a)
  let trisB = meshTris(b)
  var total = 0.0
  for ta in trisA:
    let na = (ta[1] - ta[0]).cross(ta[2] - ta[0])
    let naLen = na.len
    if naLen <= 1e-30:
      continue
    let naHat = na / naLen
    let bbA = triAabb(ta)
    # Orthonormal basis in A's plane for the 2D projection.
    let helper = if abs(naHat.x) < 0.9: vec3(1.0, 0.0, 0.0) else: vec3(0.0, 1.0, 0.0)
    let u = naHat.cross(helper).normalized
    let v = naHat.cross(u)
    let projA: array[3, Pt2] = [
      [ (ta[0] - ta[0]).dot(u), (ta[0] - ta[0]).dot(v) ],
      [ (ta[1] - ta[0]).dot(u), (ta[1] - ta[0]).dot(v) ],
      [ (ta[2] - ta[0]).dot(u), (ta[2] - ta[0]).dot(v) ],
    ]
    for tb in trisB:
      if not bbA.overlaps(triAabb(tb), eps):
        continue
      let nb = (tb[1] - tb[0]).cross(tb[2] - tb[0])
      let nbLen = nb.len
      if nbLen <= 1e-30:
        continue
      let nbHat = nb / nbLen
      if abs(naHat.dot(nbHat)) < 0.99:
        continue
      if abs((tb[0] - ta[0]).dot(naHat)) > eps:
        continue
      let projB: array[3, Pt2] = [
        [ (tb[0] - ta[0]).dot(u), (tb[0] - ta[0]).dot(v) ],
        [ (tb[1] - ta[0]).dot(u), (tb[1] - ta[0]).dot(v) ],
        [ (tb[2] - ta[0]).dot(u), (tb[2] - ta[0]).dot(v) ],
      ]
      let clipped = clipPolygon(@[projA[0], projA[1], projA[2]], projB)
      total += polygonArea(clipped)
  total

# ---------------------------------------------------------------------------
# Pairwise contact info and graph
# ---------------------------------------------------------------------------

proc contactInfo*(aName: string, aMesh: PolyMesh, aIndex: int,
    bName: string, bMesh: PolyMesh, bIndex: int,
    opts: ContactOptions): ContactInfo =
  let (kind, dist) = classifyContact(
    aMesh, bMesh, opts.grazingRatio, opts.contactTolerance)
  result = ContactInfo(
    a: aName, b: bName, aIndex: aIndex, bIndex: bIndex,
    kind: kind, minDistance: dist,
    closestA: Vec3Zero, closestB: Vec3Zero,
    penetration: 0.0, mtv: Vec3Zero, contactArea: 0.0)
  if kind == ckIntersecting and opts.computeMtv:
    let (depth, mtv) = computeMtv(aMesh, bMesh)
    result.penetration = depth
    result.mtv = mtv
  if opts.computeClosest or (kind == ckIntersecting and opts.computeMtv):
    let rep = clearance(aMesh, bMesh)
    result.closestA = vec3(rep.closestA[0], rep.closestA[1], rep.closestA[2])
    result.closestB = vec3(rep.closestB[0], rep.closestB[1], rep.closestB[2])
  if opts.computeContactArea and kind == ckFlushContact:
    let bba = aMesh.aabb()
    let bbb = bMesh.aabb()
    var unionBb = bba
    if bbb.isValid:
      unionBb.includePoint(bbb.min)
      unionBb.includePoint(bbb.max)
    let scale = if unionBb.isValid: unionBb.size.len else: 0.0
    let eps = if opts.contactTolerance.isSome:
      max(opts.contactTolerance.get, 1e-12)
    else:
      max(opts.grazingRatio * scale, 1e-9)
    result.contactArea = coplanarContactArea(aMesh, bMesh, eps)

## Build the contact graph with the same x-sweep and pair budget rules
## as the lint reports. Entry `bounds` are taken as given (invalid
## bounds are recomputed from the mesh); `index` in each contact refers
## to the entry's position in `entriesIn`.
proc buildContactGraph*(entriesIn: seq[AssemblyEntry],
    opts: ContactOptions): ContactGraph =
  var entries: seq[AssemblyEntry] = @[]
  for i, e in entriesIn:
    var entry = e
    entry.index = i
    if not entry.bounds.isValid and entry.mesh.faces.len > 0:
      entry.bounds = entry.mesh.aabb()
    entries.add entry
  entries.sort(proc(x, y: AssemblyEntry): int =
    result = totalCmp(x.bounds.min.x, y.bounds.min.x)
    if result == 0:
      result = cmp(x.name, y.name)
  )
  var sceneBounds = emptyAabb()
  for entry in entries:
    if entry.bounds.isValid:
      sceneBounds.includePoint(entry.bounds.min)
      sceneBounds.includePoint(entry.bounds.max)
  let margin =
    if opts.reportDisjoint: Inf
    elif opts.contactTolerance.isSome: max(opts.contactTolerance.get, 1e-12)
    else: opts.grazingRatio * max(sceneBounds.size().len, 1e-9)
  var pairs: seq[(int, int)] = @[]
  var incomplete = false
  var remaining = opts.maxPairs
  block pairLoop:
    for i in 0 ..< entries.len:
      for offset in 0 ..< entries.len - i - 1:
        let j = i + 1 + offset
        if entries[j].bounds.min.x > entries[i].bounds.max.x + margin:
          break
        if not opts.reportDisjoint and
            not entries[i].bounds.overlaps(entries[j].bounds, margin):
          continue
        if pairIgnored(opts, entries[i].name, entries[j].name):
          continue
        if remaining == 0 and opts.maxPairs > 0:
          incomplete = true
          break pairLoop
        if opts.maxPairs > 0:
          dec remaining
        if entries[i].name <= entries[j].name:
          pairs.add (i, j)
        else:
          pairs.add (j, i)
  pairs.sort(proc(x, y: (int, int)): int =
    result = cmp(entries[x[0]].name, entries[y[0]].name)
    if result == 0:
      result = cmp(entries[x[1]].name, entries[y[1]].name)
  )
  result.incomplete = incomplete
  for (ia, ib) in pairs:
    let info = contactInfo(
      entries[ia].name, entries[ia].mesh, entries[ia].index,
      entries[ib].name, entries[ib].mesh, entries[ib].index, opts)
    inc result.checkedPairs
    if info.kind != ckDisjoint or opts.reportDisjoint:
      result.contacts.add info

# ---------------------------------------------------------------------------
# Solver
# ---------------------------------------------------------------------------

func entryVolume(e: AssemblyEntry): float =
  let v = compute(e.mesh).volume
  if v > 0.0 and v.isFinite:
    return v
  let s = e.mesh.aabb().size
  let boxVol = s.x * s.y * s.z
  if boxVol > 0.0 and boxVol.isFinite: boxVol else: 1.0

func projectDelta(delta: Vec3, lockAxes: seq[char]): Vec3 =
  if lockAxes.len == 0:
    return delta
  result = Vec3Zero
  if 'x' in lockAxes: result.x = delta.x
  if 'y' in lockAxes: result.y = delta.y
  if 'z' in lockAxes: result.z = delta.z

func isPinned(opts: SolveOptions, name: string): bool =
  name in opts.pinned

## Iteratively translate entries apart until no (non-ignored) pair
## interpenetrates, the iteration cap is hit, or no pair can move.
## Mutates `entries` meshes in place; `report.deltas[i]` is the total
## translation applied to entries[i]. Converged=false with the
## remaining pairs in `residual` is a normal outcome for pinned or
## axis-locked scenes, never a silent success.
proc solveCollisions*(entries: var seq[AssemblyEntry],
    opts: SolveOptions): SolveReport =
  for i in 0 ..< entries.len:
    entries[i].index = i
  result.deltas = newSeq[Vec3](entries.len)
  var volumes: seq[float] = @[]
  for e in entries:
    volumes.add entryVolume(e)
  let maxIter = max(opts.maxIterations, 0)
  var iter = 0
  while true:
    var gopts = defaultContactOptions()
    gopts.grazingRatio = opts.grazingRatio
    gopts.contactTolerance = opts.contactTolerance
    gopts.maxPairs = opts.maxPairs
    gopts.ignorePairs = opts.ignorePairs
    gopts.ignoreNames = opts.ignoreNames
    gopts.computeClosest = opts.seatGaps
    let graph = buildContactGraph(entries, gopts)
    result.incomplete = graph.incomplete
    var intersecting: seq[ContactInfo] = @[]
    var seatPairs: seq[ContactInfo] = @[]
    for c in graph.contacts:
      if c.kind == ckIntersecting:
        intersecting.add c
      elif surfacesCross(entries[c.aIndex].mesh, entries[c.bIndex].mesh):
        # Micro-overlap below the classifier tolerance: still a real
        # penetration the exact predicate sees; solve it too so a
        # converged report never leaves proper crossings behind.
        var syn = c
        syn.kind = ckIntersecting
        intersecting.add syn
      elif c.kind == ckNearGap and opts.seatGaps:
        seatPairs.add c
    if intersecting.len == 0 and seatPairs.len == 0:
      result.converged = not graph.incomplete
      break
    if iter >= maxIter:
      result.converged = false
      break
    var progress = false
    # Resolve intersecting pairs first, recomputing fresh contact info
    # per pair because earlier moves in this pass changed the meshes.
    for snap in intersecting:
      let ia = snap.aIndex
      let ib = snap.bIndex
      let aPinned = isPinned(opts, entries[ia].name)
      let bPinned = isPinned(opts, entries[ib].name)
      if aPinned and bPinned:
        continue
      var fopts = gopts
      fopts.computeMtv = true
      fopts.computeClosest = true
      let fresh = contactInfo(
        entries[ia].name, entries[ia].mesh, ia,
        entries[ib].name, entries[ib].mesh, ib, fopts)
      var mtv = fresh.mtv
      if fresh.kind != ckIntersecting:
        # Synthetic exact-crossing pair (see graph scan above).
        if not surfacesCross(entries[ia].mesh, entries[ib].mesh):
          continue
        let (_, found) = computeMtv(entries[ia].mesh, entries[ib].mesh)
        mtv = found
      if mtv.lenSq == 0.0:
        continue
      var deltaB = mtv
      if opts.clearance > 0.0:
        let dir = mtv.normalized
        deltaB = deltaB + dir * opts.clearance
      deltaB = projectDelta(deltaB, opts.lockAxes)
      if deltaB.lenSq == 0.0:
        continue
      var moveA = Vec3Zero
      var moveB = Vec3Zero
      if aPinned:
        moveB = deltaB
      elif bPinned:
        moveA = -deltaB
      else:
        let tot = volumes[ia] + volumes[ib]
        let shareB = if tot > 0.0: volumes[ia] / tot else: 0.5
        moveB = deltaB * shareB
        moveA = deltaB * (-(1.0 - shareB))
      if moveA.lenSq > 0.0:
        entries[ia].mesh.translate(moveA)
        entries[ia].bounds = entries[ia].mesh.aabb()
        result.deltas[ia] = result.deltas[ia] + moveA
        progress = true
      if moveB.lenSq > 0.0:
        entries[ib].mesh.translate(moveB)
        entries[ib].bounds = entries[ib].mesh.aabb()
        result.deltas[ib] = result.deltas[ib] + moveB
        progress = true
    # Then seat grazing gaps flush along the closest-point vector.
    for snap in seatPairs:
      let ia = snap.aIndex
      let ib = snap.bIndex
      let aPinned = isPinned(opts, entries[ia].name)
      let bPinned = isPinned(opts, entries[ib].name)
      if aPinned and bPinned:
        continue
      var fopts = gopts
      fopts.computeClosest = true
      let fresh = contactInfo(
        entries[ia].name, entries[ia].mesh, ia,
        entries[ib].name, entries[ib].mesh, ib, fopts)
      if fresh.kind != ckNearGap:
        continue
      var deltaB = fresh.closestA - fresh.closestB
      if fresh.minDistance > 0.0:
        let l = deltaB.len
        if l > 0.0:
          deltaB = deltaB * (fresh.minDistance / l)
      deltaB = projectDelta(deltaB, opts.lockAxes)
      if deltaB.lenSq == 0.0:
        continue
      var moveA = Vec3Zero
      var moveB = Vec3Zero
      if aPinned:
        moveB = deltaB
      elif bPinned:
        moveA = -deltaB
      else:
        let tot = volumes[ia] + volumes[ib]
        let shareB = if tot > 0.0: volumes[ia] / tot else: 0.5
        moveB = deltaB * shareB
        moveA = deltaB * (-(1.0 - shareB))
      if moveA.lenSq > 0.0:
        entries[ia].mesh.translate(moveA)
        entries[ia].bounds = entries[ia].mesh.aabb()
        result.deltas[ia] = result.deltas[ia] + moveA
        progress = true
      if moveB.lenSq > 0.0:
        entries[ib].mesh.translate(moveB)
        entries[ib].bounds = entries[ib].mesh.aabb()
        result.deltas[ib] = result.deltas[ib] + moveB
        progress = true
    inc iter
    result.iterations = iter
    if not progress:
      result.converged = false
      # Recompute the residual against the (unchanged) meshes.
      let finalGraph = buildContactGraph(entries, gopts)
      result.incomplete = finalGraph.incomplete
      for c in finalGraph.contacts:
        if c.kind == ckIntersecting or
            surfacesCross(entries[c.aIndex].mesh, entries[c.bIndex].mesh):
          result.residual.add (c.a, c.b)
      break
  if not result.converged and result.residual.len == 0:
    # Loop exited via cap or no-progress recompute above already filled
    # residual; the cap path needs its own final graph.
    var gopts = defaultContactOptions()
    gopts.grazingRatio = opts.grazingRatio
    gopts.contactTolerance = opts.contactTolerance
    gopts.maxPairs = opts.maxPairs
    gopts.ignorePairs = opts.ignorePairs
    gopts.ignoreNames = opts.ignoreNames
    let finalGraph = buildContactGraph(entries, gopts)
    result.incomplete = finalGraph.incomplete
    for c in finalGraph.contacts:
      if c.kind == ckIntersecting or
          surfacesCross(entries[c.aIndex].mesh, entries[c.bIndex].mesh):
        result.residual.add (c.a, c.b)
  for i, d in result.deltas:
    if d.lenSq > 0.0:
      result.moves.add MoveRecord(
        part: entries[i].name, entryIndex: i, delta: d)

# ---------------------------------------------------------------------------
# Fuse
# ---------------------------------------------------------------------------

proc tryFuseComponent(meshes: seq[PolyMesh]): PolyMesh =
  ## Batch union with a sequential fallback; raises DrawingbadgerError
  ## or returns a non-single-solid result for the caller to reject.
  if meshes.len == 1:
    return meshes[0]
  try:
    return booleanBatch(meshes[0], meshes[1 .. ^1], boUnion, none(string), 0'u32)
  except DrawingbadgerError:
    var acc = meshes[0]
    for m in meshes[1 .. ^1]:
      acc = booleanOp(acc, m, boUnion, none(string), 0'u32)
    return acc

## Fuse connected components of touching/interpenetrating parts.
## `keyOf` supplies the compatibility key per part name; only equal keys
## fuse (pass a constant proc to fuse keylessly). Input meshes are not
## mutated. On success the merged mesh replaces the first (sorted)
## member's entry; failed components stay as they were and are listed
## in `report.failures`.
proc fuseParts*(parts: OrderedTable[string, PolyMesh], opts: FuseOptions,
    keyOf: proc(name: string): string {.closure.}):
    (OrderedTable[string, PolyMesh], FuseReport) =
  result[0] = parts
  var names: seq[string] = @[]
  for name in parts.keys:
    names.add name
  names.sort()
  var indexOf = initTable[string, int]()
  var entries: seq[AssemblyEntry] = @[]
  for i, name in names:
    indexOf[name] = i
    entries.add assemblyEntry(name, parts[name], i)
  var gopts = defaultContactOptions()
  gopts.grazingRatio = opts.grazingRatio
  gopts.contactTolerance = opts.contactTolerance
  gopts.maxPairs = opts.maxPairs
  gopts.ignorePairs = opts.ignorePairs
  gopts.ignoreNames = opts.ignoreNames
  gopts.computeContactArea = true
  let graph = buildContactGraph(entries, gopts)
  result[1].incomplete = graph.incomplete
  var parent: seq[uint32] = @[]
  for i in 0 ..< names.len:
    parent.add uint32(i)
  for c in graph.contacts:
    if pairIgnored(opts, c.a, c.b):
      continue
    if keyOf(c.a) != keyOf(c.b):
      continue
    var eligible = false
    if c.kind == ckIntersecting:
      eligible = true
    elif c.kind == ckFlushContact:
      let bba = parts[c.a].aabb()
      let bbb = parts[c.b].aabb()
      var unionBb = bba
      if bbb.isValid:
        unionBb.includePoint(bbb.min)
        unionBb.includePoint(bbb.max)
      let scale = if unionBb.isValid: unionBb.size.len else: 0.0
      let areaTol = max(opts.minContactArea, 1e-7 * scale * scale)
      eligible = c.contactArea > areaTol
    if eligible:
      dsuUnion(parent, uint32(indexOf[c.a]), uint32(indexOf[c.b]))
  var groups: Table[uint32, seq[string]] = initTable[uint32, seq[string]]()
  for i, name in names:
    let root = dsuFind(parent, uint32(i))
    groups.mgetOrPut(root, @[]).add name
  var components: seq[seq[string]] = @[]
  for members in groups.values:
    if members.len > 1:
      var sortedMembers = members
      sortedMembers.sort()
      components.add sortedMembers
  components.sort(proc(x, y: seq[string]): int = cmp(x[0], y[0]))
  for members in components:
    var meshes: seq[PolyMesh] = @[]
    for m in members:
      meshes.add parts[m]
    try:
      let fused = tryFuseComponent(meshes)
      let inv = compute(fused)
      if fused.faces.len == 0 or inv.components != 1:
        result[1].failures.add FuseFailure(
          members: members,
          message: "union did not produce a single solid")
        continue
      for m in members[1 .. ^1]:
        result[0].del(m)
      result[0][members[0]] = fused
      result[1].components.add FusedComponent(
        name: members[0], members: members)
    except DrawingbadgerError as e:
      result[1].failures.add FuseFailure(members: members, message: e.msg)

## Canonical fuse compatibility key from a part's attribute table and
## group path: group first, then sorted `key=value;` pairs excluding the
## display `name`. Parts fuse only with equal keys.
func fuseCompatKey*(attrs: Table[string, string], group: string): string =
  if group.len > 0:
    result.add "group=" & group & ";"
  var keys: seq[string] = @[]
  for k in attrs.keys:
    if k != "name":
      keys.add k
  keys.sort()
  for k in keys:
    result.add k & "=" & attrs[k] & ";"

# ---------------------------------------------------------------------------
# Reports (text + JSON)
# ---------------------------------------------------------------------------

func fmtVec(v: Vec3): string =
  "[" & formatFloat(v.x, ffDecimal, 3) & "," &
    formatFloat(v.y, ffDecimal, 3) & "," &
    formatFloat(v.z, ffDecimal, 3) & "]"

proc summary*(r: SolveReport): string =
  result = "solve: converged=" & (if r.converged: "true" else: "false") &
    " iterations=" & $r.iterations & " moves=" & $r.moves.len &
    " residual=" & $r.residual.len
  for mv in r.moves:
    result.add "\n move " & mv.part & " delta=" & fmtVec(mv.delta)
  for (a, b) in r.residual:
    result.add "\n residual " & a & "<->" & b
  if r.incomplete:
    result.add "\n contact check incomplete (pair budget reached)"

proc summary*(r: FuseReport): string =
  result = "fuse: components=" & $r.components.len &
    " failures=" & $r.failures.len
  for c in r.components:
    result.add "\n fused " & c.members.join(",") & " -> " & c.name
  for f in r.failures:
    result.add "\n fuse-failed " & f.members.join(",") & ": " & f.message
  if r.incomplete:
    result.add "\n contact check incomplete (pair budget reached)"

proc solveReportJson*(r: SolveReport): JsonNode =
  var moves = newJArray()
  for mv in r.moves:
    moves.add %*{
      "part": mv.part,
      "delta": [mv.delta.x, mv.delta.y, mv.delta.z],
    }
  var residual = newJArray()
  for (a, b) in r.residual:
    residual.add %*{"a": a, "b": b}
  %*{
    "converged": r.converged,
    "iterations": r.iterations,
    "incomplete": r.incomplete,
    "moves": moves,
    "residual": residual,
  }

proc fuseReportJson*(r: FuseReport): JsonNode =
  var comps = newJArray()
  for c in r.components:
    comps.add %*{"name": c.name, "members": c.members}
  var fails = newJArray()
  for f in r.failures:
    fails.add %*{"members": f.members, "message": f.message}
  %*{
    "components": comps,
    "failures": fails,
    "incomplete": r.incomplete,
  }
