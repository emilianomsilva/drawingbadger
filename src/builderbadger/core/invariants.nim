## Automatic post-operation topological & geometric invariant checker.
##
## Port of `drawingbadger-core/src/invariants.rs`.

import std/[algorithm, math, options, strutils, tables]
import ./[errors, mesh, spatial, vecmath]

## Smallest `volume / surface_area^1.5` a solid may have.
const MinCompactness* = 1e-9

func dsuFind*(parent: var seq[uint32], x0: uint32): uint32 =
  var x = x0
  while parent[int(x)] != x:
    let gp = parent[int(parent[int(x)])]
    parent[int(x)] = gp
    x = gp
  x

func dsuUnion*(parent: var seq[uint32], a, b: uint32) =
  let ra = dsuFind(parent, a)
  let rb = dsuFind(parent, b)
  if ra != rb:
    parent[int(rb)] = ra

## Strict `true` iff half-edge `a` sorts before `b` by (v, face, dir) — the
## per-bucket key used when grouping half-edges by their min endpoint.
func halfEdgeBefore(a, b: (uint32, uint32, uint32, int8)): bool =
  if a[1] != b[1]:
    a[1] < b[1]
  elif a[2] != b[2]:
    a[2] < b[2]
  else:
    a[3] < b[3]

func isSignPositive(x: float): bool =
  (cast[uint64](x) and (1'u64 shl 63)) == 0

## Rust's `DisplayVolume`: `{:.2e}` below 1e-3, `{:.5}` below 1e-2, else `{:.3}`.
func displayVolume*(value: float, plus: bool = false): string =
  var s = ""
  if plus and value.isSignPositive:
    s.add "+"
  if value != 0.0 and abs(value) < 0.001:
    s.add formatFloat(value, ffScientific, 2)
  elif value != 0.0 and abs(value) < 0.01:
    s.add formatFloat(value, ffDecimal, 5)
  else:
    s.add formatFloat(value, ffDecimal, 3)
  s

type
  MeshInvariants* = object
    verts*: int
    edges*: int
    faces*: int
    tris*: int
    euler*: int64
    genus*: int64
    watertight*: bool
    consistentWinding*: bool
    nonManifoldEdges*: int
    nonManifoldVerts*: int
    boundaryEdges*: int
    degenerateFaces*: int
    nanVerts*: int
    components*: int
    signedVolume*: float
    volume*: float
    surfaceArea*: float
    bboxMin*: array[3, float]
    bboxMax*: array[3, float]
    size*: array[3, float]
    tags*: OrderedTable[string, int]

# ---------------------------------------------------------------------------
# Core invariant pass
# ---------------------------------------------------------------------------

proc computeImpl(mesh: PolyMesh, certified: bool): Option[MeshInvariants] =
  let verts = mesh.verts.len
  let faces = mesh.faces.len
  var nanVerts = 0
  var bb = emptyAabb()
  for v in mesh.verts:
    if not v.isFinite:
      inc nanVerts
    bb.includePoint(v)

  let volOrigin =
    if bb.isValid and bb.center().isFinite: bb.center()
    else: Vec3Zero

  # Single-pass half-edge collection, face area/tri count, and signed volume.
  var halfEdges: seq[(uint32, uint32, uint32, int8)] =
    newSeqOfCap[(uint32, uint32, uint32, int8)](if certified: 0 else: faces * 4)
  var cornerCount = newSeq[uint32](if certified: 0 else: verts)
  var halfEdgeTotal = 0
  var degenerateFaces = 0
  var topoInvalidFaces = 0
  var consistentWinding = true
  var tris = 0
  var vol6 = 0.0
  var surfaceArea = 0.0

  for fi, f in mesh.faces:
    let fv = f.verts
    let n = fv.len
    var outOfRange = false
    for vi in fv:
      if vi >= verts:
        outOfRange = true
        break
    if outOfRange:
      inc degenerateFaces
      inc topoInvalidFaces
      consistentWinding = false
      continue

    if n >= 3:
      tris += n - 2
      let v0 = mesh.verts[fv[0]]
      var areaVec = Vec3Zero
      if n == 3:
        let v1 = mesh.verts[fv[1]]
        let v2 = mesh.verts[fv[2]]
        areaVec = (v1 - v0).cross(v2 - v0)
        let a = v0 - volOrigin
        let b = v1 - volOrigin
        let c = v2 - volOrigin
        vol6 += a.dot(b.cross(c))
      else:
        for k in 1..<n - 1:
          let e1 = mesh.verts[fv[k]] - v0
          let e2 = mesh.verts[fv[k + 1]] - v0
          areaVec = areaVec + e1.cross(e2)
        for tri in mesh.triangulateFace(fi):
          let a = mesh.verts[tri[0]] - volOrigin
          let b = mesh.verts[tri[1]] - volOrigin
          let c = mesh.verts[tri[2]] - volOrigin
          vol6 += a.dot(b.cross(c))
      let fArea = 0.5 * areaVec.len()
      surfaceArea += fArea
      if fArea < 1e-12:
        inc degenerateFaces
    else:
      inc degenerateFaces
      inc topoInvalidFaces

    let fi32 = uint32(fi)
    var faceEdges = 0
    for i in 0..<n:
      let u = fv[i]
      let v = fv[(i + 1) mod n]
      if u == v:
        continue
      inc faceEdges
      if certified:
        continue
      if u < v:
        halfEdges.add((uint32(u), uint32(v), fi32, 1'i8))
      else:
        halfEdges.add((uint32(v), uint32(u), fi32, -1'i8))
    halfEdgeTotal += faceEdges
    if certified:
      if n < 3 or faceEdges < 3:
        inc topoInvalidFaces
      continue
    if n >= 3:
      if faceEdges < 3:
        inc topoInvalidFaces
      elif faceEdges == n:
        for vi in fv:
          inc cornerCount[vi]
      else:
        for i in 0..<n:
          if fv[i] != fv[(i + 1) mod n]:
            inc cornerCount[fv[i]]

  var edges = 0
  var boundaryEdges = 0
  var nonManifoldEdges = 0
  var nonManifoldVerts = 0
  var components = 0

  if certified:
    # Edge-manifold and closed: each undirected edge is exactly two half-edges.
    # Pinch-free: vertex connectivity gives the same components.
    if topoInvalidFaces > 0 or nanVerts > 0 or halfEdgeTotal mod 2 != 0:
      return none(MeshInvariants)
    var parent = newSeq[uint32](verts)
    for i in 0..<verts:
      parent[i] = uint32(i)
    for f in mesh.faces:
      let r = uint32(f.verts[0])
      for j in 1..<f.verts.len:
        dsuUnion(parent, r, uint32(f.verts[j]))
    var seen = newSeq[bool](verts)
    var nComp = 0
    for f in mesh.faces:
      let r = int(dsuFind(parent, uint32(f.verts[0])))
      if not seen[r]:
        seen[r] = true
        inc nComp
    edges = halfEdgeTotal div 2
    components = nComp
  else:
    # Group half-edges by (u, v): counting sort on `u`, then tiny per-bucket
    # sorts on `v`, instead of one O(E log E) sort over the whole mesh.
    var grouped: seq[(uint32, uint32, uint32, int8)]
    block:
      var start = newSeq[uint32](verts + 1)
      for he in halfEdges:
        inc start[int(he[0]) + 1]
      for k in 0..<verts:
        start[k + 1] += start[k]
      var fill = start
      grouped = newSeq[(uint32, uint32, uint32, int8)](halfEdges.len)
      for he in halfEdges:
        let slot = int(fill[int(he[0])])
        grouped[slot] = he
        inc fill[int(he[0])]
      for k in 0..<verts:
        let lo = int(start[k])
        let hi = int(start[k + 1])
        let bucketLen = hi - lo
        if bucketLen > 1 and bucketLen <= 24:
          # Tiny buckets dominate (avg ~4): inline insertion sort on the same
          # (v, face, dir) key avoids a stdlib sort call + comparator closure
          # per vertex. Produces the identical ordering for these buckets.
          for i in lo + 1..<hi:
            let key = grouped[i]
            var j = i - 1
            while j >= lo and halfEdgeBefore(key, grouped[j]):
              grouped[j + 1] = grouped[j]
              dec j
            grouped[j + 1] = key
        elif bucketLen > 1:
          sort(grouped.toOpenArray(lo, hi - 1), proc(a, b: (uint32, uint32, uint32, int8)): int =
            result = cmp(a[1], b[1])
            if result == 0:
              result = cmp(a[2], b[2])
              if result == 0:
                result = cmp(a[3], b[3])
          )

    var parent = newSeq[uint32](faces)
    for i in 0..<faces:
      parent[i] = uint32(i)

    var i = 0
    let m = grouped.len
    while i < m:
      let u = grouped[i][0]
      let v = grouped[i][1]
      let f0 = grouped[i][2]
      var j = i + 1
      var dirSum = int(grouped[i][3])
      var intraFaceSelfPair = false
      while j < m and grouped[j][0] == u and grouped[j][1] == v:
        dirSum += int(grouped[j][3])
        if grouped[j][2] == f0:
          intraFaceSelfPair = true
        dsuUnion(parent, f0, grouped[j][2])
        inc j
      inc edges
      let run = j - i
      if intraFaceSelfPair:
        inc nonManifoldEdges
        consistentWinding = false
      elif run == 1:
        inc boundaryEdges
      elif run == 2:
        if dirSum != 0:
          consistentWinding = false
      else:
        inc nonManifoldEdges
        consistentWinding = false
      i = j

    # O(V + F) flat-array vertex-star (link) manifoldness check: every vertex
    # used by >= 2 faces must have all incident corners in one edge-connected fan.
    var offsets = newSeqOfCap[uint32](verts + 1)
    var acc = 0'u32
    offsets.add 0
    for c in cornerCount:
      acc += c
      offsets.add acc
    var corners = newSeq[(uint32, uint32)](int(acc))
    var cursor = offsets[0..<verts]
    var dedupBuf: seq[int]
    for f in mesh.faces:
      let fv = f.verts
      let n = fv.len
      var outOfRange = false
      for vi in fv:
        if vi >= verts:
          outOfRange = true
          break
      if n < 3 or outOfRange:
        continue
      var hasConsecDup = false
      for k in 0..<n:
        if fv[k] == fv[(k + 1) mod n]:
          hasConsecDup = true
          break
      if not hasConsecDup:
        for k in 0..<n:
          let prev = uint32(fv[if k == 0: n - 1 else: k - 1])
          let v = fv[k]
          let next = uint32(fv[if k + 1 == n: 0 else: k + 1])
          let pos = int(cursor[v])
          inc cursor[v]
          corners[pos] = (prev, next)
      else:
        dedupBuf.setLen(0)
        for k in 0..<n:
          if fv[k] != fv[(k + 1) mod n]:
            dedupBuf.add fv[k]
        let dn = dedupBuf.len
        if dn >= 3:
          for k in 0..<dn:
            let prev = uint32(dedupBuf[if k == 0: dn - 1 else: k - 1])
            let v = dedupBuf[k]
            let next = uint32(dedupBuf[if k + 1 == dn: 0 else: k + 1])
            let pos = int(cursor[v])
            inc cursor[v]
            corners[pos] = (prev, next)

    var lastCorner = newSeq[uint32](verts)
    for x in mitems(lastCorner):
      x = high(uint32)
    var touchedNbrs = newSeqOfCap[uint32](32)
    var vParent = newSeqOfCap[uint32](32)
    for v in 0..<verts:
      let startI = int(offsets[v])
      let endI = int(offsets[v + 1])
      let deg = endI - startI
      if deg <= 1:
        continue
      if deg == 2:
        let (a0, b0) = corners[startI]
        let (a1, b1) = corners[startI + 1]
        if a0 != a1 and a0 != b1 and b0 != a1 and b0 != b1:
          inc nonManifoldVerts
        continue
      vParent.setLen(0)
      for ci in 0..<deg:
        vParent.add uint32(ci)
      touchedNbrs.setLen(0)
      for ci in 0..<deg:
        let (a, b) = corners[startI + ci]
        let ci32 = uint32(ci)
        for nbr in [a, b]:
          let prevC = lastCorner[int(nbr)]
          if prevC == high(uint32):
            lastCorner[int(nbr)] = ci32
            touchedNbrs.add nbr
          else:
            dsuUnion(vParent, prevC, ci32)
      for nbr in touchedNbrs:
        lastCorner[int(nbr)] = high(uint32)
      let r0 = dsuFind(vParent, 0)
      var bad = false
      for ci in 1..<deg:
        if dsuFind(vParent, uint32(ci)) != r0:
          bad = true
          break
      if bad:
        inc nonManifoldVerts

    components = 0
    for fi in 0..<faces:
      if dsuFind(parent, uint32(fi)) == uint32(fi):
        inc components

  let euler = int64(verts) - int64(edges) + int64(faces)
  let signedVolume = vol6 / 6.0
  let watertight = faces > 0 and topoInvalidFaces == 0 and boundaryEdges == 0 and
    nonManifoldEdges == 0 and nonManifoldVerts == 0 and nanVerts == 0 and
    consistentWinding
  let genus =
    if watertight:
      max((2 * int64(components) - euler) div 2, 0'i64)
    else:
      0'i64

  var bmin = [0.0, 0.0, 0.0]
  var bmax = [0.0, 0.0, 0.0]
  var sz = [0.0, 0.0, 0.0]
  if bb.isValid:
    bmin = bb.min.toArray()
    bmax = bb.max.toArray()
    sz = bb.size().toArray()

  some(MeshInvariants(
    verts: verts,
    edges: edges,
    faces: faces,
    tris: tris,
    euler: euler,
    genus: genus,
    watertight: watertight,
    consistentWinding: consistentWinding,
    nonManifoldEdges: nonManifoldEdges,
    nonManifoldVerts: nonManifoldVerts,
    boundaryEdges: boundaryEdges,
    degenerateFaces: degenerateFaces,
    nanVerts: nanVerts,
    components: components,
    signedVolume: signedVolume,
    volume: abs(signedVolume),
    surfaceArea: surfaceArea,
    bboxMin: bmin,
    bboxMax: bmax,
    size: sz,
    tags: mesh.tagHistogram(),
  ))

proc computeKnown*(mesh: PolyMesh, manifoldCertified: bool): MeshInvariants =
  if manifoldCertified:
    let inv = computeImpl(mesh, true)
    if inv.isSome:
      return inv.get
  let full = computeImpl(mesh, false)
  doAssert full.isSome, "full pass always returns"
  full.get

## Sort-based invariant computation with Union-Find component counting.
proc compute*(mesh: PolyMesh): MeshInvariants =
  computeKnown(mesh, mesh.manifoldCertified())

## `volume / surface_area^1.5`, a unitless shape factor.
func compactness*(inv: MeshInvariants): float =
  inv.signedVolume / pow(inv.surfaceArea, 1.5)

## True for a part with negligible solid volume.
func hasNegligibleVolume*(inv: MeshInvariants): bool =
  let c = inv.compactness()
  not (inv.signedVolume.isFinite and inv.surfaceArea.isFinite and
    inv.surfaceArea > 0.0 and c.isFinite and c > MinCompactness)

func isValidSolid*(inv: MeshInvariants): bool =
  inv.watertight and inv.consistentWinding and inv.nonManifoldEdges == 0 and
    inv.nonManifoldVerts == 0 and inv.nanVerts == 0 and
    not inv.hasNegligibleVolume()

func summaryLine*(inv: MeshInvariants, name: string): string =
  let wt = if inv.watertight and inv.consistentWinding: "ok" else: "BAD"
  result = "- " & name & ": V=" & $inv.verts & " F=" & $inv.faces & " WT=" & wt &
    " NM=" & $inv.nonManifoldEdges & " B=" & $inv.boundaryEdges & " g=" & $inv.genus &
    " vol=" & displayVolume(inv.volume) &
    " bbox=[" & formatFloat(inv.bboxMin[0], ffDecimal, 2) & "," &
    formatFloat(inv.bboxMin[1], ffDecimal, 2) & "," &
    formatFloat(inv.bboxMin[2], ffDecimal, 2) & "]..[" &
    formatFloat(inv.bboxMax[0], ffDecimal, 2) & "," &
    formatFloat(inv.bboxMax[1], ffDecimal, 2) & "," &
    formatFloat(inv.bboxMax[2], ffDecimal, 2) & "] size=[" &
    formatFloat(inv.size[0], ffDecimal, 2) & "," &
    formatFloat(inv.size[1], ffDecimal, 2) & "," &
    formatFloat(inv.size[2], ffDecimal, 2) & "]"
  if inv.tags.len > 0:
    var tagStr: seq[string] = @[]
    var taken = 0
    for k, v in inv.tags:
      if taken >= 8:
        break
      tagStr.add(k & "(" & $v & ")")
      inc taken
    result.add("\n  tags: " & tagStr.join(" "))

# ---------------------------------------------------------------------------
# Layer A craftsmanship lint
# ---------------------------------------------------------------------------

## Severity of a deterministic Layer A lint finding.
type
  LintSeverity* = enum
    lsWarn
    lsInfo

  ## Domain-specific threshold presets.
  LintProfile* = enum
    lpGeneral
    lpMechanical
    lpPrint

func asStr*(s: LintSeverity): string =
  case s
  of lsWarn: "WARN"
  of lsInfo: "INFO"

func parseLintProfile*(s: string): LintProfile =
  let other = s.strip().toLowerAscii()
  case other
  of "general", "default": lpGeneral
  of "mechanical", "mech": lpMechanical
  of "print", "dfm": lpPrint
  else:
    raise newException(
      DrawingbadgerError,
      "unknown lint profile '" & other & "' (valid: general, mechanical, print)"
    )

func asStr*(p: LintProfile): string =
  case p
  of lpGeneral: "general"
  of lpMechanical: "mechanical"
  of lpPrint: "print"

type
  ## Configuration for deterministic Layer A craftsmanship lint.
  LintOptions* = object
    ## Minimum `(2 * vol / area) / bbox_diag` before flagging paper-thin walls.
    wallProxyMin*: float
    ## Maximum `max_dim / min_dim` for 1D rods/needles.
    aspectMax*: float
    ## Maximum `max_dim / min_dim` for 2D flat sheets/panels/PCBs.
    sheetAspectMax*: float
    ## Maximum `degenerate_faces / faces` before flagging sliver faces.
    degenRatioMax*: float
    ## Scale-relative grazing gap ceiling.
    grazingRatio*: float
    ## Absolute NEAR_GAP window, overriding `grazingRatio * pair_diag` when set.
    contactTolerance*: Option[float]
    ## Emit DISJOINT pairs in the contact graph.
    reportDisjoint*: bool
    ## Opt-in advisory lint for raw un-beveled single 6-face boxes.
    includeRawBox*: bool
    ## Include intermediate parts consumed as operands.
    includeConsumedHelpers*: bool

  ## A single deterministic craftsmanship lint finding.
  LintFinding* = object
    severity*: LintSeverity
    code*: string
    part*: string
    message*: string

  ## Deterministic Layer A geometric critique & pairwise assembly contact report.
  LintReport* = object
    clean*: bool
    findings*: seq[LintFinding]
    contacts*: seq[PartContact]

func defaultLintOptions*(): LintOptions =
  LintOptions(
    wallProxyMin: 0.005,
    aspectMax: 45.0,
    sheetAspectMax: 200.0,
    degenRatioMax: 0.005,
    grazingRatio: 3e-4,
    contactTolerance: none(float),
    reportDisjoint: false,
    includeRawBox: false,
    includeConsumedHelpers: false,
  )

## Construct calibrated lint thresholds for a named domain profile.
func forProfile*(profile: LintProfile): LintOptions =
  case profile
  of lpGeneral:
    defaultLintOptions()
  of lpMechanical:
    LintOptions(
      wallProxyMin: 0.005,
      aspectMax: 25.0,
      sheetAspectMax: 100.0,
      degenRatioMax: 0.005,
      grazingRatio: 5e-4,
      contactTolerance: none(float),
      reportDisjoint: false,
      includeRawBox: false,
      includeConsumedHelpers: false,
    )
  of lpPrint:
    LintOptions(
      wallProxyMin: 0.01,
      aspectMax: 20.0,
      sheetAspectMax: 80.0,
      degenRatioMax: 0.005,
      grazingRatio: 5e-4,
      contactTolerance: none(float),
      reportDisjoint: false,
      includeRawBox: false,
      includeConsumedHelpers: false,
    )

## True if any finding has WARN severity (excludes advisory INFO notices).
func hasWarnings*(r: LintReport): bool =
  for f in r.findings:
    if f.severity == lsWarn:
      return true
  false

## Compact critique string: `none` (0 tokens) when clean.
func critiqueText*(r: LintReport): Option[string] =
  if r.findings.len == 0:
    return none(string)
  var lines: seq[string] = @[]
  for f in r.findings:
    lines.add("lint[" & f.severity.asStr & "|" & f.code & "]: " & f.part & ": " & f.message)
  some(lines.join("\n"))

## Full formatted report for explicit `drawingbadger lint` / MCP `inspect(lint=true)`.
func fullText*(r: LintReport): string =
  var lines: seq[string] = @[]
  if r.findings.len == 0:
    lines.add("OK lint: 0 findings")
  else:
    lines.add("LINT: " & $r.findings.len & " finding(s)")
    for f in r.findings:
      lines.add("- [" & f.severity.asStr & "|" & f.code & "] " & f.part & ": " & f.message)
  if r.contacts.len > 0:
    var summary: seq[string] = @[]
    for c in r.contacts:
      if c.minDistance > 0.0:
        summary.add(c.a & "<->" & c.b & "=" & c.kind.asStr & "(" &
          formatFloat(c.minDistance, ffDecimal, 4) & ")")
      else:
        summary.add(c.a & "<->" & c.b & "=" & c.kind.asStr)
    lines.add("contacts: " & summary.join(", "))
  lines.join("\n")

## Evaluate per-part deterministic craftsmanship checks.
proc lintPartInvariants*(
    name: string,
    inv: MeshInvariants,
    totalParts: int,
    opts: LintOptions,
    outFindings: var seq[LintFinding],
) =
  if not inv.isValidSolid:
    outFindings.add(LintFinding(
      severity: lsWarn,
      code: "INVALID_SOLID",
      part: name,
      message: "non-manifold/open solid (WT=" & $inv.watertight & " CW=" &
        $inv.consistentWinding & " NM=" & $inv.nonManifoldEdges & " NMV=" &
        $inv.nonManifoldVerts & " B=" & $inv.boundaryEdges & ")",
    ))
    return
  let isPureText = inv.faces > 0 and inv.tags.getOrDefault("text", 0) == inv.faces
  if inv.components > 1 and not isPureText:
    outFindings.add(LintFinding(
      severity: lsWarn,
      code: "FLOATING_SHELL",
      part: name,
      message: $inv.components &
        " disconnected shells in one part (overlap/union or split into named parts)",
    ))
  let degenRatio = float(inv.degenerateFaces) / float(max(inv.faces, 1))
  if degenRatio > opts.degenRatioMax:
    outFindings.add(LintFinding(
      severity: lsWarn,
      code: "DEGENERATE_FACES",
      part: name,
      message: $inv.degenerateFaces & "/" & $inv.faces & " micro-sliver faces (" &
        formatFloat(degenRatio * 100.0, ffDecimal, 2) & "% > " &
        formatFloat(opts.degenRatioMax * 100.0, ffDecimal, 2) & "%)",
    ))
  var dims = inv.size
  sort(dims, proc(a, b: float): int = totalCmp(a, b))
  let diag = sqrt(dims[0] * dims[0] + dims[1] * dims[1] + dims[2] * dims[2])
  if diag > 1e-12 and inv.surfaceArea > 1e-18:
    let wallProxy = (2.0 * inv.volume / inv.surfaceArea) / diag
    if wallProxy < opts.wallProxyMin:
      outFindings.add(LintFinding(
        severity: lsWarn,
        code: "THIN_WALL",
        part: name,
        message: "paper-thin geometry (wall_proxy=" &
          formatFloat(wallProxy, ffDecimal, 4) & " < " &
          formatFloat(opts.wallProxyMin, ffDecimal, 4) & ")",
      ))
  if dims[0] > 1e-12:
    let aspect = dims[2] / dims[0]
    let isFlatSheet = dims[1] >= 3.0 * dims[0]
    let limit = if isFlatSheet: opts.sheetAspectMax else: opts.aspectMax
    if aspect > limit:
      outFindings.add(LintFinding(
        severity: lsWarn,
        code: "EXTREME_ASPECT",
        part: name,
        message: "extreme aspect ratio (" & formatFloat(aspect, ffDecimal, 1) & ":1 > " &
          formatFloat(limit, ffDecimal, 1) & ":1)",
      ))
  if opts.includeRawBox and totalParts == 1 and inv.faces == 6 and inv.verts == 8:
    outFindings.add(LintFinding(
      severity: lsInfo,
      code: "RAW_BOX",
      part: name,
      message: "un-beveled raw 6-face CAD box (consider bevel() or feature detail)",
    ))
