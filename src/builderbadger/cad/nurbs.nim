## Pure-Rust style rational tensor-product NURBS surface evaluator & tessellator.
##
## Port of `drawingbadger-cad/src/nurbs.rs`: arbitrary clamped/unclamped B-spline and
## rational NURBS patches (`B_SPLINE_SURFACE_WITH_KNOTS` /
## `RATIONAL_B_SPLINE_SURFACE`), exact first partial derivatives via Cox-de Boor
## recursion, Coons patch construction, and deterministic quad-grid
## tessellation into a `PolyMesh`.

import std/[math, options, sequtils]
import ../core/[mesh, vecmath]
import ./errors

type
  ## Tessellation controls for `NurbsSurface.tessellate`.
  NurbsTessOptions* = object
    uSegs*: int
    vSegs*: int
    opId*: uint32

  ## Rational tensor-product NURBS surface `S(u, v)`.
  NurbsSurface* = object
    degreeU*: int
    degreeV*: int
    knotsU*: seq[float]
    knotsV*: seq[float]
    ## Control net `[uIdx][vIdx]` with shape `nu x nv`.
    ctrlPts*: seq[seq[Vec3]]
    ## Rational weights `[uIdx][vIdx]` with shape `nu x nv` (all > 0).
    weights*: seq[seq[float]]

## Default tessellation controls (`u_segs = v_segs = 24`, `op_id = 1`).
func defaultNurbsTessOptions*(): NurbsTessOptions =
  NurbsTessOptions(uSegs: 24, vSegs: 24, opId: 1'u32)

func expandStepKnots(mults: seq[int], unique: seq[float]): seq[float] =
  if mults.len != unique.len or mults.len == 0:
    raise newException(
      NurbsError,
      "STEP knot multiplicities and knot values must be non-empty with equal length",
    )
  var total = 0
  for m in mults:
    total += m
  result = newSeqOfCap[float](total)
  for i in 0 ..< mults.len:
    for _ in 0 ..< mults[i]:
      result.add(unique[i])

## Construct and validate a rational tensor-product NURBS surface.
proc newNurbsSurface*(
    degreeU, degreeV: int,
    knotsU, knotsV: seq[float],
    ctrlPts: seq[seq[Vec3]],
    weights: Option[seq[seq[float]]] = none(seq[seq[float]]),
): NurbsSurface =
  let nu = ctrlPts.len
  if nu < 2:
    raise newException(NurbsError, "NURBS surface requires at least 2 control rows in U")
  let nv = ctrlPts[0].len
  if nv < 2 or ctrlPts.anyIt(it.len != nv):
    raise newException(
      NurbsError,
      "NURBS control net must be rectangular with at least 2 columns in V",
    )
  if degreeU < 1 or degreeU >= nu or degreeV < 1 or degreeV >= nv:
    raise newException(
      NurbsError,
      "invalid NURBS degrees (" & $degreeU & ", " & $degreeV & ") for control net " &
        $nu & "×" & $nv,
    )
  if knotsU.len != nu + degreeU + 1:
    raise newException(
      NurbsError,
      "knots_u length " & $knotsU.len & " != nu (" & $nu & ") + degree_u (" &
        $degreeU & ") + 1",
    )
  if knotsV.len != nv + degreeV + 1:
    raise newException(
      NurbsError,
      "knots_v length " & $knotsV.len & " != nv (" & $nv & ") + degree_v (" &
        $degreeV & ") + 1",
    )
  var knotsBad = false
  for i in 0 ..< max(knotsU.len - 1, 0):
    if not isFinite(knotsU[i]) or not isFinite(knotsU[i + 1]) or knotsU[i + 1] < knotsU[i]:
      knotsBad = true
      break
  if not knotsBad:
    for i in 0 ..< max(knotsV.len - 1, 0):
      if not isFinite(knotsV[i]) or not isFinite(knotsV[i + 1]) or knotsV[i + 1] < knotsV[i]:
        knotsBad = true
        break
  if knotsBad:
    raise newException(NurbsError, "NURBS knot vectors must be finite and non-decreasing")
  var w: seq[seq[float]]
  if weights.isSome:
    let provided = weights.get
    if provided.len != nu or provided.anyIt(it.len != nv):
      raise newException(NurbsError, "NURBS weight grid dimensions must match control net")
    for row in provided:
      for val in row:
        if not isFinite(val) or val <= 0.0:
          raise newException(NurbsError, "NURBS weights must be finite and strictly positive")
    w = provided
  else:
    w = newSeqWith(nu, newSeqWith(nv, 1.0))
  NurbsSurface(
    degreeU: degreeU,
    degreeV: degreeV,
    knotsU: knotsU,
    knotsV: knotsV,
    ctrlPts: ctrlPts,
    weights: w,
  )

## Construct from STEP `B_SPLINE_SURFACE_WITH_KNOTS` multiplicity + unique-knot arrays.
proc fromStepKnots*(
    degreeU, degreeV: int,
    multsU: seq[int],
    uniqueKnotsU: seq[float],
    multsV: seq[int],
    uniqueKnotsV: seq[float],
    ctrlPts: seq[seq[Vec3]],
    weights: Option[seq[seq[float]]] = none(seq[seq[float]]),
): NurbsSurface =
  let knotsU = expandStepKnots(multsU, uniqueKnotsU)
  let knotsV = expandStepKnots(multsV, uniqueKnotsV)
  newNurbsSurface(degreeU, degreeV, knotsU, knotsV, ctrlPts, weights)

func uniformClampedKnots(nCtrl, degree: int): seq[float] =
  let m = nCtrl + degree + 1
  result = newSeq[float](m)
  let internal = m - 2 * (degree + 1)
  let denom = float(max(internal + 1, 1))
  for i in 0 ..< m:
    if i <= degree:
      result[i] = 0.0
    elif i >= m - degree - 1:
      result[i] = 1.0
    else:
      result[i] = float(i - degree) / denom

## Construct a clamped uniform B-spline surface directly from a rectangular control net.
proc clampedUniform*(
    degreeU, degreeV: int,
    ctrlPts: seq[seq[Vec3]],
    weights: Option[seq[seq[float]]] = none(seq[seq[float]]),
): NurbsSurface =
  let nu = ctrlPts.len
  let nv = if ctrlPts.len > 0: ctrlPts[0].len else: 0
  if nu < 2 or nv < 2:
    raise newException(NurbsError, "control net must be at least 2×2")
  let du = clamp(degreeU, 1, nu - 1)
  let dv = clamp(degreeV, 1, nv - 1)
  let ku = uniformClampedKnots(nu, du)
  let kv = uniformClampedKnots(nv, dv)
  newNurbsSurface(du, dv, ku, kv, ctrlPts, weights)

## Bilinear NURBS patch through four corner points.
proc bilinearPatch*(p00, p10, p01, p11: Vec3): NurbsSurface =
  clampedUniform(1, 1, @[@[p00, p01], @[p10, p11]])

## Bilinearly blended Coons patch interpolating four boundary polylines
## `u0(v)`, `u1(v)` (len `nv`) and `v0(u)`, `v1(u)` (len `nu`).
proc coonsPatch*(
    u0Curve, u1Curve, v0Curve, v1Curve: seq[Vec3]
): NurbsSurface =
  let nv = u0Curve.len
  let nu = v0Curve.len
  if nv < 2 or u1Curve.len != nv or nu < 2 or v1Curve.len != nu:
    raise newException(
      NurbsError,
      "Coons patch opposing boundary curves must have matching lengths >= 2",
    )
  let p00 = u0Curve[0]
  let p01 = u0Curve[nv - 1]
  let p10 = u1Curve[0]
  let p11 = u1Curve[nv - 1]
  var net = newSeqWith(nu, newSeq[Vec3](nv))
  for i in 0 ..< nu:
    let u = float(i) / float(nu - 1)
    for j in 0 ..< nv:
      let v = float(j) / float(nv - 1)
      let lc = u0Curve[j] * (1.0 - u) + u1Curve[j] * u
      let ld = v0Curve[i] * (1.0 - v) + v1Curve[i] * v
      let b = p00 * ((1.0 - u) * (1.0 - v)) +
        p10 * (u * (1.0 - v)) +
        p01 * ((1.0 - u) * v) +
        p11 * (u * v)
      net[i][j] = lc + ld - b
  let du = min(nu - 1, 3)
  let dv = min(nv - 1, 3)
  clampedUniform(du, dv, net)

## Valid parameter domain `(u_min, u_max)` and `(v_min, v_max)`.
func domain*(self: NurbsSurface): ((float, float), (float, float)) =
  let u0 = self.knotsU[self.degreeU]
  let u1 = self.knotsU[self.ctrlPts.len]
  let v0 = self.knotsV[self.degreeV]
  let v1 = self.knotsV[self.ctrlPts[0].len]
  ((u0, u1), (v0, v1))

func findKnotSpan(nCtrl, p: int, u: float, knots: seq[float]): int =
  if u >= knots[nCtrl]:
    return nCtrl - 1
  if u <= knots[p]:
    return p
  var lo = p
  var hi = nCtrl
  var mid = (lo + hi) div 2
  while u < knots[mid] or u >= knots[mid + 1]:
    if u < knots[mid]:
      hi = mid
    else:
      lo = mid
    mid = (lo + hi) div 2
    if hi - lo <= 1:
      break
  mid

## Piegl & Tiller Algorithm A2.3 (orders 0 and 1): non-vanishing basis
## functions `N_{i-p..i,p}(u)` and their first derivatives.
func basisAndFirstDeriv(span: int, u: float, p: int, knots: seq[float]): (seq[float], seq[float]) =
  var ndu = newSeqWith(p + 1, newSeq[float](p + 1))
  var left = newSeq[float](p + 1)
  var right = newSeq[float](p + 1)
  ndu[0][0] = 1.0

  for j in 1 .. p:
    left[j] = u - knots[span + 1 - j]
    right[j] = knots[span + j] - u
    var saved = 0.0
    for r in 0 ..< j:
      ndu[j][r] = right[r + 1] + left[j - r]
      let temp =
        if abs(ndu[j][r]) > 1e-15: ndu[r][j - 1] / ndu[j][r]
        else: 0.0
      ndu[r][j] = saved + right[r + 1] * temp
      saved = left[j - r] * temp
    ndu[j][j] = saved

  var nVals = newSeq[float](p + 1)
  var dVals = newSeq[float](p + 1)
  for j in 0 .. p:
    nVals[j] = ndu[j][p]

  let pf = float(p)
  for r in 0 .. p:
    var d = 0.0
    if r >= 1:
      let denom = ndu[p][r - 1]
      if abs(denom) > 1e-15:
        d += ndu[r - 1][p - 1] / denom
    if r < p:
      let denom = ndu[p][r]
      if abs(denom) > 1e-15:
        d -= ndu[r][p - 1] / denom
    dVals[r] = pf * d
  (nVals, dVals)

## Evaluate `(S(u, v), dS/du, dS/dv)` via exact rational quotient rule.
func evalPointAndPartials*(self: NurbsSurface, u, v: float): (Vec3, Vec3, Vec3) =
  let ((u0, u1), (v0, v1)) = self.domain()
  let uc = clamp(u, u0, u1)
  let vc = clamp(v, v0, v1)

  let nu = self.ctrlPts.len
  let nv = self.ctrlPts[0].len
  let spanU = findKnotSpan(nu, self.degreeU, uc, self.knotsU)
  let spanV = findKnotSpan(nv, self.degreeV, vc, self.knotsV)

  let (bu, dbu) = basisAndFirstDeriv(spanU, uc, self.degreeU, self.knotsU)
  let (bv, dbv) = basisAndFirstDeriv(spanV, vc, self.degreeV, self.knotsV)

  var a = Vec3Zero
  var au = Vec3Zero
  var av = Vec3Zero
  var w = 0.0
  var wu = 0.0
  var wv = 0.0

  for iu in 0 .. self.degreeU:
    let ci = spanU - self.degreeU + iu
    for iv in 0 .. self.degreeV:
      let cj = spanV - self.degreeV + iv
      let wt = self.weights[ci][cj]
      let p = self.ctrlPts[ci][cj]
      let bUv = bu[iu] * bv[iv] * wt
      let duV = dbu[iu] * bv[iv] * wt
      let uDv = bu[iu] * dbv[iv] * wt
      a = a + p * bUv
      au = au + p * duV
      av = av + p * uDv
      w += bUv
      wu += duV
      wv += uDv

  let invW = if abs(w) > 1e-15: 1.0 / w else: 1.0
  let s = a * invW
  let su = (au - s * wu) * invW
  let sv = (av - s * wv) * invW
  (s, su, sv)

## Evaluate surface position `S(u, v)`.
func evalPoint*(self: NurbsSurface, u, v: float): Vec3 =
  self.evalPointAndPartials(u, v)[0]

## Evaluate `(position, unit_normal)` at `(u, v)`.
func evalPointAndNormal*(self: NurbsSurface, u, v: float): (Vec3, Vec3) =
  let (p, su, sv) = self.evalPointAndPartials(u, v)
  let n = su.cross(sv)
  let unitN = if n.lenSq() > 1e-24: n.normalized() else: Vec3Z
  (p, unitN)

## Tessellate the NURBS patch into an open manifold quad sheet `PolyMesh`.
proc tessellate*(self: NurbsSurface, opts: NurbsTessOptions): PolyMesh =
  let uSegs = clamp(opts.uSegs, 2, 256)
  let vSegs = clamp(opts.vSegs, 2, 256)
  let ((u0, u1), (v0, v1)) = self.domain()

  result = newPolyMesh()
  var grid = newSeqWith(uSegs + 1, newSeq[int](vSegs + 1))
  for i in 0 .. uSegs:
    let u = u0 + (u1 - u0) * (float(i) / float(uSegs))
    for j in 0 .. vSegs:
      let v = v0 + (v1 - v0) * (float(j) / float(vSegs))
      let p = self.evalPoint(u, v)
      if not p.isFinite:
        raise newException(
          NurbsError,
          "non-finite point encountered during NURBS tessellation",
        )
      grid[i][j] = result.addVert(p)
  for i in 0 ..< uSegs:
    for j in 0 ..< vSegs:
      discard result.addFace(
        @[grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1]],
        opts.opId,
        some("nurbs"),
      )
