## Persistent semantic & geometric selectors for faces and edges.
##
## Port of `drawingbadger-core/src/selector.rs`.
##
## Material assignment lives here rather than on `PolyMesh` because Nim does
## not allow the cyclic import that Rust's single crate permits.

import std/[algorithm, math, options, strutils, tables]
import ./[errors, mesh, vecmath]

type
  FaceSelectorKind* = enum
    fskAll, fskTop, fskBottom, fskFront, fskBack, fskLeft, fskRight, fskSides,
    fskNormal, fskTag, fskOp, fskMaxZ, fskMinZ, fskMaxX, fskMinX, fskMaxY, fskMinY,
    fskCoordGt, fskCoordLt, fskAnd, fskOr, fskNot

  FaceSelector* = object
    case kind*: FaceSelectorKind
    of fskNormal:
      normalDir*: Vec3
      normalTolDeg*: float
    of fskTag:
      tagName*: string
    of fskOp:
      opId*: uint32
    of fskCoordGt:
      gtAxis*: char
      gtVal*: float
    of fskCoordLt:
      ltAxis*: char
      ltVal*: float
    of fskAnd, fskOr:
      lhs*: ref FaceSelector
      rhs*: ref FaceSelector
    of fskNot:
      operand*: ref FaceSelector
    else:
      discard

  EdgeSelectorKind* = enum
    eskAll, eskVertical, eskHorizontal, eskTopRim, eskBottomRim, eskOuterRim,
    eskSharp, eskBoundary, eskOnFaces, eskBetween, eskAnd, eskOr, eskNot

  EdgeSelector* = object
    case kind*: EdgeSelectorKind
    of eskSharp:
      minDeg*: float
    of eskOnFaces:
      onFaces*: FaceSelector
    of eskBetween:
      betweenA*: FaceSelector
      betweenB*: FaceSelector
    of eskAnd, eskOr:
      elhs*: ref EdgeSelector
      erhs*: ref EdgeSelector
    of eskNot:
      eoperand*: ref EdgeSelector
    else:
      discard

# ---------------------------------------------------------------------------
# FaceSelector
# ---------------------------------------------------------------------------

func faceAll*(): FaceSelector = FaceSelector(kind: fskAll)

func boxed(s: FaceSelector): ref FaceSelector =
  result = new(FaceSelector)
  result[] = s

func faceTag*(t: string): FaceSelector = FaceSelector(kind: fskTag, tagName: t)

func faceAnd*(a, b: FaceSelector): FaceSelector =
  FaceSelector(kind: fskAnd, lhs: boxed(a), rhs: boxed(b))

func faceOr*(a, b: FaceSelector): FaceSelector =
  FaceSelector(kind: fskOr, lhs: boxed(a), rhs: boxed(b))

func faceNot*(a: FaceSelector): FaceSelector =
  FaceSelector(kind: fskNot, operand: boxed(a))

func parseCoord(s: string, start: int): float =
  try:
    parseFloat(s[start..^1].strip())
  except ValueError as e:
    raise newException(DrawingbadgerError, e.msg)

## Parse a simple textual face selector. Bare identifiers fall back to tags.
func parseFaceSelector*(input: string): FaceSelector =
  let s = input.strip()
  case s.toLowerAscii()
  of "all", "*": faceAll()
  of "top", "+z": FaceSelector(kind: fskTop)
  of "bottom", "bot", "-z": FaceSelector(kind: fskBottom)
  of "front", "-y": FaceSelector(kind: fskFront)
  of "back", "+y": FaceSelector(kind: fskBack)
  of "left", "-x": FaceSelector(kind: fskLeft)
  of "right", "+x": FaceSelector(kind: fskRight)
  of "sides", "side": FaceSelector(kind: fskSides)
  of "max_z": FaceSelector(kind: fskMaxZ)
  of "min_z": FaceSelector(kind: fskMinZ)
  of "max_x": FaceSelector(kind: fskMaxX)
  of "min_x": FaceSelector(kind: fskMinX)
  of "max_y": FaceSelector(kind: fskMaxY)
  of "min_y": FaceSelector(kind: fskMinY)
  else:
    if s.startsWith("tag:"):
      faceTag(s[4..^1])
    elif s.startsWith("z>"):
      FaceSelector(kind: fskCoordGt, gtAxis: 'z', gtVal: parseCoord(s, 2))
    elif s.startsWith("z<"):
      FaceSelector(kind: fskCoordLt, ltAxis: 'z', ltVal: parseCoord(s, 2))
    elif s.startsWith("x>"):
      FaceSelector(kind: fskCoordGt, gtAxis: 'x', gtVal: parseCoord(s, 2))
    elif s.startsWith("x<"):
      FaceSelector(kind: fskCoordLt, ltAxis: 'x', ltVal: parseCoord(s, 2))
    elif s.startsWith("y>"):
      FaceSelector(kind: fskCoordGt, gtAxis: 'y', gtVal: parseCoord(s, 2))
    elif s.startsWith("y<"):
      FaceSelector(kind: fskCoordLt, ltAxis: 'y', ltVal: parseCoord(s, 2))
    else:
      # Fallback: treat a bare identifier as a semantic tag.
      faceTag(s)

func matches(sel: FaceSelector, mesh: PolyMesh, fi: int, bmin, bmax: Vec3, eps: float): bool =
  case sel.kind
  of fskAll: true
  of fskTop: mesh.faceNormal(fi).z > 0.7
  of fskBottom: mesh.faceNormal(fi).z < -0.7
  of fskFront: mesh.faceNormal(fi).y < -0.7
  of fskBack: mesh.faceNormal(fi).y > 0.7
  of fskLeft: mesh.faceNormal(fi).x < -0.7
  of fskRight: mesh.faceNormal(fi).x > 0.7
  of fskSides: abs(mesh.faceNormal(fi).z) < 0.3
  of fskNormal:
    let n = mesh.faceNormal(fi)
    let d = sel.normalDir.normalized()
    n.dot(d) >= cos(toRadians(sel.normalTolDeg))
  of fskTag:
    mesh.faces[fi].hasTag(sel.tagName)
  of fskOp:
    mesh.faces[fi].opId == sel.opId
  of fskMaxZ: abs(mesh.faceCentroid(fi).z - bmax.z) < eps + 1e-3
  of fskMinZ: abs(mesh.faceCentroid(fi).z - bmin.z) < eps + 1e-3
  of fskMaxX: abs(mesh.faceCentroid(fi).x - bmax.x) < eps + 1e-3
  of fskMinX: abs(mesh.faceCentroid(fi).x - bmin.x) < eps + 1e-3
  of fskMaxY: abs(mesh.faceCentroid(fi).y - bmax.y) < eps + 1e-3
  of fskMinY: abs(mesh.faceCentroid(fi).y - bmin.y) < eps + 1e-3
  of fskCoordGt:
    let c = mesh.faceCentroid(fi)
    case sel.gtAxis
    of 'x': c.x > sel.gtVal
    of 'y': c.y > sel.gtVal
    else: c.z > sel.gtVal
  of fskCoordLt:
    let c = mesh.faceCentroid(fi)
    case sel.ltAxis
    of 'x': c.x < sel.ltVal
    of 'y': c.y < sel.ltVal
    else: c.z < sel.ltVal
  of fskAnd:
    sel.lhs[].matches(mesh, fi, bmin, bmax, eps) and
      sel.rhs[].matches(mesh, fi, bmin, bmax, eps)
  of fskOr:
    sel.lhs[].matches(mesh, fi, bmin, bmax, eps) or
      sel.rhs[].matches(mesh, fi, bmin, bmax, eps)
  of fskNot:
    not sel.operand[].matches(mesh, fi, bmin, bmax, eps)

func select*(sel: FaceSelector, mesh: PolyMesh): seq[int] =
  let bb = mesh.aabb()
  let eps = 1e-4
  for fi in 0..<mesh.faces.len:
    if sel.matches(mesh, fi, bb.min, bb.max, eps):
      result.add fi

# ---------------------------------------------------------------------------
# EdgeSelector
# ---------------------------------------------------------------------------

func edgeAll*(): EdgeSelector = EdgeSelector(kind: eskAll)

## Parse a simple textual edge selector.
func parseEdgeSelector*(input: string): EdgeSelector =
  let s = input.strip()
  case s.toLowerAscii()
  of "all", "*": edgeAll()
  of "vertical", "vert": EdgeSelector(kind: eskVertical)
  of "horizontal", "horiz": EdgeSelector(kind: eskHorizontal)
  of "top_rim", "top", "top_edges": EdgeSelector(kind: eskTopRim)
  of "bottom_rim", "bottom", "bot_rim": EdgeSelector(kind: eskBottomRim)
  of "outer_rim", "rim", "rims", "top_and_bottom": EdgeSelector(kind: eskOuterRim)
  of "sharp": EdgeSelector(kind: eskSharp, minDeg: 35.0)
  of "boundary": EdgeSelector(kind: eskBoundary)
  else:
    if s.startsWith("sharp:") or s.startsWith("dihedral>"):
      let start = if s.startsWith("sharp:"): 6 else: 9
      let rest = s[start..^1]
      try:
        EdgeSelector(kind: eskSharp, minDeg: parseFloat(rest))
      except ValueError as e:
        raise newException(DrawingbadgerError, e.msg)
    else:
      raise newException(
        DrawingbadgerError,
        "unknown edge selector '" & s &
          "' (valid: all, vertical, horizontal, top_rim, bottom_rim, outer_rim, sharp, sharp:<deg>, boundary)",
      )

func matches(
    sel: EdgeSelector,
    mesh: PolyMesh,
    u, v: int,
    faces: seq[int],
    bmin, bmax: Vec3,
    eps: float,
): bool =
  let pu = mesh.verts[u]
  let pv = mesh.verts[v]
  let d = pv - pu
  let length = d.len()
  if length < 1e-12:
    return false
  case sel.kind
  of eskAll: true
  of eskVertical:
    if abs(d.z) <= 0.7 * length:
      false
    elif faces.len == 2:
      radToDeg(mesh.dihedralAngle(faces[0], faces[1])) >= 20.0
    else:
      true
  of eskHorizontal: abs(d.z) < 0.2 * length
  of eskTopRim:
    abs(pu.z - bmax.z) < eps and abs(pv.z - bmax.z) < eps and
      (faces.len != 2 or radToDeg(mesh.dihedralAngle(faces[0], faces[1])) >= 2.0)
  of eskBottomRim:
    abs(pu.z - bmin.z) < eps and abs(pv.z - bmin.z) < eps and
      (faces.len != 2 or radToDeg(mesh.dihedralAngle(faces[0], faces[1])) >= 2.0)
  of eskOuterRim:
    ((abs(pu.z - bmax.z) < eps and abs(pv.z - bmax.z) < eps) or
      (abs(pu.z - bmin.z) < eps and abs(pv.z - bmin.z) < eps)) and
      (faces.len != 2 or radToDeg(mesh.dihedralAngle(faces[0], faces[1])) >= 2.0)
  of eskSharp:
    if faces.len == 2:
      radToDeg(mesh.dihedralAngle(faces[0], faces[1])) >= sel.minDeg
    else:
      false
  of eskBoundary: faces.len == 1
  of eskOnFaces:
    for fi in faces:
      if sel.onFaces.matches(mesh, fi, bmin, bmax, 1e-4):
        return true
    false
  of eskBetween:
    var hasA = false
    var hasB = false
    for fi in faces:
      if sel.betweenA.matches(mesh, fi, bmin, bmax, 1e-4):
        hasA = true
      if sel.betweenB.matches(mesh, fi, bmin, bmax, 1e-4):
        hasB = true
    hasA and hasB
  of eskAnd:
    sel.elhs[].matches(mesh, u, v, faces, bmin, bmax, eps) and
      sel.erhs[].matches(mesh, u, v, faces, bmin, bmax, eps)
  of eskOr:
    sel.elhs[].matches(mesh, u, v, faces, bmin, bmax, eps) or
      sel.erhs[].matches(mesh, u, v, faces, bmin, bmax, eps)
  of eskNot:
    not sel.eoperand[].matches(mesh, u, v, faces, bmin, bmax, eps)

func select*(sel: EdgeSelector, mesh: PolyMesh): seq[(int, int)] =
  let adj = mesh.buildAdjacency()
  let bb = mesh.aabb()
  let eps = 1e-3
  for uv, faces in adj.edgeFaces:
    let (u, v) = uv
    if sel.matches(mesh, u, v, faces, bb.min, bb.max, eps):
      result.add uv
  result.sort()

# ---------------------------------------------------------------------------
# Material assignment (Rust keeps these on PolyMesh)
# ---------------------------------------------------------------------------

## Assign a PBR material to faces matching `sel`.
proc assignMaterialSelector*(m: var PolyMesh, mat: Material, sel: FaceSelector) =
  let isAll = sel.kind == fskAll
  if not isAll and m.materials.len == 0:
    m.materials.add(defaultMaterial())
  let selected = sel.select(m)
  let id = m.addMaterial(mat)
  for fi in selected:
    m.faces[fi].matId = id

## Assign a PBR material to all faces, or only faces matching `tagFilter`.
proc assignMaterial*(m: var PolyMesh, mat: Material, tagFilter: Option[string] = none(string)) =
  if tagFilter.isSome:
    try:
      let sel = parseFaceSelector(tagFilter.get)
      m.assignMaterialSelector(mat, sel)
      return
    except DrawingbadgerError:
      discard
  if tagFilter.isSome and m.materials.len == 0:
    m.materials.add(defaultMaterial())
  let id = m.addMaterial(mat)
  for f in mitems(m.faces):
    if tagFilter.isNone or f.hasTag(tagFilter.get):
      f.matId = id
