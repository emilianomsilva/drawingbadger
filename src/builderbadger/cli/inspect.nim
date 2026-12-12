## `drawingbadger inspect` adapter: mesh import (.glb/.obj/.stl), CAD feature
## extraction and the compact text/JSON report.
##
## Uses the core importers and feature compiler; only the unit conversion for
## GLB (metres -> scene unit) and the JSON serialization live here.

import std/[json, options, os, strutils, times]

import ../core/[errors, features, importers, invariants, mesh, units, vecmath]
import ../lang/scene
import ./[format, ioerr]

## Load a mesh file by extension, honouring the scene unit for GLB.
proc loadAssetMesh(path: string, unit: Unit, yup: Option[bool]): PolyMesh =
  var bytes: seq[byte]
  try:
    let raw = readFile(path)
    bytes = newSeq[byte](raw.len)
    for i, ch in raw:
      bytes[i] = byte(ch)
  except IOError:
    raise newException(DrawingbadgerError, "read " & path & ": " & rustIoReasonForPath(path))
  let ext = splitFile(path).ext
  # The importers strip a leading dot themselves but quote the raw value in
  # their unsupported-extension message, so pass the bare extension.
  let bare = if ext.len > 0: ext[1 .. ^1] else: ext
  result = importMeshBytesWithOpts(bytes, bare, yup)
  # glTF positions are metres; convert them back to the scene unit. `.obj` and
  # `.stl` carry no unit and are read as model units.
  if ext.toLowerAscii() == ".glb":
    let k = metersPerUnit(unit)
    if k != 1.0:
      let s = 1.0 / k
      result.scale(vec3(s, s, s))

func z0(v: float): float =
  if abs(v) < 5e-4: 0.0 else: v

func f3(v: float): string =
  formatFloat(v, ffDecimal, 3)

func f2(v: float): string =
  formatFloat(v, ffDecimal, 2)

## Rust `{:.0}`: Nim's zero-precision decimal keeps a trailing dot.
func f0(v: float): string =
  result = formatFloat(v, ffDecimal, 0)
  if result.endsWith("."):
    result.setLen(result.len - 1)

## Compact, agent-readable feature summary (reference formatting).
proc featureSummary(f: MeshFeatures, name: string, unit: Unit): string =
  var symStr = ""
  if f.symmetry[0]: symStr.add "X"
  if f.symmetry[1]: symStr.add "Y"
  if f.symmetry[2]: symStr.add "Z"
  if symStr.len == 0: symStr = "none"
  let unitSuffix = if unit == DefaultUnit: "" else: " unit=" & $unit
  var wallSuffix = ""
  if f.wallThickness.isSome:
    let w = f.wallThickness.get
    wallSuffix = " wall_min=" & f3(z0(w.min)) & " wall_p01=" & f3(z0(w.p01)) &
      " wall_med=" & f3(z0(w.median))
  var lines: seq[string] = @[]
  lines.add "features(" & name & "): size=[" & f3(z0(f.size[0])) & "," &
    f3(z0(f.size[1])) & "," & f3(z0(f.size[2])) & "] center=[" &
    f3(z0(f.center[0])) & "," & f3(z0(f.center[1])) & "," &
    f3(z0(f.center[2])) & "] sym=" & symStr & wallSuffix & unitSuffix
  if f.planes.len > 0:
    let shown = min(f.planes.len, 6)
    let extra =
      if f.planes.len > shown: " (top " & $shown & " of " & $f.planes.len & ")"
      else: ""
    lines.add "  planes(" & $f.planes.len & ")" & extra & ":"
    for pi in 0 ..< shown:
      let p = f.planes[pi]
      let coordDesc =
        case p.orientation
        of "+z": "z=" & f3(z0(p.offset))
        of "-z": "z=" & f3(z0(-p.offset))
        of "+x": "x=" & f3(z0(p.offset))
        of "-x": "x=" & f3(z0(-p.offset))
        of "+y": "y=" & f3(z0(p.offset))
        of "-y": "y=" & f3(z0(-p.offset))
        else:
          "n=[" & f2(z0(p.normal[0])) & "," & f2(z0(p.normal[1])) & "," &
            f2(z0(p.normal[2])) & "] d=" & f3(z0(p.offset))
      lines.add "    " & p.orientation & " @ " & coordDesc & " area=" &
        f3(z0(p.area)) & " center=[" & f3(z0(p.centroid[0])) & "," &
        f3(z0(p.centroid[1])) & "," & f3(z0(p.centroid[2])) & "] span=[" &
        f3(z0(p.span[0])) & "," & f3(z0(p.span[1])) & "," &
        f3(z0(p.span[2])) & "]"
  if f.cylinders.len > 0:
    let shown = min(f.cylinders.len, 12)
    let extra =
      if f.cylinders.len > shown: " (top " & $shown & " of " & $f.cylinders.len & ")"
      else: ""
    lines.add "  cylinders(" & $f.cylinders.len & ")" & extra & ":"
    for ci in 0 ..< shown:
      let c = f.cylinders[ci]
      let axisDesc =
        if c.axisLabel == "oblique":
          "[" & f2(z0(c.axis[0])) & "," & f2(z0(c.axis[1])) & "," &
            f2(z0(c.axis[2])) & "]"
        else:
          c.axisLabel
      lines.add "    " & c.kind & " axis=" & axisDesc & " r=" & f3(z0(c.radius)) &
        " d=" & f3(z0(c.diameter)) & " h=" & f3(z0(c.height)) & " center=[" &
        f3(z0(c.center[0])) & "," & f3(z0(c.center[1])) & "," &
        f3(z0(c.center[2])) & "] arc=" & f0(c.arcDeg) & "deg"
  lines.join("\n")

proc featuresJson(f: MeshFeatures): JsonNode =
  var planes = newJArray()
  for p in f.planes:
    planes.add %*{
      "area": p.area,
      "bbox_max": @[p.bboxMax[0], p.bboxMax[1], p.bboxMax[2]],
      "bbox_min": @[p.bboxMin[0], p.bboxMin[1], p.bboxMin[2]],
      "centroid": @[p.centroid[0], p.centroid[1], p.centroid[2]],
      "face_count": p.faceCount,
      "normal": @[p.normal[0], p.normal[1], p.normal[2]],
      "offset": p.offset,
      "orientation": p.orientation,
      "span": @[p.span[0], p.span[1], p.span[2]],
    }
  var cylinders = newJArray()
  for c in f.cylinders:
    cylinders.add %*{
      "arc_deg": c.arcDeg,
      "axis": @[c.axis[0], c.axis[1], c.axis[2]],
      "axis_label": c.axisLabel,
      "center": @[c.center[0], c.center[1], c.center[2]],
      "diameter": c.diameter,
      "face_count": c.faceCount,
      "height": c.height,
      "kind": c.kind,
      "radius": c.radius,
    }
  var wall: JsonNode = newJNull()
  if f.wallThickness.isSome:
    let w = f.wallThickness.get
    wall = %*{"median": w.median, "min": w.min, "p01": w.p01, "samples": w.samples}
  %*{
    "bbox_max": @[f.bboxMax[0], f.bboxMax[1], f.bboxMax[2]],
    "bbox_min": @[f.bboxMin[0], f.bboxMin[1], f.bboxMin[2]],
    "center": @[f.center[0], f.center[1], f.center[2]],
    "cylinders": cylinders,
    "planes": planes,
    "size": @[f.size[0], f.size[1], f.size[2]],
    "surface_area": f.surfaceArea,
    "symmetry": @[f.symmetry[0], f.symmetry[1], f.symmetry[2]],
    "wall_thickness": wall,
  }

## Inspect one mesh file: returns the report text and the JSON form.
proc inspectMesh*(path: string, unit: Unit, yup: Option[bool]): tuple[text: string, json: JsonNode] =
  let t0 = epochTime()
  let mesh = loadAssetMesh(path, unit, yup)
  let inv = compute(mesh)
  let feats = extractFeatures(mesh)
  let ms = (epochTime() - t0) * 1000.0
  let name = splitFile(path).name
  let text = normalizeRustExp(
    "OK [" & formatFloat(ms, ffDecimal, 2) & "ms]\n" &
      summaryLine(inv, name) & "\n" & featureSummary(feats, name, unit)
  )
  result.text = text
  result.json = %*{
    "elapsed_ms": ms,
    "features": featuresJson(feats),
    "invariants": invariantsJson(inv),
    "ok": true,
    "part": name,
    "text": text,
    "unit": $unit,
  }
