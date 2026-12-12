## Tests for core/features.nim (ported from `feature_extraction.rs` where the
## dependencies are already available in Nim).

import std/[math, options, strutils, unittest]
import builderbadger/core/[features, mesh, primitives, units]

suite "features":
  test "box_planes_symmetry_and_wall_thickness":
    let m = makeBox(4.0, 2.0, 0.4, 1)
    let f = extractFeatures(m)
    check f.planes.len == 6
    check f.cylinders.len == 0
    check f.symmetry == [true, true, true]
    check f.wallThickness.isSome
    let wt = f.wallThickness.get
    check abs(wt.min - 0.4) < 1e-3
    check wt.samples > 0

  test "sphere_and_torus_do_not_produce_false_cylinders":
    let sph = makeSphere(1.0, 24, 16, 1)
    let sf = extractFeatures(sph)
    check sf.cylinders.len == 0

    let tor = makeTorus(2.0, 0.5, 24, 16, 2)
    let tf = extractFeatures(tor)
    check tf.cylinders.len == 0

  test "summary_reports_wall_percentiles_and_unit":
    let m = makeBox(4.0, 2.0, 0.4, 1)
    let f = extractFeatures(m)
    let summary = f.summary("box", Unit.Meter)
    check summary.startsWith("features(box): size=[4.000,2.000,0.400]")
    check "wall_min=" in summary
    check "wall_p01=" in summary
    check "wall_med=" in summary
    check "sym=XYZ" in summary
    # Non-metre units append the unit symbol.
    let mm = f.summary("box", Unit.Millimeter)
    check "unit=mm" in mm

  test "planar_regions_are_sorted_by_area_and_oriented":
    let m = makeBox(4.0, 2.0, 0.4, 1)
    let f = extractFeatures(m)
    for i in 1..<f.planes.len:
      check f.planes[i - 1].area >= f.planes[i].area
    var labels: seq[string] = @[]
    for p in f.planes:
      labels.add(p.orientation)
    check "+x" in labels
    check "-x" in labels
    check "+y" in labels
    check "-y" in labels
    check "+z" in labels
    check "-z" in labels

  test "empty_mesh_gives_empty_features":
    let f = extractFeatures(default(PolyMesh))
    check f.planes.len == 0
    check f.cylinders.len == 0
    check f.wallThickness.isNone
    check f.symmetry == [false, false, false]

  test "summary_formats_zero_decimals_without_trailing_dot":
    # Regression: `arc={:.0}deg` must print `360deg`, not `360.deg`.
    let f = MeshFeatures(
      size: [1.0, 1.0, 1.0],
      symmetry: [false, false, false],
      wallThickness: none(WallThicknessReport),
      planes: @[],
      cylinders: @[
        CylindricalFeature(
          kind: "bore", axisLabel: "+z", axis: [0.0, 0.0, 1.0],
          center: [0.0, 0.0, 0.0], radius: 0.5, diameter: 1.0, height: 2.0,
          arcDeg: 360.0, faceCount: 8),
        CylindricalFeature(
          kind: "boss", axisLabel: "+x", axis: [1.0, 0.0, 0.0],
          center: [0.0, 0.0, 0.0], radius: 0.25, diameter: 0.5, height: 1.0,
          arcDeg: 182.4, faceCount: 4),
      ],
    )
    let text = f.summary("part", Unit.Meter)
    check "arc=360deg" in text
    check "360.deg" notin text
    check "arc=182deg" in text
