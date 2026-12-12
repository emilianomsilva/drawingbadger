## ISO 286 fits + metric fastener table.
##
## Golden values captured from the Rust reference `drawingbadger-cad fit ... --json`
## / `drawingbadger-cad hardware ... --json`.

import std/[math, unittest]
import builderbadger/cad/[errors, fits]

proc approx(a, b: float, tol = 1e-9): bool =
  abs(a - b) <= tol

suite "ISO 286 fits":
  test "H7/g6 is a clearance fit":
    let r = computeIsoFit(20.0, "H7", "g6")
    check r.fitDesignation == "H7/g6"
    check r.fitClass == fitClearance
    check r.hole.symbol == "H7"
    check r.hole.isHole
    check r.hole.itGrade == 7
    check approx(r.hole.lowerUm, 0.0)
    check approx(r.hole.upperUm, 21.0)
    check approx(r.hole.minMm, 20.0)
    check approx(r.hole.maxMm, 20.021)
    check r.shaft.symbol == "g6"
    check not r.shaft.isHole
    check r.shaft.itGrade == 6
    check approx(r.shaft.lowerUm, -20.0)
    check approx(r.shaft.upperUm, -7.0)
    check approx(r.shaft.minMm, 19.98)
    check approx(r.shaft.maxMm, 19.993)
    check approx(r.minClearanceUm, 7.0)
    check approx(r.maxClearanceUm, 41.0)

  test "H7/k6 is a transition fit":
    let r = computeIsoFit(20.0, "H7", "k6")
    check r.fitClass == fitTransition
    check approx(r.shaft.lowerUm, 2.0)
    check approx(r.shaft.upperUm, 15.0)
    check approx(r.minClearanceUm, -15.0)
    check approx(r.maxClearanceUm, 19.0)

  test "H7/p6 is an interference fit":
    let r = computeIsoFit(20.0, "H7", "p6")
    check r.fitClass == fitInterference
    check approx(r.shaft.lowerUm, 22.0)
    check approx(r.shaft.upperUm, 35.0)
    check approx(r.minClearanceUm, -35.0)
    check approx(r.maxClearanceUm, -1.0)

  test "H8/f7 golden":
    let r = computeIsoFit(20.0, "H8", "f7")
    check r.fitClass == fitClearance
    check approx(r.hole.upperUm, 33.0)
    check approx(r.shaft.lowerUm, -41.0)
    check approx(r.shaft.upperUm, -20.0)
    check approx(r.minClearanceUm, 20.0)
    check approx(r.maxClearanceUm, 74.0)

  test "H9/d9 golden at 20 mm":
    let r = computeIsoFit(20.0, "H9", "d9")
    check r.fitClass == fitClearance
    check approx(r.hole.upperUm, 52.0)
    check approx(r.shaft.lowerUm, -116.0)
    check approx(r.shaft.upperUm, -64.0)
    check approx(r.minClearanceUm, 64.0)
    check approx(r.maxClearanceUm, 168.0)

  test "H7/h6 locational clearance at 10 mm":
    let r = computeIsoFit(10.0, "H7", "h6")
    check r.fitClass == fitClearance
    check approx(r.hole.upperUm, 14.0)
    check approx(r.shaft.lowerUm, -9.0)
    check approx(r.shaft.upperUm, 0.0)
    check approx(r.minClearanceUm, 0.0)
    check approx(r.maxClearanceUm, 23.0)

  test "H7/js6 transition at 50 mm":
    let r = computeIsoFit(50.0, "H7", "js6")
    check r.fitClass == fitTransition
    check approx(r.hole.upperUm, 25.0)
    check approx(r.shaft.lowerUm, -8.0)
    check approx(r.shaft.upperUm, 8.0)
    check approx(r.minClearanceUm, -8.0)
    check approx(r.maxClearanceUm, 33.0)

  test "H5/g5 at the 1 mm lower bound":
    let r = computeIsoFit(1.0, "H5", "g5")
    check approx(r.hole.upperUm, 4.0)
    check approx(r.shaft.lowerUm, -7.0)
    check approx(r.shaft.upperUm, -3.0)
    check approx(r.minClearanceUm, 3.0)
    check approx(r.maxClearanceUm, 11.0)

  test "H11/d11 at the 500 mm upper bound":
    let r = computeIsoFit(500.0, "H11", "d11")
    check approx(r.hole.upperUm, 389.0)
    check approx(r.shaft.lowerUm, -624.0)
    check approx(r.shaft.upperUm, -235.0)
    check approx(r.minClearanceUm, 235.0)
    check approx(r.maxClearanceUm, 1013.0)

  test "H7/n6 transition at 6 mm":
    let r = computeIsoFit(6.0, "H7", "n6")
    check r.fitClass == fitTransition
    check approx(r.hole.upperUm, 12.0)
    check approx(r.shaft.lowerUm, 8.0)
    check approx(r.shaft.upperUm, 15.0)

  test "H7/s6 interference at 30 mm":
    let r = computeIsoFit(30.0, "H7", "s6")
    check r.fitClass == fitInterference
    check approx(r.shaft.lowerUm, 30.0)
    check approx(r.shaft.upperUm, 43.0)
    check approx(r.minClearanceUm, -43.0)
    check approx(r.maxClearanceUm, -9.0)

  test "fit class names":
    check fitClearance.asStr == "clearance"
    check fitTransition.asStr == "transition"
    check fitInterference.asStr == "interference"

  test "nominal outside 1..500 is rejected":
    expect InvalidFitError:
      discard computeIsoFit(0.0, "H7", "g6")
    expect InvalidFitError:
      discard computeIsoFit(500.5, "H7", "g6")
    expect InvalidFitError:
      discard computeIsoFit(NaN, "H7", "g6")

  test "bad grades and deviations are rejected":
    expect InvalidFitError:
      discard computeIsoFit(20.0, "H4", "g6")
    expect InvalidFitError:
      discard computeIsoFit(20.0, "H7", "x6")
    expect InvalidFitError:
      discard computeIsoFit(20.0, "g7", "g6") # hole class must be uppercase
    expect InvalidFitError:
      discard computeIsoFit(20.0, "h7", "g6") # uppercase required for hole
    expect InvalidFitError:
      discard computeIsoFit(20.0, "H", "g6") # missing grade
    expect InvalidFitError:
      discard computeIsoFit(20.0, "H7_0", "g6") # underscores are not Rust digits
    var msg = ""
    try:
      discard computeIsoFit(20.0, "H7_0", "g6")
    except InvalidFitError as e:
      msg = e.msg
    check msg == "invalid IT grade in 'H7_0'"
    # Full-u64 grades still fail the u8 range check; overflow past u64max
    # fails the parse itself. Both surface as the same invalid-grade error.
    var bigMsg = ""
    try:
      discard computeIsoFit(20.0, "H18446744073709551615", "g6")
    except InvalidFitError as e:
      bigMsg = e.msg
    check bigMsg == "invalid IT grade in 'H18446744073709551615'"
    var overflowMsg = ""
    try:
      discard computeIsoFit(20.0, "H18446744073709551616", "g6")
    except InvalidFitError as e:
      overflowMsg = e.msg
    check overflowMsg == "invalid IT grade in 'H18446744073709551616'"

suite "Metric fastener hardware table":
  test "all nine sizes are listed in order":
    let all = listMetricFasteners()
    check all.len == 9
    check all[0].size == "M2"
    check all[1].size == "M2.5"
    check all[2].size == "M3"
    check all[8].size == "M12"

  test "M4 golden values":
    let m4 = lookupMetricFastener("M4")
    check m4.size == "M4"
    check approx(m4.nominalMm, 4.0)
    check approx(m4.pitchMm, 0.7)
    check approx(m4.tapDrillMm, 3.3)
    check approx(m4.clearanceCloseMm, 4.3)
    check approx(m4.clearanceNormalMm, 4.5)
    check approx(m4.clearanceLooseMm, 4.8)
    check approx(m4.shcsHeadDiaMm, 7.0)
    check approx(m4.shcsCounterboreDiaMm, 7.6)
    check approx(m4.shcsCounterboreDepthMm, 4.3)
    check approx(m4.hexNutAcrossFlatsMm, 7.0)
    check approx(m4.hexNutThicknessMm, 3.2)

  test "M2.5 golden values":
    let m = lookupMetricFastener("M2.5")
    check approx(m.pitchMm, 0.45)
    check approx(m.tapDrillMm, 2.05)
    check approx(m.shcsCounterboreDiaMm, 5.0)
    check approx(m.hexNutThicknessMm, 2.0)

  test "lookup is case-insensitive and trims":
    check lookupMetricFastener("m3").size == "M3"
    check lookupMetricFastener("  M6 ").size == "M6"

  test "unknown fastener is rejected":
    expect InvalidFitError:
      discard lookupMetricFastener("M7")
