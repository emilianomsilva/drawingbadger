## ISO 286-1 / ISO 286-2 hole & shaft tolerance and fit calculator.
##
## Port of `drawingbadger-cad/src/fits.rs`: exact upper/lower deviations (in
## micrometres and millimetres) and `Clearance`/`Transition`/`Interference`
## classification for fits such as `H7/g6`, `H7/k6`, `H7/p6`, `H8/f7`, `H9/d9`,
## plus the built-in ISO metric fastener hardware table.

import std/[math, options, strutils]
import ./[errors, rustfmt]

type
  ## Tolerance band for one feature (hole or shaft).
  ToleranceBand* = object
    symbol*: string
    isHole*: bool
    itGrade*: uint8
    lowerUm*: float
    upperUm*: float
    minMm*: float
    maxMm*: float

  ## Mechanical fit classification.
  FitClass* = enum
    fitClearance
    fitTransition
    fitInterference

  ## Complete ISO 286 mating-fit analysis.
  IsoFitResult* = object
    nominalMm*: float
    fitDesignation*: string
    hole*: ToleranceBand
    shaft*: ToleranceBand
    minClearanceUm*: float
    maxClearanceUm*: float
    fitClass*: FitClass

  ## Standard ISO metric fastener hardware specification (ISO 273 clearance
  ## holes, DIN 912 / ISO 4762 socket-head cap screw counterbores, and
  ## ISO 4032 hex nut pockets).
  MetricFastenerSpec* = object
    size*: string
    nominalMm*: float
    pitchMm*: float
    tapDrillMm*: float
    clearanceCloseMm*: float
    clearanceNormalMm*: float
    clearanceLooseMm*: float
    shcsHeadDiaMm*: float
    shcsCounterboreDiaMm*: float
    shcsCounterboreDepthMm*: float
    hexNutAcrossFlatsMm*: float
    hexNutThicknessMm*: float

const MetricFasteners*: array[9, MetricFastenerSpec] = [
  MetricFastenerSpec(
    size: "M2", nominalMm: 2.0, pitchMm: 0.4, tapDrillMm: 1.6,
    clearanceCloseMm: 2.2, clearanceNormalMm: 2.4, clearanceLooseMm: 2.6,
    shcsHeadDiaMm: 3.8, shcsCounterboreDiaMm: 4.3, shcsCounterboreDepthMm: 2.2,
    hexNutAcrossFlatsMm: 4.0, hexNutThicknessMm: 1.6,
  ),
  MetricFastenerSpec(
    size: "M2.5", nominalMm: 2.5, pitchMm: 0.45, tapDrillMm: 2.05,
    clearanceCloseMm: 2.7, clearanceNormalMm: 2.9, clearanceLooseMm: 3.1,
    shcsHeadDiaMm: 4.5, shcsCounterboreDiaMm: 5.0, shcsCounterboreDepthMm: 2.7,
    hexNutAcrossFlatsMm: 5.0, hexNutThicknessMm: 2.0,
  ),
  MetricFastenerSpec(
    size: "M3", nominalMm: 3.0, pitchMm: 0.5, tapDrillMm: 2.5,
    clearanceCloseMm: 3.2, clearanceNormalMm: 3.4, clearanceLooseMm: 3.6,
    shcsHeadDiaMm: 5.5, shcsCounterboreDiaMm: 6.0, shcsCounterboreDepthMm: 3.2,
    hexNutAcrossFlatsMm: 5.5, hexNutThicknessMm: 2.4,
  ),
  MetricFastenerSpec(
    size: "M4", nominalMm: 4.0, pitchMm: 0.7, tapDrillMm: 3.3,
    clearanceCloseMm: 4.3, clearanceNormalMm: 4.5, clearanceLooseMm: 4.8,
    shcsHeadDiaMm: 7.0, shcsCounterboreDiaMm: 7.6, shcsCounterboreDepthMm: 4.3,
    hexNutAcrossFlatsMm: 7.0, hexNutThicknessMm: 3.2,
  ),
  MetricFastenerSpec(
    size: "M5", nominalMm: 5.0, pitchMm: 0.8, tapDrillMm: 4.2,
    clearanceCloseMm: 5.3, clearanceNormalMm: 5.5, clearanceLooseMm: 5.8,
    shcsHeadDiaMm: 8.5, shcsCounterboreDiaMm: 9.2, shcsCounterboreDepthMm: 5.3,
    hexNutAcrossFlatsMm: 8.0, hexNutThicknessMm: 4.0,
  ),
  MetricFastenerSpec(
    size: "M6", nominalMm: 6.0, pitchMm: 1.0, tapDrillMm: 5.0,
    clearanceCloseMm: 6.4, clearanceNormalMm: 6.6, clearanceLooseMm: 7.0,
    shcsHeadDiaMm: 10.0, shcsCounterboreDiaMm: 11.0, shcsCounterboreDepthMm: 6.4,
    hexNutAcrossFlatsMm: 10.0, hexNutThicknessMm: 5.0,
  ),
  MetricFastenerSpec(
    size: "M8", nominalMm: 8.0, pitchMm: 1.25, tapDrillMm: 6.8,
    clearanceCloseMm: 8.4, clearanceNormalMm: 9.0, clearanceLooseMm: 10.0,
    shcsHeadDiaMm: 13.0, shcsCounterboreDiaMm: 14.5, shcsCounterboreDepthMm: 8.4,
    hexNutAcrossFlatsMm: 13.0, hexNutThicknessMm: 6.5,
  ),
  MetricFastenerSpec(
    size: "M10", nominalMm: 10.0, pitchMm: 1.5, tapDrillMm: 8.5,
    clearanceCloseMm: 10.5, clearanceNormalMm: 11.0, clearanceLooseMm: 12.0,
    shcsHeadDiaMm: 16.0, shcsCounterboreDiaMm: 17.5, shcsCounterboreDepthMm: 10.5,
    hexNutAcrossFlatsMm: 16.0, hexNutThicknessMm: 8.0,
  ),
  MetricFastenerSpec(
    size: "M12", nominalMm: 12.0, pitchMm: 1.75, tapDrillMm: 10.2,
    clearanceCloseMm: 13.0, clearanceNormalMm: 13.5, clearanceLooseMm: 14.5,
    shcsHeadDiaMm: 18.0, shcsCounterboreDiaMm: 20.0, shcsCounterboreDepthMm: 12.5,
    hexNutAcrossFlatsMm: 18.0, hexNutThicknessMm: 10.0,
  ),
]

## JSON name of a fit class (`clearance` / `transition` / `interference`).
func asStr*(c: FitClass): string =
  case c
  of fitClearance: "clearance"
  of fitTransition: "transition"
  of fitInterference: "interference"

## Round to one decimal place (Rust `round1`).
func round1(x: float): float =
  (x * 10.0).round() / 10.0

## ISO 286 nominal diameter step geometric mean `D = sqrt(D1 * D2)` (mm).
func isoStepGeomMean(d: float): float =
  const Steps: array[13, (float, float)] = [
    (1.0, 3.0), (3.0, 6.0), (6.0, 10.0), (10.0, 18.0), (18.0, 30.0),
    (30.0, 50.0), (50.0, 80.0), (80.0, 120.0), (120.0, 180.0),
    (180.0, 250.0), (250.0, 315.0), (315.0, 400.0), (400.0, 500.0),
  ]
  for (lo, hi) in Steps:
    if d <= hi:
      return sqrt(lo * hi)
  sqrt(400.0 * 500.0)

## ISO 286 standard tolerance width `IT_n` in micrometres
## (`i = 0.45 * D^(1/3) + 0.001 * D`).
func isoItWidthUm(nominalMm: float, grade: uint8): float =
  let d = isoStepGeomMean(nominalMm)
  let i = 0.45 * cbrt(d) + 0.001 * d
  let factor =
    case grade
    of 5: 7.0
    of 6: 10.0
    of 7: 16.0
    of 8: 25.0
    of 9: 40.0
    of 10: 64.0
    of 11: 100.0
    else: 16.0
  round(factor * i)

func parseAndEvalBand(nominalMm: float, spec: string, expectHole: bool): ToleranceBand =
  let s = spec.strip()
  var splitIdx = -1
  for i, c in s:
    if c in {'0'..'9'}:
      splitIdx = i
      break
  if splitIdx < 0:
    raise newException(InvalidFitError, "missing IT grade in '" & spec & "'")
  let letters = s[0 ..< splitIdx]
  let gradeStr = s[splitIdx .. ^1]
  var grade: uint8
  block:
    # Rust parses the grade suffix as `u8` (whole string, no underscores).
    let g = parseRustUsize(gradeStr)
    if g.isNone or g.get > 255'u64:
      raise newException(InvalidFitError, "invalid IT grade in '" & spec & "'")
    grade = uint8(g.get)
  if grade < 5 or grade > 11:
    raise newException(
      InvalidFitError,
      "unsupported IT grade IT" & $grade & " (supported: IT5..=IT11)",
    )
  var isHole = true
  var isShaft = true
  for c in letters:
    if c notin {'A'..'Z'}:
      isHole = false
    if c notin {'a'..'z'}:
      isShaft = false
  if expectHole and not isHole:
    raise newException(
      InvalidFitError,
      "hole class '" & spec & "' must use uppercase fundamental deviation (e.g. H7)",
    )
  if not expectHole and not isShaft:
    raise newException(
      InvalidFitError,
      "shaft class '" & spec & "' must use lowercase fundamental deviation (e.g. g6)",
    )

  let itUm = isoItWidthUm(nominalMm, grade)
  let dGeom = isoStepGeomMean(nominalMm)

  var lowerUm: float
  var upperUm: float
  if isHole:
    case letters
    of "H":
      (lowerUm, upperUm) = (0.0, itUm)
    of "JS":
      (lowerUm, upperUm) = (-0.5 * itUm, 0.5 * itUm)
    of "G":
      let ei = round(2.5 * pow(dGeom, 0.34))
      (lowerUm, upperUm) = (ei, ei + itUm)
    of "F":
      let ei = round(5.5 * pow(dGeom, 0.41))
      (lowerUm, upperUm) = (ei, ei + itUm)
    of "K":
      let es = 0.0
      (lowerUm, upperUm) = (es - itUm, es)
    else:
      raise newException(
        InvalidFitError,
        "unsupported hole deviation '" & letters & "' (supported: H, JS, G, F, K)",
      )
  else:
    case letters
    of "h":
      (lowerUm, upperUm) = (-itUm, 0.0)
    of "js":
      (lowerUm, upperUm) = (-0.5 * itUm, 0.5 * itUm)
    of "g":
      let es = -round(2.5 * pow(dGeom, 0.34))
      (lowerUm, upperUm) = (es - itUm, es)
    of "f":
      let es = -round(5.5 * pow(dGeom, 0.41))
      (lowerUm, upperUm) = (es - itUm, es)
    of "e":
      let es = -round(11.0 * pow(dGeom, 0.41))
      (lowerUm, upperUm) = (es - itUm, es)
    of "d":
      let es = -round(16.0 * pow(dGeom, 0.44))
      (lowerUm, upperUm) = (es - itUm, es)
    of "k":
      let ei = max(round(0.6 * cbrt(dGeom)), 1.0)
      (lowerUm, upperUm) = (ei, ei + itUm)
    of "m":
      let ei = round(2.8 * cbrt(dGeom))
      (lowerUm, upperUm) = (ei, ei + itUm)
    of "n":
      let ei = round(5.0 * pow(dGeom, 0.34))
      (lowerUm, upperUm) = (ei, ei + itUm)
    of "p":
      let ei = max(isoItWidthUm(nominalMm, 7) + 1.0, round(5.6 * pow(dGeom, 0.41)))
      (lowerUm, upperUm) = (ei, ei + itUm)
    of "s":
      let ei = round(isoItWidthUm(nominalMm, 7) + 0.4 * dGeom)
      (lowerUm, upperUm) = (ei, ei + itUm)
    else:
      raise newException(
        InvalidFitError,
        "unsupported shaft deviation '" & letters &
          "' (supported: d, e, f, g, h, js, k, m, n, p, s)",
      )

  ToleranceBand(
    symbol: letters & $grade,
    isHole: isHole,
    itGrade: grade,
    lowerUm: round1(lowerUm),
    upperUm: round1(upperUm),
    minMm: nominalMm + lowerUm * 1e-3,
    maxMm: nominalMm + upperUm * 1e-3,
  )

## Compute an ISO 286 hole/shaft fit for `nominalMm` (supported range
## `1.0..=500.0` mm), e.g. `computeIsoFit(10.0, "H7", "g6")`.
proc computeIsoFit*(nominalMm: float, holeClass, shaftClass: string): IsoFitResult =
  if nominalMm.isNaN or nominalMm == Inf or nominalMm == NegInf or
      nominalMm < 1.0 or nominalMm > 500.0:
    raise newException(
      InvalidFitError,
      "nominal_mm must be in 1.0..=500.0 mm (got " & displayF64(nominalMm) & ")",
    )
  let hole = parseAndEvalBand(nominalMm, holeClass, true)
  let shaft = parseAndEvalBand(nominalMm, shaftClass, false)

  let minClearanceUm = hole.lowerUm - shaft.upperUm
  let maxClearanceUm = hole.upperUm - shaft.lowerUm
  let fitClass =
    if minClearanceUm >= 0.0:
      fitClearance
    elif maxClearanceUm <= 0.0:
      fitInterference
    else:
      fitTransition

  IsoFitResult(
    nominalMm: nominalMm,
    fitDesignation: hole.symbol & "/" & shaft.symbol,
    hole: hole,
    shaft: shaft,
    minClearanceUm: round1(minClearanceUm),
    maxClearanceUm: round1(maxClearanceUm),
    fitClass: fitClass,
  )

## Return all built-in ISO metric fastener hardware specs (`M2`..`M12`).
func listMetricFasteners*(): array[9, MetricFastenerSpec] =
  MetricFasteners

## Look up an ISO metric fastener spec by size (e.g., `"M3"`, `"m6"`, `"M2.5"`).
proc lookupMetricFastener*(size: string): MetricFastenerSpec =
  let norm = size.strip().toUpperAscii()
  for f in MetricFasteners:
    if f.size == norm:
      return f
  raise newException(
    InvalidFitError,
    "unknown metric fastener '" & size &
      "' (supported: M2, M2.5, M3, M4, M5, M6, M8, M10, M12)",
  )
