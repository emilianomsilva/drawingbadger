## Model length units.
##
## Port of `drawingbadger-core/src/units.rs`. Geometry is unitless internally: a
## coordinate of `1.0` means "one model unit". Exporters that carry a unit
## (3MF, STEP) declare it; glTF (always metres) is scaled from it.

import std/strutils
import ./errors

type
  Unit* = enum
    Micrometer, Millimeter, Centimeter, Meter, Inch, Foot

## Rust uses `#[default] Meter`; Nim's `default(Unit)` is the first member,
## so callers must use this constant instead of relying on zero-init.
const DefaultUnit* = Unit.Meter

## Parse a unit name (`m`, `mm`, `cm`, `um`, `in`, `ft` and common long forms),
## case-insensitive. Raises `DrawingbadgerError` for an unknown unit.
func parseUnit*(s: string): Unit {.raises: [DrawingbadgerError].} =
  let other = s.strip().toLowerAscii()
  case other
  of "m", "meter", "meters", "metre", "metres": Unit.Meter
  of "mm", "millimeter", "millimeters", "millimetre", "millimetres": Unit.Millimeter
  of "cm", "centimeter", "centimeters", "centimetre", "centimetres": Unit.Centimeter
  of "um", "micron", "microns", "micrometer", "micrometers", "micrometre", "micrometres":
    Unit.Micrometer
  of "in", "inch", "inches": Unit.Inch
  of "ft", "foot", "feet": Unit.Foot
  else:
    raise newException(
      DrawingbadgerError, "unknown unit '" & other & "' (valid: m, cm, mm, um, in, ft)"
    )

## Length of one model unit in metres.
func metersPerUnit*(u: Unit): float =
  case u
  of Unit.Micrometer: 1e-6
  of Unit.Millimeter: 1e-3
  of Unit.Centimeter: 1e-2
  of Unit.Meter: 1.0
  of Unit.Inch: 0.0254
  of Unit.Foot: 0.3048

## Short symbol (`mm`, `m`, ...).
func symbol*(u: Unit): string =
  case u
  of Unit.Micrometer: "um"
  of Unit.Millimeter: "mm"
  of Unit.Centimeter: "cm"
  of Unit.Meter: "m"
  of Unit.Inch: "in"
  of Unit.Foot: "ft"

## Value of the 3MF core-spec `model/@unit` attribute.
func threemfName*(u: Unit): string =
  case u
  of Unit.Micrometer: "micron"
  of Unit.Millimeter: "millimeter"
  of Unit.Centimeter: "centimeter"
  of Unit.Meter: "meter"
  of Unit.Inch: "inch"
  of Unit.Foot: "foot"

func `$`*(u: Unit): string =
  u.symbol()
