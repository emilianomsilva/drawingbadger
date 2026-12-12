import std/unittest
import builderbadger/core/[units, errors]

suite "Unit":
  test "parse aliases":
    check parseUnit("MM") == Unit.Millimeter
    check parseUnit("metres") == Unit.Meter
    check parseUnit("inches") == Unit.Inch
    check parseUnit("micron") == Unit.Micrometer
    expect DrawingbadgerError:
      discard parseUnit("parsec")

  test "default is meter":
    check DefaultUnit == Unit.Meter
    check Unit.Meter.metersPerUnit() == 1.0

  test "conversions and names":
    check Unit.Millimeter.metersPerUnit() == 1e-3
    check Unit.Inch.metersPerUnit() == 0.0254
    check Unit.Micrometer.symbol() == "um"
    check Unit.Foot.threemfName() == "foot"
    check $Unit.Centimeter == "cm"
