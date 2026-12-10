import std/[options, unittest]
import builderbadger/core/cdt

proc checkCdt(c: Cdt, expectedArea2: float) =
  var area = 0.0
  for ti in 0..<c.t.len:
    check c.area2(ti) > 0.0
    area += c.area2(ti)
    for k in 0..<3:
      let n = c.nb[ti][k]
      if n != high(uint32):
        let tri = c.t[ti]
        let b = tri[(k + 1) mod 3]
        let cc = tri[(k + 2) mod 3]
        var found = false
        for k2 in 0..<3:
          let nt = c.t[int(n)]
          if nt[(k2 + 1) mod 3] == cc and nt[(k2 + 2) mod 3] == b:
            found = true
        check found
  check abs(area - expectedArea2) < 1e-9

const Corners = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]

suite "cdt":
  test "reset a counter-clockwise triangle":
    var c = Cdt.withCapacity(8, 8)
    check c.reset(Corners, 0.0)
    check c.area2OfCorners() == 1.0
    check c.t.len == 1
    checkCdt(c, 1.0)

  test "reject degenerate triangles":
    var c = Cdt.withCapacity(8, 8)
    check not c.reset([[0.0, 0.0], [1.0, 0.0], [1.0, 0.0]], 0.0)
    check not c.reset([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]], 0.0)

  test "insert interior point":
    var c = Cdt.withCapacity(8, 8)
    discard c.reset(Corners, 0.0)
    let v = c.insert([0.25, 0.25])
    check v == some(3'u32)
    check c.t.len == 3
    checkCdt(c, 1.0)

  test "insert point on edge":
    var c = Cdt.withCapacity(8, 8)
    discard c.reset(Corners, 0.0)
    let v = c.insert([0.5, 0.0])
    check v == some(3'u32)
    check c.t.len == 2
    checkCdt(c, 1.0)

  test "insert coincident point returns existing vertex":
    var c = Cdt.withCapacity(8, 8)
    discard c.reset(Corners, 0.0)
    check c.insert([0.0, 0.0]) == some(0'u32)
    check c.p.len == 3

  test "insert outside fails":
    var c = Cdt.withCapacity(8, 8)
    discard c.reset(Corners, 0.0)
    check c.insert([2.0, 2.0]).isNone

  test "many interior points preserve area and adjacency":
    var c = Cdt.withCapacity(64, 64)
    discard c.reset(Corners, 1e-12)
    for i in 0..<20:
      let x = 0.05 + 0.03 * float(i mod 5)
      let y = 0.05 + 0.03 * float(i div 5)
      discard c.insert([x, y])
    check c.t.len > 20
    checkCdt(c, 1.0)

  test "constrain a chord and label regions":
    var s = CdtScratch.withCapacity(8, 8)
    discard s.cdt.reset(Corners, 0.0)
    discard s.cdt.insert([0.5, 0.0])
    discard s.cdt.insert([0.0, 0.5])
    check s.constrain(3'u32, 4'u32)
    check s.computeRegions() == 2
    checkCdt(s.cdt, 1.0)
