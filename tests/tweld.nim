## Differential tests for the weld sweep, ported from
## `drawingbadger-core/src/mesh/weld_tests.rs`.

import std/[algorithm, math, options, unittest]
import builderbadger/core/[analytic, mesh, vecmath]

# Freeze the original sweep independently so candidate lookup changes cannot
# change the oracle.
proc oldRemap(verts: seq[Vec3], tol: float): (seq[Vec3], seq[int]) =
  let nv = verts.len
  let tolSq = tol * tol
  var order: seq[(float, uint32)] = newSeqOfCap[(float, uint32)](nv)
  for i, v in verts:
    order.add((v.x, uint32(i)))
  order.sort(proc(a, b: (float, uint32)): int =
    result = totalCmp(a[0], b[0])
    if result == 0:
      let va = verts[int(a[1])]
      let vb = verts[int(b[1])]
      result = totalCmp(va.y, vb.y)
      if result == 0:
        result = totalCmp(va.z, vb.z)
        if result == 0:
          result = cmp(a[1], b[1])
  )
  var remap = newSeq[int](nv)
  var newVerts = newSeqOfCap[Vec3](nv)
  for item in order:
    let origI = int(item[1])
    let p = verts[origI]
    var found = -1
    var k = newVerts.len
    while k > 0:
      k -= 1
      let q = newVerts[k]
      if p.x - q.x > tol:
        break
      if (p - q).lenSq() <= tolSq:
        found = k
        break
    if found != -1:
      remap[origI] = found
    else:
      let ni = newVerts.len
      newVerts.add(p)
      remap[origI] = ni
  (newVerts, remap)

proc assertVertexBits(actual, expected: seq[Vec3]) =
  check actual.len == expected.len
  for i in 0..<expected.len:
    let a = [cast[uint64](actual[i].x), cast[uint64](actual[i].y), cast[uint64](actual[i].z)]
    let b = [cast[uint64](expected[i].x), cast[uint64](expected[i].y), cast[uint64](expected[i].z)]
    check a == b

proc checkWeld(verts: seq[Vec3], tol: float): (seq[Vec3], seq[int]) =
  let expected = oldRemap(verts, tol)
  let actual = weldRemap(verts, tol)
  check actual.remap == expected[1]
  assertVertexBits(actual.verts, expected[0])
  (actual.verts, actual.remap)

proc padded(points: seq[Vec3], before, total: int): seq[Vec3] =
  result = newSeqOfCap[Vec3](max(total, before + points.len))
  for i in 0..<before:
    result.add(vec3(0.0, -8192.0 + 4.0 * float(i), 64.0))
  result.add(points)
  while result.len < total:
    result.add(vec3(1e6 + 4.0 * float(result.len), 1e6, 0.0))

suite "weld":
  test "latest representative wins not nearest":
    let points = @[
      vec3(0.0, -0.6, 0.0),
      vec3(0.0, 0.6, 0.0),
      vec3(0.1, -0.3, 0.0),
    ]
    for (before, total) in [(0, 3), (63, 255), (63, 256), (64, 256), (65, 256), (2048, 2051)]:
      let (_, remap) = checkWeld(padded(points, before, total), 1.0)
      check remap[before..<before + 3] == @[before, before + 1, before + 1]

  test "merged points do not extend tolerance chains":
    let points = @[
      Vec3Zero,
      vec3(0.75, 0.0, 0.0),
      vec3(1.5, 0.0, 0.0),
    ]
    for (before, total) in [(0, 3), (63, 255), (63, 256), (64, 256), (65, 256), (2048, 2051)]:
      let (_, remap) = checkWeld(padded(points, before, total), 1.0)
      check remap[before..<before + 3] == @[before, before, before + 1]

  test "all nine neighbor cells preserve candidates":
    for dy in -1..1:
      for dz in -1..1:
        let axis = proc(d: int): (float, float) =
          case d
          of -1: (-0.125, 0.125)
          of 0: (2.0, 2.0)
          else: (4.125, 3.875)
        let (qy, py) = axis(dy)
        let (qz, pz) = axis(dz)
        let points = @[vec3(0.0, qy, qz), vec3(0.125, py, pz)]
        for before in [0, 64, 2048]:
          let (_, remap) = checkWeld(padded(points, before, if before == 0: 2 else: 300), 1.0)
          check remap[before] == remap[before + 1]

  test "rounded distance and next bit boundaries":
    let rounded = @[vec3(0.0, -pow(2.0, -54.0), 0.0), Vec3Y]
    for before in [0, 64, 2048]:
      let (_, remap) = checkWeld(padded(rounded, before, if before == 0: 2 else: 300), 1.0)
      check remap[before] == remap[before + 1]
    let belowFour = cast[float](cast[uint64](4.0) - 1)
    let aboveFour = cast[float](cast[uint64](4.0) + 1)
    for boundary in [-aboveFour, -4.0, -belowFour, belowFour, 4.0, aboveFour]:
      for distance in [cast[float](cast[uint64](1.0) - 1), 1.0, cast[float](cast[uint64](1.0) + 1)]:
        let points = @[
          vec3(0.0, boundary, boundary),
          vec3(0.0, boundary + distance, boundary),
        ]
        for before in [0, 64, 2048]:
          discard checkWeld(padded(points, before, if before == 0: 2 else: 300), 1.0)

  test "signed zero and NaN payloads keep representative bits":
    let zeros = @[
      Vec3Zero,
      vec3(-0.0, 0.0, 0.0),
      vec3(-0.0, -0.0, 0.0),
      vec3(-0.0, -0.0, -0.0),
    ]
    let (verts, remap) = checkWeld(zeros, 1.0)
    assertVertexBits(verts, @[zeros[3]])
    check remap == @[0, 0, 0, 0]
    let payloads = @[0x7ff8000000000001'u64, 0x7ff8000000001234'u64, 0xfff8000000000001'u64]
    for axis in 0..<3:
      var points = zeros
      for bits in payloads:
        var v = [0.0, 0.0, 0.0]
        v[axis] = cast[float](bits)
        points.add(fromArray(v))
      for before in [0, 64, 2048]:
        discard checkWeld(padded(points, before, if before == 0: points.len else: 300), 1.0)
    let points = @[vec3(0.0, 2.0, 0.0), vec3(0.0, 2.0, -0.0)]
    let (verts2, remap2) = checkWeld(padded(points, 2048, 2100), 1.0)
    check cast[uint64](verts2[remap2[2048]].z) == cast[uint64](-0.0)

  test "exceptional tolerances and coordinates match old sweep":
    for tol in [0.0, -0.0, -1.0, 1e-200, 1e-160, 1e200, NaN, Inf, NegInf]:
      let points = @[
        Vec3Zero,
        Vec3Zero,
        vec3(1e-170, 0.0, 0.0),
        vec3(1.0, 0.0, 0.0),
      ]
      for before in [0, 64, 2048]:
        discard checkWeld(padded(points, before, if before == 0: points.len else: 300), tol)
    for value in [1e300, -1e300, Inf, NegInf, NaN]:
      for axis in 0..<3:
        var coords = [0.0, 0.0, 0.0]
        coords[axis] = value
        let p = fromArray(coords)
        for before in [0, 64, 2048]:
          discard checkWeld(padded(@[p, p], before, if before == 0: 2 else: 300), 1.0)

  test "safe quotient limits and normal tolerance scales":
    let bound = pow(2.0, 42.0)
    for base in [
      -bound,
      cast[float](cast[uint64](-bound) - 1),
      cast[float](cast[uint64](bound) - 1),
      bound,
      cast[float](cast[uint64](bound) + 1),
    ]:
      for axis in 1..<3:
        var a = [0.0, 0.0, 0.0]
        a[axis] = base
        var b = a
        b[axis] += 0.25
        discard checkWeld(padded(@[fromArray(a), fromArray(b)], 2048, 2100), 1.0)
    for tol in [sqrt(2.2250738585072014e-308), 1e-100, 1e-6, 1.0, 1e100, 1e150]:
      var points: seq[Vec3] = @[]
      for i in 0..<300:
        points.add(vec3(0.0, float(i) * 8.0 * tol, 0.0))
      discard checkWeld(points, tol)

  test "fixed seed plane slab volume clusters and duplicates":
    var seed = 0x8e3c9b71642ad50f'u64
    let random = proc(): float =
      seed = seed * 6364136223846793005'u64 + 1442695040888963407'u64
      float(seed shr 11) / float(1'u64 shl 53)
    var indexedCases = 0
    for n in [0, 1, 63, 64, 65, 255, 256, 257, 512, 2100, 5000]:
      for shape in 0..<5:
        for scale in [1e-100, 1.0, 1e100]:
          var points: seq[Vec3] = @[]
          for i in 0..<n:
            let a = random()
            let b = random()
            let c = random()
            let p =
              case shape
              of 0: vec3(0.0, a * 100.0, b * 100.0)
              of 1: vec3(a * 0.1, b * 100.0, c * 100.0)
              of 2: vec3(a * 100.0, b * 100.0, c * 100.0)
              of 3: vec3(a, b + float(i mod 8) * 4.0, c)
              else: vec3(float(i mod 7), float(i mod 5), 0.0)
            let pScaled = p * scale
            points.add(pScaled)
            if i mod 11 == 0:
              points.add(pScaled)
          discard checkWeld(points, scale)
          if weldRemap(points, scale).indexedAt.isSome:
            inc indexedCases
          reverse(points)
          discard checkWeld(points, scale)
          if weldRemap(points, scale).indexedAt.isSome:
            inc indexedCases
    check indexedCases > 0

  test "cleanup keeps actual corner attributes and mesh metadata":
    let points = @[
      Vec3Zero,
      vec3(0.05, 0.0, 0.0),
      vec3(3.0, 0.0, 0.0),
      vec3(0.0, 3.0, 0.0),
      vec3(1.5, 0.0, 0.0),
    ]
    for before in [0, 64, 2048]:
      var m = newPolyMesh()
      m.verts = padded(points, before, if before == 0: points.len else: 300)
      m.materials = @[
        defaultMaterial(),
        material(
          "weld-contract",
          [0.2'f32, 0.4'f32, 0.6'f32, 0.8'f32],
          metallic = 0.3'f32,
          roughness = 0.7'f32,
          emissive = [0.1'f32, 0.3'f32, 0.5'f32],
          emissiveStrength = 2.0'f32,
          transmission = 0.6'f32,
          ior = 1.4'f32,
          doubleSided = true,
        ),
      ]
      m.smoothAngleDeg = some(17.5)
      m.weightedNormals = false
      m.pivot = some(Pivot(kind: pkPoint, point: [2.0, 3.0, 4.0]))
      m.surfaces = @[plane(Vec3Zero, Vec3Z)]
      m.nextLineage = 9876
      var face = newFace(@[before, before + 1, before + 2, before + 3, before], 42, 17)
        .withTag("front")
        .withTag("custom")
      face.matId = 1
      face.surface = some(newSurfaceRef(0'u32, false))
      for i in 0..<5:
        face.uvs.add([float32(i) + 0.25'f32, -float32(i)])
        face.colors.add([float32(i) / 8.0'f32, 0.25'f32, 0.75'f32, 0.5'f32])
      var malformed = face
      malformed.uvs = @[[9.0'f32, 8.0'f32]]
      malformed.colors = @[
        [0.1'f32, 0.2'f32, 0.3'f32, 0.4'f32],
        [0.1'f32, 0.2'f32, 0.3'f32, 0.4'f32],
      ]
      m.faces = @[
        face,
        malformed,
        newFace(@[before, before + 1, before + 2], 43, 18),
        newFace(@[before, before + 4, before + 2], 44, 19),
      ]
      let saved = m
      discard checkWeld(m.verts, 0.1)
      m.weldAndClean(0.1)
      assertVertexBits(m.verts, @[points[0], points[3], points[2]])
      check m.faces.len == 2
      for actual in m.faces:
        check actual.verts == @[0, 2, 1]
        check actual.matId == 1
        check actual.tags == face.tags
        check actual.lineage == 42
        check actual.opId == 17
        check actual.surface == face.surface
      let uvBits = proc(uvs: seq[array[2, float32]]): seq[array[2, uint32]] =
        for v in uvs:
          result.add([cast[uint32](v[0]), cast[uint32](v[1])])
      let colorBits = proc(colors: seq[array[4, float32]]): seq[array[4, uint32]] =
        for v in colors:
          result.add([
            cast[uint32](v[0]), cast[uint32](v[1]), cast[uint32](v[2]), cast[uint32](v[3]),
          ])
      check uvBits(m.faces[0].uvs) == uvBits(@[face.uvs[0], face.uvs[2], face.uvs[3]])
      check colorBits(m.faces[0].colors) ==
        colorBits(@[face.colors[0], face.colors[2], face.colors[3]])
      check uvBits(m.faces[1].uvs) == uvBits(malformed.uvs)
      check colorBits(m.faces[1].colors) == colorBits(malformed.colors)
      check m.materials == saved.materials
      check m.smoothAngleDeg == saved.smoothAngleDeg
      check m.weightedNormals == saved.weightedNormals
      check m.pivot == saved.pivot
      check m.surfaces == saved.surfaces
      check m.nextLineage == saved.nextLineage

  test "moderate or cheap searches do not pay for an index":
    for reps in [255, 256, 257, 2047]:
      let points = padded(@[], reps, reps)
      discard checkWeld(points, 1.0)
      let actual = weldRemap(points, 1.0)
      check actual.indexAttempts == 0
      check actual.indexedAt.isNone
    var cheapSearches: seq[Vec3] = @[]
    for i in 0..<512:
      cheapSearches.add(vec3(float(i div 64) * 2.0, float(i mod 64) * 4.0, 0.0))
    let zeroes = newSeq[Vec3](512)
    for points in [cheapSearches, zeroes]:
      discard checkWeld(points, 1.0)
      let actual = weldRemap(points, 1.0)
      check actual.indexAttempts == 0
      check actual.indexedAt.isNone

  test "long x separated searches never activate the index":
    var points: seq[Vec3] = @[]
    for i in 0..<3000:
      points.add(vec3(float(i), 0.0, 0.0))
    discard checkWeld(points, 1e-6)
    let actual = weldRemap(points, 1e-6)
    check actual.indexAttempts == 0
    check actual.indexedAt.isNone

  test "index unsafe domain keeps the full legacy scan":
    var points: seq[Vec3] = @[]
    for i in 0..<100:
      points.add(vec3(2.0 * float(i), 0.0, 0.0))
    for i in 0..<2100:
      points.add(vec3(200.0, 2.0 * float(i), 0.0))
    discard checkWeld(points, 0.0)
    let actual = weldRemap(points, 0.0)
    check actual.indexAttempts == 1
    check actual.indexedAt.isNone

  test "a long unsuccessful search activates the index once":
    for reps in [2048, 2049, 4096]:
      let points = padded(@[], reps, reps)
      discard checkWeld(points, 1.0)
      let actual = weldRemap(points, 1.0)
      check actual.indexAttempts == (if reps > 2048: 1 else: 0)
      check actual.indexedAt == (if reps > 2048: some(2048) else: none(int))

  test "activated index uses seeded and new representatives":
    let a = vec3(0.0, -0.6, 0.0)
    let b = vec3(0.0, 0.6, 0.0)
    for (point, representative) in [
      (vec3(0.1, -0.5, 0.0), 2048),
      (vec3(0.1, -0.3, 0.0), 2049),
    ]:
      let points = padded(@[a, b, point], 2048, 2051)
      for _ in 0..<8:
        discard checkWeld(points, 1.0)
        let actual = weldRemap(points, 1.0)
        check actual.indexAttempts == 1
        check actual.indexedAt == some(2048)
        check actual.remap[2050] == representative
    let points = padded(@[Vec3Zero, vec3(1.01, 0.0, 0.0)], 2048, 2100)
    let actual = weldRemap(points, 1.0)
    check actual.indexedAt == some(2048)
    check actual.remap[2048] != actual.remap[2049]
    discard checkWeld(points, 1.0)

  test "per cell x break and emitted x window keep older representatives out":
    let points = @[
      Vec3Zero,
      vec3(3.0, 0.0, 0.0),
      vec3(4.5, 4.0, 0.0),
      vec3(5.0, 0.0, 0.0),
      vec3(10.0, 0.0, 0.0),
    ]
    let input = padded(points, 2048, 2100)
    let (_, remap) = checkWeld(input, 1.0)
    let actual = weldRemap(input, 1.0)
    check actual.indexedAt == some(2048)
    check remap[2048] == 2048
    check remap[2049] == 2049
    check remap[2050] == 2050
    check remap[2051] == 2051
    check remap[2052] == 2052

  test "unsafe domain is validated once including future points":
    for tol in [0.0, 1e-200, 1e-160, NaN]:
      let points = padded(@[], 2100, 2100)
      discard checkWeld(points, tol)
      let actual = weldRemap(points, tol)
      check actual.indexAttempts == 1
      check actual.indexedAt.isNone
    for tol in [-1.0, 1e200, Inf, NegInf]:
      check initWeldIndex(@[Vec3Zero], tol, @[]).isNone
      discard checkWeld(padded(@[], 2100, 2100), tol)
    let beyond = cast[float](cast[uint64](pow(2.0, 42.0)) + 1)
    for value in [beyond, -beyond, 1e300, Inf, NaN]:
      for axis in 0..<3:
        if axis == 0 and value.isFinite:
          continue
        var points = padded(@[], 2100, 2100)
        var coords = [1e6, 0.0, 0.0]
        coords[axis] = value
        points.add(fromArray(coords))
        discard checkWeld(points, 1.0)
        let actual = weldRemap(points, 1.0)
        check actual.indexAttempts == 1
        check actual.indexedAt.isNone

  test "numerical fixtures really use the index when safe":
    let rounded = @[vec3(0.0, -pow(2.0, -54.0), 0.0), Vec3Y]
    for before in [64, 2048]:
      let actual = weldRemap(padded(rounded, before, 300), 1.0)
      check actual.indexedAt == (if before == 2048: some(2048) else: none(int))
      check actual.remap[before] == actual.remap[before + 1]
    for tol in [sqrt(2.2250738585072014e-308), 1e-100, 1.0, 1e100, 1e150]:
      var points: seq[Vec3] = @[]
      for i in 0..<2100:
        points.add(vec3(0.0, float(i) * 8.0 * tol, 0.0))
      let actual = weldRemap(points, tol)
      check actual.indexedAt == some(2048)
    for sign in [-1.0, 1.0]:
      let bound = sign * pow(2.0, 42.0)
      var points = padded(@[], 2048, 2048)
      points.add(@[vec3(0.0, bound, bound), vec3(0.125, bound, bound)])
      discard checkWeld(points, 1.0)
      let actual = weldRemap(points, 1.0)
      check actual.indexedAt.isSome
      check actual.remap[2048] == actual.remap[2049]

  test "empty input preserves early return":
    discard checkWeld(@[], 1.0)
    var m = newPolyMesh()
    m.faces.add(newFace(@[0, 1, 2], 7, 9))
    m.weldAndClean(1.0)
    check m.verts.len == 0
    check m.faces.len == 1
    check m.faces[0].verts == @[0, 1, 2]
