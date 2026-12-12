## Scene lint adapter: per-part findings and assembly contacts.

import std/[json, tables, unittest]

import builderbadger/cli/[lint, scenestate]
import builderbadger/core/[instancing, invariants, mesh, primitives, spatial, vecmath]

proc partsOf(meshes: openArray[(string, PolyMesh)]): OrderedTable[string, PolyMesh] =
  result = initOrderedTable[string, PolyMesh]()
  for (name, m) in meshes:
    result[name] = m

suite "CLI lint":
  test "single box is clean":
    var opts = defaultLintOptions()
    let rep = lintScene(partsOf([("a", makeBox(1, 1, 1, 1))]), @[], opts)
    check rep.clean
    check rep.findings.len == 0
    check rep.contacts.len == 0

  test "raw box is advisory INFO":
    var opts = defaultLintOptions()
    opts.includeRawBox = true
    let rep = lintScene(partsOf([("a", makeBox(1, 1, 1, 1))]), @[], opts)
    check not rep.clean # `clean` is findings.is_empty(), INFO included
    check rep.findings.len == 1
    check rep.findings[0].code == "RAW_BOX"
    check rep.findings[0].severity == lsInfo

  test "far apart boxes are DISJOINT when requested":
    var b = makeBox(1, 1, 1, 2)
    b.translate(vec3(5, 0, 0))
    var opts = defaultLintOptions()
    let rep1 = lintScene(partsOf([("a", makeBox(1, 1, 1, 1)), ("b", b)]), @[], opts)
    check rep1.contacts.len == 0
    opts.reportDisjoint = true
    let rep2 = lintScene(partsOf([("a", makeBox(1, 1, 1, 1)), ("b", b)]), @[], opts)
    check rep2.contacts.len == 1
    check rep2.contacts[0].a == "a"
    check rep2.contacts[0].b == "b"
    check rep2.contacts[0].kind == ckDisjoint

  test "overlapping boxes are INTERSECTING":
    var m2 = makeBox(1, 1, 1, 2)
    m2.translate(vec3(0.2, 0.2, 0.2))
    let rep = lintScene(partsOf([("a", makeBox(1, 1, 1, 1)), ("b", m2)]), @[], defaultLintOptions())
    check not rep.clean
    check rep.contacts.len == 1
    check rep.contacts[0].kind == ckIntersecting
    var sawIntersection = false
    for f in rep.findings:
      if f.code == "PART_INTERSECTION":
        sawIntersection = true
    check sawIntersection

  test "flush contact has no finding":
    var b = makeBox(1, 1, 1, 2)
    b.translate(vec3(0, 0, 1)) # top of a touches bottom of b
    let rep = lintScene(partsOf([("a", makeBox(1, 1, 1, 1)), ("b", b)]), @[], defaultLintOptions())
    check rep.contacts.len == 1
    check rep.contacts[0].kind == ckFlushContact
    check rep.clean

  test "grazing gap is flagged":
    var b = makeBox(1, 1, 1, 2)
    b.translate(vec3(1.00001, 0, 0))
    let rep = lintScene(partsOf([("a", makeBox(1, 1, 1, 1)), ("b", b)]), @[], defaultLintOptions())
    check rep.contacts.len == 1
    check rep.contacts[0].kind == ckNearGap
    check rep.contacts[0].minDistance > 0.0
    var sawGap = false
    for f in rep.findings:
      if f.code == "GRAZING_GAP":
        sawGap = true
    check sawGap

  test "instance contacts are classified":
    let proto = makeBox(1, 1, 1, 2)
    let insts = @[
      InstanceEntry(
        protoName: "q", name: "q_0", mesh: proto, trs: fromTranslation(vec3(0.2, 0.2, 0.2))
      )
    ]
    let rep = lintScene(
      partsOf([("a", makeBox(1, 1, 1, 1))]), insts, defaultLintOptions()
    )
    check rep.contacts.len == 1
    check rep.contacts[0].a == "a"
    check rep.contacts[0].b == "q_0"
    check rep.contacts[0].kind == ckIntersecting

  test "disjoint instance needs --report-disjoint":
    let proto = makeBox(1, 1, 1, 2)
    let insts = @[
      InstanceEntry(
        protoName: "q", name: "q_0", mesh: proto, trs: fromTranslation(vec3(20, 0, 0))
      )
    ]
    let plain = lintScene(
      partsOf([("a", makeBox(1, 1, 1, 1))]), insts, defaultLintOptions()
    )
    check plain.contacts.len == 0
    var opts = defaultLintOptions()
    opts.reportDisjoint = true
    let reported = lintScene(partsOf([("a", makeBox(1, 1, 1, 1))]), insts, opts)
    check reported.contacts.len == 1
    check reported.contacts[0].kind == ckDisjoint

  test "JSON shape matches serde":
    var opts = defaultLintOptions()
    opts.includeRawBox = true
    let rep = lintScene(partsOf([("a", makeBox(1, 1, 1, 1))]), @[], opts)
    let node = lintJson(rep)
    check not node["clean"].getBool
    check node["findings"][0]["severity"].getStr == "info"
    check node["findings"][0]["code"].getStr == "RAW_BOX"
    check node["findings"][0]["part"].getStr == "a"
    check node["contacts"].len == 0

  test "invalid solid finding":
    # A single triangle is an open sheet: not a valid solid.
    var m = newPolyMesh()
    discard m.addVert(vec3(0, 0, 0))
    discard m.addVert(vec3(1, 0, 0))
    discard m.addVert(vec3(0, 1, 0))
    discard m.addFace(@[0, 1, 2], 0)
    let rep = lintScene(partsOf([("sheet", m)]), @[], defaultLintOptions())
    check not rep.clean
    check rep.findings[0].code == "INVALID_SOLID"
