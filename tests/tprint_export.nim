## 3MF/STEP export: Deflate round-trip, ZIP structure, slicer metadata.
##
## Ported from `drawingbadger-print/src/export_3mf.rs` tests, including an
## independent RFC-1951 inflate + ZIP parser for verification.

import std/[json, options, sequtils, strutils, tables, unittest]

import builderbadger/core/[mesh, primitives, selector, vecmath]
import builderbadger/print/[errors, export_3mf, profiles, units]

# ---------------------------------------------------------------------------
# Independent inflate (stored/fixed/dynamic) for verification
# ---------------------------------------------------------------------------

type
  BitReader = object
    data: seq[byte]
    bytePos: int
    bitbuf: uint64
    bitcnt: int

proc ensureBits(r: var BitReader, n: int) =
  while r.bitcnt < n and r.bytePos < r.data.len:
    r.bitbuf = r.bitbuf or (uint64(r.data[r.bytePos]) shl r.bitcnt)
    inc r.bytePos
    r.bitcnt += 8

proc readBits(r: var BitReader, n: int): uint32 =
  r.ensureBits(n)
  doAssert r.bitcnt >= n
  result = uint32(r.bitbuf and (if n == 32: high(uint32) else:
    uint32((1'u64 shl n) - 1)))
  r.bitbuf = r.bitbuf shr n
  r.bitcnt -= n

proc alignByte(r: var BitReader) =
  let skip = r.bitcnt mod 8
  if skip > 0:
    r.bitbuf = r.bitbuf shr skip
    r.bitcnt -= skip

type
  HuffTree = object
    table: Table[(int, int), int]
    maxLen: int

proc fromLengths(lens: seq[int]): HuffTree =
  var maxLen = 0
  for l in lens:
    if l > maxLen:
      maxLen = l
  var blCount = newSeq[int](maxLen + 1)
  for l in lens:
    if l > 0:
      inc blCount[l]
  var code = 0
  var nextCode = newSeq[int](maxLen + 1)
  for bits in 1..maxLen:
    code = (code + blCount[bits - 1]) shl 1
    nextCode[bits] = code
  result.table = initTable[(int, int), int]()
  result.maxLen = maxLen
  for i, l in lens:
    if l > 0:
      result.table[(l, nextCode[l])] = i
      inc nextCode[l]

proc decodeSym(r: var BitReader, tree: HuffTree): int =
  var code = 0
  for length in 1..tree.maxLen:
    code = (code shl 1) or int(r.readBits(1))
    if tree.table.hasKey((length, code)):
      return tree.table[(length, code)]
  doAssert false, "invalid Huffman symbol"
  0

const
  tLenBase = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35,
    43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258]
  tLenExtra = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3,
    4, 4, 4, 4, 5, 5, 5, 5, 0]
  tDistBase = [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
    257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289,
    16385, 24577]

proc inflateRfc1951(comp: seq[byte]): seq[byte] =
  const distExtra: array[30, int] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10,
    10, 11, 11, 12, 12, 13, 13]
  const clOrderT: array[19, int] = [
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15]
  var r = BitReader(data: comp, bytePos: 0, bitbuf: 0, bitcnt: 0)
  var outp: seq[byte] = @[]
  while true:
    let bfinal = r.readBits(1)
    let btype = r.readBits(2)
    if btype == 0:
      r.alignByte()
      let len = int(r.readBits(8)) or (int(r.readBits(8)) shl 8)
      let nlen = int(r.readBits(8)) or (int(r.readBits(8)) shl 8)
      doAssert len == (not nlen and 0xFFFF)
      for _ in 0..<len:
        outp.add(byte(r.readBits(8)))
    elif btype == 1 or btype == 2:
      var litTree: HuffTree
      var distTree: HuffTree
      if btype == 1:
        var ll = newSeq[int](288)
        for i in 0..143:
          ll[i] = 8
        for i in 144..255:
          ll[i] = 9
        for i in 256..279:
          ll[i] = 7
        for i in 280..287:
          ll[i] = 8
        let dl = newSeqWith(32, 5)
        litTree = fromLengths(ll)
        distTree = fromLengths(dl)
      else:
        let hlit = int(r.readBits(5)) + 257
        let hdist = int(r.readBits(5)) + 1
        let hclen = int(r.readBits(4)) + 4
        var clLens = newSeq[int](19)
        for i in 0..<hclen:
          clLens[clOrderT[i]] = int(r.readBits(3))
        let clTree = fromLengths(clLens)
        let total = hlit + hdist
        var combined: seq[int] = @[]
        while combined.len < total:
          let sym = decodeSym(r, clTree)
          if sym <= 15:
            combined.add(sym)
          elif sym == 16:
            let prev = combined[^1]
            let rep = int(r.readBits(2)) + 3
            for _ in 0..<rep:
              combined.add(prev)
          elif sym == 17:
            let rep = int(r.readBits(3)) + 3
            for _ in 0..<rep:
              combined.add(0)
          elif sym == 18:
            let rep = int(r.readBits(7)) + 11
            for _ in 0..<rep:
              combined.add(0)
          else:
            doAssert false
        litTree = fromLengths(combined[0..<hlit])
        distTree = fromLengths(combined[hlit..^1])
      while true:
        let sym = decodeSym(r, litTree)
        if sym < 256:
          outp.add(byte(sym))
        elif sym == 256:
          break
        else:
          let li = sym - 257
          let length = tLenBase[li] + int(r.readBits(tLenExtra[li]))
          let dsym = decodeSym(r, distTree)
          let dist = tDistBase[dsym] + int(r.readBits(distExtra[dsym]))
          for _ in 0..<length:
            outp.add(outp[outp.len - dist])
    else:
      doAssert false, "invalid BTYPE"
    if bfinal == 1:
      break
  outp

func testBytes(s: string): seq[byte] =
  result = newSeq[byte](s.len)
  for i, ch in s:
    result[i] = byte(ord(ch))

func bytesToText(b: seq[byte]): string =
  result = newString(b.len)
  for i, x in b:
    result[i] = char(x)

type
  ZipEntryMeta = object
    name: string
    zipMethodFlag: int
    dosDate: int
    crc: uint32
    compSize: int
    uncompSize: int
    data: seq[byte]

proc readU16Le(b: seq[byte], off: int): int =
  int(b[off]) or (int(b[off + 1]) shl 8)

proc readU32LeT(b: seq[byte], off: int): uint32 =
  uint32(b[off]) or (uint32(b[off + 1]) shl 8) or
    (uint32(b[off + 2]) shl 16) or (uint32(b[off + 3]) shl 24)

proc parseZip(zip: seq[byte]): Table[string, ZipEntryMeta] =
  var eocdOff = -1
  for i in countdown(zip.len - 4, 0):
    if readU32LeT(zip, i) == 0x06054B50'u32:
      eocdOff = i
      break
  doAssert eocdOff >= 0
  let total = readU16Le(zip, eocdOff + 10)
  var p = int(readU32LeT(zip, eocdOff + 16))
  result = initTable[string, ZipEntryMeta]()
  for _ in 0..<total:
    doAssert readU32LeT(zip, p) == 0x02014B50'u32
    let zipMethodFlag = readU16Le(zip, p + 10)
    let dosDate = readU16Le(zip, p + 14)
    let crc = readU32LeT(zip, p + 16)
    let compSize = int(readU32LeT(zip, p + 20))
    let uncompSize = int(readU32LeT(zip, p + 24))
    let nameLen = readU16Le(zip, p + 28)
    let extraLen = readU16Le(zip, p + 30)
    let commentLen = readU16Le(zip, p + 32)
    let lfhOff = int(readU32LeT(zip, p + 42))
    let name = bytesToText(zip[p + 46..<p + 46 + nameLen])
    doAssert readU32LeT(zip, lfhOff) == 0x04034B50'u32
    let lNameLen = readU16Le(zip, lfhOff + 26)
    let lExtraLen = readU16Le(zip, lfhOff + 28)
    let dataStart = lfhOff + 30 + lNameLen + lExtraLen
    let compBytes = zip[dataStart..<dataStart + compSize]
    let uncomp =
      if zipMethodFlag == 8: inflateRfc1951(compBytes) else: compBytes
    doAssert uncomp.len == uncompSize
    result[name] = ZipEntryMeta(
      name: name, zipMethodFlag: zipMethodFlag, dosDate: dosDate, crc: crc,
      compSize: compSize, uncompSize: uncompSize, data: uncomp)
    p += 46 + nameLen + extraLen + commentLen

suite "export_3mf":
  test "deflate roundtrip and compression":
    check inflateRfc1951(deflateRfc1951(@[])) == newSeq[byte]()
    check inflateRfc1951(deflateRfc1951(testBytes("Z"))) ==
      testBytes("Z")
    var bigXml = ""
    for i in 0..<3500:
      bigXml.add("<triangle v1=\"" & $(i mod 120) & "\" v2=\"" &
        $((i + 1) mod 120) & "\" v3=\"" & $((i + 2) mod 120) & "\"/>")
    check bigXml.len > 100_000
    let comp = deflateRfc1951(testBytes(bigXml))
    check bigXml.len >= comp.len * 5
    check inflateRfc1951(comp) == testBytes(bigXml)
    var state: uint64 = 0x123456789ABCDEF0'u64
    var randBytes = newSeq[byte](40_000)
    for i in 0..<randBytes.len:
      state = state xor (state shl 13)
      state = state xor (state shr 7)
      state = state xor (state shl 17)
      randBytes[i] = byte(state and 0xFF)
    let cRand = deflateRfc1951(randBytes)
    check cRand.len <= randBytes.len + 32
    check inflateRfc1951(cRand) == randBytes

  test "zip headers and 3mf entries":
    var b = makeBox(20.0, 20.0, 20.0, 1)
    b.translate(vec3(0.0, 0.0, 10.0))
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    let bytes = export3mfBytes(b, printer, mat,
      defaultExport3mfOptions())
    let entries = parseZip(bytes)
    check entries.len == 8
    for expected in ["[Content_Types].xml", "_rels/.rels",
        "3D/3dmodel.model", "Metadata/model_settings.config",
        "Metadata/project_settings.config", "Metadata/plate_1.json",
        "Metadata/Slic3r_PE_model.config", "Metadata/plate_1.png"]:
      check entries.hasKey(expected)
      let e = entries[expected]
      check e.zipMethodFlag == 8
      check e.dosDate != 0
      check e.uncompSize > 0
      check e.compSize > 0

  test "3mf unit scaling and namespaces":
    var meterBox = makeBox(0.04, 0.03, 0.02, 1)
    meterBox.translate(vec3(0.0, 0.0, 0.01))
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    var opts = defaultExport3mfOptions()
    opts.scaleToMm = 1000.0
    let bytes = export3mfBytes(meterBox, printer, mat, opts)
    let entries = parseZip(bytes)
    let model = bytesToText(entries["3D/3dmodel.model"].data)
    check model.contains("unit=\"millimeter\"")
    check model.contains(
      "http://schemas.microsoft.com/3dmanufacturing/material/2015/05")
    check model.contains("<basematerials id=\"1\">")
    check model.contains("<m:colorgroup id=\"2\">")
    check model.contains("x=\"20.000000\"")
    check model.contains("y=\"15.000000\"")
    check model.contains("z=\"20.000000\"")
    let ct = bytesToText(entries["[Content_Types].xml"].data)
    check ct.contains("Extension=\"png\"")
    check ct.contains("Extension=\"config\"")
    check ct.contains("Extension=\"json\"")
    let rels = bytesToText(entries["_rels/.rels"].data)
    check rels.contains("/3D/3dmodel.model")
    check rels.contains("/Metadata/plate_1.png")

  test "multi-material submeshes and slicer metadata":
    var m = makeBox(20.0, 20.0, 20.0, 1)
    m.translate(vec3(0.0, 0.0, 10.0))
    m.assignMaterial(material("base & mat",
      [0.8'f32, 0.2'f32, 0.2'f32, 1.0'f32]), none(string))
    m.assignMaterial(material("top <accent>",
      [0.2'f32, 0.8'f32, 0.3'f32, 1.0'f32]), some("top"))
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    var opts = defaultExport3mfOptions()
    opts.partName = "a & b <1> \"test\""
    let bytes = export3mfBytes(m, printer, mat, opts)
    let entries = parseZip(bytes)
    let model = bytesToText(entries["3D/3dmodel.model"].data)
    check model.contains("a &amp; b &lt;1&gt; &quot;test&quot;")
    check model.contains("base &amp; mat")
    check model.contains("top &lt;accent&gt;")
    check model.contains("pindex=\"0\"")
    check model.contains("pindex=\"1\"")
    check model.contains("<components>")
    let ms = bytesToText(entries["Metadata/model_settings.config"].data)
    check ms.contains("key=\"extruder\" value=\"1\"")
    check ms.contains("key=\"extruder\" value=\"2\"")
    check ms.contains("subtype=\"normal_part\"")
    let prusa = bytesToText(
      entries["Metadata/Slic3r_PE_model.config"].data)
    check prusa.contains("firstid=\"0\" lastid=\"9\"")
    check prusa.contains("firstid=\"10\" lastid=\"11\"")
    let proj = parseJson(bytesToText(
      entries["Metadata/project_settings.config"].data))
    check proj["printer_id"].getStr == "bambu_p1s"
    check proj["filament_colour"].len == 2
    let plate = parseJson(bytesToText(
      entries["Metadata/plate_1.json"].data))
    check plate["plate_id"].getInt == 1
    check plate["printer_id"].getStr == "bambu_p1s"
    # serde_json::Value BTreeMap ordering: keys sorted in both payloads.
    check bytesToText(entries["Metadata/project_settings.config"].data)
      .startsWith("{\n  \"filament_colour\"")
    check bytesToText(entries["Metadata/plate_1.json"].data)
      .startsWith("{\n  \"bbox_max_mm\"")

  test "scene 3mf and thumbnail":
    var partA = makeBox(20.0, 20.0, 20.0, 1)
    partA.translate(vec3(-20.0, 0.0, 10.0))
    var partB = makeBox(15.0, 15.0, 10.0, 2)
    partB.translate(vec3(20.0, 0.0, 5.0))
    let parts = @[
      PrintPart(name: "body", mesh: partA,
        group: none(string)),
      PrintPart(name: "enforcer", mesh: partB,
        group: none(string)),
    ]
    let printer = getPrinter("prusa_mk4s").get
    let mat = getMaterial("PETG").get
    var opts = defaultExport3mfOptions()
    opts.modifierParts = @["enforcer"]
    let bytes = export3mfSceneBytes(parts, printer, mat, opts)
    let entries = parseZip(bytes)
    let model = bytesToText(entries["3D/3dmodel.model"].data)
    check model.contains("name=\"body\"")
    check model.contains("name=\"enforcer\"")
    let ms = bytesToText(entries["Metadata/model_settings.config"].data)
    check ms.contains("subtype=\"modifier_part\"")
    check ms.contains("subtype=\"normal_part\"")
    let prusa = bytesToText(
      entries["Metadata/Slic3r_PE_model.config"].data)
    check prusa.contains("value=\"ParameterModifier\"")
    check prusa.contains("value=\"ModelPart\"")
    let png = entries["Metadata/plate_1.png"].data
    check png[0] == byte(0x89) and png[1] == byte('P')
    check png[12] == byte('I') and png[13] == byte('H')
    let w = (int(png[16]) shl 24) or (int(png[17]) shl 16) or
      (int(png[18]) shl 8) or int(png[19])
    check w == 256

  test "step mm export and guards":
    var m = makeBox(40.0, 30.0, 20.0, 1)
    m.translate(vec3(0.0, 0.0, 10.0))
    let step = bytesToText(exportStepMmBytes(m))
    check step.startsWith("ISO-10303-21;")
    check step.contains("SI_UNIT(.MILLI.,.METRE.)")
    check step.contains("CLOSED_SHELL")
    check step.contains("MANIFOLD_SOLID_BREP")
    check step.contains("20.000000")
    check step.strip(leading = false, trailing = true).endsWith(
      "END-ISO-10303-21;")
    let meterBox = makeBox(0.04, 0.03, 0.02, 1)
    let scaledStep = bytesToText(
      exportStepScaledMmBytes(meterBox, 1000.0))
    check scaledStep.contains("20.000000")
    check scaledStep.contains("15.000000")
    let meterCyl = makeCylinder(0.01, 0.02, 32, 1)
    let cylStep = bytesToText(
      exportStepScaledMmBytes(meterCyl, 1000.0))
    check cylStep.contains("CYLINDRICAL_SURFACE")
    check cylStep.contains("CIRCLE")
    check cylStep.contains("10.00000000")
    expect InvalidMeshError:
      discard exportStepMmBytes(newPolyMesh())
    var nanMesh = m
    nanMesh.verts[0].x = NaN
    expect InvalidMeshError:
      discard exportStepMmBytes(nanMesh)
    var oobMesh = m
    discard oobMesh.addFace(@[0, 1, 999], 2, none(string))
    expect InvalidMeshError:
      discard exportStepMmBytes(oobMesh)
    expect InvalidUnitError:
      discard exportStepScaledMmBytes(m, 0.0)
    var overflowMesh = m
    overflowMesh.verts[0].x = 1e306
    expect InvalidMeshError:
      discard exportStepScaledMmBytes(overflowMesh, 1000.0)

  test "no thumbnail and zero-length edge":
    var m = makeBox(20.0, 20.0, 10.0, 1)
    m.translate(vec3(0.0, 0.0, 5.0))
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    var opts = defaultExport3mfOptions()
    opts.includeThumbnail = false
    let bytes = export3mfBytes(m, printer, mat, opts)
    let entries = parseZip(bytes)
    check entries.len == 7
    check not entries.hasKey("Metadata/plate_1.png")
    let rels = bytesToText(entries["_rels/.rels"].data)
    check not rels.contains("plate_1.png")
    var deg = makeBox(10.0, 10.0, 10.0, 1)
    let v0 = deg.faces[0].verts[0]
    let duplicate = deg.addVert(deg.verts[v0])
    deg.faces[0].verts =
      @[deg.faces[0].verts[0], duplicate] & deg.faces[0].verts[1..^1]
    let step = bytesToText(exportStepMmBytes(deg))
    check not step.contains(
      "DIRECTION('',(0.00000000,0.00000000,0.00000000))")
    check step.split("=EDGE_CURVE(").len - 1 == 12
    check step.split("=ADVANCED_FACE(").len - 1 == 6
    deg.faces.setLen(1)
    expect CatchableError:
      discard exportStepMmBytes(deg)

  test "3mf rejects huge and collinear meshes":
    let printer = getPrinter("bambu_p1s").get
    let mat = getMaterial("PLA").get
    let opts = defaultExport3mfOptions()
    var huge = newPolyMesh()
    let h0 = huge.addVert(vec3(0.0, 0.0, 0.0))
    let h1 = huge.addVert(vec3(1e308, 0.0, 0.0))
    let h2 = huge.addVert(vec3(0.0, 1e308, 0.0))
    discard huge.addFace(@[h0, h1, h2], 0, none(string))
    expect InvalidMeshError:
      discard export3mfBytes(huge, printer, mat, opts)
    var col = newPolyMesh()
    let c0 = col.addVert(vec3(0.0, 0.0, 0.0))
    let c1 = col.addVert(vec3(10.0, 0.0, 0.0))
    let c2 = col.addVert(vec3(20.0, 0.0, 0.0))
    discard col.addFace(@[c0, c1, c2], 0, none(string))
    expect InvalidMeshError:
      discard export3mfBytes(col, printer, mat, opts)
