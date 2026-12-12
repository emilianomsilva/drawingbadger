## Pure-Nim mm-scaled Deflate `.3mf` (with Bambu/Orca/Prusa slicer metadata
## and 256x256 studio thumbnail) and mm-scaled faceted AP214 `.step` export.
##
## Port of `drawingbadger-print/src/export_3mf.rs`, including the RFC-1951 Deflate
## compressor and the OPC ZIP writer. STEP bytes delegate to the core
## analytic exporter (`core/exporters.writeStepBytesWithUnit`).

import std/[algorithm, json, math, options, strutils, tables]

import ../core/[exporters, mesh, render, units, vecmath]
import ./[errors, profiles, units]

type
  Export3mfOptions* = object
    partName*: string
    scaleToMm*: float
    layerHeightMm*: Option[float]
    nozzleMm*: Option[float]
    modifierParts*: seq[string]
    includeThumbnail*: bool

func defaultExport3mfOptions*(): Export3mfOptions =
  Export3mfOptions(
    partName: "drawingbadger_part", scaleToMm: 1.0, layerHeightMm: none(float),
    nozzleMm: none(float), modifierParts: @[], includeThumbnail: true)

# ---------------------------------------------------------------------------
# Pure-Nim RFC-1951 Deflate compressor (32 KiB LZ77 + Dynamic/Fixed/Stored)
# ---------------------------------------------------------------------------

const
  windowSize = 32_768
  minMatch = 3
  maxMatch = 258
  hashBits = 15
  hashSize = 1 shl hashBits
  maxChain = 64
  blockMaxBytes = 32_768
  blockMaxTokens = 16_384

  lenBase: array[29, int] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59,
    67, 83, 99, 115, 131, 163, 195, 227, 258]
  lenExtra: array[29, int] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4,
    5, 5, 5, 5, 0]
  distBase: array[30, int] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385,
    513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577]
  distExtra: array[30, int] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10,
    11, 11, 12, 12, 13, 13]
  clOrder: array[19, int] = [
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15]

type
  LsbBitWriter = object
    buf: seq[byte]
    bitbuf: uint64
    bitcnt: int

  LzTokenKind = enum
    lzLiteral, lzMatch

  LzToken = object
    kind: LzTokenKind
    lit: byte
    length: int
    dist: int

proc newBitWriter(cap: int): LsbBitWriter =
  LsbBitWriter(buf: newSeqOfCap[byte](cap), bitbuf: 0, bitcnt: 0)

proc writeBitsLsb(w: var LsbBitWriter, val: uint32, n: int) =
  if n == 0:
    return
  let mask: uint32 = if n == 32: high(uint32) else: (1'u32 shl n) - 1
  w.bitbuf = w.bitbuf or (uint64(val and mask) shl w.bitcnt)
  w.bitcnt += n
  while w.bitcnt >= 8:
    w.buf.add(byte(w.bitbuf and 0xFF))
    w.bitbuf = w.bitbuf shr 8
    w.bitcnt -= 8

proc alignByte(w: var LsbBitWriter) =
  if w.bitcnt > 0:
    w.buf.add(byte(w.bitbuf and 0xFF))
    w.bitbuf = 0
    w.bitcnt = 0

proc writeStoredBlock(w: var LsbBitWriter, chunk: openArray[byte],
    isFinal: bool) =
  w.writeBitsLsb(if isFinal: 1'u32 else: 0'u32, 1)
  w.writeBitsLsb(0, 2)
  w.alignByte()
  let len = uint16(chunk.len)
  let nlen = not len
  w.buf.add(byte(len and 0xFF))
  w.buf.add(byte((len shr 8) and 0xFF))
  w.buf.add(byte(nlen and 0xFF))
  w.buf.add(byte((nlen shr 8) and 0xFF))
  for b in chunk:
    w.buf.add(b)

proc finishWriter(w: var LsbBitWriter): seq[byte] =
  w.alignByte()
  w.buf

func revBits(code: uint16, bits: int): uint16 =
  if bits == 0:
    return 0
  var c = code
  var r: uint16 = 0
  for i in 0..<bits:
    r = (r shl 1) or (c and 1)
    c = c shr 1
  r

func lenToCode(length: int): (int, int, uint32) =
  var i = 0
  while i + 1 < lenBase.len and lenBase[i + 1] <= length:
    inc i
  (257 + i, lenExtra[i], uint32(length - lenBase[i]))

func distToCode(dist: int): (int, int, uint32) =
  var i = 0
  while i + 1 < distBase.len and distBase[i + 1] <= dist:
    inc i
  (i, distExtra[i], uint32(dist - distBase[i]))

func fixedLitCodeAndBits(sym: int): (uint16, int) =
  if sym <= 143:
    (revBits(uint16(48 + sym), 8), 8)
  elif sym <= 255:
    (revBits(uint16(400 + (sym - 144)), 9), 9)
  elif sym <= 279:
    (revBits(uint16(sym - 256), 7), 7)
  else:
    (revBits(uint16(192 + (sym - 280)), 8), 8)

func fmaxU(a: uint64, b: uint64): uint64 =
  if a > b: a else: b

proc buildHuffmanLengths(freqs: seq[uint32], maxBits: int): seq[int] =
  let n = freqs.len
  var activeIndices: seq[int] = @[]
  for i in 0..<n:
    if freqs[i] > 0:
      activeIndices.add(i)
  if activeIndices.len == 0:
    return newSeq[int](n)
  if activeIndices.len == 1:
    var lens = newSeq[int](n)
    lens[activeIndices[0]] = 1
    return lens
  var scaled: seq[uint64] = @[]
  for idx in activeIndices:
    scaled.add(uint64(freqs[idx]))
  type HuffNode = object
    sym: int
    hasSym: bool
    left: int
    right: int
  for _ in 0..<64:
    var nodes: seq[HuffNode] = @[]
    var heap: seq[(uint64, int)] = @[]
    for k, f in scaled:
      let idx = nodes.len
      nodes.add(HuffNode(sym: activeIndices[k], hasSym: true,
        left: -1, right: -1))
      heap.add((fmaxU(f, 1), idx))
    proc popMin(heap: var seq[(uint64, int)]): (uint64, int) =
      var bestIdx = 0
      for i in 1..<heap.len:
        if heap[i][0] < heap[bestIdx][0] or
            (heap[i][0] == heap[bestIdx][0] and heap[i][1] < heap[bestIdx][1]):
          bestIdx = i
      result = heap[bestIdx]
      heap.delete(bestIdx)
    while heap.len > 1:
      let (f1, i1) = popMin(heap)
      let (f2, i2) = popMin(heap)
      let idx = nodes.len
      nodes.add(HuffNode(sym: -1, hasSym: false, left: i1, right: i2))
      heap.add((f1 + f2, idx))
    let root = popMin(heap)[1]
    var lens = newSeq[int](n)
    var stack: seq[(int, int)] = @[(root, 0)]
    var maxDepth = 0
    while stack.len > 0:
      let (ni, depth) = stack.pop()
      let node = nodes[ni]
      if node.hasSym:
        let d = max(depth, 1)
        lens[node.sym] = d
        if d > maxDepth:
          maxDepth = d
      else:
        stack.add((node.left, depth + 1))
        stack.add((node.right, depth + 1))
    if maxDepth <= maxBits:
      return lens
    for f in mitems(scaled):
      f = fmaxU(f shr 1, 1)
  var lens = newSeq[int](n)
  var bits = 0
  var p = 1
  var cnt = activeIndices.len
  while p < cnt:
    p = p shl 1
    inc bits
  if bits < 1:
    bits = 1
  if bits > maxBits:
    bits = maxBits
  for sym in activeIndices:
    lens[sym] = bits
  lens

proc assignCanonicalCodes(lens: seq[int]): seq[uint16] =
  var maxLen = 0
  for l in lens:
    if l > maxLen:
      maxLen = l
  var blCount = newSeq[uint32](maxLen + 1)
  for l in lens:
    if l > 0:
      inc blCount[l]
  var code: uint32 = 0
  var nextCode = newSeq[uint32](maxLen + 1)
  for bits in 1..maxLen:
    code = (code + blCount[bits - 1]) shl 1
    nextCode[bits] = code
  var codes = newSeq[uint16](lens.len)
  for i, l in lens:
    if l > 0:
      codes[i] = revBits(uint16(nextCode[l]), l)
      inc nextCode[l]
  codes

proc rleEncodeCodeLengths(
    lens: seq[int]
): seq[(int, int, uint32)] =
  var outToks: seq[(int, int, uint32)] = @[]
  var i = 0
  while i < lens.len:
    let v = lens[i]
    var run = 1
    while i + run < lens.len and lens[i + run] == v:
      inc run
    if v == 0:
      var rem = run
      while rem >= 3:
        if rem >= 11:
          let take = min(rem, 138)
          outToks.add((18, 7, uint32(take - 11)))
          rem -= take
        else:
          let take = min(rem, 10)
          outToks.add((17, 3, uint32(take - 3)))
          rem -= take
      for _ in 0..<rem:
        outToks.add((0, 0, 0'u32))
    else:
      outToks.add((v, 0, 0'u32))
      var rem = run - 1
      while rem >= 3:
        let take = min(rem, 6)
        outToks.add((16, 2, uint32(take - 3)))
        rem -= take
      for _ in 0..<rem:
        outToks.add((v, 0, 0'u32))
    i += run
  outToks

proc encodeBlock(w: var LsbBitWriter, raw: openArray[byte],
    tokens: seq[LzToken], isFinal: bool) =
  let padBits = (8 - ((w.bitcnt + 3) mod 8)) mod 8
  let storedBits = 3 + padBits + 32 + raw.len * 8
  var fixedBits = 3
  for tok in tokens:
    if tok.kind == lzLiteral:
      fixedBits += fixedLitCodeAndBits(int(tok.lit))[1]
    else:
      let (lsym, lextra, _) = lenToCode(tok.length)
      let (_, dextra, _) = distToCode(tok.dist)
      fixedBits += fixedLitCodeAndBits(lsym)[1] + lextra + 5 + dextra
  fixedBits += fixedLitCodeAndBits(256)[1]
  var litFreq = newSeq[uint32](286)
  var distFreq = newSeq[uint32](30)
  litFreq[256] = 1
  for tok in tokens:
    if tok.kind == lzLiteral:
      inc litFreq[int(tok.lit)]
    else:
      let (lsym, _, _) = lenToCode(tok.length)
      let (dsym, _, _) = distToCode(tok.dist)
      inc litFreq[lsym]
      inc distFreq[dsym]
  let litLens = buildHuffmanLengths(litFreq, 15)
  let distLens = buildHuffmanLengths(distFreq, 15)
  var hlitCount = 257
  for i in countdown(286, 257):
    if litLens[i - 1] > 0:
      hlitCount = i
      break
  var hdistCount = 1
  for i in countdown(30, 1):
    if distLens[i - 1] > 0:
      hdistCount = i
      break
  var combinedLens: seq[int] = @[]
  for i in 0..<hlitCount:
    combinedLens.add(litLens[i])
  for i in 0..<hdistCount:
    combinedLens.add(distLens[i])
  let rle = rleEncodeCodeLengths(combinedLens)
  var clFreq = newSeq[uint32](19)
  for (sym, _, _) in rle:
    inc clFreq[sym]
  let clLens = buildHuffmanLengths(clFreq, 7)
  var hclenCount = 19
  while hclenCount > 4 and clLens[clOrder[hclenCount - 1]] == 0:
    dec hclenCount
  var dynBits = 3 + 5 + 5 + 4 + 3 * hclenCount
  for (sym, extraBits, _) in rle:
    dynBits += clLens[sym] + extraBits
  for sym, f in litFreq:
    if f > 0:
      dynBits += int(f) * litLens[sym]
  for sym, f in distFreq:
    if f > 0:
      dynBits += int(f) * distLens[sym]
  for tok in tokens:
    if tok.kind == lzMatch:
      let (_, lextra, _) = lenToCode(tok.length)
      let (_, dextra, _) = distToCode(tok.dist)
      dynBits += lextra + dextra
  if storedBits <= fixedBits and storedBits <= dynBits:
    w.writeStoredBlock(raw, isFinal)
  elif fixedBits <= dynBits:
    w.writeBitsLsb(if isFinal: 1'u32 else: 0'u32, 1)
    w.writeBitsLsb(1, 2)
    for tok in tokens:
      if tok.kind == lzLiteral:
        let (code, bits) = fixedLitCodeAndBits(int(tok.lit))
        w.writeBitsLsb(uint32(code), bits)
      else:
        let (lsym, lextra, lval) = lenToCode(tok.length)
        let (lcode, lbits) = fixedLitCodeAndBits(lsym)
        w.writeBitsLsb(uint32(lcode), lbits)
        w.writeBitsLsb(lval, lextra)
        let (dsym, dextra, dval) = distToCode(tok.dist)
        w.writeBitsLsb(uint32(revBits(uint16(dsym), 5)), 5)
        w.writeBitsLsb(dval, dextra)
    let (eobCode, eobBits) = fixedLitCodeAndBits(256)
    w.writeBitsLsb(uint32(eobCode), eobBits)
  else:
    let litCodes = assignCanonicalCodes(litLens)
    let distCodes = assignCanonicalCodes(distLens)
    let clCodes = assignCanonicalCodes(clLens)
    w.writeBitsLsb(if isFinal: 1'u32 else: 0'u32, 1)
    w.writeBitsLsb(2, 2)
    w.writeBitsLsb(uint32(hlitCount - 257), 5)
    w.writeBitsLsb(uint32(hdistCount - 1), 5)
    w.writeBitsLsb(uint32(hclenCount - 4), 4)
    for i in 0..<hclenCount:
      w.writeBitsLsb(uint32(clLens[clOrder[i]]), 3)
    for (sym, extraBits, extraVal) in rle:
      w.writeBitsLsb(uint32(clCodes[sym]), clLens[sym])
      w.writeBitsLsb(extraVal, extraBits)
    for tok in tokens:
      if tok.kind == lzLiteral:
        let sym = int(tok.lit)
        w.writeBitsLsb(uint32(litCodes[sym]), litLens[sym])
      else:
        let (lsym, lextra, lval) = lenToCode(tok.length)
        w.writeBitsLsb(uint32(litCodes[lsym]), litLens[lsym])
        w.writeBitsLsb(lval, lextra)
        let (dsym, dextra, dval) = distToCode(tok.dist)
        w.writeBitsLsb(uint32(distCodes[dsym]), distLens[dsym])
        w.writeBitsLsb(dval, dextra)
    w.writeBitsLsb(uint32(litCodes[256]), litLens[256])

func hash3(data: openArray[byte], pos: int): int =
  (((int(data[pos]) shl 10) xor (int(data[pos + 1]) shl 5) xor
    int(data[pos + 2])) and (hashSize - 1))

proc findBestMatch(
    data: openArray[byte], pos: int, head: seq[int32],
    prev: seq[int32], minLen: int,
): (int, int) =
  if pos + minMatch > data.len:
    return (0, 0)
  let h = hash3(data, pos)
  var cand = head[h]
  var bestLen = max(minLen, minMatch - 1)
  var bestDist = 0
  let maxPossible = min(data.len - pos, maxMatch)
  var steps = 0
  while cand >= 0 and steps < maxChain:
    let cpos = int(cand)
    let dist = pos - cpos
    if dist == 0 or dist > windowSize:
      break
    if bestLen < maxPossible and
        data[cpos + bestLen] == data[pos + bestLen] and
        data[cpos] == data[pos] and data[cpos + 1] == data[pos + 1] and
        data[cpos + 2] == data[pos + 2]:
      var l = 3
      while l < maxPossible and data[cpos + l] == data[pos + l]:
        inc l
      if l > bestLen:
        bestLen = l
        bestDist = dist
        if bestLen == maxPossible:
          break
    cand = prev[cpos and (windowSize - 1)]
    inc steps
  if bestDist > 0 and bestLen >= minMatch:
    (bestLen, bestDist)
  else:
    (0, 0)

proc deflateRfc1951*(data: seq[byte]): seq[byte] =
  var w = newBitWriter(data.len div 2 + 64)
  if data.len == 0:
    w.writeStoredBlock(newSeq[byte](), true)
    return w.finishWriter()
  var head = newSeq[int32](hashSize)
  for h in mitems(head):
    h = -1
  var prev = newSeq[int32](windowSize)
  for p in mitems(prev):
    p = -1
  proc insertPos(pos: int, head: var seq[int32], prev: var seq[int32]) =
    if pos + minMatch <= data.len:
      let h = hash3(data, pos)
      prev[pos and (windowSize - 1)] = head[h]
      head[h] = int32(pos)
  var blockStart = 0
  var tokens: seq[LzToken] = @[]
  var pos = 0
  while pos < data.len:
    var (mlen, mdist) = findBestMatch(data, pos, head, prev, 0)
    if mlen >= minMatch and mlen < 64 and
        pos + 1 + minMatch <= data.len:
      insertPos(pos, head, prev)
      let (nextLen, nextDist) =
        findBestMatch(data, pos + 1, head, prev, mlen + 1)
      if nextLen > mlen + 1:
        tokens.add(LzToken(kind: lzLiteral, lit: data[pos]))
        pos += 1
        mlen = nextLen
        mdist = nextDist
      else:
        tokens.add(LzToken(kind: lzMatch, length: mlen, dist: mdist))
        let insEnd = min(pos + mlen, pos + 16)
        for ip in (pos + 1)..<insEnd:
          insertPos(ip, head, prev)
        pos += mlen
        if pos < data.len and
            (pos - blockStart >= blockMaxBytes or
              tokens.len >= blockMaxTokens):
          encodeBlock(w, data[blockStart..<pos], tokens, false)
          blockStart = pos
          tokens.setLen(0)
        continue
    else:
      insertPos(pos, head, prev)
    if mlen >= minMatch and mdist > 0:
      tokens.add(LzToken(kind: lzMatch, length: mlen, dist: mdist))
      let insEnd = min(pos + mlen, pos + 16)
      for ip in (pos + 1)..<insEnd:
        insertPos(ip, head, prev)
      pos += mlen
    else:
      tokens.add(LzToken(kind: lzLiteral, lit: data[pos]))
      pos += 1
    if pos < data.len and
        (pos - blockStart >= blockMaxBytes or
          tokens.len >= blockMaxTokens):
      encodeBlock(w, data[blockStart..<pos], tokens, false)
      blockStart = pos
      tokens.setLen(0)
  encodeBlock(w, data[blockStart..^1], tokens, true)
  w.finishWriter()

# ---------------------------------------------------------------------------
# OPC ZIP writer (CRC-32 + Deflate method = 8)
# ---------------------------------------------------------------------------

proc makeCrc32Table(): array[256, uint32] =
  for i in 0..<256:
    var crc = uint32(i)
    for _ in 0..<8:
      if (crc and 1) != 0:
        crc = (crc shr 1) xor 0xEDB88320'u32
      else:
        crc = crc shr 1
    result[i] = crc

const crc32Table = makeCrc32Table()

func zipCrc32(data: openArray[byte]): uint32 =
  var crc: uint32 = 0xFFFFFFFF'u32
  for b in data:
    crc = (crc shr 8) xor crc32Table[int((crc xor uint32(b)) and 0xFF)]
  not crc

proc addU16Le(buf: var seq[byte], v: uint16) =
  buf.add(byte(v and 0xFF))
  buf.add(byte((v shr 8) and 0xFF))

proc addU32Le(buf: var seq[byte], v: uint32) =
  buf.add(byte(v and 0xFF))
  buf.add(byte((v shr 8) and 0xFF))
  buf.add(byte((v shr 16) and 0xFF))
  buf.add(byte((v shr 24) and 0xFF))

proc writeZip*(entries: seq[(string, seq[byte])]): seq[byte] =
  if entries.len > int(high(uint16)):
    exportError("too many ZIP entries for standard 32-bit archive")
  var zip: seq[byte] = @[]
  var central: seq[byte] = @[]
  for (name, data) in entries:
    if name.len > int(high(uint16)):
      exportError("ZIP entry name too long: '" & name & "'")
    let comp = deflateRfc1951(data)
    let crc = zipCrc32(data)
    var flags: uint16 = 0x0000
    var isAscii = true
    for ch in name:
      if ord(ch) > 127:
        isAscii = false
        break
    if not isAscii:
      flags = 0x0800
    let zipMethod: uint16 = 8
    let dosTime: uint16 = 0x0000
    let dosDate: uint16 = 0x0021
    let localOff = uint32(zip.len)
    zip.addU32Le(0x04034B50'u32)
    zip.addU16Le(20)
    zip.addU16Le(flags)
    zip.addU16Le(zipMethod)
    zip.addU16Le(dosTime)
    zip.addU16Le(dosDate)
    zip.addU32Le(crc)
    zip.addU32Le(uint32(comp.len))
    zip.addU32Le(uint32(data.len))
    zip.addU16Le(uint16(name.len))
    zip.addU16Le(0)
    for ch in name:
      zip.add(byte(ord(ch)))
    for b in comp:
      zip.add(b)
    central.addU32Le(0x02014B50'u32)
    central.addU16Le(20)
    central.addU16Le(20)
    central.addU16Le(flags)
    central.addU16Le(zipMethod)
    central.addU16Le(dosTime)
    central.addU16Le(dosDate)
    central.addU32Le(crc)
    central.addU32Le(uint32(comp.len))
    central.addU32Le(uint32(data.len))
    central.addU16Le(uint16(name.len))
    central.addU16Le(0)
    central.addU16Le(0)
    central.addU16Le(0)
    central.addU16Le(0)
    central.addU32Le(0)
    central.addU32Le(localOff)
    for ch in name:
      central.add(byte(ord(ch)))
  let cdOff = uint32(zip.len)
  let cdLen = uint32(central.len)
  let nEntries = uint16(entries.len)
  for b in central:
    zip.add(b)
  zip.addU32Le(0x06054B50'u32)
  zip.addU16Le(0)
  zip.addU16Le(0)
  zip.addU16Le(nEntries)
  zip.addU16Le(nEntries)
  zip.addU32Le(cdLen)
  zip.addU32Le(cdOff)
  zip.addU16Le(0)
  zip

# ---------------------------------------------------------------------------
# 3MF document & slicer metadata export
# ---------------------------------------------------------------------------

proc validateMeshBounds(mesh: PolyMesh, label: string) =
  if mesh.verts.len == 0 or mesh.faces.len == 0:
    invalidMesh("cannot export empty mesh '" & label & "'")
  for v in mesh.verts:
    if not v.isFinite:
      invalidMesh("mesh '" & label &
        "' contains non-finite vertex coordinates")
  for f in mesh.faces:
    for vi in f.verts:
      if vi >= mesh.verts.len:
        invalidMesh("mesh '" & label &
          "' contains out-of-bounds vertex index")

func xmlEscape(s: string): string =
  result = ""
  for ch in s:
    case ch
    of '&': result.add("&amp;")
    of '<': result.add("&lt;")
    of '>': result.add("&gt;")
    of '"': result.add("&quot;")
    of '\'': result.add("&apos;")
    else: result.add(ch)

func rgbaU8(c: array[4, float32]): array[4, byte] =
  [byte(round(clamp(c[0], 0.0'f32, 1.0'f32) * 255.0'f32)),
   byte(round(clamp(c[1], 0.0'f32, 1.0'f32) * 255.0'f32)),
   byte(round(clamp(c[2], 0.0'f32, 1.0'f32) * 255.0'f32)),
   byte(round(clamp(c[3], 0.0'f32, 1.0'f32) * 255.0'f32))]

func hex2(b: byte): string =
  const hexDigits = "0123456789ABCDEF"
  var r = ""
  r.add(hexDigits[int(b) shr 4])
  r.add(hexDigits[int(b) and 0xF])
  r

func fmt6(v: float): string = formatFloat(v, ffDecimal, 6)
func fmt1(v: float): string = formatFloat(v, ffDecimal, 1)
func fmt2(v: float): string = formatFloat(v, ffDecimal, 2)

type
  SubMeshInfo = object
    subObjId: int
    name: string
    extruder1Based: int
    triStart: int
    triEnd: int
    isModifier: bool

  AssemblyInfo = object
    asmObjId: int
    partName: string
    bbox: Aabb
    areaMm2: float
    submeshes: seq[SubMeshInfo]

proc export3mfParts(
    parts: seq[(string, PolyMesh)], printer: PrinterProfile,
    material: MaterialProfile, options: Export3mfOptions,
): seq[byte] =
  if parts.len == 0:
    invalidMesh("cannot export empty scene to 3MF")
  for (name, mesh) in parts:
    validateMeshBounds(mesh, name)
    var areaMm2 = 0.0
    for fi in 0..<mesh.faces.len:
      areaMm2 += mesh.faceArea(fi)
    var hasValidFace = false
    for fi in 0..<mesh.faces.len:
      let fnrm = mesh.faceNormal(fi)
      if fnrm.isFinite and fnrm.lenSq >= 0.5 and
          mesh.faceArea(fi).isFinite:
        hasValidFace = true
        break
    if not hasValidFace or not areaMm2.isFinite or areaMm2 <= 0.0:
      invalidMesh("mesh '" & name &
        "' has no valid finite non-degenerate faces for 3MF export")
  var globalMats: seq[(string, array[4, byte])] = @[]
  var matLookup: Table[(string, array[4, byte]), int]
  var partSlotGroups: seq[Table[int, seq[int]]] = @[]
  let defaultRgba = rgbaU8(defaultMaterial().color)
  for (_, mesh) in parts:
    for m in mesh.materials:
      let key = (m.name, rgbaU8(m.color))
      if not matLookup.hasKey(key):
        matLookup[key] = globalMats.len
        globalMats.add(key)
    var groups: Table[int, seq[int]]
    for fi, f in mesh.faces:
      var mname: string
      var mrgba: array[4, byte]
      if mesh.materials.len == 0:
        mname = material.id
        mrgba = defaultRgba
      else:
        let idx = min(int(f.matId), mesh.materials.len - 1)
        let m = mesh.materials[idx]
        mname = m.name
        mrgba = rgbaU8(m.color)
      let key = (mname, mrgba)
      let slot =
        if matLookup.hasKey(key):
          matLookup[key]
        else:
          matLookup[key] = globalMats.len
          globalMats.add(key)
          globalMats.len - 1
      groups.mgetOrPut(slot, @[]).add(fi)
    partSlotGroups.add(groups)
  var modelXml = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" &
    "<model unit=\"millimeter\" xml:lang=\"en-US\" " &
    "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" " &
    "xmlns:m=\"http://schemas.microsoft.com/3dmanufacturing/material/2015/05\">" &
    "<metadata name=\"Application\">drawingbadger-print</metadata><resources>"
  modelXml.add("<basematerials id=\"1\">")
  for (mname, rgba) in globalMats:
    if rgba[3] == 255:
      modelXml.add("<base name=\"" & xmlEscape(mname) &
        "\" displaycolor=\"#" & hex2(rgba[0]) & hex2(rgba[1]) &
        hex2(rgba[2]) & "\"/>")
    else:
      modelXml.add("<base name=\"" & xmlEscape(mname) &
        "\" displaycolor=\"#" & hex2(rgba[0]) & hex2(rgba[1]) &
        hex2(rgba[2]) & hex2(rgba[3]) & "\"/>")
  modelXml.add("</basematerials>")
  modelXml.add("<m:colorgroup id=\"2\">")
  for (_, rgba) in globalMats:
    modelXml.add("<m:color color=\"#" & hex2(rgba[0]) & hex2(rgba[1]) &
      hex2(rgba[2]) & hex2(rgba[3]) & "\"/>")
  modelXml.add("</m:colorgroup>")
  let maxSlots = max(printer.multiMaterialSlots, 1)
  var nextObjId = 3
  var assemblies: seq[AssemblyInfo] = @[]
  for pi, (partName, mesh) in parts:
    let groups = partSlotGroups[pi]
    var submeshes: seq[SubMeshInfo] = @[]
    var triOffset = 0
    var isMod = false
    for mp in options.modifierParts:
      if mp == partName:
        isMod = true
        break
    var slotKeys: seq[int] = @[]
    for slot in groups.keys:
      slotKeys.add(slot)
    slotKeys.sort()
    for slot in slotKeys:
      let faceIndices = groups[slot]
      var remap = newSeq[int](mesh.verts.len)
      for r in mitems(remap):
        r = -1
      var subVerts: seq[Vec3] = @[]
      var subTris: seq[array[3, int]] = @[]
      for fi in faceIndices:
        for tri in mesh.triangulateFace(fi):
          var mapped: array[3, int]
          for ci in 0..<3:
            let vi = tri[ci]
            if remap[vi] == -1:
              remap[vi] = subVerts.len
              subVerts.add(mesh.verts[vi])
            mapped[ci] = remap[vi]
          subTris.add(mapped)
      if subTris.len == 0:
        continue
      let subObjId = nextObjId
      inc nextObjId
      modelXml.add("<object id=\"" & $subObjId &
        "\" type=\"model\" pid=\"1\" pindex=\"" & $slot &
        "\"><mesh><vertices>")
      for v in subVerts:
        modelXml.add("<vertex x=\"" & fmt6(v.x) & "\" y=\"" &
          fmt6(v.y) & "\" z=\"" & fmt6(v.z) & "\"/>")
      modelXml.add("</vertices><triangles>")
      for tri in subTris:
        modelXml.add("<triangle v1=\"" & $tri[0] & "\" v2=\"" &
          $tri[1] & "\" v3=\"" & $tri[2] & "\"/>")
      modelXml.add("</triangles></mesh></object>")
      let triCount = subTris.len
      submeshes.add(SubMeshInfo(
        subObjId: subObjId, name: partName & "_slot" & $(slot + 1),
        extruder1Based: (slot mod maxSlots) + 1,
        triStart: triOffset, triEnd: triOffset + triCount - 1,
        isModifier: isMod))
      triOffset += triCount
    if submeshes.len == 0:
      exportError("part '" & partName &
        "' produced zero triangles for 3MF export")
    let asmObjId = nextObjId
    inc nextObjId
    modelXml.add("<object id=\"" & $asmObjId &
      "\" type=\"model\" name=\"" & xmlEscape(partName) &
      "\"><components>")
    for sm in submeshes:
      modelXml.add("<component objectid=\"" & $sm.subObjId & "\"/>")
    modelXml.add("</components></object>")
    var areaMm2 = 0.0
    for fi in 0..<mesh.faces.len:
      areaMm2 += mesh.faceArea(fi)
    assemblies.add(AssemblyInfo(
      asmObjId: asmObjId, partName: partName, bbox: mesh.aabb,
      areaMm2: areaMm2, submeshes: submeshes))
  modelXml.add("</resources><build>")
  for asmInfo in assemblies:
    modelXml.add("<item objectid=\"" & $asmInfo.asmObjId & "\"/>")
  modelXml.add("</build></model>")
  let contentTypes =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" &
    "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">" &
    "<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>" &
    "<Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>" &
    "<Default Extension=\"png\" ContentType=\"image/png\"/>" &
    "<Default Extension=\"config\" ContentType=\"text/plain\"/>" &
    "<Default Extension=" & "\"json\" ContentType=\"application/json\"/>" &
    "</Types>"
  var rels = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" &
    "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">" &
    "<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" " &
    "Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>"
  if options.includeThumbnail:
    rels.add("<Relationship Target=\"/Metadata/plate_1.png\" Id=\"rel1\" " &
      "Type=\"http://schemas.openxmlformats.org/package/2006/relationships/metadata/thumbnail\"/>")
  rels.add("</Relationships>")
  var modelSettings =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?><config>"
  for asmInfo in assemblies:
    let firstExt =
      if asmInfo.submeshes.len > 0: asmInfo.submeshes[0].extruder1Based else: 1
    modelSettings.add("<object id=\"" & $asmInfo.asmObjId &
      "\"><metadata key=\"name\" value=\"" &
      xmlEscape(asmInfo.partName) &
      "\"/><metadata key=\"extruder\" value=\"" & $firstExt & "\"/>")
    for sm in asmInfo.submeshes:
      let subtype = if sm.isModifier: "modifier_part" else: "normal_part"
      modelSettings.add("<part id=\"" & $sm.subObjId &
        "\" subtype=\"" & subtype &
        "\"><metadata key=\"name\" value=\"" & xmlEscape(sm.name) &
        "\"/><metadata key=\"extruder\" value=\"" &
        $sm.extruder1Based & "\"/></part>")
    modelSettings.add("</object>")
  modelSettings.add("<plate><metadata key=\"plater_id\" value=\"1\"/>" &
    "<metadata key=\"plater_name\" value=\"\"/>")
  for asmInfo in assemblies:
    modelSettings.add("<model_instance><metadata key=\"object_id\" " &
      "value=\"" & $asmInfo.asmObjId &
      "\"/><metadata key=\"instance_id\" value=\"0\"/></model_instance>")
  modelSettings.add("</plate></config>")
  var prusaConfig =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?><config>"
  for asmInfo in assemblies:
    prusaConfig.add("<object id=\"" & $asmInfo.asmObjId &
      "\" instances_count=\"1\"><metadata type=\"object\" key=\"name\" " &
      "value=\"" & xmlEscape(asmInfo.partName) & "\"/>")
    for sm in asmInfo.submeshes:
      let vtype =
        if sm.isModifier: "ParameterModifier" else: "ModelPart"
      prusaConfig.add("<volume firstid=\"" & $sm.triStart &
        "\" lastid=\"" & $sm.triEnd &
        "\"><metadata type=\"volume\" key=\"name\" value=\"" &
        xmlEscape(sm.name) &
        "\"/><metadata type=\"volume\" key=\"extruder\" value=\"" &
        $sm.extruder1Based &
        "\"/><metadata type=\"volume\" key=\"volume_type\" value=\"" &
        vtype & "\"/></volume>")
    prusaConfig.add("</object>")
  prusaConfig.add("</config>")
  let nozzle = fmax(
    if options.nozzleMm.isSome: options.nozzleMm.get
    else: printer.defaultNozzleMm, 0.01)
  let layerH = fmax(
    if options.layerHeightMm.isSome: options.layerHeightMm.get
    else: printer.defaultLayerHeightMm, 0.01)
  let nozzleTemp =
    if material.nozzleTempC.isSome:
      int((material.nozzleTempC.get[0] + material.nozzleTempC.get[1]) div 2)
    else:
      0
  let bedTemp =
    if material.bedTempC.isSome:
      int((material.bedTempC.get[0] + material.bedTempC.get[1]) div 2)
    else:
      0
  var filamentColours: seq[string] = @[]
  for (_, rgba) in globalMats:
    filamentColours.add("#" & hex2(rgba[0]) & hex2(rgba[1]) & hex2(rgba[2]))
  var filamentTypes: seq[string] = @[]
  var filamentDensities: seq[string] = @[]
  for _ in globalMats:
    filamentTypes.add(material.id)
    filamentDensities.add(fmt2(material.densityGCm3))
  let bx = printer.buildVolumeMm[0]
  let by = printer.buildVolumeMm[1]
  let bz = printer.buildVolumeMm[2]
  var nozzleArr = newJArray()
  nozzleArr.add(%fmt2(nozzle))
  var printableArea = newJArray()
  printableArea.add(%"0x0")
  printableArea.add(%(fmt1(bx) & "x0"))
  printableArea.add(%(fmt1(bx) & "x" & fmt1(by)))
  printableArea.add(%("0x" & fmt1(by)))
  var fcArr = newJArray()
  for c in filamentColours:
    fcArr.add(%c)
  var ftArr = newJArray()
  for t in filamentTypes:
    ftArr.add(%t)
  var fdArr = newJArray()
  for d in filamentDensities:
    fdArr.add(%d)
  let projectSettingsJson = %*{
    "printer_model": printer.name,
    "printer_id": printer.id,
    "nozzle_diameter": nozzleArr,
    "layer_height": fmt2(layerH),
    "initial_layer_print_height": fmt2(layerH),
    "printable_area": printableArea,
    "printable_height": fmt1(bz),
    "nozzle_temperature": [nozzleTemp],
    "hot_plate_temp": [bedTemp],
    "filament_colour": fcArr,
    "filament_type": ftArr,
    "filament_density": fdArr,
  }
  # Rust builds this via serde_json::Value (BTreeMap: sorted keys).
  let projectSettings = sortJsonKeys(projectSettingsJson).pretty()
  var fullBb = emptyAabb()
  for asmInfo in assemblies:
    if asmInfo.bbox.isValid:
      fullBb.includePoint(asmInfo.bbox.min)
      fullBb.includePoint(asmInfo.bbox.max)
  var bboxObjects = newJArray()
  for asmInfo in assemblies:
    bboxObjects.add(%*{
      "id": asmInfo.asmObjId,
      "name": asmInfo.partName,
      "bbox": [asmInfo.bbox.min.x, asmInfo.bbox.min.y, asmInfo.bbox.max.x,
        asmInfo.bbox.max.y],
      "layer_height": layerH,
      "area": asmInfo.areaMm2,
    })
  var bvArr = newJArray()
  bvArr.add(%printer.buildVolumeMm[0])
  bvArr.add(%printer.buildVolumeMm[1])
  bvArr.add(%printer.buildVolumeMm[2])
  let plateJsonVal = %*{
    "plate_id": 1,
    "printer_id": printer.id,
    "build_volume_mm": bvArr,
    "bbox_min_mm": [fullBb.min.x, fullBb.min.y, fullBb.min.z],
    "bbox_max_mm": [fullBb.max.x, fullBb.max.y, fullBb.max.z],
    "bbox_objects": bboxObjects,
    "filament_ids": ftArr,
    "filament_colors": fcArr,
    "nozzle_diameter": nozzle,
    "is_seq_print": false,
  }
  # Rust builds this via serde_json::Value (BTreeMap: sorted keys).
  let plateJson = sortJsonKeys(plateJsonVal).pretty()
  var thumbPng: seq[byte] = @[]
  var hasThumb = false
  if options.includeThumbnail:
    var merged = newPolyMesh()
    for (_, m) in parts:
      merged.appendMesh(m)
    let png = renderQuadPngBytes(merged, 256)
    thumbPng = newSeq[byte](png.len)
    for i, b in png:
      thumbPng[i] = byte(b)
    hasThumb = true
  proc strBytes(s: string): seq[byte] =
    result = newSeq[byte](s.len)
    for i, ch in s:
      result[i] = byte(ord(ch))
  var entries: seq[(string, seq[byte])] = @[
    ("[Content_Types].xml", strBytes(contentTypes)),
    ("_rels/.rels", strBytes(rels)),
    ("3D/3dmodel.model", strBytes(modelXml)),
    ("Metadata/model_settings.config", strBytes(modelSettings)),
    ("Metadata/project_settings.config", strBytes(projectSettings)),
    ("Metadata/plate_1.json", strBytes(plateJson)),
    ("Metadata/Slic3r_PE_model.config", strBytes(prusaConfig)),
  ]
  if hasThumb:
    entries.add(("Metadata/plate_1.png", thumbPng))
  writeZip(entries)

proc export3mfBytes*(
    mesh: PolyMesh, printer: PrinterProfile,
    material: MaterialProfile, options: Export3mfOptions,
): seq[byte] =
  if not options.scaleToMm.isFinite or options.scaleToMm <= 0.0:
    invalidUnit("scale_to_mm must be finite and > 0, got " &
      rustFloat(options.scaleToMm))
  validateMeshBounds(mesh, options.partName)
  let scaled = scaleMeshToMm(mesh, options.scaleToMm)
  let name =
    if options.partName.strip().len == 0: "drawingbadger_part"
    else: options.partName
  export3mfParts(@[(name, scaled)], printer, material, options)

proc export3mfSceneBytes*(
    parts: seq[PrintPart], printer: PrinterProfile,
    material: MaterialProfile, options: Export3mfOptions,
): seq[byte] =
  if not options.scaleToMm.isFinite or options.scaleToMm <= 0.0:
    invalidUnit("scale_to_mm must be finite and > 0, got " &
      rustFloat(options.scaleToMm))
  var namedParts: seq[(string, PolyMesh)] = @[]
  for part in parts:
    if part.mesh.verts.len == 0 or part.mesh.faces.len == 0:
      continue
    var m = part.mesh
    if options.scaleToMm != 1.0:
      m.scale(splat(options.scaleToMm))
    namedParts.add((part.name, m))
  export3mfParts(namedParts, printer, material, options)

proc exportStepScaledMmBytes*(
    mesh: PolyMesh, scaleToMm: float
): seq[byte] =
  if not scaleToMm.isFinite or scaleToMm <= 0.0:
    invalidUnit("scale_to_mm must be finite and > 0, got " &
      rustFloat(scaleToMm))
  validateMeshBounds(mesh, "step_part")
  var scaled = scaleMeshToMm(mesh, scaleToMm)
  validateMeshBounds(scaled, "step_part")
  for face in mitems(scaled.faces):
    var deduped: seq[int] = @[]
    for vi in face.verts:
      if deduped.len == 0 or
          (scaled.verts[vi] - scaled.verts[deduped[^1]]).lenSq > 1e-18:
        deduped.add(vi)
    if deduped.len > 1 and
        (scaled.verts[deduped[0]] -
          scaled.verts[deduped[^1]]).lenSq <= 1e-18:
      discard deduped.pop()
    face.verts = deduped
  try:
    writeStepBytesWithUnit(scaled, Unit.Millimeter)
  except CatchableError as e:
    exportError(e.msg)

proc exportStepMmBytes*(mesh: PolyMesh): seq[byte] =
  exportStepScaledMmBytes(mesh, 1.0)

