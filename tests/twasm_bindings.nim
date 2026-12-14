## Native tests for the C-ABI binding layer (`wasm/wasm_bindings.nim`):
## pointer/length readers, the allocator contract, and a full
## host-style flow over the exact Rust export names.

import std/[json, strutils, unittest]

import builderbadger/wasm/session
import builderbadger/wasm/wasm_bindings
import builderbadger/lang/specs

proc hostPtr(s: string): ptr uint8 =
  cast[ptr uint8](unsafeAddr s[0])

proc readResult(): seq[byte] =
  let n = int(drawingbadgerResultLenC())
  result = newSeq[byte](n)
  if n > 0:
    copyMem(addr result[0], drawingbadgerResultPtr(), n)

proc readResultStr(): string =
  bytesToStr(readResult())

proc isErrC(): bool =
  drawingbadgerResultIsErrC() == 1'u32

suite "wasm C-ABI allocator and result accessors":
  test "result starts empty":
    check drawingbadgerResultLenC() == 0'u32
    check not isErrC()

  test "alloc/dealloc round trip":
    let p0 = drawingbadgerAlloc(0)
    check p0 != nil
    let p = drawingbadgerAlloc(16)
    check p != nil
    var host: seq[byte] = @[1'u8, 2, 3, 4, 5, 6, 7, 8,
      9, 10, 11, 12, 13, 14, 15, 16]
    copyMem(p, addr host[0], 16)
    var back = newSeq[byte](16)
    copyMem(addr back[0], p, 16)
    check back == host
    drawingbadgerDealloc(p, 16)
    drawingbadgerDealloc(p0, 0)
    drawingbadgerDealloc(nil, 4)

suite "wasm C-ABI pointer readers":
  test "null pointer with non-zero length is an error":
    discard drawingbadgerSpecTopicC(nil, 4)
    check isErrC()
    check readResultStr() == "null pointer with non-zero length"

  test "zero length never dereferences, even when null":
    discard drawingbadgerSpecTopicC(nil, 0)
    check isErrC()
    check readResultStr().contains("unknown spec topic")

  test "invalid utf-8 is an error naming the index":
    var bad = "\xff\xfe"
    discard drawingbadgerSpecTopicC(hostPtr(bad), csize_t(bad.len))
    check isErrC()
    check readResultStr().contains("invalid utf-8")
    check readResultStr().contains("index 0")

  test "utf-8 error reports maximal-subpart lengths like Rust":
    proc checkUtf8Err(bytes: string, expected: string) =
      var data = bytes
      discard drawingbadgerSpecTopicC(hostPtr(data), csize_t(data.len))
      check isErrC()
      check readResultStr() == "invalid utf-8: " & expected
    # Truncated sequences at end of input: incomplete form, no length.
    checkUtf8Err("\xC3", "incomplete utf-8 byte sequence from index 0")
    checkUtf8Err("\xE2\x82", "incomplete utf-8 byte sequence from index 0")
    checkUtf8Err("\xF0\x9F\x98", "incomplete utf-8 byte sequence from index 0")
    checkUtf8Err("ab\xC3", "incomplete utf-8 byte sequence from index 2")
    # Bad continuation after a valid maximal subpart.
    checkUtf8Err(
      "ab\xE2\x82\x41", "invalid utf-8 sequence of 2 bytes from index 2")
    checkUtf8Err("\xF0\x9F\x41\x80", "invalid utf-8 sequence of 2 bytes from index 0")
    checkUtf8Err("\xF0\x9F\x98\x41", "invalid utf-8 sequence of 3 bytes from index 0")
    # Overlong encodings and surrogates fail on the constrained byte.
    checkUtf8Err("\xC0\x80", "invalid utf-8 sequence of 1 bytes from index 0")
    checkUtf8Err("\xE0\x80\x80", "invalid utf-8 sequence of 1 bytes from index 0")
    checkUtf8Err("\xED\xA0\x80", "invalid utf-8 sequence of 1 bytes from index 0")
    checkUtf8Err("\xF4\x90\x80\x80", "invalid utf-8 sequence of 1 bytes from index 0")
    # Lone continuation byte and bad lead after a valid prefix.
    checkUtf8Err("a\x80", "invalid utf-8 sequence of 1 bytes from index 1")
    checkUtf8Err("\xE2\x41\x82", "invalid utf-8 sequence of 1 bytes from index 0")

  test "valid multi-byte utf-8 passes validation":
    # Reaches the session layer (unknown topic), not the utf-8 error.
    var eAcute = "\xC3\xA9"
    discard drawingbadgerSpecTopicC(hostPtr(eAcute), csize_t(eAcute.len))
    check isErrC()
    check readResultStr().contains("unknown spec topic")
    var emoji = "\xF0\x9F\x98\x80"
    discard drawingbadgerSpecTopicC(hostPtr(emoji), csize_t(emoji.len))
    check isErrC()
    check readResultStr().contains("unknown spec topic")

  test "valid topic through a host buffer":
    var topic = "deform"
    discard drawingbadgerSpecTopicC(hostPtr(topic), csize_t(topic.len))
    check not isErrC()
    check readResultStr().len > 0
    check drawingbadgerResultLenC() == uint32(readResultStr().len)
    check drawingbadgerResultPtr() != nil

suite "wasm C-ABI host flow":
  test "spec via pointer":
    discard drawingbadgerSpecC(1'u32, 0'u32)
    check not isErrC()
    check readResultStr() == SPEC_COMPACT

  test "new/eval/export/invariants/free over pointers":
    let id = drawingbadgerSessionNewC()
    check id >= 1'u32
    var code = "b = box(1, 2, 3)"
    discard drawingbadgerSessionEvalC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 1'u32)
    check not isErrC()
    let obs = parseJson(readResultStr())
    check obs["ok"].getBool()
    check obs["parts"].hasKey("b")
    var ext = "obj"
    discard drawingbadgerSessionExportC(
      id, hostPtr(ext), csize_t(ext.len), nil, 0, 0'u32)
    check not isErrC()
    check readResultStr().contains("v ")
    var part = "b"
    discard drawingbadgerSessionInvariantsC(id, hostPtr(part), csize_t(part.len))
    check not isErrC()
    check parseJson(readResultStr())["faces"].getInt() > 0
    discard drawingbadgerSessionSyncStatusC(id)
    check not isErrC()
    check parseJson(readResultStr())["last_part"].getStr() == "b"
    drawingbadgerSessionFreeC(id)
    discard drawingbadgerSessionInspectC(id)
    check isErrC()
    check readResultStr() == "invalid session id " & $id

  test "eval_with_unit null vs empty unit pointer":
    let id = drawingbadgerSessionNewC()
    var code = "b = box(1, 1, 1)"
    discard drawingbadgerSessionEvalWithUnitC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 0'u32, nil, 0)
    check not isErrC()
    var dummy = "x"
    discard drawingbadgerSessionEvalWithUnitC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 0'u32,
      hostPtr(dummy), 0)
    check isErrC()
    check readResultStr().contains("unknown unit ''")
    var unit = "mm"
    discard drawingbadgerSessionEvalWithUnitC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 0'u32,
      hostPtr(unit), csize_t(unit.len))
    check not isErrC()
    drawingbadgerSessionFreeC(id)

  test "insert_asset through an allocated buffer":
    let src = drawingbadgerSessionNewC()
    var code = "b = box(1, 1, 1)"
    discard drawingbadgerSessionEvalC(
      src, hostPtr(code), csize_t(code.len), 0'u32, 0'u32)
    check not isErrC()
    var ext = "obj"
    discard drawingbadgerSessionExportC(
      src, hostPtr(ext), csize_t(ext.len), nil, 0, 0'u32)
    check not isErrC()
    let objBytes = readResult()
    let id = drawingbadgerSessionNewC()
    let buf = drawingbadgerAlloc(csize_t(objBytes.len))
    check buf != nil
    copyMem(buf, unsafeAddr objBytes[0], objBytes.len)
    var name = "part.obj"
    discard drawingbadgerSessionInsertAssetC(
      id, hostPtr(name), csize_t(name.len), buf, csize_t(objBytes.len))
    check not isErrC()
    check readResultStr() == "OK"
    drawingbadgerDealloc(buf, csize_t(objBytes.len))
    var loadCode = "x = load(\"part.obj\")"
    discard drawingbadgerSessionEvalC(
      id, hostPtr(loadCode), csize_t(loadCode.len), 0'u32, 0'u32)
    check not isErrC()
    check parseJson(readResultStr())["parts"].hasKey("x")
    drawingbadgerSessionFreeC(src)
    drawingbadgerSessionFreeC(id)

  test "remaining wrappers smoke":
    let id = drawingbadgerSessionNewC()
    var code = "b = box(1, 2, 3)"
    discard drawingbadgerSessionEvalC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 0'u32)
    check not isErrC()
    var part = "b"
    discard drawingbadgerSessionInspectPartC(id, hostPtr(part), csize_t(part.len))
    check not isErrC()
    check readResultStr().contains("WT=ok")
    discard drawingbadgerSessionLintC(id, 0'u32)
    check not isErrC()
    check parseJson(readResultStr())["clean"].getBool()
    var action = "checkpoint"
    var tag = "v1"
    discard drawingbadgerSessionTxC(
      id, hostPtr(action), csize_t(action.len),
      hostPtr(tag), csize_t(tag.len))
    check readResultStr() == "OK checkpoint 'v1' saved (parts=1)"
    var unit = "cm"
    discard drawingbadgerSessionSetUnitC(id, hostPtr(unit), csize_t(unit.len))
    check readResultStr() == "cm"
    discard drawingbadgerSessionMarkRenderedC(id)
    check readResultStr() == "OK"
    discard drawingbadgerSessionExportSceneC(id)
    check readResultStr()[0..3] == "glTF"
    var fmt = "png"
    discard drawingbadgerSessionExportSceneFormatC(
      id, hostPtr(fmt), csize_t(fmt.len))
    check readResultStr()[0..3] == "\x89PNG"
    discard drawingbadgerSessionExportScenePngC(id, 0'u32)
    check readResultStr()[0..3] == "\x89PNG"
    var view = "iso"
    discard drawingbadgerSessionExportPngViewC(
      id, nil, 0, hostPtr(view), csize_t(view.len), 0'u32)
    check readResultStr()[0..3] == "\x89PNG"
    discard drawingbadgerSessionExportViewPngC(
      id, nil, 0, 0'u32, hostPtr(view), csize_t(view.len), 1'u32)
    check readResultStr()[0..3] == "\x89PNG"
    discard drawingbadgerSessionExportScenePngViewC(
      id, hostPtr(view), csize_t(view.len), 0'u32)
    check readResultStr()[0..3] == "\x89PNG"
    discard drawingbadgerSessionExportSceneSvgC(id)
    check not isErrC()
    check readResultStr().contains("<svg")
    discard drawingbadgerSessionFeaturesC(id, hostPtr(part), csize_t(part.len))
    check not isErrC()
    check parseJson(readResultStr())["part"].getStr() == "b"
    drawingbadgerSessionFreeC(id)

  test "assembly solve/fuse over pointers":
    let id = drawingbadgerSessionNewC()
    var code = "a = box(1,1,1)\nb = box(1,1,1) | translate(0.5,0,0)"
    discard drawingbadgerSessionEvalC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 0'u32)
    check not isErrC()
    var pinned = "[\"a\"]"
    discard drawingbadgerSessionSolveC(
      id, hostPtr(pinned), csize_t(pinned.len), 0.0, 0'u32)
    check not isErrC()
    check readResultStr().contains("solve: converged=true")
    check readResultStr().contains("move b")
    drawingbadgerSessionFreeC(id)

    let fuseId = drawingbadgerSessionNewC()
    var code2 = "c = box(1,1,1)\nd = box(1,1,1) | translate(1,0,0)"
    discard drawingbadgerSessionEvalC(
      fuseId, hostPtr(code2), csize_t(code2.len), 0'u32, 0'u32)
    check not isErrC()
    discard drawingbadgerSessionFuseC(fuseId)
    check not isErrC()
    check readResultStr().contains("fuse: components=1")
    drawingbadgerSessionFreeC(fuseId)
