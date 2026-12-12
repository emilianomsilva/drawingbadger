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
  let n = int(scultaResultLenC())
  result = newSeq[byte](n)
  if n > 0:
    copyMem(addr result[0], scultaResultPtr(), n)

proc readResultStr(): string =
  bytesToStr(readResult())

proc isErrC(): bool =
  scultaResultIsErrC() == 1'u32

suite "wasm C-ABI allocator and result accessors":
  test "result starts empty":
    check scultaResultLenC() == 0'u32
    check not isErrC()

  test "alloc/dealloc round trip":
    let p0 = scultaAlloc(0)
    check p0 != nil
    let p = scultaAlloc(16)
    check p != nil
    var host: seq[byte] = @[1'u8, 2, 3, 4, 5, 6, 7, 8,
      9, 10, 11, 12, 13, 14, 15, 16]
    copyMem(p, addr host[0], 16)
    var back = newSeq[byte](16)
    copyMem(addr back[0], p, 16)
    check back == host
    scultaDealloc(p, 16)
    scultaDealloc(p0, 0)
    scultaDealloc(nil, 4)

suite "wasm C-ABI pointer readers":
  test "null pointer with non-zero length is an error":
    discard scultaSpecTopicC(nil, 4)
    check isErrC()
    check readResultStr() == "null pointer with non-zero length"

  test "zero length never dereferences, even when null":
    discard scultaSpecTopicC(nil, 0)
    check isErrC()
    check readResultStr().contains("unknown spec topic")

  test "invalid utf-8 is an error naming the index":
    var bad = "\xff\xfe"
    discard scultaSpecTopicC(hostPtr(bad), csize_t(bad.len))
    check isErrC()
    check readResultStr().contains("invalid utf-8")
    check readResultStr().contains("index 0")

  test "utf-8 error reports maximal-subpart lengths like Rust":
    proc checkUtf8Err(bytes: string, expected: string) =
      var data = bytes
      discard scultaSpecTopicC(hostPtr(data), csize_t(data.len))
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
    discard scultaSpecTopicC(hostPtr(eAcute), csize_t(eAcute.len))
    check isErrC()
    check readResultStr().contains("unknown spec topic")
    var emoji = "\xF0\x9F\x98\x80"
    discard scultaSpecTopicC(hostPtr(emoji), csize_t(emoji.len))
    check isErrC()
    check readResultStr().contains("unknown spec topic")

  test "valid topic through a host buffer":
    var topic = "deform"
    discard scultaSpecTopicC(hostPtr(topic), csize_t(topic.len))
    check not isErrC()
    check readResultStr().len > 0
    check scultaResultLenC() == uint32(readResultStr().len)
    check scultaResultPtr() != nil

suite "wasm C-ABI host flow":
  test "spec via pointer":
    discard scultaSpecC(1'u32, 0'u32)
    check not isErrC()
    check readResultStr() == SPEC_COMPACT

  test "new/eval/export/invariants/free over pointers":
    let id = scultaSessionNewC()
    check id >= 1'u32
    var code = "b = box(1, 2, 3)"
    discard scultaSessionEvalC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 1'u32)
    check not isErrC()
    let obs = parseJson(readResultStr())
    check obs["ok"].getBool()
    check obs["parts"].hasKey("b")
    var ext = "obj"
    discard scultaSessionExportC(
      id, hostPtr(ext), csize_t(ext.len), nil, 0, 0'u32)
    check not isErrC()
    check readResultStr().contains("v ")
    var part = "b"
    discard scultaSessionInvariantsC(id, hostPtr(part), csize_t(part.len))
    check not isErrC()
    check parseJson(readResultStr())["faces"].getInt() > 0
    discard scultaSessionSyncStatusC(id)
    check not isErrC()
    check parseJson(readResultStr())["last_part"].getStr() == "b"
    scultaSessionFreeC(id)
    discard scultaSessionInspectC(id)
    check isErrC()
    check readResultStr() == "invalid session id " & $id

  test "eval_with_unit null vs empty unit pointer":
    let id = scultaSessionNewC()
    var code = "b = box(1, 1, 1)"
    discard scultaSessionEvalWithUnitC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 0'u32, nil, 0)
    check not isErrC()
    var dummy = "x"
    discard scultaSessionEvalWithUnitC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 0'u32,
      hostPtr(dummy), 0)
    check isErrC()
    check readResultStr().contains("unknown unit ''")
    var unit = "mm"
    discard scultaSessionEvalWithUnitC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 0'u32,
      hostPtr(unit), csize_t(unit.len))
    check not isErrC()
    scultaSessionFreeC(id)

  test "insert_asset through an allocated buffer":
    let src = scultaSessionNewC()
    var code = "b = box(1, 1, 1)"
    discard scultaSessionEvalC(
      src, hostPtr(code), csize_t(code.len), 0'u32, 0'u32)
    check not isErrC()
    var ext = "obj"
    discard scultaSessionExportC(
      src, hostPtr(ext), csize_t(ext.len), nil, 0, 0'u32)
    check not isErrC()
    let objBytes = readResult()
    let id = scultaSessionNewC()
    let buf = scultaAlloc(csize_t(objBytes.len))
    check buf != nil
    copyMem(buf, unsafeAddr objBytes[0], objBytes.len)
    var name = "part.obj"
    discard scultaSessionInsertAssetC(
      id, hostPtr(name), csize_t(name.len), buf, csize_t(objBytes.len))
    check not isErrC()
    check readResultStr() == "OK"
    scultaDealloc(buf, csize_t(objBytes.len))
    var loadCode = "x = load(\"part.obj\")"
    discard scultaSessionEvalC(
      id, hostPtr(loadCode), csize_t(loadCode.len), 0'u32, 0'u32)
    check not isErrC()
    check parseJson(readResultStr())["parts"].hasKey("x")
    scultaSessionFreeC(src)
    scultaSessionFreeC(id)

  test "remaining wrappers smoke":
    let id = scultaSessionNewC()
    var code = "b = box(1, 2, 3)"
    discard scultaSessionEvalC(
      id, hostPtr(code), csize_t(code.len), 0'u32, 0'u32)
    check not isErrC()
    var part = "b"
    discard scultaSessionInspectPartC(id, hostPtr(part), csize_t(part.len))
    check not isErrC()
    check readResultStr().contains("WT=ok")
    discard scultaSessionLintC(id, 0'u32)
    check not isErrC()
    check parseJson(readResultStr())["clean"].getBool()
    var action = "checkpoint"
    var tag = "v1"
    discard scultaSessionTxC(
      id, hostPtr(action), csize_t(action.len),
      hostPtr(tag), csize_t(tag.len))
    check readResultStr() == "OK checkpoint 'v1' saved (parts=1)"
    var unit = "cm"
    discard scultaSessionSetUnitC(id, hostPtr(unit), csize_t(unit.len))
    check readResultStr() == "cm"
    discard scultaSessionMarkRenderedC(id)
    check readResultStr() == "OK"
    discard scultaSessionExportSceneC(id)
    check readResultStr()[0..3] == "glTF"
    var fmt = "png"
    discard scultaSessionExportSceneFormatC(
      id, hostPtr(fmt), csize_t(fmt.len))
    check readResultStr()[0..3] == "\x89PNG"
    discard scultaSessionExportScenePngC(id, 0'u32)
    check readResultStr()[0..3] == "\x89PNG"
    var view = "iso"
    discard scultaSessionExportPngViewC(
      id, nil, 0, hostPtr(view), csize_t(view.len), 0'u32)
    check readResultStr()[0..3] == "\x89PNG"
    discard scultaSessionExportViewPngC(
      id, nil, 0, 0'u32, hostPtr(view), csize_t(view.len), 1'u32)
    check readResultStr()[0..3] == "\x89PNG"
    discard scultaSessionExportScenePngViewC(
      id, hostPtr(view), csize_t(view.len), 0'u32)
    check readResultStr()[0..3] == "\x89PNG"
    discard scultaSessionExportSceneSvgC(id)
    check not isErrC()
    check readResultStr().contains("<svg")
    discard scultaSessionFeaturesC(id, hostPtr(part), csize_t(part.len))
    check not isErrC()
    check parseJson(readResultStr())["part"].getStr() == "b"
    scultaSessionFreeC(id)
