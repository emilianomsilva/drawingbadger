## Native tests for the wasm bridge session logic (`wasm/session.nim`),
## exercising every exported `sculta_*` operation at the string/bytes level.

import std/[json, options, strutils, unittest]

import builderbadger/wasm/session
import builderbadger/lang/specs

proc txt(): string =
  resultString()

proc isErr(): bool =
  scultaResultIsErr() == 1'u32

proc asJson(): JsonNode =
  parseJson(resultString())

proc boxedSession(): uint32 =
  result = scultaSessionNew()
  discard scultaSessionEval(result, "b = box(1, 2, 3)", 0'u32, 0'u32)
  check not isErr()

suite "wasm spec":
  test "session ids start at 1 and increase":
    let a = scultaSessionNew()
    let b = scultaSessionNew()
    check a == 1'u32
    check b == 2'u32
    scultaSessionFree(a)
    scultaSessionFree(b)

  test "spec dialects and gbnf precedence":
    discard scultaSpec(0'u32, 0'u32)
    check not isErr()
    check txt() == SPEC_PIPE
    check scultaResultLen() == uint32(SPEC_PIPE.len)
    discard scultaSpec(1'u32, 0'u32)
    check txt() == SPEC_COMPACT
    discard scultaSpec(7'u32, 0'u32)
    check txt() == SPEC_PIPE
    discard scultaSpec(1'u32, 1'u32)
    check txt() == SPEC_PIPE_GBNF
    discard scultaSpec(0'u32, 9'u32)
    check txt() == SPEC_PIPE_GBNF

  test "spec topics":
    for topic in ["deform", "curves", "uv", "remesh", "scene"]:
      discard scultaSpecTopic(topic)
      check not isErr()
      check txt().len > 0
    discard scultaSpecTopic(" DEFORM ")
    check not isErr()
    discard scultaSpecTopic("bogus")
    check isErr()
    check txt().contains("unknown spec topic 'bogus'")

suite "wasm sessions and units":
  test "set_unit parses, stores, and reports the symbol":
    let id = scultaSessionNew()
    discard scultaSessionSetUnit(id, "mm")
    check not isErr()
    check txt() == "mm"
    discard scultaSessionSetUnit(id, "bogus-unit")
    check isErr()
    check txt().contains("unknown unit 'bogus-unit'")
    scultaSessionFree(id)

  test "set_unit parses before session lookup (Rust error order)":
    discard scultaSessionSetUnit(9999'u32, "bogus-unit")
    check isErr()
    check txt().contains("unknown unit")
    discard scultaSessionSetUnit(9999'u32, "mm")
    check isErr()
    check txt() == "invalid session id 9999"

  test "free drops the session and leaves the result buffer alone":
    let id = scultaSessionNew()
    discard scultaSpec(0'u32, 0'u32)
    let before = txt()
    scultaSessionFree(id)
    check txt() == before
    check not isErr()
    discard scultaSessionInspect(id)
    check isErr()
    check txt() == "invalid session id " & $id
    scultaSessionFree(424242'u32)

  test "session_new leaves the result buffer alone":
    discard scultaSpecTopic("uv")
    let before = txt()
    let id = scultaSessionNew()
    check txt() == before
    scultaSessionFree(id)

suite "wasm eval":
  test "pipe eval returns a JSON observation":
    let id = scultaSessionNew()
    discard scultaSessionEval(id, "b = box(1, 2, 3)", 0'u32, 0'u32)
    check not isErr()
    let obs = asJson()
    check obs["ok"].getBool()
    check obs["parts"].hasKey("b")
    check obs["text"].getStr().contains("parts=1")
    check obs["text"].getStr().contains("WT=ok")
    scultaSessionFree(id)

  test "compact eval (dialect 1)":
    let id = scultaSessionNew()
    discard scultaSessionEval(id, "new b box 1 2 3", 1'u32, 0'u32)
    check not isErr()
    check asJson()["parts"].hasKey("b")
    scultaSessionFree(id)

  test "invalid session id and script errors set the error buffer":
    discard scultaSessionEval(9999'u32, "b = box(1, 1, 1)", 0'u32, 0'u32)
    check isErr()
    check txt() == "invalid session id 9999"
    let id = boxedSession()
    discard scultaSessionEval(id, "b = frobnicate(1)", 0'u32, 0'u32)
    check isErr()
    check scultaResultLen() == uint32(txt().len)
    # The session survives a failed eval (transaction rolled back).
    discard scultaSessionInspect(id)
    check not isErr()
    check asJson()["parts"].hasKey("b")
    scultaSessionFree(id)

  test "strict eval rejects an empty result, non-strict keeps it":
    let id = scultaSessionNew()
    discard scultaSessionEval(
      id, "b = box(1, 2, 3) | cut(box(10, 10, 10))", 0'u32, 1'u32)
    check isErr()
    check txt().contains("invariant violation")
    discard scultaSessionEval(
      id, "b = box(1, 2, 3) | cut(box(10, 10, 10))", 0'u32, 0'u32)
    check not isErr()
    scultaSessionFree(id)

  test "eval_with_unit applies transactionally":
    let id = scultaSessionNew()
    discard scultaSessionEvalWithUnit(
      id, "b = box(1, 1, 1)", 0'u32, 0'u32, some("mm"))
    check not isErr()
    discard scultaSessionInspect(id)
    check asJson()["text"].getStr().contains("unit=mm")
    # A failing eval rolls the unit override back too.
    discard scultaSessionEvalWithUnit(
      id, "b = frobnicate(1)", 0'u32, 0'u32, some("cm"))
    check isErr()
    discard scultaSessionInspect(id)
    let text = asJson()["text"].getStr()
    check text.contains("unit=mm")
    check not text.contains("unit=cm")
    scultaSessionFree(id)

  test "eval_with_unit empty unit string fails like Rust":
    let id = scultaSessionNew()
    discard scultaSessionEvalWithUnit(
      id, "b = box(1, 1, 1)", 0'u32, 0'u32, some(""))
    check isErr()
    check txt().contains("unknown unit ''")
    discard scultaSessionEvalWithUnit(
      id, "b = box(1, 1, 1)", 0'u32, 0'u32, none(string))
    check not isErr()
    scultaSessionFree(id)

suite "wasm inspect and sync":
  test "inspect returns JSON observation with a sync line":
    let id = boxedSession()
    discard scultaSessionInspect(id)
    check not isErr()
    let obs = asJson()
    check obs["ok"].getBool()
    check obs["text"].getStr().contains("\nsync: rev=")
    check obs["parts"]["b"]["volume"].getFloat() > 5.9
    discard scultaSessionInspect(9999'u32)
    check txt() == "invalid session id 9999"
    scultaSessionFree(id)

  test "inspect_part returns plain text":
    let id = boxedSession()
    discard scultaSessionInspectPart(id, "b")
    check not isErr()
    check txt().contains("b:")
    check txt().contains("WT=ok")
    check txt().contains("sync: rev=")
    discard scultaSessionInspectPart(id, "nope")
    check isErr()
    check txt().contains("unknown part 'nope'")
    scultaSessionFree(id)

  test "sync_status JSON and staleness flow":
    let id = boxedSession()
    discard scultaSessionSyncStatus(id)
    check not isErr()
    var sync = asJson()
    check sync["parts"].getInt() == 1
    check sync["last_part"].getStr() == "b"
    check sync["consumed_helpers"].kind == JArray
    check sync["text"].getStr().contains("sync: rev=")
    check sync["rev"].getInt() >= 1
    # Fresh marks clear staleness; a new edit makes them stale again.
    discard scultaSessionMarkRendered(id)
    check txt() == "OK"
    discard scultaSessionExport(id, "obj", "", 0'u32)
    check not isErr()
    discard scultaSessionSyncStatus(id)
    sync = asJson()
    check not sync["stale_render"].getBool()
    check not sync["stale_export"].getBool()
    discard scultaSessionEval(id, "c = box(1, 1, 1)", 0'u32, 0'u32)
    discard scultaSessionSyncStatus(id)
    sync = asJson()
    check sync["stale_render"].getBool()
    check sync["stale_export"].getBool()
    check sync["parts"].getInt() == 2
    scultaSessionFree(id)

suite "wasm lint and tx":
  test "lint returns a JSON report":
    let id = boxedSession()
    discard scultaSessionLint(id, 0'u32)
    check not isErr()
    let rep = asJson()
    check rep["clean"].getBool()
    check rep["findings"].kind == JArray
    check rep["contacts"].kind == JArray
    check rep["text"].getStr().contains("lint")
    check rep["critique"].kind == JNull
    discard scultaSessionLint(id, 1'u32)
    check not isErr()
    check asJson()["text"].getStr().len > 0
    discard scultaSessionLint(9999'u32, 0'u32)
    check txt() == "invalid session id 9999"
    scultaSessionFree(id)

  test "tx checkpoint/rollback/undo/reset":
    let id = boxedSession()
    discard scultaSessionTx(id, "checkpoint", " v1 ")
    check not isErr()
    check txt() == "OK checkpoint 'v1' saved (parts=1)"
    discard scultaSessionTx(id, "checkpoint", "")
    check txt() == "OK checkpoint 'default' saved (parts=1)"
    discard scultaSessionEval(id, "c = cyl(1, 2)", 0'u32, 0'u32)
    discard scultaSessionTx(id, "rollback", "v1")
    check not isErr()
    check txt().startsWith("OK rolled back to 'v1'\n")
    discard scultaSessionInspect(id)
    check asJson()["parts"].len == 1
    check not asJson()["parts"].hasKey("c")
    discard scultaSessionTx(id, "rollback", "")
    check txt().startsWith("OK rolled back to 'default'\n")
    discard scultaSessionTx(id, "rollback", "nope")
    check isErr()
    check txt().contains("unknown checkpoint 'nope'")
    discard scultaSessionEval(id, "c = cyl(1, 2)", 0'u32, 0'u32)
    discard scultaSessionTx(id, "undo", "")
    check txt().startsWith("OK undo\n")
    discard scultaSessionTx(id, "bogus", "")
    check isErr()
    check txt() ==
      "unknown tx action 'bogus' (valid: checkpoint, rollback, undo, reset)"
    discard scultaSessionTx(id, "reset", "")
    check txt() == "OK scene reset"
    discard scultaSessionInspect(id)
    check asJson()["text"].getStr().contains("parts=0")
    discard scultaSessionTx(9999'u32, "reset", "")
    check txt() == "invalid session id 9999"
    scultaSessionFree(id)

suite "wasm assets":
  test "insert_asset enables sandboxed load":
    let src = boxedSession()
    discard scultaSessionExport(src, "obj", "", 0'u32)
    check not isErr()
    let objBytes = resultBytes()
    let id = scultaSessionNew()
    discard scultaSessionInsertAsset(id, "part.obj", objBytes)
    check not isErr()
    check txt() == "OK"
    discard scultaSessionEval(id, "x = load(\"part.obj\")", 0'u32, 0'u32)
    check not isErr()
    check asJson()["parts"].hasKey("x")
    discard scultaSessionInsertAsset(9999'u32, "p.obj", objBytes)
    check txt() == "invalid session id 9999"
    scultaSessionFree(src)
    scultaSessionFree(id)

suite "wasm export":
  test "single-part formats":
    let id = boxedSession()
    discard scultaSessionExport(id, "glb", "", 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "glTF"
    discard scultaSessionExport(id, ".OBJ", "", 0'u32)
    check not isErr()
    check txt().contains("v ")
    discard scultaSessionExport(id, "stl", "", 0'u32)
    check not isErr()
    check resultBytes().len >= 84
    discard scultaSessionExport(id, "3mf", "", 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..1]) == "PK"
    discard scultaSessionExport(id, "step", "", 0'u32)
    check not isErr()
    check txt().contains("ISO-10303-21")
    discard scultaSessionExport(id, "svg", "", 0'u32)
    check not isErr()
    check txt().contains("<svg")
    check not txt().contains("\\\"")
    discard scultaSessionExport(id, "png", "", 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "\x89PNG"
    discard scultaSessionExport(id, "xyz", "", 0'u32)
    check isErr()
    check txt().contains("unsupported")
    discard scultaSessionExport(id, "obj", "nope", 0'u32)
    check isErr()
    check txt().contains("unknown part 'nope'")
    discard scultaSessionExport(id, "obj", "b", 0'u32)
    check not isErr()
    scultaSessionFree(id)

  test "export on an empty scene errors":
    let id = scultaSessionNew()
    discard scultaSessionExport(id, "obj", "", 0'u32)
    check isErr()
    check txt().contains("scene has no parts to export")
    discard scultaSessionExport(id, "glb", "", 0'u32)
    check isErr()
    scultaSessionFree(id)

  test "scene exports":
    let id = scultaSessionNew()
    discard scultaSessionEval(
      id, "a = box(1, 1, 1)\nb = cyl(0.5, 2, z0=1)", 0'u32, 0'u32)
    check not isErr()
    discard scultaSessionExportScene(id)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "glTF"
    for ext in ["glb", "obj", "stl", "3mf", "step", "png", "svg"]:
      discard scultaSessionExportSceneFormat(id, ext)
      check not isErr()
      check resultBytes().len > 0
    discard scultaSessionExportSceneFormat(id, " .Obj ")
    check not isErr()
    discard scultaSessionExportSceneFormat(id, "xyz")
    check isErr()
    check txt().contains("unsupported scene export extension")
    discard scultaSessionExportSceneSvg(id)
    check not isErr()
    check txt().contains("<svg")
    check not txt().contains("\\\"")
    scultaSessionFree(id)

  test "png views":
    let id = boxedSession()
    discard scultaSessionExportPngView(id, "", "iso", 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "\x89PNG"
    discard scultaSessionExportPngView(id, "b", "bogus-view", 0'u32)
    check isErr()
    check txt().contains("unknown render view")
    discard scultaSessionExportPngView(id, "", "", 256'u32)
    check not isErr()
    let png = resultBytes()
    let w = (uint32(png[16]) shl 24) or (uint32(png[17]) shl 16) or
      (uint32(png[18]) shl 8) or uint32(png[19])
    check w == 256'u32
    discard scultaSessionExportScenePng(id, 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "\x89PNG"
    discard scultaSessionExportViewPng(id, "", 0'u32, "top", 1'u32)
    check not isErr()
    discard scultaSessionExportViewPng(id, "b", 0'u32, "front", 0'u32)
    check not isErr()
    discard scultaSessionExportScenePngView(id, "quad", 0'u32)
    check not isErr()
    discard scultaSessionExportScenePngView(9999'u32, "quad", 0'u32)
    check txt() == "invalid session id 9999"
    scultaSessionFree(id)

suite "wasm invariants and features":
  test "invariants recomputed from the merged mesh":
    let id = boxedSession()
    discard scultaSessionInvariants(id, "")
    check not isErr()
    let inv = asJson()
    check inv["verts"].getInt() >= 8
    check inv["watertight"].getBool()
    check abs(inv["volume"].getFloat() - 6.0) < 1e-6
    discard scultaSessionInvariants(id, "b")
    check not isErr()
    discard scultaSessionInvariants(id, "nope")
    check isErr()
    check txt().contains("unknown part 'nope'")
    scultaSessionFree(id)

  test "features payload":
    let id = boxedSession()
    discard scultaSessionFeatures(id, "")
    check not isErr()
    let payload = asJson()
    check payload["part"].getStr() == "b"
    check payload["unit"].getStr() == "m"
    check payload["text"].getStr().contains("features(b)")
    let feats = payload["features"]
    check feats["bbox_min"].len == 3
    check feats["planes"].len > 0
    check feats["cylinders"].kind == JArray
    discard scultaSessionFeatures(id, "b")
    check not isErr()
    discard scultaSessionFeatures(9999'u32, "")
    check txt() == "invalid session id 9999"
    scultaSessionFree(id)
