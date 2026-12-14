## Native tests for the wasm bridge session logic (`wasm/session.nim`),
## exercising every exported `drawingbadger_*` operation at the string/bytes level.

import std/[json, options, strutils, unittest]

import builderbadger/wasm/session
import builderbadger/lang/specs

proc txt(): string =
  resultString()

proc isErr(): bool =
  drawingbadgerResultIsErr() == 1'u32

proc asJson(): JsonNode =
  parseJson(resultString())

proc boxedSession(): uint32 =
  result = drawingbadgerSessionNew()
  discard drawingbadgerSessionEval(result, "b = box(1, 2, 3)", 0'u32, 0'u32)
  check not isErr()

suite "wasm spec":
  test "session ids start at 1 and increase":
    let a = drawingbadgerSessionNew()
    let b = drawingbadgerSessionNew()
    check a == 1'u32
    check b == 2'u32
    drawingbadgerSessionFree(a)
    drawingbadgerSessionFree(b)

  test "spec dialects and gbnf precedence":
    discard drawingbadgerSpec(0'u32, 0'u32)
    check not isErr()
    check txt() == SPEC_PIPE
    check drawingbadgerResultLen() == uint32(SPEC_PIPE.len)
    discard drawingbadgerSpec(1'u32, 0'u32)
    check txt() == SPEC_COMPACT
    discard drawingbadgerSpec(7'u32, 0'u32)
    check txt() == SPEC_PIPE
    discard drawingbadgerSpec(1'u32, 1'u32)
    check txt() == SPEC_PIPE_GBNF
    discard drawingbadgerSpec(0'u32, 9'u32)
    check txt() == SPEC_PIPE_GBNF

  test "spec topics":
    for topic in ["deform", "curves", "uv", "remesh", "scene"]:
      discard drawingbadgerSpecTopic(topic)
      check not isErr()
      check txt().len > 0
    discard drawingbadgerSpecTopic(" DEFORM ")
    check not isErr()
    discard drawingbadgerSpecTopic("bogus")
    check isErr()
    check txt().contains("unknown spec topic 'bogus'")

suite "wasm sessions and units":
  test "set_unit parses, stores, and reports the symbol":
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSessionSetUnit(id, "mm")
    check not isErr()
    check txt() == "mm"
    discard drawingbadgerSessionSetUnit(id, "bogus-unit")
    check isErr()
    check txt().contains("unknown unit 'bogus-unit'")
    drawingbadgerSessionFree(id)

  test "set_unit parses before session lookup (Rust error order)":
    discard drawingbadgerSessionSetUnit(9999'u32, "bogus-unit")
    check isErr()
    check txt().contains("unknown unit")
    discard drawingbadgerSessionSetUnit(9999'u32, "mm")
    check isErr()
    check txt() == "invalid session id 9999"

  test "free drops the session and leaves the result buffer alone":
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSpec(0'u32, 0'u32)
    let before = txt()
    drawingbadgerSessionFree(id)
    check txt() == before
    check not isErr()
    discard drawingbadgerSessionInspect(id)
    check isErr()
    check txt() == "invalid session id " & $id
    drawingbadgerSessionFree(424242'u32)

  test "session_new leaves the result buffer alone":
    discard drawingbadgerSpecTopic("uv")
    let before = txt()
    let id = drawingbadgerSessionNew()
    check txt() == before
    drawingbadgerSessionFree(id)

suite "wasm eval":
  test "pipe eval returns a JSON observation":
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSessionEval(id, "b = box(1, 2, 3)", 0'u32, 0'u32)
    check not isErr()
    let obs = asJson()
    check obs["ok"].getBool()
    check obs["parts"].hasKey("b")
    check obs["text"].getStr().contains("parts=1")
    check obs["text"].getStr().contains("WT=ok")
    drawingbadgerSessionFree(id)

  test "compact eval (dialect 1)":
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSessionEval(id, "new b box 1 2 3", 1'u32, 0'u32)
    check not isErr()
    check asJson()["parts"].hasKey("b")
    drawingbadgerSessionFree(id)

  test "invalid session id and script errors set the error buffer":
    discard drawingbadgerSessionEval(9999'u32, "b = box(1, 1, 1)", 0'u32, 0'u32)
    check isErr()
    check txt() == "invalid session id 9999"
    let id = boxedSession()
    discard drawingbadgerSessionEval(id, "b = frobnicate(1)", 0'u32, 0'u32)
    check isErr()
    check drawingbadgerResultLen() == uint32(txt().len)
    # The session survives a failed eval (transaction rolled back).
    discard drawingbadgerSessionInspect(id)
    check not isErr()
    check asJson()["parts"].hasKey("b")
    drawingbadgerSessionFree(id)

  test "strict eval rejects an empty result, non-strict keeps it":
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSessionEval(
      id, "b = box(1, 2, 3) | cut(box(10, 10, 10))", 0'u32, 1'u32)
    check isErr()
    check txt().contains("invariant violation")
    discard drawingbadgerSessionEval(
      id, "b = box(1, 2, 3) | cut(box(10, 10, 10))", 0'u32, 0'u32)
    check not isErr()
    drawingbadgerSessionFree(id)

  test "eval_with_unit applies transactionally":
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSessionEvalWithUnit(
      id, "b = box(1, 1, 1)", 0'u32, 0'u32, some("mm"))
    check not isErr()
    discard drawingbadgerSessionInspect(id)
    check asJson()["text"].getStr().contains("unit=mm")
    # A failing eval rolls the unit override back too.
    discard drawingbadgerSessionEvalWithUnit(
      id, "b = frobnicate(1)", 0'u32, 0'u32, some("cm"))
    check isErr()
    discard drawingbadgerSessionInspect(id)
    let text = asJson()["text"].getStr()
    check text.contains("unit=mm")
    check not text.contains("unit=cm")
    drawingbadgerSessionFree(id)

  test "eval_with_unit empty unit string fails like Rust":
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSessionEvalWithUnit(
      id, "b = box(1, 1, 1)", 0'u32, 0'u32, some(""))
    check isErr()
    check txt().contains("unknown unit ''")
    discard drawingbadgerSessionEvalWithUnit(
      id, "b = box(1, 1, 1)", 0'u32, 0'u32, none(string))
    check not isErr()
    drawingbadgerSessionFree(id)

suite "wasm inspect and sync":
  test "inspect returns JSON observation with a sync line":
    let id = boxedSession()
    discard drawingbadgerSessionInspect(id)
    check not isErr()
    let obs = asJson()
    check obs["ok"].getBool()
    check obs["text"].getStr().contains("\nsync: rev=")
    check obs["parts"]["b"]["volume"].getFloat() > 5.9
    discard drawingbadgerSessionInspect(9999'u32)
    check txt() == "invalid session id 9999"
    drawingbadgerSessionFree(id)

  test "inspect_part returns plain text":
    let id = boxedSession()
    discard drawingbadgerSessionInspectPart(id, "b")
    check not isErr()
    check txt().contains("b:")
    check txt().contains("WT=ok")
    check txt().contains("sync: rev=")
    discard drawingbadgerSessionInspectPart(id, "nope")
    check isErr()
    check txt().contains("unknown part 'nope'")
    drawingbadgerSessionFree(id)

  test "sync_status JSON and staleness flow":
    let id = boxedSession()
    discard drawingbadgerSessionSyncStatus(id)
    check not isErr()
    var sync = asJson()
    check sync["parts"].getInt() == 1
    check sync["last_part"].getStr() == "b"
    check sync["consumed_helpers"].kind == JArray
    check sync["text"].getStr().contains("sync: rev=")
    check sync["rev"].getInt() >= 1
    # Fresh marks clear staleness; a new edit makes them stale again.
    discard drawingbadgerSessionMarkRendered(id)
    check txt() == "OK"
    discard drawingbadgerSessionExport(id, "obj", "", 0'u32)
    check not isErr()
    discard drawingbadgerSessionSyncStatus(id)
    sync = asJson()
    check not sync["stale_render"].getBool()
    check not sync["stale_export"].getBool()
    discard drawingbadgerSessionEval(id, "c = box(1, 1, 1)", 0'u32, 0'u32)
    discard drawingbadgerSessionSyncStatus(id)
    sync = asJson()
    check sync["stale_render"].getBool()
    check sync["stale_export"].getBool()
    check sync["parts"].getInt() == 2
    drawingbadgerSessionFree(id)

suite "wasm lint and tx":
  test "lint returns a JSON report":
    let id = boxedSession()
    discard drawingbadgerSessionLint(id, 0'u32)
    check not isErr()
    let rep = asJson()
    check rep["clean"].getBool()
    check rep["findings"].kind == JArray
    check rep["contacts"].kind == JArray
    check rep["text"].getStr().contains("lint")
    check rep["critique"].kind == JNull
    discard drawingbadgerSessionLint(id, 1'u32)
    check not isErr()
    check asJson()["text"].getStr().len > 0
    discard drawingbadgerSessionLint(9999'u32, 0'u32)
    check txt() == "invalid session id 9999"
    drawingbadgerSessionFree(id)

  test "tx checkpoint/rollback/undo/reset":
    let id = boxedSession()
    discard drawingbadgerSessionTx(id, "checkpoint", " v1 ")
    check not isErr()
    check txt() == "OK checkpoint 'v1' saved (parts=1)"
    discard drawingbadgerSessionTx(id, "checkpoint", "")
    check txt() == "OK checkpoint 'default' saved (parts=1)"
    discard drawingbadgerSessionEval(id, "c = cyl(1, 2)", 0'u32, 0'u32)
    discard drawingbadgerSessionTx(id, "rollback", "v1")
    check not isErr()
    check txt().startsWith("OK rolled back to 'v1'\n")
    discard drawingbadgerSessionInspect(id)
    check asJson()["parts"].len == 1
    check not asJson()["parts"].hasKey("c")
    discard drawingbadgerSessionTx(id, "rollback", "")
    check txt().startsWith("OK rolled back to 'default'\n")
    discard drawingbadgerSessionTx(id, "rollback", "nope")
    check isErr()
    check txt().contains("unknown checkpoint 'nope'")
    discard drawingbadgerSessionEval(id, "c = cyl(1, 2)", 0'u32, 0'u32)
    discard drawingbadgerSessionTx(id, "undo", "")
    check txt().startsWith("OK undo\n")
    discard drawingbadgerSessionTx(id, "bogus", "")
    check isErr()
    check txt() ==
      "unknown tx action 'bogus' (valid: checkpoint, rollback, undo, reset)"
    discard drawingbadgerSessionTx(id, "reset", "")
    check txt() == "OK scene reset"
    discard drawingbadgerSessionInspect(id)
    check asJson()["text"].getStr().contains("parts=0")
    discard drawingbadgerSessionTx(9999'u32, "reset", "")
    check txt() == "invalid session id 9999"
    drawingbadgerSessionFree(id)

suite "wasm assets":
  test "insert_asset enables sandboxed load":
    let src = boxedSession()
    discard drawingbadgerSessionExport(src, "obj", "", 0'u32)
    check not isErr()
    let objBytes = resultBytes()
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSessionInsertAsset(id, "part.obj", objBytes)
    check not isErr()
    check txt() == "OK"
    discard drawingbadgerSessionEval(id, "x = load(\"part.obj\")", 0'u32, 0'u32)
    check not isErr()
    check asJson()["parts"].hasKey("x")
    discard drawingbadgerSessionInsertAsset(9999'u32, "p.obj", objBytes)
    check txt() == "invalid session id 9999"
    drawingbadgerSessionFree(src)
    drawingbadgerSessionFree(id)

suite "wasm export":
  test "single-part formats":
    let id = boxedSession()
    discard drawingbadgerSessionExport(id, "glb", "", 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "glTF"
    discard drawingbadgerSessionExport(id, ".OBJ", "", 0'u32)
    check not isErr()
    check txt().contains("v ")
    discard drawingbadgerSessionExport(id, "stl", "", 0'u32)
    check not isErr()
    check resultBytes().len >= 84
    discard drawingbadgerSessionExport(id, "3mf", "", 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..1]) == "PK"
    discard drawingbadgerSessionExport(id, "step", "", 0'u32)
    check not isErr()
    check txt().contains("ISO-10303-21")
    discard drawingbadgerSessionExport(id, "svg", "", 0'u32)
    check not isErr()
    check txt().contains("<svg")
    check not txt().contains("\\\"")
    discard drawingbadgerSessionExport(id, "png", "", 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "\x89PNG"
    discard drawingbadgerSessionExport(id, "xyz", "", 0'u32)
    check isErr()
    check txt().contains("unsupported")
    discard drawingbadgerSessionExport(id, "obj", "nope", 0'u32)
    check isErr()
    check txt().contains("unknown part 'nope'")
    discard drawingbadgerSessionExport(id, "obj", "b", 0'u32)
    check not isErr()
    drawingbadgerSessionFree(id)

  test "export on an empty scene errors":
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSessionExport(id, "obj", "", 0'u32)
    check isErr()
    check txt().contains("scene has no parts to export")
    discard drawingbadgerSessionExport(id, "glb", "", 0'u32)
    check isErr()
    drawingbadgerSessionFree(id)

  test "scene exports":
    let id = drawingbadgerSessionNew()
    discard drawingbadgerSessionEval(
      id, "a = box(1, 1, 1)\nb = cyl(0.5, 2, z0=1)", 0'u32, 0'u32)
    check not isErr()
    discard drawingbadgerSessionExportScene(id)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "glTF"
    for ext in ["glb", "obj", "stl", "3mf", "step", "png", "svg"]:
      discard drawingbadgerSessionExportSceneFormat(id, ext)
      check not isErr()
      check resultBytes().len > 0
    discard drawingbadgerSessionExportSceneFormat(id, " .Obj ")
    check not isErr()
    discard drawingbadgerSessionExportSceneFormat(id, "xyz")
    check isErr()
    check txt().contains("unsupported scene export extension")
    discard drawingbadgerSessionExportSceneSvg(id)
    check not isErr()
    check txt().contains("<svg")
    check not txt().contains("\\\"")
    drawingbadgerSessionFree(id)

  test "png views":
    let id = boxedSession()
    discard drawingbadgerSessionExportPngView(id, "", "iso", 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "\x89PNG"
    discard drawingbadgerSessionExportPngView(id, "b", "bogus-view", 0'u32)
    check isErr()
    check txt().contains("unknown render view")
    discard drawingbadgerSessionExportPngView(id, "", "", 256'u32)
    check not isErr()
    let png = resultBytes()
    let w = (uint32(png[16]) shl 24) or (uint32(png[17]) shl 16) or
      (uint32(png[18]) shl 8) or uint32(png[19])
    check w == 256'u32
    discard drawingbadgerSessionExportScenePng(id, 0'u32)
    check not isErr()
    check bytesToStr(resultBytes()[0..3]) == "\x89PNG"
    discard drawingbadgerSessionExportViewPng(id, "", 0'u32, "top", 1'u32)
    check not isErr()
    discard drawingbadgerSessionExportViewPng(id, "b", 0'u32, "front", 0'u32)
    check not isErr()
    discard drawingbadgerSessionExportScenePngView(id, "quad", 0'u32)
    check not isErr()
    discard drawingbadgerSessionExportScenePngView(9999'u32, "quad", 0'u32)
    check txt() == "invalid session id 9999"
    drawingbadgerSessionFree(id)

suite "wasm invariants and features":
  test "invariants recomputed from the merged mesh":
    let id = boxedSession()
    discard drawingbadgerSessionInvariants(id, "")
    check not isErr()
    let inv = asJson()
    check inv["verts"].getInt() >= 8
    check inv["watertight"].getBool()
    check abs(inv["volume"].getFloat() - 6.0) < 1e-6
    discard drawingbadgerSessionInvariants(id, "b")
    check not isErr()
    discard drawingbadgerSessionInvariants(id, "nope")
    check isErr()
    check txt().contains("unknown part 'nope'")
    drawingbadgerSessionFree(id)

  test "assembly solve and fuse":
    let solveId = drawingbadgerSessionNew()
    discard drawingbadgerSessionEval(solveId,
      "a = box(1,1,1)\nb = box(1,1,1) | translate(0.5,0,0)\n", 0'u32, 0'u32)
    check not isErr()
    discard drawingbadgerSessionSolve(solveId, "[\"a\"]", 0.0, 0'u32)
    check not isErr()
    check txt().contains("solve: converged=true")
    discard drawingbadgerSessionInspect(solveId)
    let obs = asJson()
    check obs["parts"]["b"]["bbox_min"][0].getFloat() >= 0.5 - 1e-6
    check abs(obs["parts"]["a"]["bbox_min"][0].getFloat() + 0.5) < 1e-9
    discard drawingbadgerSessionSolve(solveId, "{", 0.0, 0'u32)
    check isErr()
    check txt().contains("invalid pinned list")
    discard drawingbadgerSessionSolve(solveId, "[\"a\"]", -1.0, 0'u32)
    check isErr()
    check txt().contains("non-negative")
    drawingbadgerSessionFree(solveId)

    let fuseId = drawingbadgerSessionNew()
    discard drawingbadgerSessionEval(fuseId,
      "a = box(1,1,1)\nb = box(1,1,1) | translate(1,0,0)\n", 0'u32, 0'u32)
    check not isErr()
    discard drawingbadgerSessionFuse(fuseId)
    check not isErr()
    check txt().contains("fuse: components=1")
    discard drawingbadgerSessionInspect(fuseId)
    check asJson()["parts"].len == 1
    drawingbadgerSessionFree(fuseId)

  test "features payload":
    let id = boxedSession()
    discard drawingbadgerSessionFeatures(id, "")
    check not isErr()
    let payload = asJson()
    check payload["part"].getStr() == "b"
    check payload["unit"].getStr() == "m"
    check payload["text"].getStr().contains("features(b)")
    let feats = payload["features"]
    check feats["bbox_min"].len == 3
    check feats["planes"].len > 0
    check feats["cylinders"].kind == JArray
    discard drawingbadgerSessionFeatures(id, "b")
    check not isErr()
    discard drawingbadgerSessionFeatures(9999'u32, "")
    check txt() == "invalid session id 9999"
    drawingbadgerSessionFree(id)
