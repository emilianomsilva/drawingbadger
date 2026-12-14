## Route handlers (`/health`, `/spec`, `/v1/eval`, `/v1/process`)
## exercised directly through `routeRequest`/`handleProcess`.
##
## Includes a port of the reference's
## `process_converts_glb_metres_to_the_requested_unit` test.

import std/[json, math, strutils, unittest]

import builderbadger/core/[exporters, importers, mesh, primitives, vecmath]
import builderbadger/lang/specs
import builderbadger/server/[base64, connection, httpio]

proc post(path: string, body: string): HttpResponse =
  routeRequest("POST", path, bytesOf(body), 2)

proc postJson(path: string, obj: JsonNode): HttpResponse =
  post(path, $obj)

proc bodyJson(resp: HttpResponse): JsonNode =
  parseJson(stringOf(resp.body))

proc headerVal(resp: HttpResponse, name: string): string =
  for (k, v) in resp.headers:
    if k == name:
      return v
  ""

suite "server routing":
  test "health_shape":
    let resp = routeRequest("GET", "/health", @[], 3)
    check resp.status == 200
    check resp.contentType == "application/json; charset=utf-8"
    let body = bodyJson(resp)
    check body["status"].getStr() == "ok"
    check body["version"].getStr() == "0.1.0"
    check body["workers"].getInt() == 3
    check stringOf(resp.body) == "{\"status\":\"ok\",\"version\":\"0.1.0\",\"workers\":3}"

  test "spec_variants_and_precedence":
    let pipe = routeRequest("GET", "/spec", @[], 1)
    check pipe.status == 200
    check pipe.contentType == "text/plain; charset=utf-8"
    check stringOf(pipe.body) == SPEC_PIPE
    check stringOf(routeRequest("GET", "/spec?dialect=compact", @[], 1).body) == SPEC_COMPACT
    check stringOf(routeRequest("GET", "/spec?gbnf=1", @[], 1).body) == SPEC_PIPE_GBNF
    # topic wins over gbnf; empty topic falls through to gbnf.
    check stringOf(routeRequest("GET", "/spec?topic=deform&gbnf=1", @[], 1).body) == specTopic("deform")
    check stringOf(routeRequest("GET", "/spec?topic=&gbnf=1", @[], 1).body) == SPEC_PIPE_GBNF
    # first topic= segment wins.
    check stringOf(routeRequest("GET", "/spec?topic=uv&topic=deform", @[], 1).body) == specTopic("uv")
    # segment match is exact: gbnf=12 is not gbnf=1.
    check stringOf(routeRequest("GET", "/spec?gbnf=12", @[], 1).body) == SPEC_PIPE

  test "spec_unknown_topic":
    let resp = routeRequest("GET", "/spec?topic=NOPE", @[], 1)
    check resp.status == 400
    check bodyJson(resp)["error"].getStr() ==
      "unknown spec topic 'nope' (valid: deform, curves, uv, remesh, scene, bim, assembly)"

  test "unknown_route_uses_full_target":
    let resp = routeRequest("DELETE", "/health?x=1", @[], 1)
    check resp.status == 404
    check bodyJson(resp)["error"].getStr() ==
      "unknown route DELETE /health?x=1; valid endpoints: GET /health, " &
      "GET /spec, POST /v1/eval, POST /v1/process"
    check bodyJson(resp)["ok"].getBool() == false

suite "server eval":
  test "json_format_shape":
    let resp = postJson("/v1/eval", %*{"code": "p = box(1,1,1)"})
    check resp.status == 200
    check headerVal(resp, "X-Drawingbadger-Exec-Ms").len > 0
    let body = bodyJson(resp)
    check body["ok"].getBool() == true
    check body["parts"]["p"]["verts"].getInt() == 8
    check body["parts"]["p"]["faces"].getInt() == 6
    check body["parts"]["p"]["watertight"].getBool() == true
    check body["parts"]["p"]["non_manifold_edges"].getInt() == 0
    check body["parts"]["p"]["volume"].getFloat() == 1.0
    check body["diff"].getStr() == "+p (vol=1.000)"
    check body["warnings"].len == 0
    check body["text"].getStr().contains("- p: V=8 F=6 WT=ok")
    check body["elapsed_ms"].getFloat() >= 0.0

  test "assembly_fix_and_fuse_flags":
    let fixed = postJson("/v1/eval", %*{
      "code": "a = box(1,1,1)\nb = box(1,1,1) | translate(0.5,0,0)\n",
      "fix_collisions": true,
      "pinned": ["a"],
    })
    check fixed.status == 200
    let fixedBody = bodyJson(fixed)
    check fixedBody["solve"]["converged"].getBool()
    check fixedBody["solve"]["moves"][0]["part"].getStr() == "b"
    check fixedBody["parts"]["b"]["bbox_min"][0].getFloat() >= 0.5 - 1e-6
    check fixedBody["parts"]["a"]["bbox_min"][0].getFloat() == -0.5
    check fixedBody["text"].getStr().contains("solve: converged=true")

    let bad = postJson("/v1/eval", %*{
      "code": "a = box(1,1,1)",
      "fix_collisions": true,
      "solve_clearance": -1.0,
    })
    check bad.status == 400
    check bodyJson(bad)["error"].getStr() ==
      "solve_clearance must be a non-negative number"

    let unknown = postJson("/v1/eval", %*{
      "code": "a = box(1,1,1)",
      "fix_collisions": true,
      "pinned": ["nope"],
    })
    check unknown.status == 422
    check bodyJson(unknown)["error"].getStr().contains("unknown part 'nope'")

    let fused = postJson("/v1/eval", %*{
      "code": "a = box(1,1,1)\nb = box(1,1,1) | translate(1,0,0)\n",
      "fuse_touching": true,
    })
    check fused.status == 200
    let fusedBody = bodyJson(fused)
    check fusedBody["fuse"]["components"].len == 1
    check fusedBody["fuse"]["components"][0]["name"].getStr() == "a"
    check fusedBody["fuse"]["components"][0]["members"].len == 2
    check fusedBody["text"].getStr().contains("fuse: components=1")

  test "text_format":
    let resp = postJson("/v1/eval", %*{"code": "p = box(1,1,1)", "format": ".TEXT"})
    check resp.status == 200
    check resp.contentType == "text/plain; charset=utf-8"
    check stringOf(resp.body).startsWith("OK [")
    check headerVal(resp, "X-Drawingbadger-Exec-Ms").len > 0

  test "request_validation_errors":
    let badJson = post("/v1/eval", "{oops")
    check badJson.status == 400
    check bodyJson(badJson)["error"].getStr() ==
      "invalid JSON: key must be a string at line 1 column 2"
    check bodyJson(post("/v1/eval", ""))["error"].getStr() ==
      "invalid JSON: EOF while parsing a value at line 1 column 0"
    check bodyJson(postJson("/v1/eval", %*{"x": 1}))["error"].getStr() ==
      "missing 'code' string"
    check bodyJson(post("/v1/eval", "[1,2]"))["error"].getStr() ==
      "missing 'code' string"
    check bodyJson(postJson("/v1/eval", %*{"code": 5}))["error"].getStr() ==
      "missing 'code' string"
    check bodyJson(postJson("/v1/eval", %*{
      "code": "p = box(1,1,1)", "dialect": "wat"}))["error"].getStr() ==
      "unknown dialect 'wat' (use 'pipe' or 'compact')"
    check bodyJson(postJson("/v1/eval", %*{
      "code": "p = box(1,1,1)", "unit": "furlong"}))["error"].getStr() ==
      "unknown unit 'furlong' (valid: m, cm, mm, um, in, ft)"

  test "asset_decode_error_reports_first_sorted_key":
    let resp = postJson("/v1/eval", %*{
      "code": "p = box(1,1,1)",
      "assets": {"b.glb": "bad!", "a.glb": "*bad*"}})
    check resp.status == 400
    check bodyJson(resp)["error"].getStr() ==
      "asset 'a.glb' base64 decode: invalid base64 byte 0x2a"

  test "eval_errors_are_422":
    let resp = postJson("/v1/eval", %*{"code": "p = nosuchop(1)"})
    check resp.status == 422
    check bodyJson(resp)["ok"].getBool() == false
    check bodyJson(resp)["error"].getStr().contains("unknown function 'nosuchop'")
    let strict = postJson("/v1/eval", %*{
      "code": "p = box(1,1,1) | cut(box(3,3,3))"})
    check strict.status == 422
    let relaxed = postJson("/v1/eval", %*{
      "code": "p = box(1,1,1) | cut(box(3,3,3))", "strict": false})
    check relaxed.status == 200
    check bodyJson(relaxed)["ok"].getBool() == false

  test "filesystem_import_disabled_but_assets_load":
    let resp = postJson("/v1/eval", %*{"code": "p = load(\"nope.glb\")"})
    check resp.status == 422
    check bodyJson(resp)["error"].getStr().contains(
      "filesystem import disabled in sandboxed mode; " &
      "upload 'nope.glb' in request assets")
    let glb = writeGlbBytes(makeBox(1.0, 1.0, 1.0, 1), true)
    let loaded = postJson("/v1/eval", %*{
      "code": "p = load(\"item.glb\")",
      "assets": {"item.glb": base64Encode(glb)},
      "format": "text"})
    check loaded.status == 200
    check stringOf(loaded.body).contains("parts=1")

  test "binary_formats_and_headers":
    let glb = postJson("/v1/eval", %*{"code": "p = box(1,1,1)", "format": "glb"})
    check glb.status == 200
    check glb.contentType == "model/gltf-binary"
    check stringOf(glb.body)[0..3] == "glTF"
    check headerVal(glb, "X-Drawingbadger-Watertight") == "true"
    check headerVal(glb, "X-Drawingbadger-NonManifold") == "0"
    check headerVal(glb, "X-Drawingbadger-Verts") == "8"
    check headerVal(glb, "X-Drawingbadger-Faces") == "6"
    let png = postJson("/v1/eval", %*{
      "code": "p = box(1,1,1)", "format": "png", "size": 128})
    check png.contentType == "image/png"
    check png.body[0] == byte(0x89) and png.body[1] == byte('P')
    let svg = postJson("/v1/eval", %*{
      "code": "p = box(1,1,1)\nq = box(2,2,2)", "format": "svg", "part": "q"})
    check svg.contentType == "image/svg+xml"
    let svgText = stringOf(svg.body)
    check svgText.contains("<svg")
    check svgText.contains("PART: q")
    check not svgText.contains("\\\"")
    let stl = postJson("/v1/eval", %*{"code": "p = box(1,1,1)", "format": ".STL"})
    check stl.contentType == "model/stl"
    check stl.body.len == 84 + 12 * 50

  test "binary_unknown_part_and_bad_format":
    let unknown = postJson("/v1/eval", %*{
      "code": "p = box(1,1,1)", "format": "glb", "part": "zz"})
    check unknown.status == 422
    check bodyJson(unknown)["error"].getStr() ==
      "unknown part 'zz' (existing parts: p)"
    let badFmt = postJson("/v1/eval", %*{
      "code": "p = box(1,1,1)", "format": "xyz"})
    check badFmt.status == 400
    check bodyJson(badFmt)["error"].getStr() ==
      "unsupported export extension '.xyz' " &
      "(supported: .glb, .obj, .stl, .3mf, .step)"

suite "server process":
  test "process_converts_glb_metres_to_the_requested_unit":
    # Port of the reference test.
    let process = proc(inFmt: string, asset: seq[byte], outFmt: string,
        unit: string): Vec3 =
      let resp = postJson("/v1/process", %*{
        "asset_base64": base64Encode(asset),
        "input_format": inFmt,
        "output_format": outFmt,
        "unit": unit,
      })
      check resp.status == 200
      importMeshBytes(resp.body, outFmt).aabb().size
    let close = proc(a: Vec3, b: Vec3): bool =
      (a - b).len < 1e-6 * b.len

    # A GLB is in metres on both ends, so GLB -> GLB keeps its size
    # for every unit.
    let glb = writeGlbBytes(makeBox(0.1, 0.2, 0.3, 1), true)
    let metres = readGlbBytes(glb).aabb().size
    for unit in ["m", "cm", "mm", "in"]:
      let size = process("glb", glb, "glb", unit)
      check close(size, metres)
    # Unit-less STL output carries the model in the requested unit.
    check close(process("glb", glb, "stl", "mm"), metres * 1000.0)
    # Unit-less STL input is already in model units and is left alone.
    let stl = writeStlBinaryBytes(makeBox(10.0, 20.0, 30.0, 1))
    let size = process("stl", stl, "stl", "mm")
    check close(size, vec3(10.0, 20.0, 30.0))

  test "process_validation_errors":
    let glbB64 = base64Encode(writeGlbBytes(makeBox(10.0, 20.0, 30.0, 1), true))
    check postJson("/v1/process", %*{}).status == 400
    check bodyJson(postJson("/v1/process", %*{}))["error"].getStr() ==
      "missing 'asset_base64'"
    check bodyJson(postJson("/v1/process", %*{
      "asset_base64": "a*b"}))["error"].getStr() ==
      "invalid base64 byte 0x2a"
    # Import runs before unit/scale validation.
    let badImport = postJson("/v1/process", %*{
      "asset_base64": base64Encode(bytesOf("hello")), "unit": "furlong"})
    check badImport.status == 422
    check bodyJson(postJson("/v1/process", %*{
      "asset_base64": glbB64, "unit": "furlong"}))["error"].getStr() ==
      "unknown unit 'furlong' (valid: m, cm, mm, um, in, ft)"
    check bodyJson(postJson("/v1/process", %*{
      "asset_base64": glbB64, "scale": "big"}))["error"].getStr() ==
      "'scale' must be a non-zero number or 3-element array [sx, sy, sz]"
    check bodyJson(postJson("/v1/process", %*{
      "asset_base64": glbB64, "scale": newJNull()}))["error"].getStr() ==
      "'scale' must be a non-zero number or 3-element array [sx, sy, sz]"
    check bodyJson(postJson("/v1/process", %*{
      "asset_base64": glbB64, "scale": 0}))["error"].getStr() ==
      "'scale' values must be finite and non-zero"
    check bodyJson(postJson("/v1/process", %*{
      "asset_base64": glbB64, "scale": [2, 1]}))["error"].getStr() ==
      "'scale' must be a non-zero number or 3-element array [sx, sy, sz]"
    let dec = postJson("/v1/process", %*{
      "asset_base64": glbB64, "decimate": -1})
    check dec.status == 422
    check bodyJson(dec)["error"].getStr() ==
      "decimate: ratio must be finite and > 0 (got -1)"
    check bodyJson(postJson("/v1/process", %*{
      "asset_base64": glbB64, "output_format": "xyz"}))["error"].getStr() ==
      "unsupported export extension '.xyz' " &
      "(supported: .glb, .obj, .stl, .3mf, .step)"

  test "process_scale_center_decimate":
    let glbB64 = base64Encode(writeGlbBytes(makeBox(10.0, 20.0, 30.0, 1), true))
    let scaled = postJson("/v1/process", %*{
      "asset_base64": glbB64, "output_format": "stl", "scale": [2, 1, 0.5]})
    check scaled.status == 200
    check headerVal(scaled, "X-Drawingbadger-Faces") == "12"
    let sm = importMeshBytes(scaled.body, "stl")
    let sz = sm.aabb().size
    check abs(sz.x - 20.0) < 1e-4 and abs(sz.y - 20.0) < 1e-4 and
      abs(sz.z - 15.0) < 1e-4
    let centered = postJson("/v1/process", %*{
      "asset_base64": glbB64, "output_format": "stl", "center_z0": true})
    check centered.status == 200
    let cm = importMeshBytes(centered.body, "stl")
    let bb = cm.aabb()
    check abs(bb.min.z) < 1e-5
    check abs(bb.center().x) < 1e-5 and abs(bb.center().y) < 1e-5
    let decimated = postJson("/v1/process", %*{
      "asset_base64": glbB64, "output_format": "stl", "target_faces": 4})
    check decimated.status == 200
    check parseInt(headerVal(decimated, "X-Drawingbadger-Faces")) == 4
