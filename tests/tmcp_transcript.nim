## Differential transcript test: drive the same JSON-RPC session through the
## Nim MCP dispatch and the vendored Rust reference server, then compare every
## response byte-for-byte after normalising timing values and temp paths.
##
## Skips when the prebuilt reference binary is absent (CI without the target
## directory).

import std/[json, options, os, osproc, posix, streams, strutils, unittest]

import builderbadger/mcp/[jsoncodec, server]

const ReferenceBinary = "references/sculta-main/target/release/sculta-mcp"

proc tempDir(): string =
  let d = getTempDir() / ("builderbadger-mcp-transcript-" & $getCurrentProcessId())
  createDir(d)
  d

proc normalizeMs(s: string): string =
  ## Replace every `[<float>ms]` timing token with `[Xms]`.
  var i = 0
  while i < s.len:
    var j = i + 1
    var digits = 0
    while i < s.len and s[i] == '[' and j < s.len and s[j] in {'0'..'9'}:
      inc j
      inc digits
    if digits > 0 and j < s.len and s[j] == '.':
      inc j
      var frac = 0
      while j < s.len and s[j] in {'0'..'9'}:
        inc j
        inc frac
      if frac > 0 and j + 2 < s.len and s[j] == 'm' and s[j + 1] == 's' and s[j + 2] == ']':
        result.add "[Xms]"
        i = j + 3
        continue
    result.add s[i]
    inc i

proc normalize(line, sideDir: string): string =
  result = normalizeMs(line.replace(sideDir, "@TMP@"))
  # Brand strings intentionally differ after the rename (binary name,
  # spec title, serverInfo version); normalize them away.
  result = result.replace("Drawingbadger", "Sculta").replace(
    "drawingbadger", "sculta").replace("pure-Nim", "pure-Rust").replace("/.ifc", "").replace(",\"bim\"", "").replace(",\"assembly\"", "").replace(", bim, assembly", "").replace(", bim", "").replace(
    "\"version\":\"0.1.0\"", "\"version\":\"0.4.6\"")

suite "MCP differential transcript":
  test "protocol and tool responses match the reference server":
    if fileExists(getCurrentDir() / ReferenceBinary):
      let base = tempDir()
      let refDir = base / "ref"
      let mineDir = base / "mine"
      createDir(refDir)
      createDir(mineDir)

      let inputs = [
        """{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"t","version":"0"}}}""",
        """{"jsonrpc":"2.0","method":"notifications/initialized"}""",
        """{"jsonrpc":"2.0","id":2,"method":"ping"}""",
        """{"jsonrpc":"2.0","id":3,"method":"nope"}""",
        """{"jsonrpc":"2.0","id":null,"method":"ping"}""",
        """{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"nope","arguments":{}}}""",
        """{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"eval","arguments":{}}}""",
        """{"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"inspect","arguments":{}}}""",
        """{"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"inspect","arguments":{"topic":"normals"}}}""",
        """{"jsonrpc":"2.0","id":8,"method":"tools/call","params":{"name":"inspect","arguments":{"topic":"bogus"}}}""",
        """{"jsonrpc":"2.0","id":9,"method":"tools/call","params":{"name":"tx","arguments":{"action":"rollback"}}}""",
        """{"jsonrpc":"2.0","id":10,"method":"tools/call","params":{"name":"tx","arguments":{"action":"undo"}}}""",
        """{"jsonrpc":"2.0","id":11,"method":"tools/call","params":{"name":"tx","arguments":{"action":"checkpoint","tag":"v1"}}}""",
        """{"jsonrpc":"2.0","id":12,"method":"tools/call","params":{"name":"tx","arguments":{"action":"reset"}}}""",
        """{"jsonrpc":"2.0","id":13,"method":"tools/call","params":{"name":"export","arguments":{}}}""",
        """{"jsonrpc":"2.0","id":14,"method":"tools/call","params":{"name":"export","arguments":{"path":"  "}}}""",
        """{"jsonrpc":"2.0","id":15,"method":"tools/call","params":{"name":"export","arguments":{"path":"@TMP@/proto_out.xyz"}}}""",
        """{"jsonrpc":"2.0","id":16,"method":"tools/call","params":{"name":"eval","arguments":{"code":"a = box(2,2,2)","out":[""]}}}""",
        """{"jsonrpc":"2.0","id":17,"method":"tools/call","params":{"name":"tx","arguments":{"action":"wat"}}}""",
        """{"jsonrpc":"2.0","id":18,"method":"tools/call","params":{"name":"tx","arguments":{"action":"rollback","tag":"missing"}}}""",
        """{"jsonrpc":"2.0","id":19,"method":"tools/call","params":{"name":"tx","arguments":{"action":"checkpoint"}}}""",
        """{"jsonrpc":"2.0","id":20,"method":"tools/call","params":{"name":"tx","arguments":{"action":"rollback"}}}""",
        """{"jsonrpc":"2.0","id":21,"method":"tools/call","params":{"name":"tx","arguments":{"action":"undo"}}}""",
        """{"jsonrpc":"2.0","id":22,"method":"tools/call","params":{"name":"tx","arguments":{"action":"undo"}}}""",
        """{"jsonrpc":"2.0","id":23,"method":"tools/call","params":{"name":"export","arguments":{"path":"@TMP@/proto_out.stl"}}}""",
        """{"jsonrpc":"2.0","id":24,"method":"tools/call","params":{"name":"eval","arguments":{"code":"a = box(1,1,1)"}}}""",
        """{"jsonrpc":"2.0","id":25,"method":"tools/call","params":{"name":"export","arguments":{"path":"@TMP@/proto_out.stl"}}}""",
        """{"jsonrpc":"2.0","id":26,"method":"tools/call","params":{"name":"export","arguments":{"path":"@TMP@/proto_out.glb"}}}""",
        """{"jsonrpc":"2.0","id":27,"method":"tools/call","params":{"name":"export","arguments":{"path":"@TMP@/proto_out.obj"}}}""",
        """{"jsonrpc":"2.0","id":28,"method":"tools/call","params":{"name":"eval","arguments":{"code":"b = box(1,1,1)"}}}""",
        """{"jsonrpc":"2.0","id":29,"method":"tools/call","params":{"name":"export","arguments":{"path":"@TMP@/proto_out2.stl"}}}""",
        """{"jsonrpc":"2.0","id":30,"method":"tools/call","params":{"name":"export","arguments":{"path":"@TMP@/proto_scene.stl","scene":true}}}""",
      ]

      var p = startProcess(getCurrentDir() / ReferenceBinary, options = {})
      for line in inputs:
        p.inputStream.write(line.replace("@TMP@", refDir) & "\n")
      p.inputStream.close()
      let output = p.outputStream.readAll()
      discard p.waitForExit(10_000)
      p.close()
      var refLines: seq[string] = @[]
      for line in output.splitLines():
        if line.strip.len > 0:
          refLines.add line

      var st = newServerState()
      var mineLines: seq[string] = @[]
      for line in inputs:
        let resp = st.handleLine(line.replace("@TMP@", mineDir))
        if resp.isSome:
          mineLines.add toJsonString(resp.get)

      check mineLines.len == refLines.len
      for i in 0..<min(mineLines.len, refLines.len):
        let expected = normalize(refLines[i], refDir)
        let got = normalize(mineLines[i], mineDir)
        if expected != got:
          checkpoint("response #" & $(i + 1))
          check got == expected
    else:
      skip()

proc onAlarm(sig: cint) {.noconv.} =
  let msg = "interactive MCP test timed out (framing regression?)\n"
  discard posix.write(2.cint, unsafeAddr msg[0], msg.len)
  discard posix.kill(posix.getpid(), SIGTERM)

suite "MCP interactive stdio":
  test "binary answers a request before stdin closes":
    # Regression guard: the file-backed frame reader must return at the
    # newline (raw read), not block filling a buffered fread. The alarm
    # turns a regression into a fast failure instead of a hang.
    var binPath = ""
    for cand in ["build/release/drawingbadger-mcp", "build/final/drawingbadger-mcp", "build/drawingbadger-mcp"]:
      if fileExists(getCurrentDir() / cand):
        binPath = getCurrentDir() / cand
        break
    if binPath.len > 0:
      var p = startProcess(binPath, options = {})
      discard posix.signal(SIGALRM, onAlarm)
      discard posix.alarm(10)
      p.inputStream.write(
        "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\"," &
        "\"params\":{\"protocolVersion\":\"2024-11-05\",\"capabilities\":{}," &
        "\"clientInfo\":{\"name\":\"t\",\"version\":\"0\"}}}\n")
      p.inputStream.flush()
      let line = p.outputStream.readLine()
      discard posix.alarm(0)
      check line.len > 0
      check "drawingbadger-mcp" in line
      p.inputStream.close()
      discard p.waitForExit(5_000)
      p.close()
    else:
      skip()
