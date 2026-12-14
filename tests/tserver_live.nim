## Live smoke test: a real server on an ephemeral loopback port,
## real socket requests per protocol path, then shutdown.
##
## The test forks after binding: the child runs `serveListener` (the
## production accept loop, which itself forks per-connection
## workers), the parent drives real HTTP requests over sockets, then
## kills and reaps the child.

import std/[json, net, strutils, unittest]

import builderbadger/server/[base64, httpio, server]

when defined(posix):
  from std/posix import fork, kill, waitpid, Pid, SIGTERM, exitnow

proc connectClient(port: Port): Socket =
  result = newSocket()
  result.connect("127.0.0.1", port)

proc recvResponse(s: Socket, timeoutMs: int = 5000): string =
  ## Read one complete HTTP response (head + Content-Length body).
  var buf = ""
  var byteBuf: array[0..0, char]
  while true:
    var n = 0
    try:
      n = s.recv(addr(byteBuf[0]), 1, timeoutMs)
    except TimeoutError:
      break
    if n == 0:
      break
    buf.add byteBuf[0]
    let headEnd = buf.find("\r\n\r\n")
    if headEnd >= 0:
      var clen = -1
      for line in buf[0..<headEnd].split("\r\n"):
        if line.toLowerAscii().startsWith("content-length:"):
          clen = parseInt(line.split(':', 1)[1].strip())
      if clen >= 0 and buf.len - (headEnd + 4) >= clen:
        break
  buf

proc request(port: Port, raw: string): string =
  let s = connectClient(port)
  defer: s.close()
  s.send(raw)
  recvResponse(s)

proc postRaw(port: Port, path: string, body: string): string =
  request(port, "POST " & path & " HTTP/1.1\r\nHost: localhost\r\n" &
    "Content-Length: " & $body.len & "\r\n\r\n" & body)

proc statusLine(resp: string): string =
  resp.split("\r\n", 1)[0]

proc respBody(resp: string): string =
  resp.split("\r\n\r\n", 1)[1]

suite "server live smoke":
  test "serve_health_spec_eval_process_then_shutdown":
    let listener = bindListener("127.0.0.1:0")
    let port = listener.getLocalAddr()[1]
    let fd = cint(listener.getFd())
    let pid = fork()
    if int(pid) == 0:
      serveListener(listener, 2, nil)
      exitnow(0)
    check int(pid) > 0
    let serverPid = pid
    closeFd(fd)

    # Health on the ephemeral port.
    let health = request(port, "GET /health HTTP/1.1\r\nHost: x\r\n\r\n")
    check statusLine(health) == "HTTP/1.1 200 OK"
    check respBody(health) == "{\"status\":\"ok\",\"version\":\"0.1.0\",\"workers\":2}"

    # Spec topic.
    let spec = request(port, "GET /spec?topic=scene HTTP/1.1\r\nHost: x\r\n\r\n")
    check statusLine(spec) == "HTTP/1.1 200 OK"
    check respBody(spec).contains("Multi-Object Scene Graph")

    # Eval (JSON format), the core request path.
    let evalBody = "{\"code\":\"p = box(1,1,1)\"}"
    let evalResp = postRaw(port, "/v1/eval", evalBody)
    check statusLine(evalResp) == "HTTP/1.1 200 OK"
    let evalJson = parseJson(respBody(evalResp))
    check evalJson["ok"].getBool() == true
    check evalJson["parts"]["p"]["verts"].getInt() == 8

    # Eval binary (GLB) + process roundtrip through the live socket.
    let glbResp = postRaw(port, "/v1/eval",
      "{\"code\":\"p = box(10,20,30)\",\"format\":\"glb\"}")
    check statusLine(glbResp) == "HTTP/1.1 200 OK"
    check glbResp.contains("X-Drawingbadger-Faces: 6")
    let glbBytes = bytesOf(respBody(glbResp))
    let procBody = $(%*{
      "asset_base64": base64Encode(glbBytes),
      "input_format": "glb",
      "output_format": "stl",
      "unit": "mm",
    })
    let procResp = postRaw(port, "/v1/process", procBody)
    check statusLine(procResp) == "HTTP/1.1 200 OK"
    check procResp.contains("Content-Type: model/stl")
    check procResp.contains("X-Drawingbadger-Faces: 12")

    # Expect: 100-continue handshake, byte for byte.
    block:
      let s = connectClient(port)
      defer: s.close()
      s.send("POST /v1/eval HTTP/1.1\r\nHost: x\r\n" &
        "Expect: 100-continue\r\nContent-Length: " & $evalBody.len & "\r\n\r\n")
      var interim = ""
      var one: array[0..0, char]
      while interim.len < 25:
        check s.recv(addr(one[0]), 1, 5000) == 1
        interim.add one[0]
      check interim == "HTTP/1.1 100 Continue\r\n\r\n"
      s.send(evalBody)
      check statusLine(recvResponse(s)) == "HTTP/1.1 200 OK"

    # Transport guards over the wire.
    check statusLine(request(port,
      "POST /v1/eval HTTP/1.1\r\nHost: x\r\nContent-Length: nope\r\n\r\n")) ==
      "HTTP/1.1 400 Bad Request"
    check statusLine(request(port,
      "POST /v1/eval HTTP/1.1\r\nHost: x\r\nTransfer-Encoding: chunked\r\n\r\n")) ==
      "HTTP/1.1 501 Not Implemented"
    check statusLine(request(port,
      "POST /v1/eval HTTP/1.1\r\nHost: x\r\nContent-Length: 16777217\r\n\r\n")) ==
      "HTTP/1.1 413 Payload Too Large"
    let notFound = request(port, "GET /nope HTTP/1.1\r\nHost: x\r\n\r\n")
    check statusLine(notFound) == "HTTP/1.1 404 Not Found"
    check respBody(notFound).contains("unknown route GET /nope")

    # Concurrency: a partial request on one connection does not block
    # a complete request on another (workers=2).
    block:
      let a = connectClient(port)
      defer: a.close()
      a.send("GET /health HTTP/1.1\r\nHost: x\r\n")
      let bResp = request(port, "GET /health HTTP/1.1\r\nHost: x\r\n\r\n")
      check statusLine(bResp) == "HTTP/1.1 200 OK"
      a.send("\r\n")
      check statusLine(recvResponse(a)) == "HTTP/1.1 200 OK"

    # Shutdown: SIGTERM runs the server's graceful teardown (kills and
    # reaps its forked workers, closes the listener) and the child exits
    # 0 — a signal death would leave the signal number in the low byte.
    discard kill(Pid(serverPid), SIGTERM)
    var status: cint
    discard waitpid(Pid(serverPid), status, 0)
    check status == 0
    var refused = false
    try:
      let s = connectClient(port)
      s.close()
    except OSError:
      refused = true
    check refused
