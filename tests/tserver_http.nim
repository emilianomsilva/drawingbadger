## HTTP wire layer: ports of the reference's `read_line_limited`
## tests, plus response-shape checks over a real socketpair.

import std/[json, net, options, strutils, unicode, unittest]

import builderbadger/server/[connection, httpio, server]

proc tcpPair(): (Socket, Socket) =
  ## `(client, accepted)` connected pair on an ephemeral loopback port.
  let listener = bindListener("127.0.0.1:0")
  var client = newSocket()
  client.connect("127.0.0.1", listener.getLocalAddr()[1])
  var accepted: Socket
  var peer = ""
  listener.acceptAddr(accepted, peer)
  listener.close()
  (client, accepted)

proc serverFd(pair: (Socket, Socket)): cint =
  cint(pair[1].getFd())

proc sendAll(s: Socket, data: string) =
  s.send(data)

proc recvRaw(s: Socket, timeoutMs: int = 3000): string =
  # Byte-wise reads: `std/net`'s sized string recv tries to fill the
  # whole buffer, which stalls on a still-open test socket.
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

suite "server http":
  test "read_line_limited_handles_multibyte_utf8_across_buffer_chunks":
    # Port of the reference test: split a 3-byte UTF-8 char across tiny
    # reader chunks ('€' = E2 82 AC) and still decode the whole line.
    let pair = tcpPair()
    defer: pair[0].close()
    defer: pair[1].close()
    let payload = "X-Test: \u20acuro\r\n"
    sendAll(pair[0], payload)
    var reader = initConnReader(serverFd(pair), chunkSize = 2)
    let (line, err) = readLineLimited(reader, 1024, 3000)
    check err == none(ReadLineError)
    check line == payload

  test "read_line_limited_distinguishes_too_long_and_invalid_utf8":
    block:
      let pair = tcpPair()
      defer: pair[0].close()
      defer: pair[1].close()
      sendAll(pair[0], "abcdef\n")
      var reader = initConnReader(serverFd(pair))
      let (_, err) = readLineLimited(reader, 4, 3000)
      check err == some(rleTooLong)
    block:
      let pair = tcpPair()
      defer: pair[0].close()
      defer: pair[1].close()
      sendAll(pair[0], "\xff\xfe\n")
      var reader = initConnReader(serverFd(pair))
      let (_, err) = readLineLimited(reader, 32, 3000)
      check err == some(rleInvalidUtf8)

  test "read_line_timeout_and_eof_shapes":
    block:
      let pair = tcpPair()
      defer: pair[0].close()
      defer: pair[1].close()
      var reader = initConnReader(serverFd(pair))
      let (_, err) = readLineLimited(reader, 1024, 60)
      check err == some(rleTimedOut)
    block:
      let pair = tcpPair()
      defer: pair[1].close()
      sendAll(pair[0], "partial-without-newline")
      pair[0].close()
      var reader = initConnReader(serverFd(pair))
      let (line, err) = readLineLimited(reader, 1024, 3000)
      check err == none(ReadLineError)
      check line == "partial-without-newline"
    block:
      let pair = tcpPair()
      defer: pair[1].close()
      pair[0].close()
      var reader = initConnReader(serverFd(pair))
      let (line, err) = readLineLimited(reader, 1024, 3000)
      check err == none(ReadLineError)
      check line == ""

  test "read_some_into_preserves_buffered_body_across_fills":
    # Body bytes already buffered behind the header line must survive
    # the header/body boundary, and bytes arriving in later fills must
    # land at the right offset (tiny chunks force many fills).
    let pair = tcpPair()
    defer: pair[0].close()
    defer: pair[1].close()
    sendAll(pair[0], "first\r\n0123456789")
    var reader = initConnReader(serverFd(pair), chunkSize = 2)
    let (line, err) = readLineLimited(reader, 1024, 3000)
    check err == none(ReadLineError)
    check line == "first\r\n"
    var body = newSeq[byte](10)
    var total = 0
    var guard = 0
    while total < body.len:
      let (n, kind) = readSomeInto(reader, body, total,
        body.len - total, 3000)
      check kind == brkData
      check n > 0
      total += n
      inc guard
      check guard < 100
    check stringOf(body) == "0123456789"

  test "content_type_for_matches_reference":
    check contentTypeFor("glb") == "model/gltf-binary"
    check contentTypeFor("obj") == "text/plain; charset=utf-8"
    check contentTypeFor("stl") == "model/stl"
    check contentTypeFor("3mf") == "model/3mf"
    check contentTypeFor("step") == "application/step"
    check contentTypeFor("stp") == "application/step"
    check contentTypeFor("png") == "image/png"
    check contentTypeFor("svg") == "image/svg+xml"
    check contentTypeFor("xyz") == "application/octet-stream"

  test "write_to_emits_reference_head_shape":
    let pair = tcpPair()
    defer: pair[0].close()
    defer: pair[1].close()
    var resp = jsonResponse(200, "OK", newJObject())
    resp.headers.add ("X-Test", "1")
    resp.writeTo(serverFd(pair))
    let raw = recvRaw(pair[0])
    check raw.startsWith(
      "HTTP/1.1 200 OK\r\n" &
      "Content-Type: application/json; charset=utf-8\r\n" &
      "Content-Length: 2\r\n" &
      "Connection: close\r\n" &
      "X-Test: 1\r\n" &
      "\r\n" &
      "{}")

  test "split_whitespace_rust_unicode_semantics":
    # Rust `char::is_whitespace` (Unicode White_Space) tokenization.
    check splitWhitespaceRust("GET\u00A0/health\u3000HTTP/1.1\r\n") ==
      @["GET", "/health", "HTTP/1.1"]
    check splitWhitespaceRust(" \t GET\u2028\u2029/health\u2007 HTTP/1.1 ") ==
      @["GET", "/health", "HTTP/1.1"]
    check splitWhitespaceRust("GET\x0b/health\x0cHTTP/1.1") ==
      @["GET", "/health", "HTTP/1.1"]
    check splitWhitespaceRust("") == newSeq[string]()
    check splitWhitespaceRust(" \u00A0\u3000\t") == newSeq[string]()
    # Not White_Space: zero-width space, BOM-as-char, Mongolian vowel sep.
    check splitWhitespaceRust("GET\u200B/health HTTP/1.1") ==
      @["GET\u200B/health", "HTTP/1.1"]
    check splitWhitespaceRust("GET\uFEFF/health HTTP/1.1") ==
      @["GET\uFEFF/health", "HTTP/1.1"]
    check splitWhitespaceRust("GET\u180E/health HTTP/1.1") ==
      @["GET\u180E/health", "HTTP/1.1"]
    check isRustWhitespace(Rune(0x000B))
    check isRustWhitespace(Rune(0x0085))
    check isRustWhitespace(Rune(0x00A0))
    check isRustWhitespace(Rune(0x2009))
    check isRustWhitespace(Rune(0x2028))
    check isRustWhitespace(Rune(0x3000))
    check not isRustWhitespace(Rune(0x200B))
    check not isRustWhitespace(Rune(0xFEFF))
    check not isRustWhitespace(Rune(0x180E))

  test "request_line_exotic_separators_route_like_rust":
    proc roundTrip(raw: string): string =
      let pair = tcpPair()
      defer: pair[0].close()
      # `handleConnection` owns and closes the accepted fd, so the
      # server-side Socket wrapper is deliberately not closed here.
      sendAll(pair[0], raw)
      handleConnection(serverFd(pair), 2)
      recvRaw(pair[0])
    for sep in ["\u00A0", "\u2028", "\u2029", "\u3000", "\t", "\u0085", "\u2007"]:
      let resp = roundTrip("GET" & sep & "/health" & sep &
        "HTTP/1.1\r\nHost: x\r\n\r\n")
      check resp.startsWith("HTTP/1.1 200 OK\r\n")
      check resp.contains("\"workers\":2")
    # All-separator ZWSP request line is a single token: malformed,
    # exactly like the reference.
    let bad = roundTrip("GET\u200B/health\u200BHTTP/1.1\r\nHost: x\r\n\r\n")
    check bad.startsWith("HTTP/1.1 400 Bad Request\r\n")
    check bad.contains("\"error\":\"malformed HTTP request\"")
    # ZWSP inside the method token routes to 404 with the token echoed.
    let notFound = roundTrip("GE\u200BT /health HTTP/1.1\r\nHost: x\r\n\r\n")
    check notFound.startsWith("HTTP/1.1 404 Not Found\r\n")
    check notFound.contains("unknown route GE\u200BT /health")

  test "read_line_error_texts":
    check readLineErrorText(rleTooLong) == "header line exceeds limit"
    check readLineErrorText(rleInvalidUtf8) == "invalid utf-8 in header"
    check readLineErrorText(rleTimedOut) == "request read timeout"
    check readLineErrorText(rleIo) == "read error"
