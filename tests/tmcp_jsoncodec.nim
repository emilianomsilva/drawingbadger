import std/[json, options, os, osproc, streams, strutils, unittest]

import builderbadger/mcp/[framing, jsoncodec]

const ReferenceBinary = "references/sculta-main/target/release/sculta-mcp"

suite "jsoncodec serialization":
  test "object keys are sorted like serde_json":
    check toJsonString(%*{"b": 1, "a": 2}) == """{"a":2,"b":1}"""
    check toJsonString(%*{"z": {"y": 1, "x": 2}}) == """{"z":{"x":2,"y":1}}"""

  test "string escaping matches serde_json":
    check toJsonString(%"a\"b\\c") == "\"a\\\"b\\\\c\""
    check toJsonString(%"line\nnext\ttab") == "\"line\\nnext\\ttab\""
    check toJsonString(%"\u0001\u001f") == "\"\\u0001\\u001f\""
    check toJsonString(%"é") == "\"é\""

  test "float formatting":
    check formatJsonFloat(0.0) == "0.0"
    check formatJsonFloat(-0.0) == "-0.0"
    check formatJsonFloat(2.0) == "2.0"
    check formatJsonFloat(3.25) == "3.25"
    check formatJsonFloat(0.1) == "0.1"
    check formatJsonFloat(0.01) == "0.01"
    check formatJsonFloat(0.0001) == "0.0001"
    check formatJsonFloat(1e-5) == "0.00001"
    check formatJsonFloat(1e-6) == "1e-6"
    check formatJsonFloat(9.9e-7) == "9.9e-7"
    check formatJsonFloat(2.5e-10) == "2.5e-10"
    check formatJsonFloat(1e15) == "1000000000000000.0"
    check formatJsonFloat(9.9e15) == "9900000000000000.0"
    check formatJsonFloat(1e16) == "1e+16"
    check formatJsonFloat(1.2345e16) == "1.2345e+16"
    check formatJsonFloat(1e20) == "1e+20"
    check formatJsonFloat(1.5e300) == "1.5e+300"
    check formatJsonFloat(5e-324) == "5e-324"
    check formatJsonFloat(1234567890123456.0) == "1234567890123456.0"

  test "arrays keep order":
    check toJsonString(%[3, 1, 2]) == "[3,1,2]"

suite "jsoncodec parsing":
  test "round trip":
    let src = """{"a":[1,2.5,true,null,"x"],"b":{"c":-3e2}}"""
    let node = parseJsonLine(src)
    check node["a"][1].getFloat() == 2.5
    check node["b"]["c"].getFloat() == -300.0
    check toJsonString(node) == """{"a":[1,2.5,true,null,"x"],"b":{"c":-300.0}}"""

  test "unicode escapes":
    check parseJsonLine("\"\\u00e9\"").getStr() == "é"
    check parseJsonLine("\"\\ud83d\\ude00\"").getStr() == "😀"

  test "minus zero parses as float -0.0 like serde_json":
    let negZero = parseJsonLine("-0")
    check negZero.kind == JFloat
    check 1.0 / negZero.getFloat() < 0.0
    check toJsonString(negZero) == "-0.0"
    check parseJsonLine("-0.0").kind == JFloat
    check parseJsonLine("0").kind == JInt

  test "integers above i64max keep exact u64 digits":
    check toJsonString(parseJsonLine("9223372036854775807")) == "9223372036854775807"
    check toJsonString(parseJsonLine("9223372036854775808")) == "9223372036854775808"
    let big = parseJsonLine("18446744073709551615")
    check isBigU64(big)
    check asBigU64(big).get == high(uint64)
    check toJsonString(big) == "18446744073709551615"
    # Beyond u64max serde falls back to f64.
    check toJsonString(parseJsonLine("18446744073709551616")) ==
      "1.8446744073709552e+19"
    check toJsonString(parseJsonLine("-9223372036854775808")) ==
      "-9223372036854775808"

  test "float parsing reproduces serde_json's approximate conversion":
    # Correctly-rounded parsing would give different bits (and echoes) for
    # these; the reference truncates the significand at u64 and scales by a
    # power of ten, and we must match it bit-for-bit.
    check toJsonString(parseJsonLine("180985.02489807922")) ==
      "180985.0248980792"
    check toJsonString(parseJsonLine("8.921795677048455e-212")) ==
      "8.921795677048454e-212"
    check toJsonString(parseJsonLine("0e999")) == "0.0"
    check toJsonString(parseJsonLine("1e-999")) == "0.0"

  test "recursion limit matches serde_json at the boundary":
    discard parseJsonLine("[".repeat(127) & "]".repeat(127))
    var got = ""
    try:
      discard parseJsonLine("[".repeat(128) & "]".repeat(128))
    except JsonParseError as e:
      got = e.msg
    check got == "recursion limit exceeded at line 1 column 128"
    discard parseJsonLine("""{"x":""" & "[".repeat(126) & "]".repeat(126) & "}")
    got = ""
    try:
      discard parseJsonLine("""{"x":""" & "[".repeat(127) & "]".repeat(127) & "}")
    except JsonParseError as e:
      got = e.msg
    check got == "recursion limit exceeded at line 1 column 132"

  test "serde-compatible error messages":
    for (src, msg) in [
      ("{bad}", "key must be a string at line 1 column 2"),
      ("""{"a":}""", "expected value at line 1 column 6"),
      ("""{"jsonrpc":"2.0","id":1,"method":"ping"} trailing""",
        "trailing characters at line 1 column 42"),
      ("", "EOF while parsing a value at line 1 column 0"),
      ("[", "EOF while parsing a list at line 1 column 1"),
      ("{", "EOF while parsing an object at line 1 column 1"),
      ("[1,]", "trailing comma at line 1 column 4"),
      ("tru", "EOF while parsing a value at line 1 column 3"),
      ("trux", "expected ident at line 1 column 4"),
      ("\"a\\uzzzz\"", "invalid escape at line 1 column 8"),
      ("\"\\uzzzz\"", "invalid escape at line 1 column 7"),
      ("\"\\u000z\"", "invalid escape at line 1 column 7"),
      ("\"\\uD800\\n\"", "unexpected end of hex escape at line 1 column 9"),
      ("\"\\uD800x\"", "unexpected end of hex escape at line 1 column 8"),
      ("1e999", "number out of range at line 1 column 5"),
      ("1e2147483648", "number out of range at line 1 column 12"),
    ]:
      var got = ""
      try:
        discard parseJsonLine(src)
      except JsonParseError as e:
        got = e.msg
      check got == msg

suite "framing":
  test "frames within limit and eof":
    var src = initStringSource("{\"a\":1}\n{\"b\":2}\n")
    var f = readFrame(src, 64)
    check f.kind == fkLine
    check f.line == "{\"a\":1}\n"
    f = readFrame(src, 64)
    check f.kind == fkLine
    check f.line == "{\"b\":2}\n"
    check readFrame(src, 64).kind == fkEof

  test "frame limit includes the newline":
    var src = initStringSource("abcd\n")
    check readFrame(src, 5).line == "abcd\n"
    var src2 = initStringSource("abcd\n")
    check readFrame(src2, 4).kind == fkTooLong

  test "oversized frame is drained and the session recovers":
    var input = 'x'.repeat(128) & "\n" & "{\"ok\":true}\n"
    var src = initStringSource(input)
    check readFrame(src, 64).kind == fkTooLong
    let f = readFrame(src, 64)
    check f.kind == fkLine
    check f.line == "{\"ok\":true}\n"
    check readFrame(src, 64).kind == fkEof

  test "unterminated final frame behaves like read line":
    var src = initStringSource("last")
    check readFrame(src, 16).line == "last"
    check readFrame(src, 16).kind == fkEof

    var src2 = initStringSource("0123456789")
    check readFrame(src2, 8).kind == fkTooLong
    check readFrame(src2, 8).kind == fkEof

  test "strict utf-8 validation matches String::from_utf8":
    check isValidUtf8("plain ascii")
    check isValidUtf8("é € 😀")
    check not isValidUtf8("\xed\xa0\x80") # CESU-8 surrogate half
    check not isValidUtf8("\xf4\x90\x80\x80") # above U+10FFFF
    check not isValidUtf8("\xc0\xaf") # overlong
    check not isValidUtf8("\xe0\x80\x80") # overlong
    check not isValidUtf8("\xe2\x82") # truncated
    check not isValidUtf8("\x80") # lone continuation
    check not isValidUtf8("\xf5\x88\x98\xa0") # invalid lead byte

  test "base64 matches RFC 4648 vectors":
    check base64Encode(newSeq[byte]()) == ""
    check base64Encode([byte 'f']) == "Zg=="
    check base64Encode([byte 'f', byte 'o']) == "Zm8="
    check base64Encode([byte 'f', byte 'o', byte 'o']) == "Zm9v"
    check base64Encode([byte 'f', byte 'o', byte 'o', byte 'b']) == "Zm9vYg=="
    check base64Encode([byte 'f', byte 'o', byte 'o', byte 'b', byte 'a']) == "Zm9vYmE="
    check base64Encode([byte 'f', byte 'o', byte 'o', byte 'b', byte 'a', byte 'r']) == "Zm9vYmFy"
    check base64Encode([0x89'u8, 0x50, 0x4e, 0x47]) == "iVBORw=="

suite "jsoncodec differential against serde_json":
  test "parse error messages match the reference server":
    if fileExists(getCurrentDir() / ReferenceBinary):
      let deep = '['.repeat(130) & ']'.repeat(130)
      let cases = [
        "{bad}",
        """{"a":}""",
        """{"a" 1}""",
        """{"a":1""",
        """{"a":1,}""",
        "[1,2",
        "[1,2,]",
        "nul",
        "nulx",
        "\"abc",
        "\"a\\qb\"",
        "\"a\\u12\"",
        "01",
        "1.",
        "1e",
        "-",
        """{"a":1} x""",
        "[]x",
        "tru e",
        "{",
        "[",
        """{"a":1 "b":2}""",
        "1e999",
        "-1e999",
        "1.2.3",
        "0x1",
        "-x",
        "\"\\uD800\"",
        "\"\\uDC00\"",
        "\"\\uD800\\u0041\"",
        "\"\\uzzzz\"",
        "\"a\\uzzzz\"",
        "\"\\u000z\"",
        "\"\\uD800\\n\"",
        "\"\\uD800\\\\\"",
        "\"a\\u0000b\"",
        deep,
      ]
      let bin = getCurrentDir() / ReferenceBinary
      for c in cases:
        # One process per case keeps the reference's (possibly absent) response
        # unambiguously attributable to its input.
        var p = startProcess(bin, options = {})
        p.inputStream.write(c & "\n")
        p.inputStream.close()
        let output = p.outputStream.readAll()
        discard p.waitForExit(10_000)
        p.close()
        var referenceMsg = ""
        for line in output.splitLines():
          if line.strip.len == 0:
            continue
          let node = parseJson(line)
          if node.hasKey("error"):
            referenceMsg = node["error"]["message"].getStr()
        var mine = ""
        try:
          discard parseJsonLine(c)
        except JsonParseError as e:
          mine = "parse error: " & e.msg
        check mine == referenceMsg
    else:
      skip()
