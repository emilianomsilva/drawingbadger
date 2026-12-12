## Base64 codec: the reference decoder's lenient edges.

import std/unittest

import builderbadger/server/base64
import builderbadger/server/httpio

suite "server base64":
  test "roundtrip_all_lengths":
    for n in 0..8:
      var data: seq[byte] = @[]
      for i in 0..<n:
        data.add byte(200 - i * 37)
      check base64Decode(base64Encode(data)) == data

  test "known_vectors":
    check base64Decode("aGVsbG8=") == bytesOf("hello")
    check base64Encode(bytesOf("hello")) == "aGVsbG8="
    check base64Encode(bytesOf("")) == ""
    check base64Decode("") == newSeq[byte]()

  test "whitespace_skipped_and_padding_optional":
    check base64Decode("aGVs\nbG8=") == bytesOf("hello")
    check base64Decode("aGVs bG8") == bytesOf("hello")
    check base64Decode("\taGVsbG8=\r\n") == bytesOf("hello")

  test "decoding_stops_at_first_equals":
    check base64Decode("aGVsbG8=junk*here") == bytesOf("hello")

  test "urlsafe_alphabet_accepted":
    # 0xfb 0xff encodes as "+/8=" standard, "-_8=" url-safe.
    check base64Decode("-_8=") == @[byte(0xfb), byte(0xff)]
    check base64Decode("+/8=") == @[byte(0xfb), byte(0xff)]

  test "leftover_bits_dropped":
    check base64Decode("YQ") == bytesOf("a")
    check base64Decode("YWI") == bytesOf("ab")

  test "invalid_byte_error_names_hex":
    try:
      discard base64Decode("a*b")
      fail()
    except ValueError as e:
      check e.msg == "invalid base64 byte 0x2a"
    try:
      discard base64Decode("\xff")
      fail()
    except ValueError as e:
      check e.msg == "invalid base64 byte 0xff"
