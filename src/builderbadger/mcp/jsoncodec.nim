## JSON codec tuned for JSON-RPC parity with the Rust reference server.
##
## `serde_json` (the reference) serializes object keys in sorted order and
## escapes strings with the RFC 8259 short forms, so the output helpers here
## reproduce that byte-for-byte. The parser reports errors with
## `serde_json`-style messages ("expected value at line 1 column 2").

import std/[algorithm, json, options, strutils, unicode]

type
  JsonParseError* = object of CatchableError
    ## Malformed JSON-RPC frame. `msg` is the serde-compatible description.

when not defined(js):
  proc cStrtod(s: cstring, endptr: ptr cstring): cdouble {.
    importc: "strtod", header: "<stdlib.h>".}

proc parseDecimalFloat(s: string): float =
  ## Correctly-rounded decimal-to-binary conversion via libc `strtod`.
  ## Nim's `parseFloat` can be 1 ulp off for long mantissas, which would
  ## change the f64 value (and every later echo) vs serde_json.
  when defined(js):
    # JS `Number` is correctly rounded, and there is no libc strtod.
    parseFloat(s)
  else:
    float(cStrtod(s.cstring, nil))

# ---------------------------------------------------------------------------
# Parsing
# ---------------------------------------------------------------------------

const RecursionLimit = 128

## Integers in `(i64max, u64max]` do not fit `JsonNode`'s `int`, but serde_json
## keeps them exact (and echoes them verbatim in `id`/journal args). They are
## carried as a marker-prefixed string node; `renderJson` emits the digits raw
## and the MCP arg helpers decode them back to `uint64`.
const BigU64Prefix* = "\x00u64:"

proc asBigU64*(node: JsonNode): Option[uint64] =
  ## The exact `uint64` value when `node` is a marker-carried big integer.
  if node.kind != JString or not node.getStr().startsWith(BigU64Prefix):
    return none(uint64)
  let digits = node.getStr()[BigU64Prefix.len..^1]
  if digits.len == 0:
    return none(uint64)
  var acc: uint64 = 0
  for c in digits:
    if c notin {'0'..'9'}:
      return none(uint64)
    let d = uint64(ord(c) - ord('0'))
    if acc > (high(uint64) - d) div 10:
      return none(uint64)
    acc = acc * 10 + d
  some(acc)

proc isBigU64*(node: JsonNode): bool =
  asBigU64(node).isSome

proc position(s: string, index: int): string =
  ## serde_json's error suffix: `at line L column C` for a byte position.
  var line = 1
  var lineStart = 0
  for i in 0..<min(index, s.len):
    if s[i] == '\n':
      inc line
      lineStart = i + 1
  " at line " & $line & " column " & $(index - lineStart)

proc parseErr(s: string, index: int, code: string): ref JsonParseError =
  newException(JsonParseError, code & position(s, index))

proc skipWhitespace(s: string, pos: var int) =
  while pos < s.len and s[pos] in {' ', '\t', '\n', '\r'}:
    inc pos

proc hexVal(h: char): int =
  case h
  of '0'..'9': int(h) - int('0')
  of 'a'..'f': int(h) - int('a') + 10
  of 'A'..'F': int(h) - int('A') + 10
  else: -1

proc decodeHex4(s: string, pos: var int): int =
  ## Read exactly four hex digits, advancing `pos` past them. Like serde, an
  ## incomplete escape reports EOF before any hex validation, and an invalid
  ## digit is only reported after all four digits are consumed.
  result = 0
  if pos + 4 > s.len:
    raise parseErr(s, s.len, "EOF while parsing a string")
  var invalid = false
  for _ in 0..<4:
    let v = hexVal(s[pos])
    if v < 0:
      invalid = true
    else:
      result = result * 16 + v
    inc pos
  if invalid:
    raise parseErr(s, pos, "invalid escape")

proc parseString(s: string, pos: var int): string =
  # Caller guarantees s[pos] == '"'.
  inc pos
  result = ""
  while true:
    if pos >= s.len:
      raise parseErr(s, pos, "EOF while parsing a string")
    let c = s[pos]
    if c == '"':
      inc pos
      return
    if c == '\\':
      inc pos # escape character
      if pos >= s.len:
        raise parseErr(s, pos, "EOF while parsing a string")
      case s[pos]
      of '"': result.add '"'
      of '\\': result.add '\\'
      of '/': result.add '/'
      of 'b': result.add '\b'
      of 'f': result.add '\f'
      of 'n': result.add '\n'
      of 'r': result.add '\r'
      of 't': result.add '\t'
      of 'u':
        inc pos # first hex digit
        let code = decodeHex4(s, pos)
        if code >= 0xDC00 and code <= 0xDFFF:
          raise parseErr(s, pos, "lone leading surrogate in hex escape")
        if code >= 0xD800 and code <= 0xDBFF:
          if pos >= s.len:
            raise parseErr(s, pos, "EOF while parsing a string")
          if s[pos] == '\\':
            inc pos
            if pos < s.len and s[pos] == 'u':
              inc pos
              let low = decodeHex4(s, pos)
              if low < 0xDC00 or low > 0xDFFF:
                raise parseErr(s, pos, "lone leading surrogate in hex escape")
              let cp = 0x10000 + ((code - 0xD800) shl 10) + (low - 0xDC00)
              result.add Rune(cp)
            else:
              if pos < s.len:
                inc pos
              raise parseErr(s, pos, "unexpected end of hex escape")
          else:
            inc pos
            raise parseErr(s, pos, "unexpected end of hex escape")
        else:
          result.add Rune(code)
        # decodeHex4 (and surrogate handling) already consumed the escape.
        continue
      else:
        raise parseErr(s, pos + 1, "invalid escape")
      inc pos
    elif c.ord < 0x20:
      raise parseErr(s, pos + 1, "control character (\\u0000-\\u001F) found while parsing a string")
    else:
      result.add c
      inc pos


## serde_json's POW10 table (10^0..10^308 as f64 bit patterns) for its
## approximate float parser below.
const Pow10Bits: array[309, uint64] = [
  0x3ff0000000000000u64, 0x4024000000000000u64, 0x4059000000000000u64, 0x408f400000000000u64, 0x40c3880000000000u64, 0x40f86a0000000000u64,
  0x412e848000000000u64, 0x416312d000000000u64, 0x4197d78400000000u64, 0x41cdcd6500000000u64, 0x4202a05f20000000u64, 0x42374876e8000000u64,
  0x426d1a94a2000000u64, 0x42a2309ce5400000u64, 0x42d6bcc41e900000u64, 0x430c6bf526340000u64, 0x4341c37937e08000u64, 0x4376345785d8a000u64,
  0x43abc16d674ec800u64, 0x43e158e460913d00u64, 0x4415af1d78b58c40u64, 0x444b1ae4d6e2ef50u64, 0x4480f0cf064dd592u64, 0x44b52d02c7e14af6u64,
  0x44ea784379d99db4u64, 0x45208b2a2c280291u64, 0x4554adf4b7320335u64, 0x4589d971e4fe8402u64, 0x45c027e72f1f1281u64, 0x45f431e0fae6d721u64,
  0x46293e5939a08ceau64, 0x465f8def8808b024u64, 0x4693b8b5b5056e17u64, 0x46c8a6e32246c99cu64, 0x46fed09bead87c03u64, 0x4733426172c74d82u64,
  0x476812f9cf7920e3u64, 0x479e17b84357691bu64, 0x47d2ced32a16a1b1u64, 0x48078287f49c4a1du64, 0x483d6329f1c35ca5u64, 0x48725dfa371a19e7u64,
  0x48a6f578c4e0a061u64, 0x48dcb2d6f618c879u64, 0x4911efc659cf7d4cu64, 0x49466bb7f0435c9eu64, 0x497c06a5ec5433c6u64, 0x49b18427b3b4a05cu64,
  0x49e5e531a0a1c873u64, 0x4a1b5e7e08ca3a8fu64, 0x4a511b0ec57e649au64, 0x4a8561d276ddfdc0u64, 0x4ababa4714957d30u64, 0x4af0b46c6cdd6e3eu64,
  0x4b24e1878814c9ceu64, 0x4b5a19e96a19fc41u64, 0x4b905031e2503da9u64, 0x4bc4643e5ae44d13u64, 0x4bf97d4df19d6057u64, 0x4c2fdca16e04b86du64,
  0x4c63e9e4e4c2f344u64, 0x4c98e45e1df3b015u64, 0x4ccf1d75a5709c1bu64, 0x4d03726987666191u64, 0x4d384f03e93ff9f5u64, 0x4d6e62c4e38ff872u64,
  0x4da2fdbb0e39fb47u64, 0x4dd7bd29d1c87a19u64, 0x4e0dac74463a989fu64, 0x4e428bc8abe49f64u64, 0x4e772ebad6ddc73du64, 0x4eacfa698c95390cu64,
  0x4ee21c81f7dd43a7u64, 0x4f16a3a275d49491u64, 0x4f4c4c8b1349b9b5u64, 0x4f81afd6ec0e1411u64, 0x4fb61bcca7119916u64, 0x4feba2bfd0d5ff5bu64,
  0x502145b7e285bf99u64, 0x50559725db272f7fu64, 0x508afcef51f0fb5fu64, 0x50c0de1593369d1bu64, 0x50f5159af8044462u64, 0x512a5b01b605557bu64,
  0x516078e111c3556du64, 0x5194971956342ac8u64, 0x51c9bcdfabc1357au64, 0x5200160bcb58c16cu64, 0x52341b8ebe2ef1c7u64, 0x526922726dbaae39u64,
  0x529f6b0f092959c7u64, 0x52d3a2e965b9d81du64, 0x53088ba3bf284e24u64, 0x533eae8caef261adu64, 0x53732d17ed577d0cu64, 0x53a7f85de8ad5c4fu64,
  0x53ddf67562d8b363u64, 0x5412ba095dc7701eu64, 0x5447688bb5394c25u64, 0x547d42aea2879f2eu64, 0x54b249ad2594c37du64, 0x54e6dc186ef9f45cu64,
  0x551c931e8ab87173u64, 0x5551dbf316b346e8u64, 0x558652efdc6018a2u64, 0x55bbe7abd3781ecau64, 0x55f170cb642b133fu64, 0x5625ccfe3d35d80eu64,
  0x565b403dcc834e12u64, 0x569108269fd210cbu64, 0x56c54a3047c694feu64, 0x56fa9cbc59b83a3du64, 0x5730a1f5b8132466u64, 0x5764ca732617ed80u64,
  0x5799fd0fef9de8e0u64, 0x57d03e29f5c2b18cu64, 0x58044db473335defu64, 0x583961219000356bu64, 0x586fb969f40042c5u64, 0x58a3d3e2388029bbu64,
  0x58d8c8dac6a0342au64, 0x590efb1178484135u64, 0x59435ceaeb2d28c1u64, 0x59783425a5f872f1u64, 0x59ae412f0f768fadu64, 0x59e2e8bd69aa19ccu64,
  0x5a17a2ecc414a03fu64, 0x5a4d8ba7f519c84fu64, 0x5a827748f9301d32u64, 0x5ab7151b377c247eu64, 0x5aecda62055b2d9eu64, 0x5b22087d4358fc82u64,
  0x5b568a9c942f3ba3u64, 0x5b8c2d43b93b0a8cu64, 0x5bc19c4a53c4e697u64, 0x5bf6035ce8b6203du64, 0x5c2b843422e3a84du64, 0x5c6132a095ce4930u64,
  0x5c957f48bb41db7cu64, 0x5ccadf1aea12525bu64, 0x5d00cb70d24b7379u64, 0x5d34fe4d06de5057u64, 0x5d6a3de04895e46du64, 0x5da066ac2d5daec4u64,
  0x5dd4805738b51a75u64, 0x5e09a06d06e26112u64, 0x5e400444244d7cabu64, 0x5e7405552d60dbd6u64, 0x5ea906aa78b912ccu64, 0x5edf485516e7577fu64,
  0x5f138d352e5096afu64, 0x5f48708279e4bc5bu64, 0x5f7e8ca3185deb72u64, 0x5fb317e5ef3ab327u64, 0x5fe7dddf6b095ff1u64, 0x601dd55745cbb7edu64,
  0x6052a5568b9f52f4u64, 0x60874eac2e8727b1u64, 0x60bd22573a28f19du64, 0x60f2357684599702u64, 0x6126c2d4256ffcc3u64, 0x615c73892ecbfbf4u64,
  0x6191c835bd3f7d78u64, 0x61c63a432c8f5cd6u64, 0x61fbc8d3f7b3340cu64, 0x62315d847ad00087u64, 0x6265b4e5998400a9u64, 0x629b221effe500d4u64,
  0x62d0f5535fef2084u64, 0x630532a837eae8a5u64, 0x633a7f5245e5a2cfu64, 0x63708f936baf85c1u64, 0x63a4b378469b6732u64, 0x63d9e056584240feu64,
  0x64102c35f729689fu64, 0x6444374374f3c2c6u64, 0x647945145230b378u64, 0x64af965966bce056u64, 0x64e3bdf7e0360c36u64, 0x6518ad75d8438f43u64,
  0x654ed8d34e547314u64, 0x6583478410f4c7ecu64, 0x65b819651531f9e8u64, 0x65ee1fbe5a7e7861u64, 0x6622d3d6f88f0b3du64, 0x665788ccb6b2ce0cu64,
  0x668d6affe45f818fu64, 0x66c262dfeebbb0f9u64, 0x66f6fb97ea6a9d38u64, 0x672cba7de5054486u64, 0x6761f48eaf234ad4u64, 0x679671b25aec1d89u64,
  0x67cc0e1ef1a724ebu64, 0x680188d357087713u64, 0x6835eb082cca94d7u64, 0x686b65ca37fd3a0du64, 0x68a11f9e62fe4448u64, 0x68d56785fbbdd55au64,
  0x690ac1677aad4ab1u64, 0x6940b8e0acac4eafu64, 0x6974e718d7d7625au64, 0x69aa20df0dcd3af1u64, 0x69e0548b68a044d6u64, 0x6a1469ae42c8560cu64,
  0x6a498419d37a6b8fu64, 0x6a7fe52048590673u64, 0x6ab3ef342d37a408u64, 0x6ae8eb0138858d0au64, 0x6b1f25c186a6f04cu64, 0x6b537798f4285630u64,
  0x6b88557f31326bbbu64, 0x6bbe6adefd7f06aau64, 0x6bf302cb5e6f642au64, 0x6c27c37e360b3d35u64, 0x6c5db45dc38e0c82u64, 0x6c9290ba9a38c7d1u64,
  0x6cc734e940c6f9c6u64, 0x6cfd022390f8b837u64, 0x6d3221563a9b7323u64, 0x6d66a9abc9424febu64, 0x6d9c5416bb92e3e6u64, 0x6dd1b48e353bce70u64,
  0x6e0621b1c28ac20cu64, 0x6e3baa1e332d728fu64, 0x6e714a52dffc6799u64, 0x6ea59ce797fb817fu64, 0x6edb04217dfa61dfu64, 0x6f10e294eebc7d2cu64,
  0x6f451b3a2a6b9c76u64, 0x6f7a6208b5068394u64, 0x6fb07d457124123du64, 0x6fe49c96cd6d16ccu64, 0x7019c3bc80c85c7fu64, 0x70501a55d07d39cfu64,
  0x708420eb449c8843u64, 0x70b9292615c3aa54u64, 0x70ef736f9b3494e9u64, 0x7123a825c100dd11u64, 0x7158922f31411456u64, 0x718eb6bafd91596bu64,
  0x71c33234de7ad7e3u64, 0x71f7fec216198ddcu64, 0x722dfe729b9ff153u64, 0x7262bf07a143f6d4u64, 0x72976ec98994f489u64, 0x72cd4a7bebfa31abu64,
  0x73024e8d737c5f0bu64, 0x7336e230d05b76cdu64, 0x736c9abd04725481u64, 0x73a1e0b622c774d0u64, 0x73d658e3ab795204u64, 0x740bef1c9657a686u64,
  0x74417571ddf6c814u64, 0x7475d2ce55747a18u64, 0x74ab4781ead1989eu64, 0x74e10cb132c2ff63u64, 0x75154fdd7f73bf3cu64, 0x754aa3d4df50af0bu64,
  0x7580a6650b926d67u64, 0x75b4cffe4e7708c0u64, 0x75ea03fde214caf1u64, 0x7620427ead4cfed6u64, 0x7654531e58a03e8cu64, 0x768967e5eec84e2fu64,
  0x76bfc1df6a7a61bbu64, 0x76f3d92ba28c7d15u64, 0x7728cf768b2f9c5au64, 0x775f03542dfb8370u64, 0x779362149cbd3226u64, 0x77c83a99c3ec7eb0u64,
  0x77fe494034e79e5cu64, 0x7832edc82110c2f9u64, 0x7867a93a2954f3b8u64, 0x789d9388b3aa30a5u64, 0x78d27c35704a5e67u64, 0x79071b42cc5cf601u64,
  0x793ce2137f743382u64, 0x79720d4c2fa8a031u64, 0x79a6909f3b92c83du64, 0x79dc34c70a777a4du64, 0x7a11a0fc668aac70u64, 0x7a46093b802d578cu64,
  0x7a7b8b8a6038ad6fu64, 0x7ab137367c236c65u64, 0x7ae585041b2c477fu64, 0x7b1ae64521f7595eu64, 0x7b50cfeb353a97dbu64, 0x7b8503e602893dd2u64,
  0x7bba44df832b8d46u64, 0x7bf06b0bb1fb384cu64, 0x7c2485ce9e7a065fu64, 0x7c59a742461887f6u64, 0x7c9008896bcf54fau64, 0x7cc40aabc6c32a38u64,
  0x7cf90d56b873f4c7u64, 0x7d2f50ac6690f1f8u64, 0x7d63926bc01a973bu64, 0x7d987706b0213d0au64, 0x7dce94c85c298c4cu64, 0x7e031cfd3999f7b0u64,
  0x7e37e43c8800759cu64, 0x7e6ddd4baa009303u64, 0x7ea2aa4f4a405be2u64, 0x7ed754e31cd072dau64, 0x7f0d2a1be4048f90u64, 0x7f423a516e82d9bau64,
  0x7f76c8e5ca239029u64, 0x7fac7b1f3cac7433u64, 0x7fe1ccf385ebc8a0u64,
]

proc pow10f(k: int): float =
  cast[float64](Pow10Bits[k])

proc f64FromParts(sig: uint64, exponent: int64): Option[float] =
  ## serde_json's non-`float_roundtrip` conversion: one multiply/divide by a
  ## power of ten (chunked by 1e308 for very negative exponents). Returns
  ## `none` for its `NumberOutOfRange` cases.
  var f = float(sig)
  var e = exponent
  while true:
    let ae = if e >= 0: e else: -e
    if ae <= 308:
      if e >= 0:
        f *= pow10f(int(ae))
        if f == Inf:
          return none(float)
      else:
        f /= pow10f(int(ae))
      break
    if f == 0.0:
      break
    if e >= 0:
      return none(float)
    f /= pow10f(308)
    e += 308
  some(f)

proc serdeFloatValue(s: string, text: string, endPos: int): JsonNode =
  ## Parse a validated JSON number token the way serde_json does without
  ## the `float_roundtrip` feature: accumulate the significand into a u64,
  ## truncating (dropping) any digits that would overflow, then apply the
  ## decimal exponent via `f64FromParts`. This is deliberately NOT correctly
  ## rounded - it reproduces the reference's f64 bit-for-bit.
  var i = 0
  let positive = text[0] != '-'
  if not positive:
    inc i
  var sig: uint64 = 0
  var expBefore: int64 = 0
  var droppedInt = false
  while i < text.len and text[i] in {'0'..'9'}:
    let d = uint64(ord(text[i]) - ord('0'))
    if droppedInt:
      inc expBefore
    elif sig > (high(uint64) - d) div 10:
      droppedInt = true
      inc expBefore
    else:
      sig = sig * 10 + d
    inc i
  var expAfter: int64 = 0
  if i < text.len and text[i] == '.':
    inc i
    var droppedFrac = false
    while i < text.len and text[i] in {'0'..'9'}:
      let d = uint64(ord(text[i]) - ord('0'))
      if not droppedFrac:
        if sig > (high(uint64) - d) div 10:
          droppedFrac = true
        else:
          sig = sig * 10 + d
          dec expAfter
      inc i
  var startingExp = expBefore + expAfter
  if i < text.len and text[i] in {'e', 'E'}:
    inc i
    var posExp = true
    if i < text.len and text[i] in {'+', '-'}:
      posExp = text[i] == '+'
      inc i
    var expVal: int64 = 0
    var expOverflow = false
    while i < text.len and text[i] in {'0'..'9'}:
      let d = int64(ord(text[i]) - ord('0'))
      if not expOverflow:
        if expVal > (int64(high(int32)) - d) div 10:
          expOverflow = true
        else:
          expVal = expVal * 10 + d
      inc i
    if expOverflow:
      if sig != 0 and posExp:
        raise parseErr(s, endPos, "number out of range")
      return %(if positive: 0.0 else: -0.0)
    startingExp =
      if posExp:
        min(startingExp + expVal, int64(high(int32)))
      else:
        max(startingExp - expVal, int64(low(int32)))
  let f = f64FromParts(sig, startingExp)
  if f.isNone:
    raise parseErr(s, endPos, "number out of range")
  %(if positive: f.get else: -f.get)

proc parseNumber(s: string, pos: var int): JsonNode =
  let start = pos
  if pos < s.len and s[pos] == '-':
    inc pos
  if pos >= s.len:
    raise parseErr(s, pos, "EOF while parsing a value")
  if s[pos] == '0':
    inc pos
    if pos < s.len and s[pos] in {'0'..'9'}:
      raise parseErr(s, pos + 1, "invalid number")
  elif s[pos] in {'1'..'9'}:
    while pos < s.len and s[pos] in {'0'..'9'}:
      inc pos
  else:
    raise parseErr(s, pos + 1, "invalid number")
  var isFloat = false
  if pos < s.len and s[pos] == '.':
    isFloat = true
    inc pos
    if pos >= s.len:
      raise parseErr(s, pos, "EOF while parsing a value")
    if s[pos] notin {'0'..'9'}:
      raise parseErr(s, pos + 1, "invalid number")
    while pos < s.len and s[pos] in {'0'..'9'}:
      inc pos
  if pos < s.len and s[pos] in {'e', 'E'}:
    isFloat = true
    inc pos
    if pos < s.len and s[pos] in {'+', '-'}:
      inc pos
    if pos >= s.len:
      raise parseErr(s, pos, "EOF while parsing a value")
    if s[pos] notin {'0'..'9'}:
      raise parseErr(s, pos + 1, "invalid number")
    while pos < s.len and s[pos] in {'0'..'9'}:
      inc pos
  let text = s[start..<pos]
  if not isFloat:
    if text == "-0":
      return %(-0.0) # serde_json parses -0 as f64 -0.0
    try:
      return %parseInt(text)
    except ValueError:
      discard
    # Integer outside i64: serde_json keeps positive u64 exact (carried as a
    # marker node - see BigU64Prefix) and negates the u64-to-f64 conversion
    # for negative magnitudes beyond i64min. Beyond u64 it falls through to
    # the long-integer float path like the reference.
    let magText = if text.startsWith("-"): text[1..^1] else: text
    var mag: uint64 = 0
    var magOk = true
    for c in magText:
      let d = uint64(ord(c) - ord('0'))
      if mag > (high(uint64) - d) div 10:
        magOk = false
        break
      mag = mag * 10 + d
    if magOk:
      if text.startsWith("-"):
        return %(-float(mag))
      return %(BigU64Prefix & text)
  serdeFloatValue(s, text, pos)

proc parseValue(s: string, pos: var int, depth: int): JsonNode

proc parseArray(s: string, pos: var int, depth: int): JsonNode =
  if depth >= RecursionLimit - 1:
    raise parseErr(s, pos + 1, "recursion limit exceeded")
  inc pos # '['
  result = newJArray()
  skipWhitespace(s, pos)
  if pos >= s.len:
    raise parseErr(s, pos, "EOF while parsing a list")
  if s[pos] == ']':
    inc pos
    return
  while true:
    result.add parseValue(s, pos, depth + 1)
    skipWhitespace(s, pos)
    if pos >= s.len:
      raise parseErr(s, pos, "EOF while parsing a list")
    case s[pos]
    of ',':
      inc pos
      skipWhitespace(s, pos)
      if pos >= s.len:
        raise parseErr(s, pos, "EOF while parsing a list")
      if s[pos] == ']':
        raise parseErr(s, pos + 1, "trailing comma")
    of ']':
      inc pos
      return
    else:
      raise parseErr(s, pos + 1, "expected `,` or `]`")

proc parseObject(s: string, pos: var int, depth: int): JsonNode =
  if depth >= RecursionLimit - 1:
    raise parseErr(s, pos + 1, "recursion limit exceeded")
  inc pos # '{'
  result = newJObject()
  skipWhitespace(s, pos)
  if pos >= s.len:
    raise parseErr(s, pos, "EOF while parsing an object")
  if s[pos] == '}':
    inc pos
    return
  while true:
    skipWhitespace(s, pos)
    if pos >= s.len:
      raise parseErr(s, pos, "EOF while parsing an object")
    if s[pos] != '"':
      raise parseErr(s, pos + 1, "key must be a string")
    let key = parseString(s, pos)
    skipWhitespace(s, pos)
    if pos >= s.len:
      raise parseErr(s, pos, "EOF while parsing an object")
    if s[pos] != ':':
      raise parseErr(s, pos + 1, "expected `:`")
    inc pos
    let value = parseValue(s, pos, depth + 1)
    result[key] = value
    skipWhitespace(s, pos)
    if pos >= s.len:
      raise parseErr(s, pos, "EOF while parsing an object")
    case s[pos]
    of ',':
      inc pos
      skipWhitespace(s, pos)
      if pos >= s.len:
        raise parseErr(s, pos, "EOF while parsing an object")
      if s[pos] == '}':
        raise parseErr(s, pos + 1, "trailing comma")
    of '}':
      inc pos
      return
    else:
      raise parseErr(s, pos + 1, "expected `,` or `}`")

proc parseIdent(s: string, pos: var int, lit: string, value: JsonNode): JsonNode =
  for c in lit:
    if pos >= s.len:
      raise parseErr(s, pos, "EOF while parsing a value")
    if s[pos] != c:
      raise parseErr(s, pos + 1, "expected ident")
    inc pos
  value

proc parseValue(s: string, pos: var int, depth: int): JsonNode =
  skipWhitespace(s, pos)
  if pos >= s.len:
    raise parseErr(s, pos, "EOF while parsing a value")
  case s[pos]
  of 'n': parseIdent(s, pos, "null", newJNull())
  of 't': parseIdent(s, pos, "true", newJBool(true))
  of 'f': parseIdent(s, pos, "false", newJBool(false))
  of '"': %parseString(s, pos)
  of '[': parseArray(s, pos, depth)
  of '{': parseObject(s, pos, depth)
  of '-', '0'..'9': parseNumber(s, pos)
  else:
    raise parseErr(s, pos + 1, "expected value")

## Parse one JSON-RPC frame (already trimmed of surrounding whitespace).
## Raises `JsonParseError` with a serde_json-compatible message.
proc parseJsonLine*(s: string): JsonNode =
  var pos = 0
  result = parseValue(s, pos, 0)
  skipWhitespace(s, pos)
  if pos < s.len:
    raise parseErr(s, pos + 1, "trailing characters")

# ---------------------------------------------------------------------------
# Serialization
# ---------------------------------------------------------------------------

proc escapeJsonString(s: string): string =
  result = "\""
  for c in s:
    case c
    of '"': result.add "\\\""
    of '\\': result.add "\\\\"
    of '\b': result.add "\\b"
    of '\f': result.add "\\f"
    of '\n': result.add "\\n"
    of '\r': result.add "\\r"
    of '\t': result.add "\\t"
    else:
      if c.ord < 0x20:
        result.add "\\u00" & toHex(c.ord, 2).toLowerAscii()
      else:
        result.add c
  result.add '"'

## `serde_json`/ryu-compatible shortest float text for the values the MCP
## surface emits (journal milliseconds and echoed argument numbers).
## Ryu prints plain decimal notation for a scientific exponent in [-5, 15]
## and `d.ddd e±X` outside it (verified against the reference server's journal).
proc formatJsonFloat*(x: float): string =
  if x != x:
    return "null"
  if x == Inf or x == NegInf:
    return "null"
  if x == 0.0:
    return if 1.0 / x < 0.0: "-0.0" else: "0.0"
  let neg = x < 0.0
  # Nim's `$float` is not always the shortest round-trip form Ryu emits, so
  # search for the smallest precision whose scientific form parses back to
  # the exact same value (correctly-rounded libc conversion).
  let ax = abs(x)
  var s = formatFloat(ax, ffScientific, 16)
  for d in 1..17:
    let cand = formatFloat(ax, ffScientific, d - 1)
    if parseDecimalFloat(cand) == ax:
      s = cand
      break
  var mant = s
  var expPart = 0
  let ePos = s.find('e')
  if ePos >= 0:
    mant = s[0..<ePos]
    expPart = parseInt(s[ePos + 1..^1])
  var digits = ""
  var pointPos = -1
  for c in mant:
    if c == '.':
      pointPos = digits.len
    else:
      digits.add c
  if pointPos < 0:
    pointPos = digits.len
  var lead = 0
  while lead < digits.len - 1 and digits[lead] == '0':
    inc lead
  digits = digits[lead..^1]
  while digits.len > 1 and digits[^1] == '0':
    digits.setLen(digits.len - 1)
  let exp10 = expPart + pointPos - lead - 1
  result = if neg: "-" else: ""
  if exp10 >= -5 and exp10 <= 15:
    if exp10 >= 0:
      if digits.len <= exp10 + 1:
        result.add digits
        result.add repeat('0', exp10 + 1 - digits.len)
        result.add ".0"
      else:
        result.add digits[0..exp10]
        result.add "."
        result.add digits[exp10 + 1..^1]
    else:
      result.add "0."
      result.add repeat('0', -exp10 - 1)
      result.add digits
  else:
    result.add digits[0]
    if digits.len > 1:
      result.add "."
      result.add digits[1..^1]
    result.add "e"
    result.add(if exp10 >= 0: "+" else: "-")
    result.add $abs(exp10)

proc renderJson(node: JsonNode): string =
  case node.kind
  of JNull: "null"
  of JBool: $node.getBool()
  of JInt: $node.getInt()
  of JFloat: formatJsonFloat(node.getFloat())
  of JString:
    if node.getStr().startsWith(BigU64Prefix) and asBigU64(node).isSome:
      node.getStr()[BigU64Prefix.len..^1]
    else:
      escapeJsonString(node.getStr())
  of JArray:
    var parts: seq[string] = @[]
    for item in node.items:
      parts.add renderJson(item)
    "[" & parts.join(",") & "]"
  of JObject:
    var keys: seq[string] = @[]
    for k in node.keys:
      keys.add k
    keys.sort()
    var parts: seq[string] = @[]
    for k in keys:
      parts.add escapeJsonString(k) & ":" & renderJson(node[k])
    "{" & parts.join(",") & "}"

## Serialize a response exactly like `serde_json::to_string` (sorted keys).
proc toJsonString*(node: JsonNode): string =
  renderJson(node)
