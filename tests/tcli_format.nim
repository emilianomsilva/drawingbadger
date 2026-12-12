## Output formatting helpers: Rust-style exponent normalization.

import std/unittest

import builderbadger/cli/format

suite "CLI format":
  test "normalizes C exponents to Rust style":
    check normalizeRustExp("vol=9.72e-07") == "vol=9.72e-7"
    check normalizeRustExp("1.00e+00") == "1.00e0"
    check normalizeRustExp("1.65e-05") == "1.65e-5"
    check normalizeRustExp("1e+308") == "1e308"
    check normalizeRustExp("0.00e+00") == "0.00e0"

  test "idempotent on already-Rust exponents":
    check normalizeRustExp("9.72e-7") == "9.72e-7"
    check normalizeRustExp("1.00e0") == "1.00e0"

  test "leaves non-exponent text alone":
    check normalizeRustExp("size=[1.00,2.00] name") == "size=[1.00,2.00] name"
    check normalizeRustExp("expected") == "expected"
    check normalizeRustExp("e-05") == "e-05"
    check normalizeRustExp("edge 3") == "edge 3"

  test "got-float normalization to Rust Display":
    check normalizeGotFloats("vcolor: ambient must be in [0, 1] (got 2.0)") ==
      "vcolor: ambient must be in [0, 1] (got 2)"
    check normalizeGotFloats("(got -0.0)") == "(got -0)"
    check normalizeGotFloats("(got 2.5)") == "(got 2.5)"
    check normalizeGotFloats("(got 1e+20)") == "(got 100000000000000000000)"
    check normalizeGotFloats("(got 2)") == "(got 2)"
    check normalizeGotFloats("(got 'x')") == "(got 'x')"
    check normalizeGotFloats("size=[1.00,2.00] (got 3.0), next") ==
      "size=[1.00,2.00] (got 3), next"

  test "import guard message normalization":
    let langMsg = "line 1: load(): filesystem import path '/a/b.obj' is outside " &
      "the allowed --root folder(s): /root (usage: load(\"p\", yup=))"
    check normalizeImportGuardMessage(langMsg) ==
      "line 1: load(): filesystem import path '/a/b.obj' escapes allowed " &
        "directory '/root' (usage: load(\"p\", yup=))"
    let refMsg = "line 1: load(): filesystem import path '/a/b.obj' escapes " &
      "allowed directory '/root' (usage: load(\"p\", yup=))"
    check normalizeImportGuardMessage(refMsg) == refMsg
