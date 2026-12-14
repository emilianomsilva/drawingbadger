## Startup argument and environment parsing: ports of the reference's
## `parse_worker_count` test plus the `parse_args` precedence rules.

import std/[options, unittest]

import builderbadger/server/args

suite "server args":
  test "parse_worker_count_clamps_zero_and_huge_values":
    check parseWorkerCount(some("0"), 4) == 1
    check parseWorkerCount(some("999999"), 4) == 64
    check parseWorkerCount(some("abc"), 4) == 4
    check parseWorkerCount(none(string), 4) == 4
    check parseWorkerCount(some("8"), 4) == 8

  test "parse_usize_rust_semantics":
    check parseUsize("0") == some(0'u64)
    check parseUsize("+42") == some(42'u64)
    check parseUsize("007") == some(7'u64)
    check parseUsize("") == none(uint64)
    check parseUsize("+") == none(uint64)
    check parseUsize("-1") == none(uint64)
    check parseUsize(" 7") == none(uint64)
    check parseUsize("7 ") == none(uint64)
    check parseUsize("7x") == none(uint64)
    check parseUsize("18446744073709551615") == some(high(uint64))
    check parseUsize("18446744073709551616") == none(uint64)

  test "defaults_from_no_env_no_args":
    let r = parseArgs(@[], none(string), none(string))
    check r.kind == akRun
    check r.config.bindAddr == "127.0.0.1:8080"
    check r.config.workers == defaultWorkerCount()
    check r.config.workers >= 1 and r.config.workers <= 8

  test "env_bind_and_workers":
    let r = parseArgs(@[], some("0.0.0.0:9000"), some("3"))
    check r.config.bindAddr == "0.0.0.0:9000"
    check r.config.workers == 3

  test "empty_env_bind_counts_as_present":
    let r = parseArgs(@[], some(""), none(string))
    check r.config.bindAddr == ""

  test "flags_override_env":
    let r = parseArgs(@["--bind", "127.0.0.1:1", "--workers", "5"],
      some("0.0.0.0:9000"), some("3"))
    check r.config.bindAddr == "127.0.0.1:1"
    check r.config.workers == 5

  test "bad_workers_flag_falls_back_to_default_not_env":
    let r = parseArgs(@["--workers", "abc"], none(string), some("3"))
    check r.config.workers == defaultWorkerCount()

  test "short_flags":
    let r = parseArgs(@["-b", "10.0.0.1:2", "-w", "9"],
      none(string), none(string))
    check r.config.bindAddr == "10.0.0.1:2"
    check r.config.workers == 9

  test "unknown_args_skipped_and_workers_clamped":
    let r = parseArgs(@["--bogus", "x", "--workers", "999", "tail"],
      none(string), none(string))
    check r.config.workers == 64
    let r0 = parseArgs(@["--workers", "0"], none(string), none(string))
    check r0.config.workers == 1

  test "flag_without_value_ignored":
    let r = parseArgs(@["--bind"], some("env:1"), none(string))
    check r.config.bindAddr == "env:1"
    let r2 = parseArgs(@["--workers"], none(string), some("2"))
    check r2.config.workers == 2

  test "flag_value_consumed_verbatim":
    let r = parseArgs(@["--bind", "--help"], none(string), none(string))
    check r.kind == akRun
    check r.config.bindAddr == "--help"

  test "help_reached_through_parse":
    check parseArgs(@["--help"], none(string), none(string)).kind == akHelp
    check parseArgs(@["-h"], none(string), none(string)).kind == akHelp
    check parseArgs(@["--bind", "x", "--help"], none(string), none(string)).kind == akHelp
    check parseArgs(@["junk", "--help"], none(string), none(string)).kind == akHelp

  test "help_text_matches_reference_output":
    check helpText() ==
      "drawingbadger-server 0.1.0 \u2014 headless pure-Nim 3D HTTP microservice\n" &
      "USAGE: drawingbadger-server [--bind 127.0.0.1:8080] [--workers 4]\n" &
      "ENDPOINTS:\n" &
      "GET  /health\n" &
      "GET  /spec[?dialect=compact|gbnf=1|topic=deform|curves|uv|remesh|scene|bim|assembly]\n" &
      "POST /v1/eval\n" &
      "POST /v1/process"
