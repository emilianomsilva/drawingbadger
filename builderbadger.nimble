version       = "0.1.0"
author        = "Emiliano"
description   = "Nim port of the Drawingbadger headless 3D polyhedral modeling engine"
license       = "GPL-3.0-or-later"
srcDir        = "src"

requires "nim >= 2.4.0"

task test, "Run every test suite (one binary per test file)":
  exec "bash scripts/test_all.sh"

task smoke, "Run the fast aggregate test suite":
  exec "nim c -r --path:src --outdir:build tests/all_tests.nim"

task parity, "Run the differential parity harness against the Rust reference":
  exec "nim c -r --outdir:build tools/parity.nim"

task release, "Build optimized release binaries into build/release/":
  exec "bash scripts/build_release.sh"
