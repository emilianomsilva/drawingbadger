#!/usr/bin/env bash
# Build optimized release binaries into build/release/.
#
# Development/test builds (`nimble test`, plain `nim c`) intentionally
# keep Nim's debug profile (runtime checks, stack traces) so the suites
# catch bounds/range bugs. Release binaries use -d:release + --opt:speed
# with bounds/overflow checks off (release-only; measured ~20% on the
# render path with byte-identical PNG output) plus clang LTO by default,
# and are stripped at link time (-s). LTO + checks-off measured
# 2026-12-14 (tools/bench.py): residence-render-900 56ms -> 17ms,
# kernel eval 132ms -> 82ms on this machine, ahead of the Rust oracle
# (125ms).
#
# Env overrides:
#   RELEASE_LTO=0   build without clang/LTO (gcc, checks still off)
#   RELEASE_LTO=1   require clang + LTO (the default when clang exists)
#   OUTDIR=dir      output directory (default: build/release)
set -eu
cd "$(dirname "$0")/.."

OUTDIR="${OUTDIR:-build/release}"
mkdir -p "$OUTDIR"

COMMON=(-d:release --opt:speed --boundChecks:off --overflowChecks:off
  --path:src --outdir:"$OUTDIR" --passL:"-s")
LTO="${RELEASE_LTO:-}"
if [ -z "$LTO" ]; then
  if command -v clang >/dev/null; then LTO=1; else LTO=0; fi
fi
if [ "$LTO" = "1" ]; then
  command -v clang >/dev/null || {
    echo "error: RELEASE_LTO=1 needs clang on PATH (or set RELEASE_LTO=0)"; exit 1; }
  COMMON+=(--cc:clang --passC:"-flto" --passL:"-flto -O3")
fi

build() {
  local src="$1" name="$2"
  echo "== $name ($src)"
  nim c "${COMMON[@]}" -o:"$OUTDIR/$name" "$src"
  stat -c '%n %s bytes' "$OUTDIR/$name"
}

build src/drawingbadger.nim drawingbadger
build src/drawingbadger_mcp.nim drawingbadger-mcp
build src/drawingbadger_print.nim drawingbadger-print
build src/drawingbadger_server.nim drawingbadger-server
build src/builderbadger/cad/cli.nim drawingbadger-cad
echo "release binaries in $OUTDIR/"
