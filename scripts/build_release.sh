#!/usr/bin/env bash
# Build optimized release binaries into build/release/.
#
# Development/test builds (`nimble test`, plain `nim c`) intentionally
# keep Nim's debug profile (runtime checks, stack traces) so the suites
# catch bounds/range bugs. Release binaries use -d:release + --opt:speed
# and are stripped at link time (-s).
#
# Env overrides:
#   RELEASE_LTO=1   also build with clang + LTO (needs clang on PATH)
#   OUTDIR=dir      output directory (default: build/release)
set -eu
cd "$(dirname "$0")/.."

OUTDIR="${OUTDIR:-build/release}"
mkdir -p "$OUTDIR"

COMMON=(-d:release --opt:speed --path:src --outdir:"$OUTDIR" --passL:"-s")
if [ "${RELEASE_LTO:-}" = "1" ]; then
  COMMON+=(--cc:clang --passC:"-flto" --passL:"-flto -O3")
fi

build() {
  local src="$1" name="$2"
  echo "== $name ($src)"
  nim c "${COMMON[@]}" -o:"$OUTDIR/$name" "$src"
  stat -c '%n %s bytes' "$OUTDIR/$name"
}

build src/sculta.nim sculta
build src/sculta_mcp.nim sculta-mcp
build src/sculta_print.nim sculta-print
build src/sculta_server.nim sculta-server
build src/builderbadger/cad/cli.nim sculta-cad
echo "release binaries in $OUTDIR/"
