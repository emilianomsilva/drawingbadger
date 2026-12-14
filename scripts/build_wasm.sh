#!/usr/bin/env bash
# Build build/drawingbadger.wasm (drawingbadger-wasm, reactor model) from
# src/builderbadger/wasm/wasm_bindings.nim.
#
# Requirements (Debian/Ubuntu names):
#   clang-19 (or newer clang with a wasm32 target), lld-19 (wasm-ld-19),
#   wasi-libc, libclang-rt-19-dev-wasm32 (wasm32 compiler-rt builtins).
#   e.g. sudo apt-get install -y clang-19 lld-19 wasi-libc libclang-rt-19-dev-wasm32
# A wasi-sdk release tarball (clang + wasm-ld + share/wasi-sysroot) also
# works via the overrides below; verified with wasi-sdk 24 (clang 18.1.2).
#
# Overrides (for non-system installs, e.g. debs extracted to a prefix):
#   CLANG               clang binary            (default: clang)
#   WASI_SYSROOT        sysroot with include/wasm32-wasi and
#                       lib/wasm32-wasi/libc.a  (default: /usr)
#   CLANG_RESOURCE_DIR  clang resource dir; auto-detected when unset.
#                       If libclang_rt.builtins.a is not at the upstream
#                       location clang expects, a symlink override tree
#                       is assembled under build/wasm-resource.
#
# Memory manager: --mm:none (override with NIM_MM=... for experiments;
# there is no --mm:malloc in Nim 2.4). Measured 2026-12-14 with
# tools/wasm_leak_probe.js (wasi-sdk 24, clang 18.1.2): none grows
# ~0.5 MB/eval and traps after ~36 same-session evals; regions survives
# but grows unboundedly (2.8 GB / 1,000 evals); markAndSweep traps
# within 25 evals; refc crashes in GC; orc corrupts its heap under
# wasm32 + wasi-libc emulated-mman in this toolchain (crash in
# addToSharedFreeListBigChunks during parsing). No MM is bounded, so
# hosts should instantiate a fresh module per small batch (the host
# test flow of a few evals per instance) and discard it when done.
#
# Host contract: instantiate with wasi_snapshot_preview1 imports, call
# _initialize() then NimMain() once, then the drawingbadger_* exports.
# See tools/wasm_host_test.js for a working Node host.
set -eu
cd "$(dirname "$0")/.."

CLANG="${CLANG:-clang}"
SYSROOT="${WASI_SYSROOT:-/usr}"
OUT="${OUT:-build/drawingbadger.wasm}"
NIMCACHE="${NIMCACHE:-build/wasm-nimcache}"
# Memory manager override for experiments (default none; see header note).
NIM_MM="${NIM_MM:-none}"

command -v "$CLANG" >/dev/null || { echo "error: clang not found (set CLANG=...)"; exit 1; }
command -v wasm-ld-19 >/dev/null || command -v wasm-ld >/dev/null || {
  echo "error: wasm-ld not found (install lld-19 or put it on PATH)"; exit 1; }
[ -f "$SYSROOT/lib/wasm32-wasi/libc.a" ] || {
  echo "error: wasi-libc not found under $SYSROOT/lib/wasm32-wasi (set WASI_SYSROOT=...)"; exit 1; }

RES="${CLANG_RESOURCE_DIR:-}"
if [ -z "$RES" ]; then
  RES="$("$CLANG" -print-resource-dir)"
fi
BUILTINS="$RES/lib/wasm32-unknown-wasi/libclang_rt.builtins.a"
if [ ! -f "$BUILTINS" ] && [ -f "$RES/lib/wasi/libclang_rt.builtins-wasm32.a" ]; then
  # Debian ships the builtins under lib/wasi/; clang looks under
  # lib/wasm32-unknown-wasi/. Assemble an override resource dir.
  ALT="build/wasm-resource"
  mkdir -p "$ALT/lib/wasm32-unknown-wasi" "$ALT/lib/wasm32-wasi"
  ln -sfn "$RES/include" "$ALT/include"
  ln -sfn "$RES/lib/wasi/libclang_rt.builtins-wasm32.a" \
    "$ALT/lib/wasm32-unknown-wasi/libclang_rt.builtins.a"
  ln -sfn "$RES/lib/wasi/libclang_rt.builtins-wasm32.a" \
    "$ALT/lib/wasm32-wasi/libclang_rt.builtins.a"
  RES="$ALT"
  BUILTINS="$RES/lib/wasm32-unknown-wasi/libclang_rt.builtins.a"
fi
[ -f "$BUILTINS" ] || {
  echo "error: libclang_rt.builtins.a not found under $RES (install libclang-rt-19-dev-wasm32)"; exit 1; }

mkdir -p build
# Nim finishes by invoking llvm-ar to archive the staticlib; where that
# tool is missing the command reports failure AFTER all objects are
# built, and we link the objects directly below — tolerate that step.
nim c --cc:clang --cpu:wasm32 --os:linux --app:staticlib --threads:off \
  --mm:"$NIM_MM" --warningAsError:GcMem:off \
  --path:src \
  --outdir:build --nimcache:"$NIMCACHE" \
  --passC:"--target=wasm32-wasi --sysroot=$SYSROOT -resource-dir $RES -D_WASI_EMULATED_MMAN -D_WASI_EMULATED_SIGNAL" \
  src/builderbadger/wasm/wasm_bindings.nim || true

shopt -s nullglob
OBJS=("$NIMCACHE"/*.o)
[ "${#OBJS[@]}" -gt 10 ] || { echo "error: Nim produced no objects in $NIMCACHE"; exit 1; }

"$CLANG" --target=wasm32-wasi --sysroot="$SYSROOT" -resource-dir "$RES" \
  -Wl,--export-all -Wl,--no-entry \
  -Wl,--initial-memory=33554432 -Wl,-z,stack-size=8388608 \
  -o "$OUT" \
  "$SYSROOT/lib/wasm32-wasi/crt1-reactor.o" "${OBJS[@]}" \
  -lwasi-emulated-mman -lwasi-emulated-signal

echo "built $OUT ($(stat -c%s "$OUT") bytes)"
echo "host check: node tools/wasm_host_test.js $OUT"
