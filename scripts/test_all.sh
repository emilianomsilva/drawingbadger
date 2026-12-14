#!/usr/bin/env bash
# Run every tests/t*.nim suite as its own binary (each file is standalone).
#
# Suites compile+run in parallel (TEST_JOBS workers, default 4; set
# TEST_JOBS=1 for the old sequential behaviour). Each worker gets its
# own nimcache dir under build/test-cache/ so concurrent compiles never
# share cache entries; binaries land in build/ with distinct names.
# Results are printed in filename order after all workers finish.
set -u
cd "$(dirname "$0")/.."
JOBS="${TEST_JOBS:-4}"
mkdir -p build/test-cache
RESULTS="$(mktemp -d "${TMPDIR:-/tmp}/dbadger-tests.XXXXXX")"
trap 'rm -rf "$RESULTS"' EXIT
export RESULTS

printf '%s\n' tests/t*.nim | xargs -P "$JOBS" -I{} bash -c '
  f="$1"
  name="$(basename "$f" .nim)"
  if nim c -r --path:src --outdir:build --nimcache:"build/test-cache/$name" "$f" > "$RESULTS/$name.log" 2>&1; then
    echo 0 > "$RESULTS/$name.status"
  else
    echo 1 > "$RESULTS/$name.status"
  fi
' _ {}

count=0
fail=0
for f in tests/t*.nim; do
  count=$((count + 1))
  name="$(basename "$f" .nim)"
  echo "== $f"
  if [ "$(cat "$RESULTS/$name.status" 2>/dev/null)" != "0" ]; then
    echo "FAILED: $f"
    tail -30 "$RESULTS/$name.log"
    fail=1
  else
    grep -c '\[OK\]' "$RESULTS/$name.log" | xargs -I{} echo "   {} checks OK"
  fi
done
if [ "$fail" -ne 0 ]; then
  echo "TEST SUITE FAILED"
  exit 1
fi
echo "TEST SUITE PASSED ($count files)"
