#!/usr/bin/env bash
# Run every tests/t*.nim suite as its own binary (each file is standalone).
set -u
cd "$(dirname "$0")/.."
fail=0
count=0
for f in tests/t*.nim; do
  count=$((count + 1))
  echo "== $f"
  if ! nim c -r --path:src --outdir:build "$f" > /tmp/opencode/test_last.log 2>&1; then
    echo "FAILED: $f"
    tail -30 /tmp/opencode/test_last.log
    fail=1
  else
    grep -c '\[OK\]' /tmp/opencode/test_last.log | xargs -I{} echo "   {} checks OK"
  fi
done
if [ "$fail" -ne 0 ]; then
  echo "TEST SUITE FAILED"
  exit 1
fi
echo "TEST SUITE PASSED ($count files)"
