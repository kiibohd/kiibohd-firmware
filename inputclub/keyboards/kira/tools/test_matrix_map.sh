#!/usr/bin/env bash
set -euo pipefail

board=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT

host=$(rustc -vV | awk '/^host:/ {print $2}')
llvm="$(rustc --print sysroot)/lib/rustlib/$host/bin"

rustc --edition=2024 --test -C instrument-coverage "$board/src/matrix_map.rs" -o "$tmp/test"
LLVM_PROFILE_FILE="$tmp/test.profraw" "$tmp/test"
"$llvm/llvm-profdata" merge -sparse "$tmp/test.profraw" -o "$tmp/test.profdata"
"$llvm/llvm-cov" export "$tmp/test" -instr-profile="$tmp/test.profdata" \
    -ignore-filename-regex='matrix_map_tests\.rs$' -summary-only |
    python3 -c '
import json
import sys

lines = json.load(sys.stdin)["data"][0]["totals"]["lines"]
print(f"Kira matrix mapping production line coverage: {lines["percent"]:.2f}%")
if lines["count"] == 0 or lines["percent"] < 80:
    raise SystemExit("Kira matrix mapping production line coverage must reach 80%")
'
