#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

host=$(rustc +stable -vV | awk '/^host:/ {print $2}')
llvm="$(rustc +stable --print sysroot)/lib/rustlib/$host/bin"
temp=$(mktemp -d)
trap 'rm -rf -- "$temp"' EXIT
export LLVM_PROFILE_FILE="$temp/%p.profraw"
export RUSTFLAGS="-C instrument-coverage"
export CARGO_INCREMENTAL=0

cargo +stable test --locked --lib --no-default-features --target "$host" \
    --message-format=json >"$temp/cargo.json"
binary=$(python3 - "$temp/cargo.json" <<'PY'
import json
import sys
from pathlib import Path

for line in Path(sys.argv[1]).read_text().splitlines():
    event = json.loads(line)
    if (event["reason"] == "compiler-artifact" and event["target"]["name"] == "gemini_rmk"
            and event["profile"]["test"] and event.get("executable")):
        print(event["executable"])
        break
else:
    raise SystemExit("Could not find the Gemini test executable")
PY
)
"$llvm/llvm-profdata" merge -sparse "$temp"/*.profraw -o "$temp/coverage.profdata"
"$llvm/llvm-cov" report "$binary" --instr-profile="$temp/coverage.profdata" --ignore-filename-regex="/[.]cargo/"
"$llvm/llvm-cov" export "$binary" --instr-profile="$temp/coverage.profdata" --summary-only --ignore-filename-regex="/[.]cargo/" |
    python3 -c 'import json,sys; pct=json.load(sys.stdin)["data"][0]["totals"]["lines"]["percent"]; sys.exit(0 if pct >= 75 else f"Line coverage {pct:.1f}% is below 75%")'
