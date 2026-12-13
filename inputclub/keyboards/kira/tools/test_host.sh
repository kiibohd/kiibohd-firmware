#!/usr/bin/env bash
set -euo pipefail

board=$(cd "$(dirname "$0")/.." && pwd)
workspace=$(cd "$board/../../.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT

host=$(rustc -vV | awk '/^host:/ {print $2}')
llvm="$(rustc --print sysroot)/lib/rustlib/$host/bin"

# Use the same runtime and storage crate as the firmware. No PAC or board HAL
# is needed for the host test executable.
python3 - "$workspace/Cargo.lock" > "$tmp/Cargo.toml" <<'PY'
import json
import sys
import tomllib
from pathlib import Path

packages = tomllib.loads(Path(sys.argv[1]).read_text())["package"]
core = next(p for p in packages if p["name"] == "kll-core")
storage = next(p for p in packages if p["name"] == "embedded-storage")
hal = next(p for p in packages if p["name"] == "embedded-hal-async" and p["version"].startswith("1."))
source, revision = core["source"].removeprefix("git+").split("#")
git = source.split("?")[0]
print("""[package]
name = "kira-host-tests"
version = "0.0.0"
edition = "2024"
[dev-dependencies]""")
print(f'embedded-storage = "={storage["version"]}"')
print(f'embedded-hal-async = "={hal["version"]}"')
print(f'kll-core = {{ git = {json.dumps(git)}, rev = {json.dumps(revision)} }}')
PY

mkdir "$tmp/src"
for file in matrix_map matrix_map_tests factory_lighting factory_lighting_tests; do
    ln -s "$board/src/$file.rs" "$tmp/src/$file.rs"
done
for file in lighting_controls lighting_store lighting_store_tests; do
    ln -s "$workspace/common/sam4-rtic/$file.rs" "$tmp/src/$file.rs"
done
ln -s "$workspace/common/sam4s_mpu.rs" "$tmp/src/sam4s_mpu.rs"
ln -s "$workspace/common/sam4-rmk/lighting.rs" "$tmp/src/lighting.rs"
ln -s "$board/../kira-rmk/src/led_map.rs" "$tmp/src/led_map.rs"
cat > "$tmp/src/lib.rs" <<'RS'
#[cfg(test)]
mod matrix_map;
#[cfg(test)]
pub const LIGHTING_SETTINGS_LENGTH: usize = 15;
#[cfg(test)]
const LIGHTING_RECORD_LENGTH: usize = 32;
#[cfg(test)]
const LIGHTING_SETTINGS_MAGIC: [u8; 4] = *b"KIR1";
#[cfg(test)]
mod lighting_store;
#[cfg(test)]
mod factory_lighting;
#[cfg(test)]
mod lighting_controls;
#[cfg(test)]
mod lighting;
#[cfg(test)]
mod led_map;
#[cfg(test)]
const DEFAULT_MODE: lighting::Mode = lighting::Mode::Kira;
#[cfg(test)]
mod sam4s_mpu;
RS
if [[ $# == 1 ]]; then
    ln -s "$board/tools/factory_control_tests.rs" "$tmp/src/factory_control_tests.rs"
    printf '\n#[cfg(test)]\nmod factory_control_tests;\n' >> "$tmp/src/lib.rs"
    export KIRA_FACTORY_KLL
    KIRA_FACTORY_KLL=$(realpath "$1")
fi

if ! RUSTFLAGS="${RUSTFLAGS:-} -C instrument-coverage" cargo test --no-run --target "$host" \
    --target-dir "$tmp/target" --manifest-path "$tmp/Cargo.toml" --message-format=json > "$tmp/artifacts"; then
    python3 -c 'import json, sys; [sys.stderr.write(m["message"]["rendered"] or "") for line in sys.stdin if (m := json.loads(line)).get("reason") == "compiler-message"]' < "$tmp/artifacts"
    exit 1
fi
executable=$(python3 - "$tmp/artifacts" <<'PY'
import json
import sys
from pathlib import Path

for line in Path(sys.argv[1]).read_text().splitlines():
    message = json.loads(line)
    if message.get("executable") and message.get("target", {}).get("name") == "kira_host_tests":
        print(message["executable"])
        sys.exit(0)
raise SystemExit("No Kira host test executable")
PY
)
LLVM_PROFILE_FILE="$tmp/test.profraw" "$executable"
"$llvm/llvm-profdata" merge -sparse "$tmp/test.profraw" -o "$tmp/test.profdata"
"$llvm/llvm-cov" export "$executable" -instr-profile="$tmp/test.profdata" -summary-only |
    python3 -c '
import json
import sys
from pathlib import Path

files = {Path(f["filename"]).name: f["summary"]["lines"] for f in json.load(sys.stdin)["data"][0]["files"]}
for module in ["matrix_map.rs", "lighting_store.rs", "factory_lighting.rs", "sam4s_mpu.rs"]:
    lines = files[module]
    print(f"{module} production line coverage: {lines["percent"]:.2f}%")
    if not lines["count"] or lines["percent"] < 80:
        raise SystemExit(f"{module} production line coverage must reach 80%")
'
