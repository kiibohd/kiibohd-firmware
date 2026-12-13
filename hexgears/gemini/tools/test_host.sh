#!/usr/bin/env bash
set -euo pipefail

board=$(cd "$(dirname "$0")/.." && pwd)
workspace=$(cd "$board/../.." && pwd)
generated=$(realpath "${1:?Pass the Gemini generated_kll.rs from a target build}")
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT

host=$(rustc -vV | awk '/^host:/ {print $2}')
llvm="$(rustc --print sysroot)/lib/rustlib/$host/bin"
python3 - "$workspace/Cargo.lock" > "$tmp/Cargo.toml" <<'PY'
import json
import sys
import tomllib
from pathlib import Path

packages = tomllib.loads(Path(sys.argv[1]).read_text())["package"]
core = next(p for p in packages if p["name"] == "kll-core")
source, revision = core["source"].removeprefix("git+").split("#")
print("""[package]
name = "gemini-host-tests"
version = "0.0.0"
edition = "2024"
[dev-dependencies]""")
for name, major in [("embedded-storage", "0."), ("embedded-hal", "1."), ("embedded-hal-async", "1.")]:
    package = next(p for p in packages if p["name"] == name and p["version"].startswith(major))
    print(f'{name} = "={package["version"]}"')
print(f'kll-core = {{ git = {json.dumps(source.split("?")[0])}, rev = {json.dumps(revision)} }}')
PY
mkdir "$tmp/src"
for file in factory_lighting matrix; do
    ln -s "$board/src/$file.rs" "$tmp/src/$file.rs"
done
for file in lighting_controls lighting_store lighting_store_tests terminal; do
    ln -s "$workspace/common/sam4-rtic/$file.rs" "$tmp/src/$file.rs"
done
for file in debounce lighting usb_ports; do
    ln -s "$workspace/common/sam4-rmk/$file.rs" "$tmp/src/$file.rs"
done
for file in layout led_map; do
    ln -s "$board/../gemini-rmk/src/$file.rs" "$tmp/src/$file.rs"
done
ln -s "$board/tools/factory_tests.rs" "$tmp/src/factory_tests.rs"
ln -s "$generated" "$tmp/src/generated_kll.rs"
cp "$(dirname "$generated")/factory_data.rs" "$tmp/"
cat > "$tmp/build.rs" <<'RS'
fn main() {
    std::fs::copy("factory_data.rs", std::path::Path::new(&std::env::var_os("OUT_DIR").unwrap()).join("factory_data.rs")).unwrap();
}
RS
cat > "$tmp/src/lib.rs" <<'RS'
#![cfg(test)]
mod debounce;
mod factory_lighting;
mod factory_tests;
mod layout;
mod led_map;
mod lighting;
mod lighting_controls;
mod lighting_store;
mod matrix;
mod terminal;
mod usb_ports;
mod kll {
    include!("generated_kll.rs");
}
const DEFAULT_MODE: lighting::Mode = lighting::Mode::Rainbow;
pub const LIGHTING_SETTINGS_LENGTH: usize = 43;
const LIGHTING_RECORD_LENGTH: usize = 64;
const LIGHTING_SETTINGS_MAGIC: [u8; 4] = *b"GEM1";
RS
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
    if message.get("executable") and message.get("target", {}).get("name") == "gemini_host_tests":
        print(message["executable"])
        break
else:
    raise SystemExit("No Gemini host test executable")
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
failed = False
for module in ["matrix.rs", "debounce.rs", "factory_lighting.rs", "lighting_controls.rs", "lighting_store.rs", "terminal.rs", "usb_ports.rs"]:
    lines = files[module]
    print(f"{module} production line coverage: {lines["percent"]:.2f}%")
    failed |= not lines["count"] or lines["percent"] < 80
sys.exit(failed)
'
