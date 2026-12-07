#!/usr/bin/env bash
# Load a Kira qualification ELF through SWD and resume it without writing flash.
set -euo pipefail

if [[ $# != 2 ]]; then
    echo "Usage: $0 KIRA-SRAM.elf VID:PID:SERIAL" >&2
    exit 2
fi

image=$(realpath "$1")
probe=$2
gdb_address=${KIRA_GDB_ADDRESS:-127.0.0.1:1339}
temp=$(mktemp -d)
server=
trap '[[ -z $server ]] || kill "$server" 2>/dev/null || true; rm -rf -- "$temp"' EXIT

# Refuse an ELF linked at the persistent application address before touching the device.
if [[ $(arm-none-eabi-objdump -h "$image" | awk '$2==".vector_table" {print $4}') != 20000000 ]]; then
    echo "ELF does not have a vector table at the Kira SRAM base" >&2
    exit 2
fi
arm-none-eabi-objcopy -O binary "$image" "$temp/image.bin"
read -r stack reset < <(python3 - "$temp/image.bin" <<'PY'
import struct
import sys
from pathlib import Path

data = Path(sys.argv[1]).read_bytes()
stack, reset = struct.unpack_from("<II", data)
if len(data) > 128 * 1024 or stack != 0x20020000 or not 0x20000001 <= reset < stack or not reset & 1:
    raise SystemExit("Invalid Kira SRAM image length or vector table")
print(hex(stack), hex(reset))
PY
)

probe-rs gdb --chip ATSAM4S8B --protocol swd --probe "$probe" --speed 1000 \
    --reset-halt --gdb-connection-string "$gdb_address" >"$temp/probe.log" 2>&1 &
server=$!
sleep 1
if ! gdb -q -nx -batch "$image" \
    -ex "target extended-remote $gdb_address" \
    -ex "restore $temp/image.bin binary 0x20000000" \
    -ex "set \$sp = $stack" \
    -ex "set \$pc = $reset" \
    -ex "continue"; then
    cat "$temp/probe.log" >&2
    exit 1
fi
