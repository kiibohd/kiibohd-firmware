#!/usr/bin/env python3
"""Check a temporary Vial remap over two Kira power cycles."""

import argparse
import json
from pathlib import Path
import select
import sys

from qualify import VIAL, hid_descriptor, require

POSITION = b"\x00\x03\x01"  # Layer 0, row 3, column 1 (factory A).
VIAL_ID = b"Kira\xb0\xcb\x77\x42"


def vial_node(device):
    nodes = [
        Path("/dev") / node.name
        for descriptor in device.glob("*:*/*/report_descriptor")
        if hid_descriptor(descriptor.read_bytes())[0] == [VIAL]
        for node in descriptor.parent.glob("hidraw/hidraw*")
    ]
    require(len(nodes) == 1, "expected one Kira Vial hidraw device")
    return nodes[0]


def exchange(vial, request):
    require(vial.write(b"\x00" + request.ljust(32, b"\x00")) == 33, "short Vial write")
    require(bool(select.select([vial], [], [], 2)[0]), "timed out waiting for Vial")
    response = vial.read(32)
    require(len(response) == 32, "short Vial reply")
    return response


def binding(vial):
    return exchange(vial, b"\x04" + POSITION)[4:6].hex()


def set_binding(vial, value):
    exchange(vial, b"\x05" + POSITION + bytes.fromhex(value))
    require(binding(vial) == value, f"Vial did not set binding {value}")


def qualify(device, journal, step, *, board_name="Kira", pid="0013", vial_id=VIAL_ID):
    def attr(name):
        return (device / name).read_text().strip()

    require((attr("idVendor"), attr("idProduct"), attr("product")) == ("308f", pid, board_name),
            f"select {board_name} running the RMK flash build")
    serial = attr("serial")
    require(serial.startswith("vial:f64c2b3c:") and not serial.endswith("-SRAM"),
            f"persistence requires a {board_name} flash build")
    enumeration = [attr("busnum"), attr("devnum")]
    with vial_node(device).open("r+b", buffering=0) as vial:
        require(exchange(vial, b"\xfe\x00")[4:12] == vial_id, "unexpected Vial identity")
        current = binding(vial)
        if step == "prepare":
            trial = "001d" if current == "0004" else "0004"
            with journal.open("x") as saved:
                json.dump({"serial": serial, "original": current, "trial": trial,
                           "enumeration": enumeration}, saved)
            set_binding(vial, trial)
            print(f"Set temporary binding {trial}. Cold boot Kira before checking it.")
            return

        record = json.loads(journal.read_text())
        require(record["serial"] == serial, "test record belongs to a different keyboard")
        require(record["enumeration"] != enumeration, "Kira must be cold booted before checking")
        if step == "check-and-restore":
            require("restored_at" not in record, "record already contains a restoration")
            set_binding(vial, record["original"])
            record["restored_at"] = enumeration
            journal.write_text(json.dumps(record))
            require(current == record["trial"],
                    f"temporary remap did not survive; observed {current}, original binding restored")
            print("Temporary remap survived the cold boot. Original binding restored.")
        else:
            require("restored_at" in record and record["restored_at"] != enumeration,
                    "cold boot Kira after restoring the original binding")
            require(current == record["original"], f"restored binding did not survive; observed {current}")
            print("Original binding survived the second cold boot.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", type=Path, help="/sys/bus/usb/devices/<Kira port>")
    parser.add_argument("journal", type=Path, help="local test record, created by prepare")
    parser.add_argument("step", choices=("prepare", "check-and-restore", "check-restored"))
    args = parser.parse_args()
    try:
        qualify(args.device.resolve(strict=True), args.journal, args.step)
    except (OSError, ValueError, KeyError) as error:
        sys.exit(f"Kira Vial persistence check failed: {error}")


if __name__ == "__main__":
    main()
