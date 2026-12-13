#!/usr/bin/env python3
"""Qualify one attached Gemini Dusk/Dawn running RMK on Linux."""

import argparse
import lzma
from pathlib import Path
import sys

BOARD = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BOARD.parents[1] / "inputclub/keyboards/kira-rmk/tools"))
import qualify as usb_tests

NAME = "Gemini Dusk/Dawn"


def qualify_aux(usb, interface):
    cases = [
        ("Volume Down", b"\x03\xea\x00", bytes([3, 0, 0])),
        ("Volume Up", b"\x03\xe9\x00", bytes([3, 0, 0])),
        ("Fn + Period", b"\x04\x82", bytes([4, 0])),
    ]
    for label, press, release in cases:
        print(f"Press and release {label}.", flush=True)
        usb_tests.require(
            usb_tests.interrupt(usb, interface.in_endpoint, bytes(3), 20_000) == press,
            f"Unexpected {label} press report",
        )
        usb_tests.require(
            usb_tests.interrupt(usb, interface.in_endpoint, bytes(3), 5_000) == release,
            f"Unexpected {label} release report",
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", type=Path, help="board sysfs path under /sys/bus/usb/devices")
    parser.add_argument("--visual", action="store_true", help="confirm lighting on the board")
    parser.add_argument("--keys", action="store_true", help="qualify Boot, NKRO, and auxiliary input")
    parser.add_argument("--vial-write", action="store_true", help="temporarily remap and restore A")
    parser.add_argument("--dfu", action="store_true", help="enter the factory loader after checks")
    args = parser.parse_args()
    device = args.device.resolve(strict=True)

    def attr(name):
        return (device / name).read_text().strip()

    usb_tests.require(
        (attr("idVendor"), attr("idProduct"), attr("product")) == ("308f", "0015", NAME),
        f"Select the attached {NAME} running RMK",
    )
    usb_tests.require(attr("manufacturer") == "Hexgears", "Unexpected USB manufacturer")
    hid = usb_tests.interfaces(device)
    keyboard, io, vial = (hid[key] for key in (usb_tests.KEYBOARD, usb_tests.HID_IO, usb_tests.VIAL))
    node = Path(f"/dev/bus/usb/{int(attr('busnum')):03}/{int(attr('devnum')):03}")
    with node.open("r+b", buffering=0) as usb, usb_tests.claim(usb, io), usb_tests.claim(usb, vial):
        io_reports = usb_tests.RawHid(usb, io)
        vial_reports = usb_tests.RawHid(usb, vial)
        usb_tests.require(
            usb_tests.hidio(io_reports, 0) == bytes.fromhex("0000010002001600"),
            "HID-IO discovery mismatch",
        )
        usb_tests.require(
            usb_tests.hidio(io_reports, 1, b"\x04") == b"\x04" + NAME.encode(),
            "HID-IO name mismatch",
        )
        echo = bytes(range(60))
        usb_tests.require(usb_tests.hidio(io_reports, 2, echo) == echo, "HID-IO echo mismatch")
        usb_tests.qualify_endpoint_halt(usb, io)
        usb_tests.qualify_vial(
            vial_reports, args.vial_write, b"GeminiDD", BOARD / "vial.json", bytes([0, 3, 1]),
        )
        usb_tests.qualify_vial_rgb(vial_reports, io_reports, (2, 14, 26, 27, 28))
        with usb_tests.claim(usb, keyboard):
            usb_tests.qualify_lock_reports(usb, keyboard, io_reports)
            original_rgb = vial_reports.exchange(b"\x08\x41", 32)[2:8]
            try:
                usb_tests.qualify_lighting(
                    usb, keyboard, io_reports, args.visual, ((2, "Caps Lock"), (4, "Delete")),
                )
            finally:
                if original_rgb[:2] != b"\x02\x00":
                    vial_reports.exchange(b"\x07\x41" + original_rgb, 32)
            if args.keys:
                usb_tests.qualify_keys(usb, keyboard, NAME)
        if args.keys:
            with usb_tests.claim(usb, hid[usb_tests.AUX]):
                qualify_aux(usb, hid[usb_tests.AUX])
        if args.dfu:
            usb_tests.require(usb_tests.hidio(io_reports, 0x16) == bytes(2), "DFU acknowledgement mismatch")

    if args.dfu:
        def ids():
            try:
                return attr("idVendor"), attr("idProduct")
            except FileNotFoundError:
                return None

        usb_tests.wait_for(ids, lambda ids: ids == ("308f", "0014"), "Factory DFU did not enumerate", 12)
    print("Gemini USB, HID-IO, Vial, and lighting checks passed.")


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, EOFError, lzma.LZMAError) as error:
        sys.exit(f"Gemini qualification failed: {error}")
