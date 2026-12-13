#!/usr/bin/env python3
"""Smoke-test USB enumeration, HID-IO, and optional DFU on a Kira RTIC build."""

import argparse
from pathlib import Path
import sys
import time

# Share Linux USBFS transport and HID descriptor parsing with Kira RMK.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "kira-rmk" / "tools"))
from qualify import (
    HID_IO, KEYBOARD, Interface, RawHid, claim, get_protocol, hid_descriptor,
    hidio, interrupt, require, set_protocol, wait_for,
)


EXPECTED = {
    (KEYBOARD, 1, 1): ({0: 64}, [True]),
    (KEYBOARD, 0, 1): ({0: 232}, [True]),
    ((0x0C, 0x01), 0, 0): ({0: 24}, [True]),
    ((0x01, 0x02), 0, 0): ({0: 56}, [True]),
    (HID_IO, 0, 0): ({0: 512}, [False, True]),
}


def attribute(path, name):
    return (path / name).read_text().strip()


def check_descriptors(device):
    found = {}
    for interface in device.glob(f"{device.name}:*"):
        descriptors = list(interface.glob("*/report_descriptor"))
        require(len(descriptors) == 1, f"missing or ambiguous descriptor on {interface.name}")
        usages, bits = hid_descriptor(descriptors[0].read_bytes())
        interface_class, subclass, protocol, number = (
            int(attribute(interface, field), 16)
            for field in ("bInterfaceClass", "bInterfaceSubClass", "bInterfaceProtocol", "bInterfaceNumber")
        )
        require(interface_class == 3 and len(usages) == 1, f"unexpected HID class on {interface.name}")
        key = (usages[0], subclass, protocol)
        require(key in EXPECTED and key not in found, f"unexpected interface {key}")
        endpoints = tuple(int(path.read_text(), 16) for path in interface.glob("ep_*/bEndpointAddress"))
        directions = sorted(bool(ep & 0x80) for ep in endpoints)
        require((bits, directions) == EXPECTED[key], f"unexpected report or endpoints on {interface.name}")
        found[key] = Interface(number, endpoints)
    require(found.keys() == EXPECTED.keys(), f"missing RTIC interfaces: {EXPECTED.keys() - found.keys()}")
    return found


def check_keyboard_reports(usb, boot, nkro):
    def expect(interface, size, predicate, message):
        deadline = time.monotonic() + 30
        while (remaining := deadline - time.monotonic()) > 0:
            report = interrupt(usb, interface.in_endpoint, bytes(size), max(1, int(remaining * 1000)))
            if len(report) == size and predicate(report):
                return
        raise ValueError(message)

    with claim(usb, boot), claim(usb, nkro):
        old_protocol = get_protocol(usb, boot.number)
        try:
            set_protocol(usb, boot.number, 0)
            print("Press and release A on Kira in Boot mode.", flush=True)
            expect(boot, 8, lambda report: 4 in report[2:], "missing Boot A press")
            expect(boot, 8, lambda report: not any(report), "missing Boot release")

            set_protocol(usb, boot.number, 1)
            print("Hold A S D F J K L together, then release them.", flush=True)
            keys = [usage - 1 for usage in (4, 22, 7, 9, 13, 14, 15)]
            expect(nkro, 29, lambda report: all(report[key // 8] & (1 << (key % 8)) for key in keys),
                   "missing all seven keys in one NKRO report")
            expect(nkro, 29, lambda report: not any(report), "missing NKRO release")
        finally:
            set_protocol(usb, boot.number, old_protocol)
    print("Kira RTIC Boot and NKRO key reports passed.", flush=True)



def check_led_diagnostics(usb, interface, io):
    unavailable = set()
    for name, mode in (("short", 2), ("open", 3)):
        request = bytes((1, 0, mode, 0))
        require(hidio(io, 0x0050, request) == b"", f"LED {name} test was not acknowledged")

        reply = interrupt(usb, interface.in_endpoint, bytes(64))
        require(len(reply) >= 8 and reply[0] == 0 and reply[2:4] == b"\x51\x00"
                and 8 <= reply[1] + 2 <= len(reply) and reply[4:8] == request,
                f"unexpected LED {name} result: {reply.hex()}")
        payload = reply[8:reply[1] + 2]
        for controller in range(2):
            require(len(payload) >= 2 and payload[0] == controller and payload[1] in (0, 24),
                    f"invalid LED {name} result for TWI{controller}: {payload.hex()}")
            size = payload[1]
            require(len(payload) >= 2 + size, f"truncated LED {name} result for TWI{controller}")
            if not size:
                print(f"LED {name} TWI{controller}: controller unavailable", flush=True)
                unavailable.add(controller)
            else:
                print(f"LED {name} TWI{controller}: {payload[2:2 + size].hex()}", flush=True)
            payload = payload[2 + size:]
        require(not payload, f"unexpected trailing LED {name} result data")
    require(not unavailable, f"LED diagnostics unavailable on {', '.join(f'TWI{i}' for i in sorted(unavailable))}")

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", type=Path)
    parser.add_argument("--descriptors-only", action="store_true")
    parser.add_argument("--keys", action="store_true", help="prompt for Boot and NKRO key presses")
    parser.add_argument("--led-diagnostics", action="store_true", help="read both LED controllers’ open and short masks")
    parser.add_argument("--dfu", action="store_true", help="enter DFU after verifying HID-IO")
    args = parser.parse_args()
    if args.descriptors_only and (args.dfu or args.keys or args.led_diagnostics):
        parser.error("selected checks require USB transfers")
    device = args.device.resolve(strict=True)

    def ids():
        try:
            return attribute(device, "idVendor"), attribute(device, "idProduct")
        except FileNotFoundError:
            return None

    require(ids() == ("308f", "0013") and attribute(device, "product") == "Kira",
            "select a Kira RTIC application device")
    interfaces = check_descriptors(device)
    hid = interfaces[HID_IO, 0, 0]
    print("Kira RTIC USB descriptor checks passed.", flush=True)
    if args.descriptors_only:
        return

    bus, address = (int(attribute(device, field)) for field in ("busnum", "devnum"))
    node = Path(f"/dev/bus/usb/{bus:03}/{address:03}")
    with node.open("r+b", buffering=0) as usb, claim(usb, hid):
        io = RawHid(usb, hid, allow_short_reply=True)
        supported = hidio(io, 0)
        require(len(supported) % 2 == 0 and any(
            supported[i:i + 2] == b"\x16\x00" for i in range(0, len(supported), 2)
        ), "HID-IO discovery did not advertise FlashMode")
        require(hidio(io, 1, b"\x04") == b"\x04Kira", "HID-IO device name mismatch")
        echo = bytes(range(60))
        require(hidio(io, 2, echo) == echo, "HID-IO echo mismatch")
        print("Kira RTIC HID-IO checks passed.", flush=True)
        if args.led_diagnostics:
            check_led_diagnostics(usb, hid, io)
        if args.keys:
            check_keyboard_reports(usb, interfaces[KEYBOARD, 1, 1], interfaces[KEYBOARD, 0, 1])
        if args.dfu:
            require(hidio(io, 0x16) == bytes(2), "invalid FlashMode acknowledgement")
    if args.dfu:
        wait_for(ids, lambda value: value == ("308f", "0012"), "Kira DFU did not enumerate", 8)
        print("HID-IO DFU handoff passed.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as error:
        sys.exit(f"Kira RTIC USB qualification failed: {error}")
