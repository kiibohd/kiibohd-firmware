#!/usr/bin/env python3
"""Qualify one attached Kira RMK board on Linux."""

import argparse
import ctypes
import errno
from contextlib import contextmanager
from dataclasses import dataclass
import json
import lzma
from pathlib import Path
import os
import sys
import time

KEYBOARD = (0x01, 0x06)
VIAL = (0xFF60, 0x61)
HID_IO = (0xFF1C, 0x1100)
AUX = ((0x01, 0x02), (0x0C, 0x01), (0x01, 0x80))
DEFINITION = Path(__file__).resolve().parents[1] / "vial.json"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def hid_descriptor(data, *, include_output=False):
    """Return the top-level application usages and total input report bits."""
    offset = depth = page = count = size = report_id = 0
    bits, outputs = {}, {}
    usage = None
    applications = []
    while offset < len(data):
        item = data[offset]
        length = (0, 1, 2, 4)[item & 3]
        require(item != 0xFE and offset + 1 + length <= len(data), "unsupported HID item")
        value = int.from_bytes(data[offset + 1:offset + 1 + length], "little")
        offset += 1 + length
        tag = item & 0xFC
        if tag == 0x04:
            page = value
        elif tag == 0x08:
            usage = (page, value) if length < 4 else (value >> 16, value & 0xFFFF)
        elif tag == 0xA0:
            if depth == 0 and value == 1:
                applications.append(usage)
            depth += 1
        elif tag == 0xC0:
            depth -= 1
            require(depth >= 0, "invalid HID collection nesting")
        elif tag == 0x74:
            size = value
        elif tag == 0x94:
            count = value
        elif tag == 0x80:
            bits[report_id] = bits.get(report_id, 0) + size * count
        elif tag == 0x90:
            outputs[report_id] = outputs.get(report_id, 0) + size * count
        elif tag == 0x84:
            report_id = value
    require(depth == 0, "unterminated HID collection")
    return (applications, bits, outputs) if include_output else (applications, bits)


@dataclass
class Interface:
    number: int
    endpoints: tuple[int, ...]

    @property
    def in_endpoint(self):
        return next(endpoint for endpoint in self.endpoints if endpoint & 0x80)

    @property
    def out_endpoint(self):
        return next(endpoint for endpoint in self.endpoints if not endpoint & 0x80)


def interfaces(device):
    expected = {
        (KEYBOARD,): (1, 1, {0: 232}),
        (HID_IO,): (0, 0, {0: 512}),
        (VIAL,): (0, 0, {0: 256}),
        AUX: (0, 0, {2: 72, 3: 16, 4: 8}),
    }
    found = {}
    for interface in device.glob(f"{device.name}:*"):
        descriptors = list(interface.glob("*/report_descriptor"))
        require(len(descriptors) == 1, f"expected one HID descriptor on {interface.name}")
        descriptor = descriptors[0]
        usages, bits = hid_descriptor(descriptor.read_bytes())
        usages = tuple(usages)
        require(usages in expected, f"unexpected HID usages {usages}")
        key = usages[0] if len(usages) == 1 else usages
        require(key not in found, f"duplicate interface for HID usages {usages}")
        interface_class, subclass, protocol, number = (
            int((interface / field).read_text(), 16)
            for field in ("bInterfaceClass", "bInterfaceSubClass", "bInterfaceProtocol", "bInterfaceNumber")
        )
        require(interface_class == 3 and (subclass, protocol, bits) == expected[usages],
                f"unexpected HID class or report size on {interface.name}")
        endpoints = tuple(int(endpoint.read_text(), 16)
                          for endpoint in sorted(interface.glob("ep_*/bEndpointAddress")))
        directions = sorted(bool(ep & 0x80) for ep in endpoints)
        require(directions == ([True] if key == AUX else [False, True]),
                f"unexpected endpoint directions on {interface.name}")
        found[key] = Interface(number, endpoints)
    require(len(found) == len(expected), "missing expected keyboard, Vial, HID-IO or auxiliary interface")
    return found


def hidio(hid, command, data=b""):
    cid = command.to_bytes(2, "little")
    response = hid.exchange(bytes((0, len(data) + 2)) + cid + data, 64)
    require(len(response) >= 4 and response[0] == 0x20 and response[2:4] == cid
            and 2 <= response[1] <= 62 and response[1] + 2 <= len(response),
            f"unexpected HID-IO reply for {command:#06x}: {response.hex()}")
    return response[4:response[1] + 2]


def status(stream):
    state = hidio(stream, 0x1000, b"\x00")
    require(len(state) == 11 and state[0] == 1, "unsupported Kira board status")
    return state


def wait_for(read, predicate, description, timeout=3):
    end = time.monotonic() + timeout
    while True:
        result = read()
        if predicate(result):
            return result
        if time.monotonic() >= end:
            raise ValueError(f"{description}: observed {result!r}")
        time.sleep(0.025)


class ControlTransfer(ctypes.Structure):
    _fields_ = [
        ("request_type", ctypes.c_uint8),
        ("request", ctypes.c_uint8),
        ("value", ctypes.c_uint16),
        ("index", ctypes.c_uint16),
        ("length", ctypes.c_uint16),
        ("timeout", ctypes.c_uint32),
        ("data", ctypes.c_void_p),
    ]


class InterruptTransfer(ctypes.Structure):
    _fields_ = [
        ("endpoint", ctypes.c_uint),
        ("length", ctypes.c_uint),
        ("timeout", ctypes.c_uint),
        ("data", ctypes.c_void_p),
    ]


class DisconnectClaim(ctypes.Structure):
    _fields_ = [
        ("interface", ctypes.c_uint),
        ("flags", ctypes.c_uint),
        ("driver", ctypes.c_char * 256),
    ]


class DriverIoctl(ctypes.Structure):
    _fields_ = [
        ("interface", ctypes.c_int),
        ("code", ctypes.c_int),
        ("data", ctypes.c_void_p),
    ]


LIBC = ctypes.CDLL(None, use_errno=True)


def usb_ioctl(stream, direction, number, arg):
    size = 0 if arg is None else ctypes.sizeof(arg)
    pointer = None if arg is None else ctypes.byref(arg)
    command = (direction << 30) | (size << 16) | (ord("U") << 8) | number
    result = LIBC.ioctl(stream.fileno(), ctypes.c_ulong(command), pointer)
    if result < 0:
        error = ctypes.get_errno()
        raise OSError(error, f"USBFS ioctl {number}: {os.strerror(error)}")
    return result


@contextmanager
def claim(usb, iface):
    # Claim only a verified Kira interface and restore the kernel HID driver.
    usb_ioctl(usb, 2, 27, DisconnectClaim(iface.number, 1, b"usbhid"))
    try:
        yield
    finally:
        try:
            usb_ioctl(usb, 2, 16, ctypes.c_uint(iface.number))
            usb_ioctl(usb, 3, 18, DriverIoctl(iface.number, (ord("U") << 8) | 23, None))
        except OSError as error:
            if error.errno != errno.ENODEV:
                raise


def interrupt(usb, endpoint, payload, timeout=2000):
    data = ctypes.create_string_buffer(payload, len(payload))
    transfer = InterruptTransfer(endpoint, len(payload), timeout, ctypes.addressof(data))
    count = usb_ioctl(usb, 3, 2, transfer)
    return data.raw[:count]


@dataclass
class RawHid:
    usb: object
    interface: Interface
    allow_short_reply: bool = False

    def exchange(self, request, size):
        packet = request.ljust(size, b"\x00")
        require(interrupt(self.usb, self.interface.out_endpoint, packet) == packet, "short HID OUT transfer")
        response = interrupt(self.usb, self.interface.in_endpoint, bytes(size))
        require(self.allow_short_reply or len(response) == size, "short HID IN transfer")
        return response


def control(stream, iface, request_type, request, value, payload):
    data = ctypes.create_string_buffer(payload, len(payload))
    transfer = ControlTransfer(request_type, request, value, iface, len(payload), 1000,
                               ctypes.addressof(data))
    require(usb_ioctl(stream, 3, 0, transfer) == len(payload),
            f"short USB control transfer for {request:#04x}")
    return data.raw



def qualify_endpoint_halt(usb, iface):
    # Raw USB checks bypass the kernel HID driver's automatic stall handling.
    payload = b"halt recovery"
    request = (bytes([0, len(payload) + 2, 2, 0]) + payload).ljust(64, b"\x00")
    expected = b"\x20" + request[1:]
    for endpoint in iface.endpoints:
        require(control(usb, endpoint, 0x82, 0, 0, bytes(2)) == bytes(2),
                f"endpoint {endpoint:#04x} did not start unhalted")
        try:
            control(usb, endpoint, 0x02, 3, 0, b"")
            require(control(usb, endpoint, 0x82, 0, 0, bytes(2)) == b"\x01\x00",
                    f"endpoint {endpoint:#04x} did not report halt")
        finally:
            # CLEAR_FEATURE and reset the host's data toggle.
            usb_ioctl(usb, 2, 21, ctypes.c_uint(endpoint))
        require(control(usb, endpoint, 0x82, 0, 0, bytes(2)) == bytes(2),
                f"endpoint {endpoint:#04x} remained halted after clearing")
        require(interrupt(usb, iface.out_endpoint, request) == request, "short HID-IO OUT transfer")
        require(interrupt(usb, iface.in_endpoint, bytes(64)) == expected,
                f"endpoint {endpoint:#04x} did not recover after clearing halt")


def get_protocol(usb, iface):
    return control(usb, iface, 0xA1, 3, 0, b"\x00")[0]


def set_protocol(usb, iface, protocol):
    control(usb, iface, 0x21, 11, protocol, b"")
    require(get_protocol(usb, iface) == protocol, "keyboard protocol did not change")


def qualify_lock_reports(usb, keyboard, hid):
    protocol = get_protocol(usb, keyboard.number)
    original = status(hid)[2:3]
    try:
        for current_mode in (0, 1):
            set_protocol(usb, keyboard.number, current_mode)
            for mask in (0, 1, 2, 4, 7):
                control(usb, keyboard.number, 0x21, 9, 0x0200, bytes([mask]))
                wait_for(lambda: status(hid), lambda state: state[2] == mask,
                         f"lock LED mask {mask} in keyboard protocol {current_mode}")
            mask = 3
            require(interrupt(usb, keyboard.out_endpoint, bytes([mask])) == bytes([mask]),
                    "short keyboard interrupt OUT transfer")
            wait_for(lambda: status(hid), lambda state: state[2] == mask,
                     f"interrupt OUT lock LED mask in keyboard protocol {current_mode}")
    finally:
        control(usb, keyboard.number, 0x21, 9, 0x0200, original)
        set_protocol(usb, keyboard.number, protocol)


def qualify_lighting(usb, keyboard, hid, visual,
                     indicators=((1, "Num Lock"), (2, "Caps Lock"), (4, "Scroll Lock"))):
    original = wait_for(lambda: status(hid), lambda state: state[1] == 3,
                        "both ISSI buses must accept a PWM frame")
    protocol = get_protocol(usb, keyboard.number)
    try:
        for keys, underglow, description in [
            (b"\xff\x00\x00", bytes(3), "red key backlight, underglow off"),
            (bytes(3), b"\x00\x00\xff", "key backlight off, blue underglow"),
            (b"\x00\xff\x00", b"\xff\x00\x00", "green key backlight, red underglow"),
        ]:
            control(usb, keyboard.number, 0x21, 9, 0x0200, b"\x00")
            hidio(hid, 0x1000, b"\x01" + keys)
            hidio(hid, 0x1000, b"\x02" + underglow)
            wait_for(lambda: status(hid), lambda state: state[1] == 3 and state[3:9] == keys + underglow,
                     "lighting status mismatch")
            if visual:
                require(input(f"Confirm {description} [y/N] ").lower() == "y", description)
        if visual:
            for mask, label in indicators:
                control(usb, keyboard.number, 0x21, 9, 0x0200, bytes([mask]))
                require(input(f"Confirm only the {label} indicator is lit [y/N] ").lower() == "y", label)
        hidio(hid, 0x1000, b"\x03\x07\x0b")
        require(status(hid)[9:] == b"\x07\x0b", "debounce thresholds did not update")
    finally:
        hidio(hid, 0x1000, b"\x01" + original[3:6])
        hidio(hid, 0x1000, b"\x02" + original[6:9])
        hidio(hid, 0x1000, b"\x03" + original[9:11])
        control(usb, keyboard.number, 0x21, 9, 0x0200, original[2:3])
        set_protocol(usb, keyboard.number, protocol)


def qualify_vial(stream, write, board_id=b"Kira\xb0\xcb\x77\x42",
                 definition=DEFINITION, position=b"\x00\x03\x01"):
    def query(request):
        return stream.exchange(request, 32)

    require(query(b"\x01")[:3] == b"\x01\x00\x09", "unexpected VIA protocol")
    require(query(b"\xfe\x00")[:12] == b"\x06\x00\x00\x00" + board_id, "Vial ID mismatch")
    require(query(b"\x11")[1] == 4, "Vial did not report four layers")
    size = int.from_bytes(query(b"\xfe\x01")[:4], "little")
    require(0 < size <= 8192, f"invalid Vial definition size {size}")
    blob = b"".join(query(b"\xfe\x02" + page.to_bytes(2, "little"))
                    for page in range((size + 31) // 32))[:size]
    require(json.loads(lzma.decompress(blob)) == json.loads(definition.read_text()),
            "Vial definition mismatch")
    if write:
        old = query(b"\x04" + position)[4:6]
        replacement = b"\x00\x1d" if old == b"\x00\x04" else b"\x00\x04"
        try:
            query(b"\x05" + position + replacement)
            require(query(b"\x04" + position)[4:6] == replacement, "Vial remap did not apply")
        finally:
            query(b"\x05" + position + old)
            require(query(b"\x04" + position)[4:6] == old, "Vial remap could not be restored")


def qualify_factory_map(vial):
    for slot, expected in enumerate([
        "00e400e500000000002152",
        "00e400e600000000002252",
    ]):
        response = vial.exchange(bytes([0xFE, 0x0D, 0x03, slot]), 32)
        require(response[:11] == bytes.fromhex(expected), f"factory Fn chord {slot} differs")

    for position, expected in [
        ("01000f", "00aa"),  # Control Home: volume down
        ("010008", "00a6"),  # Control F8: sleep
        ("020007", "7e12"),  # Lighting F7: next effect
        ("01000a", "0001"),  # Unmapped control position: transparent
    ]:
        response = vial.exchange(b"\x04" + bytes.fromhex(position), 32)
        require(response[4:6] == bytes.fromhex(expected), f"factory binding {position} differs")


def qualify_vial_rgb(vial, io, modes=(2, 6, 14, 26, 27, 28)):
    def query(request):
        return vial.exchange(request, 32)

    require(query(b"\x08\x40")[2:5] == b"\x01\x00\x60", "unexpected VialRGB version or brightness limit")
    query_effects = query(b"\x08\x42\x00\x00")
    effects = [int.from_bytes(query_effects[i:i + 2], "little") for i in range(2, 32, 2)]
    require(effects == list(modes) + [0xFFFF] * (15 - len(modes)), "unexpected factory effects")
    original = query(b"\x08\x41")[2:8]
    original_colors = status(io)[3:9]
    try:
        for mode in (0, *modes):
            values = bytes([mode, 0, 64, 170, 255, 32])
            require(query(b"\x07\x41" + values)[:2] == b"\x07\x41", "VialRGB set rejected")
            require(query(b"\x08\x41")[2:8] == values, f"VialRGB mode {mode} failed round trip")
    finally:
        query(b"\x07\x41" + original)
        if original[:2] == b"\x02\x00":
            hidio(io, 0x1000, b"\x01" + original_colors[:3])
            hidio(io, 0x1000, b"\x02" + original_colors[3:])


def qualify_aux_keys(usb, iface):
    for key, pressed, released in [
        ("Home", b"\x03\xea\x00", b"\x03\x00\x00"),
        ("F8", b"\x04\x82", b"\x04\x00"),
    ]:
        print(f"Press Right Ctrl + Right Shift together, then tap {key} while holding the chord.", flush=True)
        require(interrupt(usb, iface.in_endpoint, bytes(3), 20000) == pressed,
                f"unexpected auxiliary report for {key}")
        require(interrupt(usb, iface.in_endpoint, bytes(3), 5000) == released,
                f"missing auxiliary release for {key}")


def qualify_keys(usb, keyboard, name="Kira"):
    def expect(predicate, message):
        end = time.monotonic() + 45
        while time.monotonic() < end:
            report = interrupt(usb, keyboard.in_endpoint, bytes(29), max(1, int((end - time.monotonic()) * 1000)))
            if predicate(report):
                return
        raise ValueError(message)

    interface = keyboard.number
    protocol = get_protocol(usb, interface)
    usages = (4, 22, 7, 9, 13, 14, 15)  # A, S, D, F, J, K, L
    try:
        set_protocol(usb, interface, 0)
        print(f"Press and release A on {name} in boot protocol.", flush=True)
        expect(lambda report: len(report) == 8 and 4 in report[2:], "no boot report for A")
        expect(lambda report: report == bytes(8), "no boot release report")

        set_protocol(usb, interface, 1)
        print("Hold A S D F J K L together, then release all seven.", flush=True)
        expect(lambda report: len(report) == 29 and all(
            report[byte] & (1 << bit) for byte, bit in ((1 + (usage - 4) // 8, (usage - 4) % 8) for usage in usages)
        ), "no seven-key NKRO report")
        expect(lambda report: report == bytes(29), "no NKRO release report")
    finally:
        set_protocol(usb, interface, protocol)


def qualify_matrix_row(usb, keyboard):
    """Hold individual switches and reject every unrelated press or modifier."""
    protocol = get_protocol(usb, keyboard.number)
    empty = bytes(29)
    try:
        set_protocol(usb, keyboard.number, 1)
        for name, usage in (("Z", 0x1D), ("M", 0x10), ("K", 0x0E)):
            bit = usage - 4
            pressed = bytearray(empty)
            pressed[1 + bit // 8] = 1 << (bit % 8)
            print(f"Hold {name} for one second, then release it without pressing other keys.", flush=True)
            report = interrupt(usb, keyboard.in_endpoint, empty, 20000)
            while report == empty:
                report = interrupt(usb, keyboard.in_endpoint, empty, 20000)
            require(report == pressed, f"unexpected keys while pressing {name}: {report.hex()}")
            while True:
                report = interrupt(usb, keyboard.in_endpoint, empty, 5000)
                if report == empty:
                    break
                require(report == pressed, f"phantom keys while holding {name}: {report.hex()}")
    finally:
        set_protocol(usb, keyboard.number, protocol)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", type=Path, help="/sys/bus/usb/devices/<Kira port>")
    parser.add_argument("--usb-only", action="store_true", help="skip LED controller and visual checks")
    parser.add_argument("--visual", action="store_true", help="prompt for visual LED checks")
    parser.add_argument("--keys", action="store_true", help="prompt for boot and seven-key NKRO tests")
    parser.add_argument("--matrix-row", action="store_true", help="check Z, M and K for phantom presses")
    parser.add_argument("--vial-write", action="store_true", help="temporarily remap and restore A using Vial")
    parser.add_argument("--factory-map", action="store_true", help="verify factory Fn chords and bindings")
    parser.add_argument("--aux-keys", action="store_true", help="check the factory volume and sleep shortcuts")
    parser.add_argument("--dfu", action="store_true", help="finish by entering DFU and verifying enumeration")
    args = parser.parse_args()
    device = args.device.resolve(strict=True)

    def attr(name):
        return (device / name).read_text().strip()

    require((attr("idVendor"), attr("idProduct"), attr("product")) == ("308f", "0013", "Kira"),
            "select the attached Kira running RMK")
    hid = interfaces(device)
    keyboard = hid[KEYBOARD]
    usb_path = Path(f"/dev/bus/usb/{int(attr('busnum')):03}/{int(attr('devnum')):03}")
    with usb_path.open("r+b", buffering=0) as usb, claim(usb, hid[HID_IO]), claim(usb, hid[VIAL]):
        io = RawHid(usb, hid[HID_IO])
        vial = RawHid(usb, hid[VIAL])
        require(hidio(io, 0) == b"\x00\x00\x01\x00\x02\x00\x16\x00", "HID-IO discovery mismatch")
        require(hidio(io, 1, b"\x04") == b"\x04Kira", "HID-IO device name mismatch")
        echo = bytes(range(60))
        require(hidio(io, 2, echo) == echo, "HID-IO full-size echo mismatch")
        qualify_endpoint_halt(usb, hid[HID_IO])
        print("USB interfaces, HID-IO, and IN/OUT endpoint halt recovery passed.", flush=True)
        qualify_vial(vial, args.vial_write)
        qualify_vial_rgb(vial, io)
        if args.factory_map:
            qualify_factory_map(vial)
        print("Vial and VialRGB passed.", flush=True)
        if args.aux_keys:
            with claim(usb, hid[AUX]):
                qualify_aux_keys(usb, hid[AUX])
            print("Native consumer and system reports passed.", flush=True)
        with claim(usb, keyboard):
            qualify_lock_reports(usb, keyboard, io)
            print("Boot/report protocol selection and control/interrupt lock reports passed.", flush=True)
            if not args.usb_only:
                original_rgb = vial.exchange(b"\x08\x41", 32)[2:8]
                try:
                    qualify_lighting(usb, keyboard, io, args.visual)
                finally:
                    if original_rgb[:2] != b"\x02\x00":
                        vial.exchange(b"\x07\x41" + original_rgb, 32)
                print("Both LED buses, lighting controls, and debounce passed.", flush=True)
            if args.matrix_row:
                qualify_matrix_row(usb, keyboard)
                print("Single-switch matrix reports passed.", flush=True)
            if args.keys:
                qualify_keys(usb, keyboard)
                print("Boot and seven-key NKRO reports passed.", flush=True)
        if args.dfu:
            require(hidio(io, 0x16) == bytes(2), "invalid DFU acknowledgement")

    if args.dfu:
        def id_product():
            try:
                return attr("idVendor"), attr("idProduct")
            except FileNotFoundError:
                return None

        wait_for(id_product, lambda ids: ids == ("308f", "0012"), "Kira DFU did not enumerate", 8)
        print("HID-IO DFU handoff passed.")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, EOFError, lzma.LZMAError) as error:
        sys.exit(f"Kira qualification failed: {error}")
