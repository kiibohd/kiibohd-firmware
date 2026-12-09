#!/usr/bin/env python3
"""Run the Linux USB qualification suite on a Kira or Gemini RMK keyboard."""

import argparse
from dataclasses import dataclass
import errno
from pathlib import Path
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
KIRA = ROOT / "inputclub/keyboards/kira-rmk"
GEMINI = ROOT / "hexgears/gemini-rmk"
sys.path.insert(0, str(KIRA / "tools"))
import qualify as usb
import qualify_vial_persistence as persistence


@dataclass(frozen=True)
class Board:
    name: str
    pid: str
    dfu_pid: str
    vial_id: bytes
    directory: Path
    alternate_connector: bool = False


BOARDS = {
    "kira": Board("Kira", "0013", "0012", b"Kira\xb0\xcb\x77\x42", KIRA),
    "gemini": Board("Gemini Dusk/Dawn", "0015", "0014", b"GeminiDD", GEMINI, True),
}


def read_attr(device, name):
    return (device / name).read_text().strip()


def identity(device):
    try:
        return tuple(read_attr(device, field) for field in ("idVendor", "idProduct", "product"))
    except FileNotFoundError:
        return None


def require_board(board, device):
    usb.require(identity(device) == ("308f", board.pid, board.name),
                f"{device} must contain {board.name} RMK")


def usb_node(device):
    return Path(f"/dev/bus/usb/{int(read_attr(device, 'busnum')):03}/{int(read_attr(device, 'devnum')):03}")


def check_endpoints(device):
    interfaces = usb.interfaces(device)
    expected = {usb.KEYBOARD: 29, usb.AUX: 16, usb.VIAL: 32, usb.HID_IO: 64}
    outputs = {usb.KEYBOARD: {0: 8}, usb.AUX: {}, usb.VIAL: {0: 256}, usb.HID_IO: {0: 512}}
    addresses = set()
    for key, iface in interfaces.items():
        path, = [p for p in device.glob(f"{device.name}:*")
                 if int(read_attr(p, "bInterfaceNumber"), 16) == iface.number]
        descriptor, = path.glob("*/report_descriptor")
        _, _, output = usb.hid_descriptor(descriptor.read_bytes(), include_output=True)
        usb.require(output == outputs[key], f"unexpected output report size for {key}: {output}")
        for endpoint in path.glob("ep_*"):
            address = int(read_attr(endpoint, "bEndpointAddress"), 16)
            usb.require(address not in addresses, f"duplicate USB endpoint {address:#x}")
            addresses.add(address)
            usb.require(read_attr(endpoint, "type") == "Interrupt"
                        and int(read_attr(endpoint, "wMaxPacketSize"), 16) == expected[key]
                        and int(read_attr(endpoint, "bInterval"), 16) != 0,
                        f"unexpected endpoint attributes on {endpoint.name}")
    usb.require(read_attr(device, "speed") == "12", "keyboard did not enumerate at full speed")
    usb.require(int(read_attr(device, "bmAttributes"), 16) & 0x20,
                "USB configuration does not advertise remote wake")
    return interfaces


def run_board_checks(board, device, full):
    command = [sys.executable, str(board.directory / "tools/qualify.py"), str(device)]
    if full:
        command += ["--visual", "--keys", "--vial-write"]
        if board.directory == KIRA:
            command += ["--factory-map", "--aux-keys", "--matrix-row"]
    subprocess.run(command, check=True)


def confirm(message):
    usb.require(input(f"{message} [y/N] ").strip().lower() == "y", message)


def check_recovery(board, device, *, keys=False, visual=False):
    require_board(board, device)
    interfaces = check_endpoints(device)
    hid_io, vial, keyboard = (interfaces[key] for key in (usb.HID_IO, usb.VIAL, usb.KEYBOARD))
    with usb_node(device).open("r+b", buffering=0) as stream:
        with usb.claim(stream, hid_io), usb.claim(stream, vial):
            io = usb.RawHid(stream, hid_io)
            rm = usb.RawHid(stream, vial)
            usb.require(usb.hidio(io, 2, b"after resume") == b"after resume", "HID-IO did not recover")
            usb.require(rm.exchange(b"\xfe\x00", 32)[4:12] == board.vial_id, "Vial did not recover")
            usb.wait_for(lambda: usb.status(io), lambda status: status[1] == 3,
                         "both LED driver frames after USB recovery", 8)
        if keys:
            with usb.claim(stream, keyboard):
                usb.qualify_keys(stream, keyboard, board.name)
    if visual:
        confirm("Did the selected animation resume?")


def check_control_pipe(device):
    with usb_node(device).open("r+b", buffering=0) as stream:
        try:
            usb.control(stream, 0, 0x80, 0x7F, 0, bytes(1))  # Unsupported standard request.
        except OSError as error:
            if error.errno != errno.EPIPE:
                raise
        else:
            raise ValueError("unsupported control request did not stall")
        usb.require(usb.control(stream, 0, 0x80, 8, 0, bytes(1)) == b"\x01",
                    "GET_CONFIGURATION failed after the control stall")


def check_mouse(board, device):
    require_board(board, device)
    interfaces = check_endpoints(device)
    aux, vial = (interfaces[key] for key in (usb.AUX, usb.VIAL))
    with usb_node(device).open("r+b", buffering=0) as stream, usb.claim(stream, aux), usb.claim(stream, vial):
        raw = usb.RawHid(stream, vial)
        position = persistence.POSITION
        original = raw.exchange(b"\x04" + position, 32)[4:6]
        try:
            raw.exchange(b"\x05" + position + b"\x00\xd1", 32)  # Mouse button 1.
            usb.require(raw.exchange(b"\x04" + position, 32)[4:6] == b"\x00\xd1",
                        "could not assign the temporary mouse button")
            print("Press and release A to check the auxiliary mouse report.", flush=True)
            for expected in (b"\x02\x01" + bytes(8), b"\x02" + bytes(9)):
                packet = usb.interrupt(stream, aux.in_endpoint, bytes(16), 20_000)
                usb.require(packet == expected, f"unexpected mouse report {packet.hex()}")
        finally:
            raw.exchange(b"\x05" + position + original, 32)
            usb.require(raw.exchange(b"\x04" + position, 32)[4:6] == original,
                        "could not restore the original A binding")


def check_bus_reset(board, device):
    with usb_node(device).open("r+b", buffering=0) as stream:
        usb.usb_ioctl(stream, 0, 20, None)  # USBDEVFS_RESET
    usb.wait_for(lambda: identity(device),
                 lambda value: value == ("308f", board.pid, board.name), "runtime after USB reset", 10)
    check_recovery(board, device)


def check_runtime_power(board, device):
    power = device / "power"
    fields = ("control", "autosuspend_delay_ms", "wakeup")
    saved = {name: read_attr(power, name) for name in fields}

    def write(name, value):
        (power / name).write_text(value + "\n")

    def status():
        return read_attr(power, "runtime_status")

    try:
        write("control", "on")
        write("wakeup", "enabled")
        write("autosuspend_delay_ms", "3000")
        print("Leave the target keyboard idle. Use another keyboard for prompts.", flush=True)
        write("control", "auto")
        usb.wait_for(status, lambda state: state == "suspended", "USB runtime suspend", 15)
        confirm("Are the key LEDs and underglow off?")
        usb.require(status() == "suspended", "target resumed before the host-resume check")
        write("control", "on")
        check_recovery(board, device, visual=True)

        write("control", "auto")
        usb.wait_for(status, lambda state: state == "suspended", "second USB runtime suspend", 15)
        print("Tap one key on the target keyboard now to request remote wake.", flush=True)
        usb.wait_for(status, lambda state: state == "active", "key-initiated USB remote wake", 30)
        write("control", "on")
        check_recovery(board, device, keys=True, visual=True)
    finally:
        # Restore policies before leaving the device to runtime PM.
        for name in ("autosuspend_delay_ms", "wakeup", "control"):
            write(name, saved[name])


def check_system_sleep(board, device):
    for wake in ("using a different input device", "by pressing a key on the target"):
        before = time.clock_gettime(time.CLOCK_BOOTTIME) - time.monotonic()
        input(f"Suspend Linux using its power menu. Check the lights, then wake {wake}. Press Enter after resume. ")
        after = time.clock_gettime(time.CLOCK_BOOTTIME) - time.monotonic()
        usb.require(after - before >= 0.1, "Linux did not record a system sleep interval")
        confirm("Did both lighting zones turn off during sleep without unplugging the board?")
        if wake.startswith("by "):
            confirm("Did the target keyboard wake Linux?")
        check_recovery(board, device, keys=True, visual=True)


def check_dfu(board, device, *, image=None, kira_flasher=None):
    require_board(board, device)
    runtime = check_endpoints(device)[usb.HID_IO]
    with usb_node(device).open("r+b", buffering=0) as stream, usb.claim(stream, runtime):
        usb.require(usb.hidio(usb.RawHid(stream, runtime), 0x16) == bytes(2),
                    "FlashMode acknowledgement failed")
    usb.wait_for(lambda: identity(device),
                 lambda value: value is not None and value[:2] == ("308f", board.dfu_pid),
                 "board's DFU loader", 12)
    interfaces = list(device.glob(f"{device.name}:*"))
    usb.require(any(tuple(read_attr(i, f) for f in ("bInterfaceClass", "bInterfaceSubClass", "bInterfaceProtocol"))
                    == ("fe", "01", "02") for i in interfaces), "DFU mode did not expose a DFU interface")
    if image is not None:
        confirm(f"Install {image.name} on {board.name} using DFU?")
        if kira_flasher is not None:
            subprocess.run([sys.executable, str(kira_flasher), "dfu", str(image)], check=True)
            if identity(device) == ("308f", board.dfu_pid, "Kira signed DFU"):
                subprocess.run([sys.executable, str(kira_flasher), "reboot"], check=True)
        else:
            subprocess.run(["dfu-util", "-d", f",308f:{board.dfu_pid}", "-p", device.name,
                            "-a", "0", "-D", str(image)], check=True)
    if identity(device) != ("308f", board.pid, board.name):
        input("Power-cycle the keyboard, then press Enter. ")
    usb.wait_for(lambda: identity(device), lambda value: value == ("308f", board.pid, board.name),
                 "runtime after exiting DFU", 12)
    check_recovery(board, device)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", choices=BOARDS)
    parser.add_argument("device", type=Path, help="keyboard path under /sys/bus/usb/devices")
    parser.add_argument("--smoke", action="store_true", help="run automated descriptor and protocol checks only")
    parser.add_argument("--second-port", type=Path, help="alternate host sysfs path for Gemini's second connector")
    parser.add_argument("--journal", type=Path, help="save the cold-boot Vial restoration record here")
    parser.add_argument("--dfu-image", type=Path, help="install this board's release image during the DFU check")
    parser.add_argument("--kira-flasher", type=Path, help="path to kiibohd-bootloader/tools/flash-kira.py")
    args = parser.parse_args()
    if args.dfu_image and args.smoke:
        parser.error("--dfu-image requires the full run")
    if args.dfu_image and args.board == "kira" and args.kira_flasher is None:
        parser.error("Kira DFU installation requires --kira-flasher")
    if args.kira_flasher is not None and args.board != "kira":
        parser.error("--kira-flasher is only valid for Kira")
    image = args.dfu_image.resolve(strict=True) if args.dfu_image else None
    kira_flasher = args.kira_flasher.resolve(strict=True) if args.kira_flasher else None
    board = BOARDS[args.board]
    device = args.device.resolve(strict=True)
    require_board(board, device)
    check_endpoints(device)
    check_control_pipe(device)
    run_board_checks(board, device, not args.smoke)
    if args.smoke:
        print(f"{board.name}: USB smoke checks passed. Release qualification requires the full run.")
        return

    check_mouse(board, device)
    check_bus_reset(board, device)
    check_runtime_power(board, device)
    check_system_sleep(board, device)
    journal = args.journal or Path(tempfile.mkdtemp(prefix="rmk-vial-qualification-")) / "restore.json"
    print(f"Vial restoration record: {journal}", flush=True)
    for step, prompt in (
        ("prepare", None),
        ("check-and-restore", "Cold boot the target to check the temporary binding, then press Enter. "),
        ("check-restored", "Cold boot again to verify restoration, then press Enter. "),
    ):
        if prompt:
            input(prompt)
        persistence.qualify(device, journal, step, board_name=board.name, pid=board.pid, vial_id=board.vial_id)
    check_dfu(board, device, image=image, kira_flasher=kira_flasher)

    if board.alternate_connector:
        input("Move the cable to Gemini's other board connector, then press Enter. ")
        device = (args.second_port or args.device).resolve(strict=True)
        check_recovery(board, device, keys=True, visual=True)
        check_runtime_power(board, device)
        check_dfu(board, device)
    if image is None:
        print(f"{board.name}: runtime and DFU entry passed. DFU download requires --dfu-image.")
    else:
        print(f"{board.name}: full USB qualification passed, including DFU download.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, EOFError, KeyError, subprocess.CalledProcessError) as error:
        sys.exit(f"USB qualification failed: {error}")
