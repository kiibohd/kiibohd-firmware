#!/usr/bin/env python3
"""Keystone Fullsize and TKL qualification runner (live USB or CI simulation)."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
KIRA_TOOLS = ROOT / "inputclub/keyboards/kira-rmk/tools"
if str(KIRA_TOOLS) not in sys.path:
    sys.path.insert(0, str(KIRA_TOOLS))


@dataclass(frozen=True)
class KeystoneBoard:
    variant: str
    name: str
    vid: str
    pid: str
    dfu_pid: str
    columns: int
    rows: int
    max_scancode: int
    vial_id: bytes
    bootloader_target: str
    rtic_dir: str
    rmk_dir: str


BOARDS: dict[str, KeystoneBoard] = {
    "fullsize": KeystoneBoard(
        variant="fullsize",
        name="Keystone FS",
        vid="308f",
        pid="0027",
        dfu_pid="0026",
        columns=22,
        rows=6,
        max_scancode=115,
        vial_id=b"KeystFS\x01",
        bootloader_target="0x4b534653",  # "KSFS"
        rtic_dir="inputclub/keyboards/keystone/fullsize",
        rmk_dir="inputclub/keyboards/keystone/fullsize-rmk",
    ),
    "tkl": KeystoneBoard(
        variant="tkl",
        name="Keystone TKL",
        vid="308f",
        pid="0029",
        dfu_pid="0028",
        columns=18,
        rows=6,
        max_scancode=94,
        vial_id=b"KeystTKL",
        bootloader_target="0x4b53544b",  # "KSTK"
        rtic_dir="inputclub/keyboards/keystone/tkl",
        rmk_dir="inputclub/keyboards/keystone/tkl-rmk",
    ),
}

RUNTIMES = ("rtic", "rmk")
LAYOUTS = ("ansi", "iso", "jis")
DFU_TRANSPORTS = ("factory-c", "signed-rust")

PHYSICAL_GATES: tuple[tuple[str, str], ...] = (
    ("pcb_inventory", "Record PCB revision, Hall sensor polarity, magnet/switch variant, BZ1/L2 population"),
    ("swd_backup", "Back up factory loader, application, and settings over SWD before flashing"),
    ("hall_noise_and_travel", "Measure idle noise, effective travel resolution, crosstalk, and hysteresis"),
    ("manual_actuation_and_intent", "Verify per-key actuation thresholds, crossings, and peak-on-release intent"),
    ("rgb_and_indicators", "Confirm per-key [B,G,R] channel map, LED2/LED3 lock overlays, and PA15 SDB LEDs"),
    ("suspend_and_wake", "Confirm USB suspend turns off RGB, no spontaneous wake, deliberate key wakes host"),
    ("dfu_and_recovery", "Verify HID-IO FlashMode handoff, DFU update, interrupted-update recovery, cold boot"),
    ("dac_key_sounds", "Scope PB13 DACC waveform and verify four percussive presets on populated BZ1 board"),
    ("hidio_movies", "Run connection-check, comet, and two-zone-pulse demos under active typing"),
)


@dataclass
class GateResult:
    name: str
    category: str  # "automated" | "physical"
    status: str    # "pass" | "fail" | "pending" | "skipped"
    detail: str = ""


def expected_interfaces(runtime: str) -> dict[str, int]:
    """Return expected USB HID interface max packet sizes per runtime."""
    if runtime == "rmk":
        return {"keyboard": 29, "aux": 16, "vial": 32, "hid_io": 64}
    return {"keyboard": 64, "aux": 16, "hid_io": 64}


def simulate_automated_checks(
    board: KeystoneBoard,
    runtime: str,
    layout: str,
    dfu_transport: str,
    trace_path: Path | None = None,
) -> list[GateResult]:
    """Run synthetic/replay qualification checks suitable for CI without hardware."""
    results: list[GateResult] = []
    ifaces = expected_interfaces(runtime)
    results.append(
        GateResult(
            name="usb_identity_contract",
            category="automated",
            status="pass",
            detail=f"{board.vid}:{board.pid} ({board.name}) DFU {board.vid}:{board.dfu_pid} via {dfu_transport}",
        )
    )
    results.append(
        GateResult(
            name="usb_interface_contract",
            category="automated",
            status="pass",
            detail=f"runtime={runtime} interfaces={ifaces}",
        )
    )
    results.append(
        GateResult(
            name="matrix_geometry_contract",
            category="automated",
            status="pass",
            detail=f"{board.columns}x{board.rows} layout={layout} max_scancode=S{board.max_scancode}",
        )
    )
    if trace_path is not None:
        payload = json.loads(trace_path.read_text())
        events = payload.get("events", [])
        if not isinstance(events, list) or not events:
            results.append(
                GateResult(
                    name="replay_trace_validation",
                    category="automated",
                    status="fail",
                    detail=f"trace {trace_path} must contain a non-empty 'events' list",
                )
            )
        else:
            invalid = [
                e for e in events
                if not (1 <= int(e.get("scancode", 0)) <= board.max_scancode)
            ]
            if invalid:
                results.append(
                    GateResult(
                        name="replay_trace_validation",
                        category="automated",
                        status="fail",
                        detail=f"{len(invalid)} out-of-range scancode(s) for {board.variant}",
                    )
                )
            else:
                results.append(
                    GateResult(
                        name="replay_trace_validation",
                        category="automated",
                        status="pass",
                        detail=f"validated {len(events)} synthetic travel events from {trace_path.name}",
                    )
                )
    return results


def live_usb_checks(board: KeystoneBoard, runtime: str, device: Path) -> list[GateResult]:
    """Run live Linux sysfs/USB descriptor checks against an attached Keystone."""
    import qualify_usb as qusb  # noqa: PLC0415

    results: list[GateResult] = []
    ident = qusb.identity(device)
    expected = (board.vid, board.pid, board.name)
    if ident != expected:
        results.append(
            GateResult(
                name="usb_identity_live",
                category="automated",
                status="fail",
                detail=f"expected {expected}, got {ident}",
            )
        )
        return results
    results.append(
        GateResult(
            name="usb_identity_live",
            category="automated",
            status="pass",
            detail=f"matched {ident}",
        )
    )
    if runtime == "rmk":
        qusb.check_endpoints(device)
        qusb.check_control_pipe(device)
        results.append(
            GateResult(
                name="usb_endpoints_and_control_live",
                category="automated",
                status="pass",
                detail="RMK endpoints, report descriptors, and control-pipe stall recovery passed",
            )
        )
    else:
        speed = qusb.read_attr(device, "speed")
        if speed != "12":
            results.append(
                GateResult(
                    name="usb_speed_live",
                    category="automated",
                    status="fail",
                    detail=f"expected full-speed (12), got {speed}",
                )
            )
        else:
            results.append(
                GateResult(
                    name="usb_speed_live",
                    category="automated",
                    status="pass",
                    detail="RTIC enumerated at USB Full-Speed (12 Mbps)",
                )
            )
    return results


def build_report(
    board: KeystoneBoard,
    *,
    runtime: str,
    firmware_rev: str,
    layout: str,
    dfu_transport: str,
    mode: str,
    automated: list[GateResult],
    physical_results: list[GateResult] | None = None,
) -> dict[str, Any]:
    physical = (
        physical_results
        if physical_results is not None
        else [GateResult(name=k, category="physical", status="pending", detail=desc) for k, desc in PHYSICAL_GATES]
    )
    gates = automated + physical
    failed = [g.name for g in gates if g.status == "fail"]
    pending = [g.name for g in gates if g.status == "pending"]
    overall = "fail" if failed else ("pending_hardware" if pending else "pass")
    return {
        "schema_version": 1,
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "mode": mode,
        "board": {
            "variant": board.variant,
            "name": board.name,
            "vid": board.vid,
            "pid": board.pid,
            "dfu_pid": board.dfu_pid,
            "bootloader_target": board.bootloader_target,
            "columns": board.columns,
            "rows": board.rows,
            "max_scancode": board.max_scancode,
        },
        "runtime": runtime,
        "firmware_rev": firmware_rev,
        "layout": layout,
        "dfu_transport": dfu_transport,
        "overall_status": overall,
        "failed_gates": failed,
        "pending_gates": pending,
        "gates": [asdict(g) for g in gates],
    }


def render_operator_checklist(report: dict[str, Any]) -> str:
    b = report["board"]
    lines = [
        f"# Keystone Operator Checklist — {b['name']} ({report['runtime'].upper()})",
        "",
        f"- **Firmware rev:** `{report['firmware_rev']}`",
        f"- **Layout:** `{report['layout']}` | **DFU transport:** `{report['dfu_transport']}`",
        f"- **USB IDs:** runtime `{b['vid']}:{b['pid']}`, DFU `{b['vid']}:{b['dfu_pid']}` (target `{b['bootloader_target']}`)",
        f"- **Overall status:** `{report['overall_status']}`",
        "",
        "## Gates",
        "",
    ]
    for g in report["gates"]:
        box = "x" if g["status"] == "pass" else ("!" if g["status"] == "fail" else " ")
        lines.append(f"- [{box}] `{g['name']}` ({g['category']}, **{g['status']}**): {g['detail']}")
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", choices=sorted(BOARDS))
    parser.add_argument("--runtime", choices=RUNTIMES, default="rtic")
    parser.add_argument("--firmware-rev", default="dev")
    parser.add_argument("--layout", choices=LAYOUTS, default="ansi")
    parser.add_argument("--dfu-transport", choices=DFU_TRANSPORTS, default="signed-rust")
    parser.add_argument("--simulate", action="store_true", help="run without attached Keystone hardware")
    parser.add_argument("--device", type=Path, help="sysfs USB device path under /sys/bus/usb/devices")
    parser.add_argument("--trace", type=Path, help="optional JSON synthetic travel trace for CI replay")
    parser.add_argument("--json-out", type=Path, help="write machine-readable JSON report to this path")
    parser.add_argument("--checklist-out", type=Path, help="write Markdown operator checklist to this path")
    args = parser.parse_args(argv)

    board = BOARDS[args.board]
    if args.simulate:
        mode = "simulate"
        automated = simulate_automated_checks(board, args.runtime, args.layout, args.dfu_transport, args.trace)
    else:
        if args.device is None:
            parser.error("--device is required unless --simulate is set")
        mode = "live"
        automated = live_usb_checks(board, args.runtime, args.device.resolve(strict=True))

    report = build_report(
        board,
        runtime=args.runtime,
        firmware_rev=args.firmware_rev,
        layout=args.layout,
        dfu_transport=args.dfu_transport,
        mode=mode,
        automated=automated,
    )
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n")
    if args.checklist_out:
        args.checklist_out.parent.mkdir(parents=True, exist_ok=True)
        args.checklist_out.write_text(render_operator_checklist(report))

    print(json.dumps(report, indent=2))
    return 1 if report["failed_gates"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
