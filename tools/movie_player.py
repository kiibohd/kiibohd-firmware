#!/usr/bin/env python3
"""Cross-platform HID-IO backlit & LCD movie player for Kiibohd keyboards.

Streams logical RGB, monochrome backlight, or monochrome LCD (with optional per-frame
RGB backlight) frames using the versioned HID-IO movie commands:
  - 0x0070 MovieCapabilities
  - 0x0071 MovieSession (Start / Stop / Heartbeat)
  - 0x0072 MovieChunk
  - 0x0073 MoviePresent

Supports:
  - Built-in deterministic scenes (`connection-check`, `comet`, `two-zone-pulse`)
  - JSON frame clips exported by `tools/rgb_movie_demos/preview.py --json`
  - Local video files decoded to RGB24 frames via `ffmpeg` (optional dependency)
  - Live HID-IO transport (`--hidraw /dev/hidrawN`) and headless `--simulate` transport
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import select
import shutil
import signal
import struct
import subprocess
import sys
import time
from typing import Callable, Iterable, List, Optional, Sequence, Tuple

MOVIE_PROTO_VERSION = 1
CMD_MOVIE_CAPS = 0x0070
CMD_MOVIE_SESSION = 0x0071
CMD_MOVIE_CHUNK = 0x0072
CMD_MOVIE_PRESENT = 0x0073

TOPOLOGY_RGB_MATRIX = 1
TOPOLOGY_ZONE_RGB = 2
TOPOLOGY_MONO_MATRIX = 3
TOPOLOGY_GLOBAL_DIMMING = 4
TOPOLOGY_MONO_LCD = 5

FMT_RGB8 = 1
FMT_MONO8 = 2
FMT_MONO_1BIT_PAGE = 5

BL_FMT_RGB8 = 1
BL_FMT_RGB16 = 2


@dataclass(frozen=True)
class DeviceMovieCaps:
    topology: int
    pixel_format: int
    pixel_count: int
    max_fps: int
    max_chunk_bytes: int
    backlight_color_bits: int = 0


def rgb_to_luma(r: int, g: int, b: int) -> int:
    return (r * 77 + g * 150 + b * 29) >> 8


def average_rgb(grid: Sequence[Tuple[int, int, int]]) -> Tuple[int, int, int]:
    if not grid:
        return (0, 0, 0)
    n = len(grid)
    return (
        sum(p[0] for p in grid) // n,
        sum(p[1] for p in grid) // n,
        sum(p[2] for p in grid) // n,
    )


def resample_grid_to_pixels(
    grid: Sequence[Tuple[int, int, int]],
    src_w: int,
    src_h: int,
    pixel_count: int,
    pixel_format: int,
) -> bytes:
    """Map a row-major `src_w x src_h` RGB frame onto `pixel_count` target device pixels."""
    if src_w <= 0 or src_h <= 0 or len(grid) < src_w * src_h:
        raise ValueError("invalid source frame geometry")
    out = bytearray()
    if pixel_count <= 0:
        return b""
    if pixel_format == FMT_MONO_1BIT_PAGE:
        # Pack into 4 horizontal ST7565R pages x (pixel_count // 4) columns using 2x2 Bayer dithering.
        bayer = ((64, 192), (160, 96))
        width = max(1, pixel_count // 4)
        for page in range(4):
            for x in range(width):
                sx = min(src_w - 1, (x * src_w) // width)
                col_byte = 0
                for bit in range(8):
                    y = page * 8 + bit
                    sy = min(src_h - 1, (y * src_h) // 32)
                    r, g, b = grid[sy * src_w + sx]
                    if rgb_to_luma(r, g, b) >= bayer[y & 1][x & 1]:
                        col_byte |= 1 << bit
                out.append(col_byte)
        return bytes(out[:pixel_count])
    # Approximate keyboard aspect ratio (~6 rows) for logical mapping when per-key coords aren't supplied
    dst_rows = 6 if pixel_count >= 48 else 1
    dst_cols = max(1, (pixel_count + dst_rows - 1) // dst_rows)
    for idx in range(pixel_count):
        dr = idx // dst_cols
        dc = idx % dst_cols
        sx = min(src_w - 1, (dc * src_w) // dst_cols)
        sy = min(src_h - 1, (dr * src_h) // dst_rows)
        r, g, b = grid[sy * src_w + sx]
        if pixel_format == FMT_MONO8:
            out.append(rgb_to_luma(r, g, b))
        else:
            out.extend((r & 0xFF, g & 0xFF, b & 0xFF))
    return bytes(out)


class MovieTransport:
    def transact(self, cmd_id: int, payload: bytes) -> bytes:
        raise NotImplementedError

    def close(self) -> None:
        pass


class HidrawTransport(MovieTransport):
    """Direct Linux hidraw 64-byte single-report HID-IO transport."""

    def __init__(self, path: str, timeout_s: float = 1.0):
        self.path = path
        self.timeout_s = timeout_s
        self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)

    def transact(self, cmd_id: int, payload: bytes) -> bytes:
        if len(payload) > 60:
            raise ValueError(f"HID-IO payload {len(payload)} exceeds 60-byte single-report limit")
        pkt = bytearray(65)
        pkt[0] = 0x00  # report ID 0
        pkt[1] = 0x00  # HID-IO Data packet
        pkt[2] = 2 + len(payload)
        pkt[3:5] = struct.pack("<H", cmd_id)
        pkt[5 : 5 + len(payload)] = payload
        os.write(self.fd, bytes(pkt))
        deadline = time.monotonic() + self.timeout_s
        while time.monotonic() < deadline:
            ready, _, _ = select.select([self.fd], [], [], 0.05)
            if ready:
                rep = os.read(self.fd, 64)
                rid = struct.unpack_from("<H", rep, 2)[0]
                if rid == cmd_id:
                    plen = max(0, rep[1] - 2)
                    return rep[4 : 4 + plen]
        raise TimeoutError(f"HID-IO timeout waiting for 0x{cmd_id:04x}")

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


class SimulatedMovieTransport(MovieTransport):
    """In-memory movie device matching `kiibohd_movie` compositors."""

    def __init__(
        self,
        topology: int = TOPOLOGY_RGB_MATRIX,
        pixel_format: int = FMT_RGB8,
        pixel_count: int = 115,
        max_fps: int = 60,
        max_chunk_bytes: int = 48,
        backlight_color_bits: int = 0,
    ):
        self.caps = DeviceMovieCaps(
            topology, pixel_format, pixel_count, max_fps, max_chunk_bytes, backlight_color_bits
        )
        self.active = False
        self.session_id = 0
        self.brightness_cap = 255
        self.staging_frame_id: Optional[int] = None
        self.staging: bytearray = bytearray()
        self.presented_frames: List[Tuple[int, bytes]] = []
        self.presented_backlights: List[Optional[Tuple[int, int, int]]] = []
        self.stop_count = 0
        self.chunk_count = 0

    def transact(self, cmd_id: int, payload: bytes) -> bytes:
        if cmd_id == CMD_MOVIE_CAPS:
            if not payload or payload[0] != MOVIE_PROTO_VERSION:
                return bytes([1, MOVIE_PROTO_VERSION])
            return struct.pack(
                "<BBBBHBBB",
                0,
                MOVIE_PROTO_VERSION,
                self.caps.topology,
                self.caps.pixel_format,
                self.caps.pixel_count,
                self.caps.max_fps,
                self.caps.max_chunk_bytes,
                self.caps.backlight_color_bits,
            )
        if cmd_id == CMD_MOVIE_SESSION:
            op = payload[1]
            if op == 0x01:
                self.session_id += 1
                self.active = True
                self.brightness_cap = payload[4] if len(payload) > 4 else 255
                bpp = 1 if self.caps.pixel_format in (FMT_MONO8, FMT_MONO_1BIT_PAGE) else 3
                self.staging = bytearray(self.caps.pixel_count * bpp)
                self.staging_frame_id = None
                return struct.pack("<BH", 0, self.session_id)
            if op == 0x02:
                sid = struct.unpack_from("<H", payload, 2)[0]
                if not self.active or sid != self.session_id:
                    return bytes([2])
                self.active = False
                self.stop_count += 1
                return bytes([0])
            if op == 0x03:
                return bytes([0])
            return bytes([2])
        if cmd_id == CMD_MOVIE_CHUNK:
            sid, fid, start, count, fmt = struct.unpack_from("<HHHBB", payload, 1)
            if not self.active or sid != self.session_id:
                return bytes([2])
            bpp = 1 if fmt in (FMT_MONO8, FMT_MONO_1BIT_PAGE) else 3
            data = payload[9 : 9 + count * bpp]
            if start + count > self.caps.pixel_count or len(data) != count * bpp:
                return bytes([3])
            self.staging_frame_id = fid
            self.staging[start * bpp : (start + count) * bpp] = data
            self.chunk_count += 1
            return bytes([0])
        if cmd_id == CMD_MOVIE_PRESENT:
            sid, fid = struct.unpack_from("<HH", payload, 1)
            if not self.active or sid != self.session_id or self.staging_frame_id != fid:
                return bytes([2])
            bl_color: Optional[Tuple[int, int, int]] = None
            if len(payload) > 5:
                bl_fmt = payload[5]
                if bl_fmt == BL_FMT_RGB8 and len(payload) >= 9:
                    bl_color = (payload[6] * 257, payload[7] * 257, payload[8] * 257)
                elif bl_fmt == BL_FMT_RGB16 and len(payload) >= 12:
                    bl_color = struct.unpack_from("<HHH", payload, 6)
                else:
                    return bytes([2])
            self.presented_frames.append((fid, bytes(self.staging)))
            self.presented_backlights.append(bl_color)
            return bytes([0])
        return bytes([5])


def query_capabilities(transport: MovieTransport) -> DeviceMovieCaps:
    rep = transport.transact(CMD_MOVIE_CAPS, bytes([MOVIE_PROTO_VERSION]))
    if len(rep) < 8 or rep[0] != 0:
        raise RuntimeError(f"0x0070 MovieCapabilities failed: {rep.hex()}")
    _, _, topo, fmt, px_count, max_fps, max_chunk = struct.unpack_from("<BBBBHBB", rep, 0)
    bl_bits = rep[8] if len(rep) >= 9 else 0
    return DeviceMovieCaps(topo, fmt, px_count, max_fps, max_chunk, bl_bits)


def stream_movie(
    transport: MovieTransport,
    frames: Iterable[Sequence[Tuple[int, int, int]]],
    src_w: int,
    src_h: int,
    fps: float,
    *,
    brightness_cap: int = 255,
    timeout_ms: int = 2000,
    pace: bool = True,
    clock: Callable[[], float] = time.monotonic,
    sleeper: Callable[[float], None] = time.sleep,
) -> dict:
    """Stream logical RGB frames to a HID-IO device with guaranteed Stop cleanup."""
    caps = query_capabilities(transport)
    eff_fps = max(1.0, min(float(fps), float(caps.max_fps)))
    bpp = 1 if caps.pixel_format in (FMT_MONO8, FMT_MONO_1BIT_PAGE) else 3
    # Fit 9-byte chunk header + pixel payload inside 60-byte single-report HID-IO limit
    max_data = min(caps.max_chunk_bytes, 60 - 9)
    px_per_chunk = max(1, max_data // bpp)

    start_rep = transport.transact(
        CMD_MOVIE_SESSION,
        struct.pack("<BBHB", MOVIE_PROTO_VERSION, 0x01, timeout_ms, brightness_cap & 0xFF),
    )
    if len(start_rep) < 3 or start_rep[0] != 0:
        raise RuntimeError(f"0x0071 Start failed: {start_rep.hex()}")
    sid = struct.unpack_from("<H", start_rep, 1)[0]

    sent_frames = 0
    sent_chunks = 0
    t0 = clock()
    try:
        for frame_idx, grid in enumerate(frames, start=1):
            if pace:
                due = t0 + (frame_idx - 1) / eff_fps
                rem = due - clock()
                if rem > 0:
                    sleeper(rem)
            encoded = resample_grid_to_pixels(grid, src_w, src_h, caps.pixel_count, caps.pixel_format)
            fid = frame_idx & 0xFFFF
            for px_start in range(0, caps.pixel_count, px_per_chunk):
                count = min(px_per_chunk, caps.pixel_count - px_start)
                chunk_bytes = encoded[px_start * bpp : (px_start + count) * bpp]
                payload = (
                    struct.pack(
                        "<BHHHBB",
                        MOVIE_PROTO_VERSION,
                        sid,
                        fid,
                        px_start,
                        count,
                        caps.pixel_format,
                    )
                    + chunk_bytes
                )
                rep = transport.transact(CMD_MOVIE_CHUNK, payload)
                if not rep or rep[0] != 0:
                    raise RuntimeError(f"0x0072 Chunk failed at frame {fid} start {px_start}: {rep.hex()}")
                sent_chunks += 1
            pres_payload = struct.pack("<BHH", MOVIE_PROTO_VERSION, sid, fid)
            if caps.backlight_color_bits == 48:
                ar, ag, ab = average_rgb(grid)
                pres_payload += struct.pack("<BHHH", BL_FMT_RGB16, ar * 257, ag * 257, ab * 257)
            elif caps.backlight_color_bits == 24:
                ar, ag, ab = average_rgb(grid)
                pres_payload += struct.pack("<BBBB", BL_FMT_RGB8, ar, ag, ab)
            pres = transport.transact(CMD_MOVIE_PRESENT, pres_payload)
            if not pres or pres[0] != 0:
                raise RuntimeError(f"0x0073 Present failed at frame {fid}: {pres.hex()}")
            sent_frames += 1
    finally:
        # Always attempt clean session Stop so firmware restores normal lighting immediately.
        try:
            transport.transact(
                CMD_MOVIE_SESSION, struct.pack("<BBH", MOVIE_PROTO_VERSION, 0x02, sid)
            )
        except Exception:
            pass

    return {
        "session_id": sid,
        "frames_sent": sent_frames,
        "chunks_sent": sent_chunks,
        "fps": eff_fps,
        "topology": caps.topology,
        "pixel_format": caps.pixel_format,
        "pixel_count": caps.pixel_count,
    }


def load_demo_scene(name: str) -> dict:
    demos_dir = Path(__file__).resolve().parent / "rgb_movie_demos"
    preview_py = demos_dir / "preview.py"
    if preview_py.is_file():
        out = subprocess.check_output([sys.executable, str(preview_py), name, "--json"], text=True)
        return json.loads(out)
    # Fallback minimal deterministic clip if rgb_movie_demos/preview.py is absent
    return {
        "name": name,
        "width": 12,
        "height": 4,
        "fps": 20,
        "frames": [[(128, 0, 0)] * 48, [(0, 128, 0)] * 48, [(0, 0, 128)] * 48, [(0, 0, 0)] * 48],
    }


def iter_video_frames(video_path: Path, width: int, height: int, fps: float) -> Iterable[List[Tuple[int, int, int]]]:
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("ffmpeg is required to decode local video files (install ffmpeg or use --scene/--json)")
    cmd = [
        ffmpeg,
        "-v",
        "error",
        "-i",
        str(video_path),
        "-vf",
        f"fps={fps},scale={width}:{height}:flags=area",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-",
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    frame_bytes = width * height * 3
    try:
        assert proc.stdout is not None
        while True:
            raw = proc.stdout.read(frame_bytes)
            if len(raw) < frame_bytes:
                break
            yield [(raw[i], raw[i + 1], raw[i + 2]) for i in range(0, frame_bytes, 3)]
    finally:
        proc.terminate()
        proc.wait()


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument("--scene", choices=("connection-check", "comet", "two-zone-pulse"))
    src.add_argument("--json", type=Path, help="JSON clip exported by preview.py --json")
    src.add_argument("--video", type=Path, help="Local video file (decoded via ffmpeg)")
    dst = parser.add_mutually_exclusive_group(required=True)
    dst.add_argument("--hidraw", help="Live Linux hidraw device path (e.g. /dev/hidraw12)")
    dst.add_argument("--simulate", action="store_true", help="Run against in-memory simulated device")
    parser.add_argument("--topology", choices=("rgb", "mono", "zone", "global", "lcd"), default="rgb")
    parser.add_argument("--pixels", type=int, default=115)
    parser.add_argument("--brightness", type=int, default=200)
    parser.add_argument("--fps", type=float, default=None)
    parser.add_argument("--no-pace", action="store_true", help="Send frames without real-time sleep")
    args = parser.parse_args(argv)

    if args.simulate:
        topo_map = {
            "rgb": (TOPOLOGY_RGB_MATRIX, FMT_RGB8, args.pixels, 0),
            "mono": (TOPOLOGY_MONO_MATRIX, FMT_MONO8, args.pixels, 0),
            "zone": (TOPOLOGY_ZONE_RGB, FMT_RGB8, args.pixels, 0),
            "global": (TOPOLOGY_GLOBAL_DIMMING, FMT_MONO8, args.pixels, 0),
            "lcd": (TOPOLOGY_MONO_LCD, FMT_MONO_1BIT_PAGE, 512, 48),
        }
        topo, fmt, px_count, bl_bits = topo_map[args.topology]
        transport: MovieTransport = SimulatedMovieTransport(
            topology=topo,
            pixel_format=fmt,
            pixel_count=px_count,
            backlight_color_bits=bl_bits,
        )
    else:
        transport = HidrawTransport(args.hidraw)

    signal.signal(signal.SIGINT, signal.default_int_handler)
    try:
        if args.scene:
            clip = load_demo_scene(args.scene)
            frames: Iterable[Sequence[Tuple[int, int, int]]] = clip["frames"]
            w, h, fps = clip["width"], clip["height"], args.fps or clip["fps"]
        elif args.json:
            clip = json.loads(args.json.read_text())
            frames = clip["frames"]
            w, h, fps = clip["width"], clip["height"], args.fps or clip["fps"]
        else:
            w, h, fps = 12, 4, args.fps or 20.0
            frames = iter_video_frames(args.video, w, h, fps)

        summary = stream_movie(
            transport,
            frames,
            w,
            h,
            fps,
            brightness_cap=args.brightness,
            pace=not args.no_pace and not args.simulate,
        )
        print(json.dumps(summary))
        return 0
    finally:
        transport.close()


if __name__ == "__main__":
    raise SystemExit(main())
