"""Compare two game screenshots pixel by pixel.

The playtester uses it to compare a release-build screenshot with a
debug-build screenshot of the same place. CI has no GPU, so a bug that only
breaks drawing in one build (such as white textures) shows up only here.

Usage:
    python tools/compare_shots.py release.png debug.png [--tolerance 8]
        [--ignore X,Y,W,H ...] [--no-default-ignore]

A pixel differs when one of its color channels differs by more than the
tolerance. By default the top-right HUD block is ignored: the FPS counter
and the tick count change from run to run.

It prints one JSON line and exits 0 when no pixel differs, 1 when some do,
and 2 when it cannot compare the files. It needs only the standard library.
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
import zlib
from dataclasses import dataclass
from pathlib import Path

PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"

# Width and height of the top-right block that holds the FPS counter and the
# tick line (see src/game/window_app.cpp). Both text lines end near the right
# edge, and the tick line is at most about 600 px wide.
HUD_BLOCK_WIDTH = 640
HUD_BLOCK_HEIGHT = 64


class PngError(Exception):
    """The file is not a PNG this tool can read."""


@dataclass(frozen=True)
class Image:
    width: int
    height: int
    channels: int  # 3 for RGB, 4 for RGBA
    rows: list[bytes]  # one bytes object per row, top to bottom

    def pixel(self, x: int, y: int) -> bytes:
        start = x * self.channels
        return self.rows[y][start : start + self.channels]


def _paeth(left: int, up: int, up_left: int) -> int:
    estimate = left + up - up_left
    to_left = abs(estimate - left)
    to_up = abs(estimate - up)
    to_up_left = abs(estimate - up_left)
    if to_left <= to_up and to_left <= to_up_left:
        return left
    if to_up <= to_up_left:
        return up
    return up_left


def _unfilter(kind: int, row: bytearray, prior: bytes, step: int) -> None:
    """Undoes one row's PNG filter in place. `step` is the bytes per pixel."""
    if kind == 0:  # None
        return
    if kind == 2:  # Up
        for i in range(len(row)):
            row[i] = (row[i] + prior[i]) & 0xFF
        return
    for i in range(len(row)):
        left = row[i - step] if i >= step else 0
        if kind == 1:  # Sub
            row[i] = (row[i] + left) & 0xFF
        elif kind == 3:  # Average
            row[i] = (row[i] + ((left + prior[i]) >> 1)) & 0xFF
        elif kind == 4:  # Paeth
            up_left = prior[i - step] if i >= step else 0
            row[i] = (row[i] + _paeth(left, prior[i], up_left)) & 0xFF
        else:
            raise PngError(f"unknown row filter {kind}")


def read_png(path: Path) -> Image:
    """Reads an 8-bit RGB or RGBA PNG without interlacing, as raylib writes."""
    data = path.read_bytes()
    if not data.startswith(PNG_SIGNATURE):
        raise PngError(f"{path} is not a PNG file")
    pos = len(PNG_SIGNATURE)
    header = None
    compressed = bytearray()
    while pos + 8 <= len(data):
        length, kind = struct.unpack(">I4s", data[pos : pos + 8])
        body = data[pos + 8 : pos + 8 + length]
        pos += 12 + length  # length, type, body, CRC
        if kind == b"IHDR":
            # A real IHDR body is exactly 13 bytes. Check first: struct.unpack
            # raises struct.error on any other size, and main() would then
            # exit 1 ("images differ") instead of 2 ("cannot compare").
            if len(body) != 13:
                raise PngError(f"{path}: IHDR chunk has {len(body)} bytes, not 13")
            header = struct.unpack(">IIBBBBB", body)
        elif kind == b"IDAT":
            compressed += body
        elif kind == b"IEND":
            break
    if header is None:
        raise PngError(f"{path} has no IHDR chunk")
    width, height, depth, color_type, _, _, interlace = header
    channels = {2: 3, 6: 4}.get(color_type)
    if depth != 8 or channels is None or interlace != 0:
        raise PngError(f"{path}: only 8-bit RGB or RGBA PNGs without interlacing are supported")

    raw = zlib.decompress(bytes(compressed))
    stride = width * channels
    if len(raw) != height * (stride + 1):
        raise PngError(f"{path}: pixel data has the wrong size")
    rows: list[bytes] = []
    prior = bytes(stride)
    for y in range(height):
        start = y * (stride + 1)
        row = bytearray(raw[start + 1 : start + 1 + stride])
        _unfilter(raw[start], row, prior, channels)
        prior = bytes(row)
        rows.append(prior)
    return Image(width, height, channels, rows)


def parse_rect(text: str) -> tuple[int, int, int, int]:
    """Reads "X,Y,W,H" in pixels, with (0, 0) at the top left."""
    parts = text.split(",")
    if len(parts) != 4:
        raise argparse.ArgumentTypeError(f"expected X,Y,W,H, got '{text}'")
    try:
        x, y, w, h = (int(p) for p in parts)
    except ValueError as error:
        raise argparse.ArgumentTypeError(f"expected whole numbers, got '{text}'") from error
    if w <= 0 or h <= 0:
        raise argparse.ArgumentTypeError(f"width and height must be positive, got '{text}'")
    return x, y, w, h


def parse_tolerance(text: str) -> int:
    """Reads the tolerance: a whole number of levels, 0 or more."""
    try:
        value = int(text)
    except ValueError as error:
        raise argparse.ArgumentTypeError(f"expected a whole number, got '{text}'") from error
    if value < 0:
        # A negative tolerance would count even identical pixels as different.
        raise argparse.ArgumentTypeError(f"tolerance must be 0 or more, got '{text}'")
    return value


def hud_block(width: int) -> tuple[int, int, int, int]:
    """The default ignored area: the FPS and tick text at the top right."""
    return max(0, width - HUD_BLOCK_WIDTH), 0, HUD_BLOCK_WIDTH, HUD_BLOCK_HEIGHT


def compare(
    a: Image, b: Image, tolerance: int, ignore: list[tuple[int, int, int, int]]
) -> dict[str, object]:
    """Counts the pixels whose color differs by more than `tolerance`."""
    if (a.width, a.height) != (b.width, b.height):
        raise PngError(f"sizes differ: {a.width}x{a.height} and {b.width}x{b.height}")

    def ignored(x: int, y: int) -> bool:
        return any(rx <= x < rx + rw and ry <= y < ry + rh for rx, ry, rw, rh in ignore)

    compared = 0
    differing = 0
    max_diff = 0
    for y in range(a.height):
        row_a = a.rows[y]
        row_b = b.rows[y]
        if row_a == row_b and not any(ry <= y < ry + rh for _, ry, _, rh in ignore):
            compared += a.width  # a fast path: identical rows need no pixel loop
            continue
        for x in range(a.width):
            if ignored(x, y):
                continue
            compared += 1
            # Compare color only. Alpha is always 255 in a screenshot.
            pa = a.pixel(x, y)
            pb = b.pixel(x, y)
            diff = max(abs(pa[c] - pb[c]) for c in range(3))
            max_diff = max(max_diff, diff)
            if diff > tolerance:
                differing += 1
    return {
        "width": a.width,
        "height": a.height,
        "compared": compared,
        "differing": differing,
        "max_diff": max_diff,
        "tolerance": tolerance,
        "ok": differing == 0,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("first", type=Path)
    parser.add_argument("second", type=Path)
    parser.add_argument("--tolerance", type=parse_tolerance, default=8, help="levels per channel (default 8)")
    parser.add_argument(
        "--ignore", type=parse_rect, action="append", default=[], help="X,Y,W,H to skip"
    )
    parser.add_argument(
        "--no-default-ignore", action="store_true", help="also compare the FPS and tick text"
    )
    args = parser.parse_args(argv)

    try:
        first = read_png(args.first)
        second = read_png(args.second)
        ignore = list(args.ignore)
        if not args.no_default_ignore:
            ignore.append(hud_block(first.width))
        result = compare(first, second, args.tolerance, ignore)
    except (OSError, PngError, zlib.error) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    print("COMPARE_RESULT " + json.dumps(result))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
