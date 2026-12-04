"""Unit tests for tools/compare_shots.py.

The tests write tiny PNG files with the standard library, so they need no
game build and no image library.
"""

from __future__ import annotations

import struct
import sys
import zlib
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import compare_shots  # noqa: E402

Pixels = list[list[tuple[int, ...]]]  # rows of (r, g, b) or (r, g, b, a)


def _chunk(kind: bytes, body: bytes) -> bytes:
    crc = zlib.crc32(kind + body)
    return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", crc)


def _filter_row(kind: int, row: bytes, prior: bytes, step: int) -> bytes:
    """Applies one PNG row filter, the opposite of what the reader undoes."""
    out = bytearray()
    for i, value in enumerate(row):
        left = row[i - step] if i >= step else 0
        up = prior[i]
        up_left = prior[i - step] if i >= step else 0
        predictor = {
            0: 0,
            1: left,
            2: up,
            3: (left + up) >> 1,
            4: compare_shots._paeth(left, up, up_left),
        }[kind]
        out.append((value - predictor) & 0xFF)
    return bytes(out)


def write_png(path: Path, pixels: Pixels, filters: list[int] | None = None) -> Path:
    """Writes an 8-bit RGB or RGBA PNG. Row y uses filter filters[y % len]."""
    height = len(pixels)
    width = len(pixels[0])
    channels = len(pixels[0][0])
    color_type = {3: 2, 4: 6}[channels]
    filters = filters or [0]
    raw = bytearray()
    prior = bytes(width * channels)
    for y, row_pixels in enumerate(pixels):
        row = bytes(v for pixel in row_pixels for v in pixel)
        kind = filters[y % len(filters)]
        raw.append(kind)
        raw += _filter_row(kind, row, prior, channels)
        prior = row
    header = struct.pack(">IIBBBBB", width, height, 8, color_type, 0, 0, 0)
    data = (
        compare_shots.PNG_SIGNATURE
        + _chunk(b"IHDR", header)
        + _chunk(b"IDAT", zlib.compress(bytes(raw)))
        + _chunk(b"IEND", b"")
    )
    path.write_bytes(data)
    return path


def gradient(width: int, height: int, channels: int = 4) -> Pixels:
    """A test pattern where neighbors differ, so every filter has work to do."""
    pixels: Pixels = []
    for y in range(height):
        row = []
        for x in range(width):
            color = ((x * 37) % 256, (y * 53) % 256, (x * y * 11) % 256)
            row.append(color + (255,) if channels == 4 else color)
        pixels.append(row)
    return pixels


@pytest.mark.parametrize("channels", [3, 4])
def test_reader_undoes_every_filter(tmp_path: Path, channels: int) -> None:
    pixels = gradient(7, 10, channels)
    path = write_png(tmp_path / "a.png", pixels, filters=[0, 1, 2, 3, 4])
    image = compare_shots.read_png(path)
    assert (image.width, image.height, image.channels) == (7, 10, channels)
    for y in range(10):
        for x in range(7):
            assert tuple(image.pixel(x, y)) == pixels[y][x]


def test_identical_images_pass(tmp_path: Path) -> None:
    a = write_png(tmp_path / "a.png", gradient(8, 6), filters=[1])
    b = write_png(tmp_path / "b.png", gradient(8, 6), filters=[4])  # same pixels, other filter
    assert compare_shots.main([str(a), str(b), "--compare-live-text"]) == 0


def test_tolerance_is_inclusive(tmp_path: Path) -> None:
    pixels = gradient(8, 6)
    a = write_png(tmp_path / "a.png", pixels)
    r, g, b, alpha = pixels[2][3]
    near = [row[:] for row in pixels]
    near[2][3] = ((r + 8) % 256 if r < 248 else r - 8, g, b, alpha)
    far = [row[:] for row in pixels]
    far[2][3] = ((r + 9) % 256 if r < 247 else r - 9, g, b, alpha)
    image_a = compare_shots.read_png(a)
    image_near = compare_shots.read_png(write_png(tmp_path / "near.png", near))
    image_far = compare_shots.read_png(write_png(tmp_path / "far.png", far))

    same = compare_shots.compare(image_a, image_near, 8, [])
    assert same["differing"] == 0
    assert same["max_diff"] == 8
    assert same["ok"] is True

    different = compare_shots.compare(image_a, image_far, 8, [])
    assert different["differing"] == 1
    assert different["max_diff"] == 9
    assert different["ok"] is False


def test_ignored_areas_are_skipped(tmp_path: Path) -> None:
    pixels = gradient(8, 6)
    changed = [row[:] for row in pixels]
    changed[1][6] = (0, 0, 0, 255) if pixels[1][6][0] > 100 else (255, 255, 255, 255)
    a = compare_shots.read_png(write_png(tmp_path / "a.png", pixels))
    b = compare_shots.read_png(write_png(tmp_path / "b.png", changed))
    assert compare_shots.compare(a, b, 8, [])["differing"] == 1
    skipped = compare_shots.compare(a, b, 8, [(5, 0, 3, 2)])
    assert skipped["differing"] == 0
    assert skipped["compared"] == 8 * 6 - 3 * 2


HUD_TEXT = (240, 232, 214, 255)  # kHudText in src/game/window_app.cpp


def draw_text(pixels: Pixels, left: int, top: int, color: tuple[int, ...]) -> Pixels:
    """Copies `pixels` and draws a 2 x 3 "digit" at (left, top) in `color`."""
    out = [row[:] for row in pixels]
    for y in range(top, top + 3):
        for x in range(left, left + 2):
            out[y][x] = color
    return out


@pytest.mark.parametrize("left, top", [(0, 0), (9, 4), (4, 8)])
def test_moved_live_text_is_skipped_anywhere(tmp_path: Path, left: int, top: int) -> None:
    # The tick count grew by a digit, so the text moved one place to the right.
    # The tool must skip it wherever the HUD draws it, not only at the top right.
    world = gradient(12, 11)
    a = compare_shots.read_png(write_png(tmp_path / "a.png", draw_text(world, left, top, HUD_TEXT)))
    b = compare_shots.read_png(write_png(tmp_path / "b.png", draw_text(world, left + 1, top, HUD_TEXT)))
    skip = compare_shots.LIVE_TEXT_COLORS

    strict = compare_shots.compare(a, b, 8, [])
    assert strict["differing"] == 6  # a column of 3 on each side of the text
    assert strict["live_text"] == 0

    result = compare_shots.compare(a, b, 8, [], skip)
    assert result["differing"] == 0
    assert result["live_text"] == 6
    assert result["compared"] == 12 * 11 - 6
    assert result["ok"] is True


@pytest.mark.parametrize("color", sorted(compare_shots.LIVE_TEXT_COLORS))
def test_every_live_text_color_is_skipped(tmp_path: Path, color: bytes) -> None:
    # The FPS counter changes color with the frame rate, so a debug build may
    # draw it in another color than a release build.
    world = gradient(6, 5)
    a = compare_shots.read_png(write_png(tmp_path / "a.png", world))
    b = compare_shots.read_png(write_png(tmp_path / "b.png", draw_text(world, 2, 1, (*color, 255))))
    result = compare_shots.compare(a, b, 8, [], compare_shots.LIVE_TEXT_COLORS)
    assert (result["differing"], result["live_text"]) == (0, 6)


def test_world_changes_beside_live_text_still_count(tmp_path: Path) -> None:
    world = gradient(10, 8)
    text = draw_text(world, 3, 2, HUD_TEXT)
    broken = [row[:] for row in text]
    broken[2][5] = (0, 0, 0, 255)  # just right of the text: a world pixel
    broken[6][1] = (241, 232, 214, 255)  # one level off the text color is not text
    a = compare_shots.read_png(write_png(tmp_path / "a.png", text))
    b = compare_shots.read_png(write_png(tmp_path / "b.png", broken))
    result = compare_shots.compare(a, b, 0, [], compare_shots.LIVE_TEXT_COLORS)
    assert result["differing"] == 2
    assert result["live_text"] == 0
    assert result["ok"] is False


def test_main_skips_live_text_unless_asked(tmp_path: Path, capsys) -> None:
    world = gradient(8, 6)
    a = write_png(tmp_path / "a.png", draw_text(world, 1, 1, HUD_TEXT))
    b = write_png(tmp_path / "b.png", draw_text(world, 5, 2, HUD_TEXT))
    assert compare_shots.main([str(a), str(b)]) == 0
    assert '"live_text": 12' in capsys.readouterr().out
    assert compare_shots.main([str(a), str(b), "--compare-live-text"]) == 1
    assert '"differing": 12' in capsys.readouterr().out


def test_main_reports_differences_and_errors(tmp_path: Path, capsys) -> None:
    a = write_png(tmp_path / "a.png", gradient(8, 6))
    b = write_png(tmp_path / "b.png", [[(0, 0, 0, 255)] * 8 for _ in range(6)])
    assert compare_shots.main([str(a), str(b), "--compare-live-text"]) == 1
    assert '"ok": false' in capsys.readouterr().out

    small = write_png(tmp_path / "small.png", gradient(4, 4))
    assert compare_shots.main([str(a), str(small)]) == 2  # sizes differ

    not_png = tmp_path / "x.png"
    not_png.write_bytes(b"hello")
    assert compare_shots.main([str(a), str(not_png)]) == 2
    assert compare_shots.main([str(a), str(tmp_path / "missing.png")]) == 2


def test_parse_rect_rejects_bad_text() -> None:
    assert compare_shots.parse_rect("1,2,3,4") == (1, 2, 3, 4)
    for bad in ["1,2,3", "a,b,c,d", "0,0,0,5", "0,0,5,-1"]:
        with pytest.raises(compare_shots.argparse.ArgumentTypeError):
            compare_shots.parse_rect(bad)


def test_short_header_chunk_cannot_be_compared(tmp_path: Path) -> None:
    a = write_png(tmp_path / "a.png", gradient(8, 6))
    short = tmp_path / "short.png"
    short.write_bytes(compare_shots.PNG_SIGNATURE + _chunk(b"IHDR", bytes(12)))
    with pytest.raises(compare_shots.PngError):
        compare_shots.read_png(short)
    assert compare_shots.main([str(a), str(short)]) == 2  # not 1, "images differ"


def test_negative_tolerance_is_rejected(tmp_path: Path) -> None:
    a = write_png(tmp_path / "a.png", gradient(8, 6))
    assert compare_shots.parse_tolerance("0") == 0
    for bad in ["-1", "x"]:
        with pytest.raises(compare_shots.argparse.ArgumentTypeError):
            compare_shots.parse_tolerance(bad)
    # argparse exits with code 2 for a bad option, the same "cannot compare" code.
    with pytest.raises(SystemExit) as stopped:
        compare_shots.main([str(a), str(a), "--tolerance", "-1"])
    assert stopped.value.code == 2
