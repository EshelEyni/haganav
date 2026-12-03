"""Small 2D geometry helpers for map data. Points are (x, y) tuples in meters."""

from __future__ import annotations

Point = tuple[float, float]

PRECISION = 1  # decimals: 0.1 m, as the map format says


def round_point(p: Point) -> list[float]:
    return [round(p[0], PRECISION), round(p[1], PRECISION)]


def signed_area(ring: list[Point]) -> float:
    """Shoelace formula. Positive for counter-clockwise rings (y north)."""
    total = 0.0
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        total += x1 * y2 - x2 * y1
    return total / 2.0


def clean_ring(points: list[Point]) -> list[list[float]] | None:
    """Make a map-format polygon: rounded, no repeated or closing points, CCW.

    Returns None if fewer than 3 distinct points remain or the area is tiny.
    """
    rounded: list[list[float]] = []
    for p in points:
        rp = round_point(p)
        if not rounded or rp != rounded[-1]:
            rounded.append(rp)
    while len(rounded) > 1 and rounded[0] == rounded[-1]:
        rounded.pop()
    if len(rounded) < 3:
        return None
    area = signed_area([(p[0], p[1]) for p in rounded])
    if abs(area) < 1.0:  # under 1 m²: noise, not a real shape
        return None
    if area < 0:
        rounded.reverse()
    return rounded


def polyline_length(points: list[Point]) -> float:
    return sum(
        ((points[i + 1][0] - points[i][0]) ** 2 + (points[i + 1][1] - points[i][1]) ** 2) ** 0.5
        for i in range(len(points) - 1)
    )
