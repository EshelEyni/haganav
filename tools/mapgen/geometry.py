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


Box = tuple[float, float, float, float]  # min_x, min_y, max_x, max_y


def clip_ring_to_box(ring: list[Point], box: Box) -> list[list[Point]]:
    """Cut a counter-clockwise ring to the parts that lie inside the box.

    The result is a list of rings, also counter-clockwise. A ring that is
    fully inside comes back unchanged. A ring that is fully outside gives
    an empty list. An upside-down U whose bar lies outside splits in two.
    """
    min_x, min_y, max_x, max_y = box
    # One straight cut per box side: (axis, limit, keep the greater side?).
    cuts = ((0, min_x, True), (0, max_x, False), (1, min_y, True), (1, max_y, False))
    rings = [ring]
    for axis, limit, keep_greater in cuts:
        rings = [part for r in rings for part in _clip_half_plane(r, axis, limit, keep_greater)]
    return rings


def _clip_half_plane(
    ring: list[Point], axis: int, limit: float, keep_greater: bool
) -> list[list[Point]]:
    """Keep the part of a CCW ring on one side of the line p[axis] == limit.

    We walk the ring and collect each run of kept points as a chain. A chain
    starts where the ring enters the kept side and ends where it leaves.
    Then we join the chains along the cut line. One ring may give several
    separate pieces, so this returns a list.
    """
    sign = 1.0 if keep_greater else -1.0

    def depth(p: Point) -> float:  # > 0 on the kept side
        return sign * (p[axis] - limit)

    depths = [depth(p) for p in ring]
    if all(d > 0 for d in depths):
        return [list(ring)]
    if all(d <= 0 for d in depths):
        return []

    def cross_point(a: Point, b: Point, da: float, db: float) -> Point:
        t = da / (da - db)
        p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
        p[axis] = limit  # exactly on the line, despite float rounding
        return (p[0], p[1])

    # Start the walk at a dropped point, so no chain wraps around the start.
    n = len(ring)
    start = next(i for i, d in enumerate(depths) if d <= 0)
    chains: list[list[Point]] = []
    chain: list[Point] = []
    for k in range(n):
        i = (start + k) % n
        j = (i + 1) % n
        a, b, da, db = ring[i], ring[j], depths[i], depths[j]
        if da <= 0 < db:  # entering the kept side
            chain = [cross_point(a, b, da, db), b]
        elif da > 0 >= db:  # leaving it
            chain.append(cross_point(a, b, da, db))
            chains.append(chain)
            chain = []
        elif da > 0:  # staying on the kept side
            chain.append(b)

    # A CCW ring keeps its area on the left. So along the cut line, the new
    # edges run in one fixed direction. `along` grows in that direction.
    other = 1 - axis
    step = -sign if axis == 0 else sign

    def along(p: Point) -> float:
        return step * p[other]

    pieces: list[list[Point]] = []
    used = [False] * len(chains)
    for first in range(len(chains)):
        if used[first]:
            continue
        piece: list[Point] = []
        current = first
        while not used[current]:
            used[current] = True
            piece.extend(chains[current])
            # From where this chain leaves, follow the line to the nearest
            # place where a chain enters. That chain comes next.
            exit_at = along(chains[current][-1])
            ahead = [c for c in range(len(chains)) if along(chains[c][0]) >= exit_at]
            if not ahead:
                break  # only bad (self-crossing) input gets here
            current = min(ahead, key=lambda c: along(chains[c][0]))
        pieces.append(piece)
    return pieces


def polyline_length(points: list[Point]) -> float:
    return sum(
        ((points[i + 1][0] - points[i][0]) ** 2 + (points[i + 1][1] - points[i][1]) ** 2) ** 0.5
        for i in range(len(points) - 1)
    )
