"""Extract roads from OSM ways tagged highway=*."""

from __future__ import annotations

import re

from .geometry import round_point
from .osm import OsmData
from .projection import LocalProjection

# Full road width in meters by OSM highway type. Used when the way has no
# usable width or lanes tag.
WIDTH_BY_KIND: dict[str, float] = {
    "motorway": 14.0,
    "trunk": 12.0,
    "primary": 11.0,
    "secondary": 9.0,
    "tertiary": 8.0,
    "motorway_link": 6.0,
    "trunk_link": 6.0,
    "primary_link": 6.0,
    "secondary_link": 6.0,
    "tertiary_link": 6.0,
    "unclassified": 6.0,
    "residential": 6.5,
    "living_street": 5.0,
    "service": 4.0,
    "road": 6.0,
    "track": 3.0,
    "pedestrian": 5.0,
    "footway": 2.0,
    "path": 1.5,
    "cycleway": 2.0,
    "steps": 2.0,
    "bridleway": 2.0,
}

DRIVABLE_KINDS = {
    "motorway", "trunk", "primary", "secondary", "tertiary",
    "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link",
    "unclassified", "residential", "living_street", "service", "road",
}

LANE_WIDTH = 3.3  # meters per lane
MIN_WIDTH = 0.5  # meters; thinner tags are treated as mistakes
MAX_WIDTH = 40.0

_NUMBER = re.compile(r"^\s*(\d+(?:\.\d+)?)\s*(m|meters?)?\s*$")


def parse_meters(value: str | None) -> float | None:
    """Parse '7', '7.5', or '7 m'. Anything else (feet, ranges) gives None."""
    if not value:
        return None
    match = _NUMBER.match(value.replace(",", "."))
    if not match:
        return None
    number = float(match.group(1))
    return number if number > 0 else None


def road_width(tags: dict) -> float:
    """Full width in meters, rounded to 0.1 m. Always at least MIN_WIDTH, so
    the game's loader (which rejects width <= 0) never sees a zero."""
    kind = tags.get("highway", "")
    width = parse_meters(tags.get("width"))
    if width is None and kind in DRIVABLE_KINDS:
        lanes = parse_meters(tags.get("lanes"))
        if lanes is not None:
            width = max(1, round(lanes)) * LANE_WIDTH
    if width is None or width < MIN_WIDTH:
        # A missing or implausibly thin value: use the table for this kind.
        width = WIDTH_BY_KIND.get(kind, 4.0)
    return round(min(width, MAX_WIDTH), 1)


def oneway_direction(tags: dict) -> int:
    """0 two-way, 1 one-way along the points, -1 one-way against the points."""
    value = tags.get("oneway", "").lower()
    if value in ("yes", "true", "1"):
        return 1
    if value == "-1":
        return -1
    if value in ("no", "false", "0"):
        return 0
    if tags.get("highway") == "motorway" or tags.get("junction") in ("roundabout", "circular"):
        return 1
    return 0


def is_road(tags: dict) -> bool:
    kind = tags.get("highway")
    if kind is None or kind not in WIDTH_BY_KIND:
        return False  # skips proposed, construction, platform, elevator, ...
    return tags.get("area") != "yes"  # pedestrian squares are areas, not lines


def extract_roads(osm: OsmData, proj: LocalProjection) -> list[dict]:
    """Return map-format road dicts. Each also has a private '_nodes' list of
    OSM node ids (one per point) for building the road graph. The writer
    removes it."""
    roads: list[dict] = []
    for way_id in sorted(osm.ways):
        way = osm.ways[way_id]
        tags = way.get("tags", {})
        if not is_road(tags):
            continue
        node_ids = osm.way_node_ids(way)
        direction = oneway_direction(tags)
        if direction == -1:
            node_ids = node_ids[::-1]
        points: list[list[float]] = []
        kept_ids: list[int] = []
        for node_id, p in zip(node_ids, osm.project_nodes(node_ids, proj)):
            rp = round_point(p)
            if points and rp == points[-1]:
                continue
            points.append(rp)
            kept_ids.append(node_id)
        if len(points) < 2:
            continue
        kind = tags["highway"]
        roads.append({
            "id": len(roads),
            "osm_id": way_id,
            "kind": kind,
            "width": road_width(tags),
            "oneway": direction != 0,
            "drivable": kind in DRIVABLE_KINDS,
            "name_he": tags.get("name:he") or tags.get("name", ""),
            "name_en": tags.get("name:en", ""),
            "points": points,
            "_nodes": kept_ids,
        })
    return roads
