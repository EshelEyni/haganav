"""Extract building footprints and estimate a height for each one."""

from __future__ import annotations

from .geometry import clean_ring
from .osm import OsmData
from .projection import LocalProjection
from .roads import parse_meters

LEVEL_HEIGHT = 3.0  # meters per floor
# The game reads exactly this height as "unknown" and picks its own
# (src/core/map/building_shape.cpp). Change both together.
DEFAULT_HEIGHT = 6.0
MIN_HEIGHT = 2.5
MAX_HEIGHT = 200.0

# Typical heights when OSM has no height or levels tag.
HEIGHT_BY_KIND: dict[str, float] = {
    "house": 6.0,
    "detached": 6.0,
    "semidetached_house": 6.0,
    "terrace": 7.0,
    "residential": 9.0,
    "apartments": 15.0,
    "commercial": 10.0,
    "office": 15.0,
    "retail": 6.0,
    "industrial": 8.0,
    "warehouse": 8.0,
    "school": 9.0,
    "synagogue": 8.0,
    "public": 9.0,
    "garage": 3.0,
    "garages": 3.0,
    "carport": 3.0,
    "shed": 3.0,
    "hut": 3.0,
    "roof": 4.0,
    "kiosk": 3.0,
}


def estimate_height(tags: dict) -> float:
    """height tag, else building:levels x 3 m (plus roof levels), else a type default."""
    height = parse_meters(tags.get("height")) or parse_meters(tags.get("building:height"))
    if height is None:
        levels = parse_meters(tags.get("building:levels"))
        if levels is not None:
            roof = parse_meters(tags.get("roof:levels")) or 0.0
            height = (levels + roof) * LEVEL_HEIGHT
    if height is None:
        height = HEIGHT_BY_KIND.get(tags.get("building", ""), DEFAULT_HEIGHT)
    return round(min(max(height, MIN_HEIGHT), MAX_HEIGHT), 1)


def _is_building(tags: dict) -> bool:
    return tags.get("building", "no") != "no"


def extract_buildings(osm: OsmData, proj: LocalProjection) -> list[dict]:
    """Buildings from closed ways and from multipolygon relations.

    A multipolygon gives one building per outer ring. Holes (inner rings)
    are dropped in format v1.
    """
    buildings: list[dict] = []

    def add(osm_id: int, tags: dict, node_ids: list[int]) -> None:
        ring = clean_ring(osm.project_nodes(node_ids, proj))
        if ring is None:
            return
        buildings.append({
            "osm_id": osm_id,
            "kind": tags.get("building", "yes"),
            "height": estimate_height(tags),
            "footprint": ring,
        })

    for way_id in sorted(osm.ways):
        way = osm.ways[way_id]
        tags = way.get("tags", {})
        node_ids = osm.way_node_ids(way)
        if _is_building(tags) and len(node_ids) >= 4 and node_ids[0] == node_ids[-1]:
            add(way_id, tags, node_ids)

    for rel_id in sorted(osm.relations):
        rel = osm.relations[rel_id]
        tags = rel.get("tags", {})
        if _is_building(tags) and tags.get("type") == "multipolygon":
            for ring in osm.outer_rings(rel):
                add(rel_id, tags, ring)
    return buildings
