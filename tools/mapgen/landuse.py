"""Extract land use areas for the ground layer.

Many OSM tags map to a small, fixed set of kinds. Unknown tags are skipped,
never guessed.
"""

from __future__ import annotations

from .geometry import Box, clean_ring, clip_ring_to_box, signed_area
from .osm import OsmData
from .projection import LocalProjection

KINDS = ("residential", "commercial", "industrial", "park", "grass", "forest", "farmland", "water")

# (tag key, tag value) -> map kind. Checked in this order, first match wins.
TAG_TO_KIND: list[tuple[str, str, str]] = [
    ("natural", "water", "water"),
    ("landuse", "reservoir", "water"),
    ("landuse", "basin", "water"),
    ("leisure", "park", "park"),
    ("leisure", "garden", "park"),
    ("leisure", "playground", "park"),
    ("leisure", "pitch", "grass"),
    ("landuse", "residential", "residential"),
    ("landuse", "commercial", "commercial"),
    ("landuse", "retail", "commercial"),
    ("landuse", "industrial", "industrial"),
    ("landuse", "grass", "grass"),
    ("landuse", "meadow", "grass"),
    ("landuse", "recreation_ground", "grass"),
    ("landuse", "village_green", "grass"),
    ("natural", "grassland", "grass"),
    ("natural", "scrub", "grass"),
    ("landuse", "forest", "forest"),
    ("landuse", "orchard", "forest"),
    ("natural", "wood", "forest"),
    ("landuse", "farmland", "farmland"),
    ("landuse", "farmyard", "farmland"),
    ("landuse", "vineyard", "farmland"),
    ("landuse", "greenhouse_horticulture", "farmland"),
]


def landuse_kind(tags: dict) -> str | None:
    for key, value, kind in TAG_TO_KIND:
        if tags.get(key) == value:
            return kind
    return None


def extract_landuse(osm: OsmData, proj: LocalProjection, box: Box) -> list[dict]:
    """Land use areas, cut to the city box.

    Overpass sends every area that touches the box, whole. One farm field
    can reach kilometers past the city. Cutting keeps the map (and its
    bounds) close to the city.
    """
    areas: list[dict] = []

    def add(osm_id: int, kind: str, node_ids: list[int]) -> None:
        # Clipping needs a CCW ring, so clean (and orient) it first.
        whole = clean_ring(osm.project_nodes(node_ids, proj))
        if whole is None:
            return
        for part in clip_ring_to_box([(p[0], p[1]) for p in whole], box):
            ring = clean_ring(part)
            if ring is not None:
                areas.append({"osm_id": osm_id, "kind": kind, "polygon": ring})

    for way_id in sorted(osm.ways):
        way = osm.ways[way_id]
        kind = landuse_kind(way.get("tags", {}))
        node_ids = osm.way_node_ids(way)
        if kind and len(node_ids) >= 4 and node_ids[0] == node_ids[-1]:
            add(way_id, kind, node_ids)

    for rel_id in sorted(osm.relations):
        rel = osm.relations[rel_id]
        tags = rel.get("tags", {})
        kind = landuse_kind(tags)
        if kind and tags.get("type") == "multipolygon":
            for ring in osm.outer_rings(rel):
                add(rel_id, kind, ring)

    # Draw big areas first, so small ones (a park inside a neighborhood) sit on top.
    areas.sort(key=lambda a: -_area(a["polygon"]))
    return areas


def _area(polygon: list[list[float]]) -> float:
    return abs(signed_area([(p[0], p[1]) for p in polygon]))
