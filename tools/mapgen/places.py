"""Extract places the game needs to find, such as clinics and police stations.

A place is one point with a kind. It has no name on purpose: the names of
clinics are mostly brands.
"""

from __future__ import annotations

from .geometry import Box, Point, round_point
from .osm import OsmData
from .projection import LocalProjection

# OSM "amenity" values we keep. The map file uses the same words.
KINDS = ("clinic", "hospital", "police")


def place_kind(tags: dict) -> str | None:
    amenity = tags.get("amenity")
    return amenity if amenity in KINDS else None


def _box_middle(points: list[Point]) -> Point:
    xs = [x for x, _ in points]
    ys = [y for _, y in points]
    return ((min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0)


def _relation_node_ids(osm: OsmData, relation: dict) -> list[int]:
    """All nodes of the relation: its node members, and the nodes of its way members."""
    node_ids: list[int] = []
    for member in relation.get("members", []):
        ref = member.get("ref")
        if member.get("type") == "node" and ref in osm.nodes:
            node_ids.append(ref)
        elif member.get("type") == "way" and ref in osm.ways:
            node_ids.extend(osm.way_node_ids(osm.ways[ref]))
    return node_ids


def extract_places(osm: OsmData, proj: LocalProjection, bounds: Box) -> list[dict]:
    """Places inside `bounds` (the map's city.bounds): nodes, then ways, then relations.

    An area (a way or a relation) becomes the middle of its box. Overpass
    also sends areas that only touch the city, so the middle can lie outside.
    Those are dropped, like every other place outside.
    """
    places: list[dict] = []
    min_x, min_y, max_x, max_y = bounds

    def add(osm_id: int, tags: dict, node_ids: list[int]) -> None:
        kind = place_kind(tags)
        if kind is None or not node_ids:
            return
        # Round first: the game checks the rounded point against the bounds.
        x, y = round_point(_box_middle(osm.project_nodes(node_ids, proj)))
        if min_x <= x <= max_x and min_y <= y <= max_y:
            places.append({"osm_id": osm_id, "kind": kind, "point": [x, y]})

    for node_id in sorted(osm.node_tags):
        add(node_id, osm.node_tags[node_id], [node_id])
    for way_id in sorted(osm.ways):
        way = osm.ways[way_id]
        add(way_id, way.get("tags", {}), osm.way_node_ids(way))
    for rel_id in sorted(osm.relations):
        relation = osm.relations[rel_id]
        add(rel_id, relation.get("tags", {}), _relation_node_ids(osm, relation))
    return places
