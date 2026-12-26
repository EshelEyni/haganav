"""Index raw Overpass JSON so extractors can look things up quickly."""

from __future__ import annotations

from dataclasses import dataclass, field

from .geometry import Point
from .projection import LocalProjection


@dataclass
class OsmData:
    nodes: dict[int, tuple[float, float]] = field(default_factory=dict)  # id -> (lat, lon)
    node_tags: dict[int, dict] = field(default_factory=dict)  # only nodes that have tags
    ways: dict[int, dict] = field(default_factory=dict)
    relations: dict[int, dict] = field(default_factory=dict)
    timestamp: str = ""

    @classmethod
    def from_overpass(cls, data: dict) -> OsmData:
        osm = cls(timestamp=data.get("osm3s", {}).get("timestamp_osm_base", ""))
        for e in data.get("elements", []):
            kind = e.get("type")
            if kind == "node":
                osm.nodes[e["id"]] = (e["lat"], e["lon"])
                if e.get("tags"):
                    osm.node_tags[e["id"]] = e["tags"]
            elif kind == "way":
                osm.ways[e["id"]] = e
            elif kind == "relation":
                osm.relations[e["id"]] = e
        return osm

    def way_node_ids(self, way: dict) -> list[int]:
        """The way's node ids, skipping any node the download did not include."""
        return [n for n in way.get("nodes", []) if n in self.nodes]

    def project_nodes(self, node_ids: list[int], proj: LocalProjection) -> list[Point]:
        return [proj.project(*self.nodes[n]) for n in node_ids]

    def outer_rings(self, relation: dict) -> list[list[int]]:
        """Join a multipolygon's outer member ways into closed rings of node ids.

        Ways can be split into pieces that share end nodes. We chain pieces
        until each ring closes. Pieces that never close are dropped.
        """
        pieces = []
        for m in relation.get("members", []):
            if m.get("type") == "way" and m.get("role") in ("outer", "") and m["ref"] in self.ways:
                ids = self.way_node_ids(self.ways[m["ref"]])
                if len(ids) >= 2:
                    pieces.append(ids)
        rings: list[list[int]] = []
        while pieces:
            ring = pieces.pop(0)
            changed = True
            while ring[0] != ring[-1] and changed:
                changed = False
                for i, piece in enumerate(pieces):
                    if piece[0] == ring[-1]:
                        ring = ring + piece[1:]
                    elif piece[-1] == ring[-1]:
                        ring = ring + piece[-2::-1]
                    elif piece[-1] == ring[0]:
                        ring = piece[:-1] + ring
                    elif piece[0] == ring[0]:
                        ring = piece[:0:-1] + ring
                    else:
                        continue
                    pieces.pop(i)
                    changed = True
                    break
            if len(ring) >= 4 and ring[0] == ring[-1]:
                rings.append(ring)
        return rings
