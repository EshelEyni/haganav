"""Assemble and write a map file in format v2 (see docs/map-format.md)."""

from __future__ import annotations

import json
from pathlib import Path

from .buildings import extract_buildings
from .config import City
from .geometry import Box
from .graph import build_graph
from .landuse import extract_landuse
from .osm import OsmData
from .places import extract_places
from .projection import LocalProjection
from .roads import extract_roads

FORMAT = "haganav-map"
VERSION = 2
ATTRIBUTION = "Map data © OpenStreetMap contributors, ODbL"


def _bounds(map_data: dict) -> list[float]:
    xs: list[float] = []
    ys: list[float] = []

    def add(points):
        for x, y in points:
            xs.append(x)
            ys.append(y)

    for road in map_data["roads"]:
        add(road["points"])
    for building in map_data["buildings"]:
        add(building["footprint"])
    for area in map_data["landuse"]:
        add(area["polygon"])
    add(map_data["graph"]["nodes"])
    if not xs:
        return [0.0, 0.0, 0.0, 0.0]
    return [min(xs), min(ys), max(xs), max(ys)]


def city_box(city: City, proj: LocalProjection) -> Box:
    """The city's download box (its bbox) in local meters.

    The local plane is tangent at the center, so the bbox edges are not
    perfectly straight on it. The corners still give a box within about
    a meter, which is plenty for cutting land use.
    """
    south, west, north, east = city.bbox
    corners = [proj.project(lat, lon) for lat in (south, north) for lon in (west, east)]
    xs = [x for x, _ in corners]
    ys = [y for _, y in corners]
    return (min(xs), min(ys), max(xs), max(ys))


def build_map(city: City, osm: OsmData) -> dict:
    proj = LocalProjection(*city.center)
    roads = extract_roads(osm, proj)
    map_data = {
        "format": FORMAT,
        "version": VERSION,
        "attribution": ATTRIBUTION,
        "city": {
            "id": city.id,
            "name": city.name,
            "name_he": city.name_he,
            "center": list(city.center),
            "bounds": [0.0, 0.0, 0.0, 0.0],
            "osm_timestamp": osm.timestamp,
        },
        "roads": roads,
        "buildings": extract_buildings(osm, proj),
        "landuse": extract_landuse(osm, proj, city_box(city, proj)),
        "graph": {"nodes": [], "edges": []},
    }
    map_data["graph"], map_data["_graph_stats"] = build_graph(roads)
    for road in roads:
        road.pop("_nodes", None)
    map_data["city"]["bounds"] = _bounds(map_data)
    replace_places(map_data, osm)
    return map_data


def replace_places(map_data: dict, osm: OsmData) -> None:
    """Set the map's `places` list from the OSM data. Nothing else changes.

    It uses the center and the bounds of the map itself, not of cities.toml.
    So the new points always fit the coordinates that are already in the map.
    """
    city = map_data["city"]
    proj = LocalProjection(*city["center"])
    map_data["places"] = extract_places(osm, proj, tuple(city["bounds"]))


def write_map(map_data: dict, path: Path) -> int:
    """Write compact UTF-8 JSON. Returns the file size in bytes."""
    public = {k: v for k, v in map_data.items() if not k.startswith("_")}
    text = json.dumps(public, ensure_ascii=False, separators=(",", ":"))
    path.parent.mkdir(parents=True, exist_ok=True)
    data = text.encode("utf-8")
    tmp = path.with_suffix(".tmp")
    tmp.write_bytes(data)
    tmp.replace(path)
    return len(data)


def summarize(map_data: dict, size: int, path: Path) -> str:
    graph = map_data["graph"]
    stats = map_data.get("_graph_stats", {})
    b = map_data["city"]["bounds"]
    return (
        f"wrote {path} ({size / 1_000_000:.1f} MB)\n"
        f"  roads:     {len(map_data['roads'])}\n"
        f"  buildings: {len(map_data['buildings'])}\n"
        f"  land use:  {len(map_data['landuse'])}\n"
        f"  places:    {len(map_data['places'])}\n"
        f"  graph:     {len(graph['nodes'])} nodes, {len(graph['edges'])} edges "
        f"(largest of {stats.get('components', 0)} strongly connected parts; "
        f"{stats.get('dropped_nodes', 0)} nodes dropped)\n"
        f"  bounds:    x {b[0]:.0f}..{b[2]:.0f} m, y {b[1]:.0f}..{b[3]:.0f} m"
    )
