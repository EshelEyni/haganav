import json
from pathlib import Path

import pytest

from mapgen.config import get_city
from mapgen.osm import OsmData
from mapgen.projection import LocalProjection
from mapgen.geometry import clean_ring, signed_area
from mapgen.roads import MIN_WIDTH, extract_roads, oneway_direction, parse_meters, road_width
from mapgen.writer import build_map, write_map

SAMPLE = Path(__file__).with_name("data") / "overpass_sample.json"


def make_osm(ways, nodes=None):
    nodes = nodes or {1: (32.0925, 34.9637), 2: (32.0930, 34.9637), 3: (32.0930, 34.9645)}
    elements = [{"type": "node", "id": i, "lat": la, "lon": lo} for i, (la, lo) in nodes.items()]
    elements += [{"type": "way", "id": wid, "nodes": n, "tags": t} for wid, n, t in ways]
    return OsmData.from_overpass({"elements": elements})


PROJ = LocalProjection(32.0925, 34.9637)


@pytest.mark.parametrize(
    "tags, width",
    [
        ({"highway": "primary"}, 11.0),
        ({"highway": "residential"}, 6.5),
        ({"highway": "footway"}, 2.0),
        ({"highway": "residential", "width": "7.5"}, 7.5),
        ({"highway": "residential", "width": "9 m"}, 9.0),
        ({"highway": "residential", "width": "30 ft"}, 6.5),  # feet are not parsed: fallback
        ({"highway": "secondary", "lanes": "4"}, 13.2),
        ({"highway": "footway", "lanes": "4"}, 2.0),  # lanes only count for car roads
        ({"highway": "residential", "width": "500"}, 40.0),  # clamped
    ],
)
def test_width_table_and_tag_overrides(tags, width):
    assert road_width(tags) == pytest.approx(width)


def test_parse_meters():
    assert parse_meters("7,5") == 7.5
    assert parse_meters("0") is None
    assert parse_meters("wide") is None
    assert parse_meters(None) is None


@pytest.mark.parametrize(
    "tags, expected",
    [
        ({"highway": "residential"}, 0),
        ({"highway": "residential", "oneway": "yes"}, 1),
        ({"highway": "residential", "oneway": "-1"}, -1),
        ({"highway": "motorway"}, 1),
        ({"highway": "motorway", "oneway": "no"}, 0),
        ({"highway": "primary", "junction": "roundabout"}, 1),
    ],
)
def test_oneway(tags, expected):
    assert oneway_direction(tags) == expected


def test_reverse_oneway_flips_the_points():
    osm = make_osm([(10, [1, 2, 3], {"highway": "residential", "oneway": "-1"})])
    road = extract_roads(osm, PROJ)[0]
    assert road["oneway"] is True
    assert road["_nodes"] == [3, 2, 1]


def test_skips_non_roads_and_areas():
    osm = make_osm([
        (10, [1, 2], {"highway": "proposed"}),
        (11, [1, 2, 3, 1], {"highway": "pedestrian", "area": "yes"}),
        (12, [1, 2], {"highway": "service"}),
    ])
    roads = extract_roads(osm, PROJ)
    assert [r["osm_id"] for r in roads] == [12]
    assert roads[0]["id"] == 0 and roads[0]["drivable"] is True


def test_hebrew_names_round_trip_as_utf8(tmp_path):
    city = get_city("rosh-haayin")
    osm = OsmData.from_overpass(json.loads(SAMPLE.read_text(encoding="utf-8")))
    map_data = build_map(city, osm)
    out = tmp_path / "map.json"
    write_map(map_data, out)
    raw = out.read_bytes()
    assert "הרצל".encode("utf-8") in raw  # stored as UTF-8, not \u escapes
    loaded = json.loads(raw.decode("utf-8"))
    road = loaded["roads"][0]
    assert road["name_he"] == "הרצל" and road["name_en"] == "Herzl"
    assert "_nodes" not in road


def test_map_file_has_v1_header_and_bounds():
    city = get_city("rosh-haayin")
    osm = OsmData.from_overpass(json.loads(SAMPLE.read_text(encoding="utf-8")))
    m = build_map(city, osm)
    assert m["format"] == "haganav-map" and m["version"] == 1
    assert "OpenStreetMap" in m["attribution"]
    min_x, min_y, max_x, max_y = m["city"]["bounds"]
    for x, y in m["roads"][0]["points"]:
        assert min_x <= x <= max_x and min_y <= y <= max_y
    assert m["city"]["osm_timestamp"] == "2026-12-01T00:00:00Z"


@pytest.mark.parametrize("tags", [
    {"highway": "residential", "lanes": "0.4"},
    {"highway": "residential", "lanes": "0.5"},
    {"highway": "footway", "width": "0.04"},
    {"highway": "residential", "width": "0.2"},
])
def test_width_never_rounds_to_zero(tags):
    width = road_width(tags)
    assert width >= MIN_WIDTH
    assert width == round(width, 1)


def test_clean_ring_drops_repeats_and_closing_point_and_makes_ccw():
    clockwise_closed = [(0, 0), (0, 10), (0, 10), (10, 10), (10, 0), (0, 0)]
    ring = clean_ring(clockwise_closed)
    assert ring is not None
    assert len(ring) == 4
    assert ring[0] != ring[-1]
    assert signed_area([tuple(p) for p in ring]) > 0


def test_clean_ring_rejects_slivers_and_too_few_points():
    assert clean_ring([(0, 0), (5, 0), (0, 0)]) is None
    assert clean_ring([(0, 0), (5, 0), (5, 0.1), (0, 0.1)]) is None  # 0.5 m²
