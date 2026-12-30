import json

import pytest

from mapgen import __main__ as cli
from mapgen.config import get_city
from mapgen.osm import OsmData
from mapgen.overpass import build_places_query, build_query, cache_path, fetch_osm
from mapgen.places import extract_places, place_kind
from mapgen.projection import LocalProjection
from mapgen.writer import build_map, write_map

CITY = get_city("rosh-haayin")
PROJ = LocalProjection(*CITY.center)
LAT, LON = CITY.center
BOUNDS = (-1000.0, -1000.0, 1000.0, 1000.0)


def _node(node_id, lat, lon, tags=None):
    node = {"type": "node", "id": node_id, "lat": lat, "lon": lon}
    return node | ({"tags": tags} if tags else {})


def _osm(elements):
    return OsmData.from_overpass({"elements": elements})


# A clinic node, a hospital way and a clinic relation, all near the center.
# The way is an L shape, so the middle of its box is not the average of its points.
PLACE_ELEMENTS = [
    _node(1, LAT + 0.001, LON, {"amenity": "clinic", "name": "Some brand"}),
    _node(2, LAT, LON),
    _node(3, LAT, LON + 0.004),
    _node(4, LAT + 0.0005, LON + 0.004),
    _node(5, LAT + 0.0005, LON + 0.001),
    _node(6, LAT + 0.002, LON),
    {"type": "way", "id": 10, "nodes": [2, 3, 4, 5, 6, 2], "tags": {"amenity": "hospital"}},
    # The relation's ring comes in two ways that have no tags of their own.
    _node(7, LAT - 0.002, LON - 0.002),
    _node(8, LAT - 0.002, LON),
    _node(9, LAT - 0.001, LON),
    {"type": "way", "id": 11, "nodes": [7, 8]},
    {"type": "way", "id": 12, "nodes": [8, 9, 7]},
    {"type": "relation", "id": 20, "tags": {"type": "multipolygon", "amenity": "clinic"},
     "members": [{"type": "way", "ref": 11, "role": "outer"},
                 {"type": "way", "ref": 12, "role": "outer"},
                 {"type": "way", "ref": 999, "role": "outer"}]},  # not in the download
]


@pytest.mark.parametrize("tags, kind", [
    ({"amenity": "clinic"}, "clinic"),
    ({"amenity": "hospital"}, "hospital"),
    ({"amenity": "police"}, "police"),
    ({"amenity": "pharmacy"}, None),
    ({"disused:amenity": "clinic"}, None),
    ({}, None),
])
def test_only_clinics_hospitals_and_police_stations_are_places(tags, kind):
    assert place_kind(tags) == kind


def test_a_node_a_way_and_a_relation_each_give_one_place():
    places = extract_places(_osm(PLACE_ELEMENTS), PROJ, BOUNDS)
    assert [(p["osm_id"], p["kind"]) for p in places] == [
        (1, "clinic"), (10, "hospital"), (20, "clinic"),
    ]
    middles = [(LAT + 0.001, LON), (LAT + 0.001, LON + 0.002), (LAT - 0.0015, LON - 0.001)]
    for place, middle in zip(places, middles, strict=True):
        assert place["point"] == pytest.approx(PROJ.project(*middle), abs=0.1)
        # Exactly these fields, so no name ever gets into the map file.
        assert set(place) == {"osm_id", "kind", "point"}


def test_a_police_station_is_a_place_at_the_middle_of_its_box():
    building = [_node(1, LAT, LON), _node(2, LAT, LON + 0.002), _node(3, LAT + 0.001, LON),
                {"type": "way", "id": 10, "nodes": [1, 2, 3, 1],
                 "tags": {"amenity": "police", "building": "yes", "name": "Some station"}}]
    x, y = PROJ.project(LAT + 0.0005, LON + 0.001)
    assert extract_places(_osm(building), PROJ, BOUNDS) == [
        {"osm_id": 10, "kind": "police", "point": pytest.approx([x, y], abs=0.1)},
    ]


def test_a_place_outside_the_bounds_is_dropped():
    # The bounds first end exactly at the clinic, then 0.1 m before it.
    x, y = (round(v, 1) for v in PROJ.project(LAT + 0.001, LON + 0.001))
    osm = _osm([_node(1, LAT + 0.001, LON + 0.001, {"amenity": "clinic"})])
    assert len(extract_places(osm, PROJ, (0.0, 0.0, x, y))) == 1
    assert extract_places(osm, PROJ, (0.0, 0.0, x - 0.1, y)) == []
    assert extract_places(osm, PROJ, (0.0, 0.0, x, y - 0.1)) == []


def test_an_area_with_no_downloaded_nodes_is_skipped():
    osm = _osm([{"type": "way", "id": 10, "nodes": [1, 2], "tags": {"amenity": "clinic"}}])
    assert extract_places(osm, PROJ, BOUNDS) == []


def test_both_queries_ask_for_the_places():
    line = 'nwr["amenity"~"^(clinic|hospital|police)$"];'
    assert line in build_query(CITY)
    small = build_places_query(CITY)
    assert line in small
    assert "highway" not in small and "building" not in small
    # A cache file of its own, so the small answer never stands in for the full one.
    assert cache_path(CITY, query=small) != cache_path(CITY)


ROAD = [
    _node(100, LAT - 0.003, LON - 0.003),
    _node(101, LAT + 0.003, LON + 0.005),
    {"type": "way", "id": 50, "nodes": [100, 101], "tags": {"highway": "residential"}},
]


def test_a_full_run_writes_the_places():
    far_away = _node(102, LAT + 0.02, LON, {"amenity": "hospital"})
    map_data = build_map(CITY, _osm(ROAD + PLACE_ELEMENTS + [far_away]))
    assert [p["osm_id"] for p in map_data["places"]] == [1, 10, 20]
    # A place never stretches the bounds.
    assert map_data["city"]["bounds"] == build_map(CITY, _osm(ROAD))["city"]["bounds"]


@pytest.fixture
def run_places_only(monkeypatch, tmp_path):
    """Runs `mapgen --places-only` on a file. The download is faked. It returns
    the exit code and the queries that were sent."""

    def run(out, *extra):
        queries = []

        def fake_post(url, query):
            queries.append(query)
            return json.dumps({"elements": PLACE_ELEMENTS}).encode("utf-8")

        def fake_fetch(city, **kwargs):
            return fetch_osm(city, cache_dir=tmp_path / "cache", post=fake_post, **kwargs)

        monkeypatch.setattr(cli, "fetch_osm", fake_fetch)
        code = cli.main(["--city", CITY.id, "--places-only", "--out", str(out), *extra])
        return code, queries

    return run


@pytest.mark.parametrize("old_places", [None, [{"osm_id": 5, "kind": "clinic", "point": [0, 0]}]])
def test_places_only_changes_nothing_else(run_places_only, tmp_path, old_places):
    old = build_map(CITY, _osm(ROAD))
    old["city"]["osm_timestamp"] = "2026-01-01T00:00:00Z"
    del old["places"]
    if old_places is not None:
        old["places"] = old_places
    out = tmp_path / "map.json"
    write_map(old, out)
    before = json.loads(out.read_text(encoding="utf-8"))

    code, queries = run_places_only(out)
    assert code == 0
    assert queries == [build_places_query(CITY)]  # one request, and the small one

    after = json.loads(out.read_text(encoding="utf-8"))
    assert [p["osm_id"] for p in after.pop("places")] == [1, 10, 20]
    before.pop("places", None)
    # Compare the text too: a number must not change from 8.0 to 8, for example.
    assert json.dumps(after) == json.dumps(before)


@pytest.mark.parametrize("content", [
    None,  # no file at all
    "not json",
    '{"format": "other"}',
    '{"format": "haganav-map"}',
    '{"format": "haganav-map", "city": {"id": "other-city"}}',
])
def test_places_only_needs_a_map_of_the_city(run_places_only, tmp_path, capsys, content):
    out = tmp_path / "map.json"
    if content is not None:
        out.write_text(content, encoding="utf-8")
    code, queries = run_places_only(out)
    assert code == 2
    assert queries == []  # nothing was downloaded
    assert "map.json" in capsys.readouterr().err
    assert (out.read_text(encoding="utf-8") if out.exists() else None) == content
