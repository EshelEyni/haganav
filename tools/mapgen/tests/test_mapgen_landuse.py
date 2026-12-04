import pytest

from mapgen.config import City
from mapgen.geometry import signed_area
from mapgen.landuse import KINDS, TAG_TO_KIND, extract_landuse, landuse_kind
from mapgen.osm import OsmData
from mapgen.projection import LocalProjection
from mapgen.writer import build_map, city_box

PROJ = LocalProjection(32.0925, 34.9637)
BIG_BOX = (-1e6, -1e6, 1e6, 1e6)  # cuts nothing


@pytest.mark.parametrize(
    "tags, kind",
    [
        ({"landuse": "residential"}, "residential"),
        ({"landuse": "retail"}, "commercial"),
        ({"leisure": "park"}, "park"),
        ({"leisure": "pitch"}, "grass"),
        ({"natural": "water"}, "water"),
        ({"landuse": "reservoir"}, "water"),
        ({"natural": "wood"}, "forest"),
        ({"landuse": "vineyard"}, "farmland"),
        ({"landuse": "cemetery"}, None),  # unknown: skipped
        ({"landuse": "residential", "natural": "water"}, "water"),  # first match wins
        ({}, None),
    ],
)
def test_tag_to_kind(tags, kind):
    assert landuse_kind(tags) == kind


def test_every_table_kind_is_a_known_kind():
    assert {kind for _, _, kind in TAG_TO_KIND} <= set(KINDS)


def test_areas_are_ccw_and_big_ones_come_first():
    nodes = {
        1: (32.090, 34.960), 2: (32.090, 34.970), 3: (32.100, 34.970), 4: (32.100, 34.960),
        5: (32.092, 34.962), 6: (32.093, 34.962), 7: (32.093, 34.963),
    }
    elements = [{"type": "node", "id": i, "lat": a, "lon": b} for i, (a, b) in nodes.items()]
    elements += [
        {"type": "way", "id": 10, "nodes": [5, 6, 7, 5], "tags": {"leisure": "park"}},
        {"type": "way", "id": 11, "nodes": [1, 4, 3, 2, 1], "tags": {"landuse": "residential"}},
        {"type": "way", "id": 12, "nodes": [1, 2, 3, 1], "tags": {"landuse": "cemetery"}},
    ]
    areas = extract_landuse(OsmData.from_overpass({"elements": elements}), PROJ, BIG_BOX)
    assert [a["kind"] for a in areas] == ["residential", "park"]
    for a in areas:
        assert signed_area([tuple(p) for p in a["polygon"]]) > 0


def _nodes(coords):
    return [{"type": "node", "id": i, "lat": a, "lon": b} for i, (a, b) in coords.items()]


def _multipolygon(rel_id, outer_way_ids, tags):
    members = [{"type": "way", "ref": w, "role": "outer"} for w in outer_way_ids]
    return {"type": "relation", "id": rel_id, "members": members,
            "tags": {"type": "multipolygon", **tags}}


def test_park_and_forest_multipolygons_become_areas():
    # Each relation's outer ring is split into two ways, as OSM often does.
    elements = _nodes({
        1: (32.090, 34.960), 2: (32.090, 34.962), 3: (32.092, 34.962), 4: (32.092, 34.960),
        5: (32.093, 34.960), 6: (32.093, 34.962), 7: (32.095, 34.962), 8: (32.095, 34.960),
    })
    elements += [
        {"type": "way", "id": 20, "nodes": [1, 2, 3]},  # no tags of their own
        {"type": "way", "id": 21, "nodes": [3, 4, 1]},
        {"type": "way", "id": 22, "nodes": [5, 6, 7]},
        {"type": "way", "id": 23, "nodes": [7, 8, 5]},
        _multipolygon(30, [20, 21], {"leisure": "park"}),
        _multipolygon(31, [22, 23], {"natural": "wood"}),
        _multipolygon(32, [20, 21], {"natural": "scrub"}),
    ]
    areas = extract_landuse(OsmData.from_overpass({"elements": elements}), PROJ, BIG_BOX)
    assert sorted((a["osm_id"], a["kind"]) for a in areas) == [
        (30, "park"), (31, "forest"), (32, "grass"),
    ]


TEST_CITY = City(
    id="test-city", name="Test", name_he="", osm_relation=None,
    bbox=(32.08, 34.95, 32.10, 34.97), center=(32.09, 34.96),
)


def test_land_use_is_cut_to_the_city_box():
    # A farm field that reaches far west of the city box.
    elements = _nodes({
        1: (32.085, 34.80), 2: (32.085, 34.955), 3: (32.095, 34.955), 4: (32.095, 34.80),
    })
    elements.append({"type": "way", "id": 10, "nodes": [1, 2, 3, 4, 1],
                     "tags": {"landuse": "farmland"}})
    proj = LocalProjection(*TEST_CITY.center)
    box = city_box(TEST_CITY, proj)
    areas = extract_landuse(OsmData.from_overpass({"elements": elements}), proj, box)
    assert len(areas) == 1
    xs = [x for x, _ in areas[0]["polygon"]]
    assert min(xs) == pytest.approx(box[0], abs=0.1)  # cut at the box edge
    assert max(xs) == pytest.approx(proj.project(32.09, 34.955)[0], abs=0.1)


def test_map_bounds_stay_close_to_the_city_box():
    # A huge park west of the city must not stretch the map bounds.
    elements = _nodes({
        1: (32.085, 34.70), 2: (32.085, 34.955), 3: (32.095, 34.955), 4: (32.095, 34.70),
        5: (32.090, 34.958), 6: (32.090, 34.962),
    })
    elements += [
        {"type": "way", "id": 10, "nodes": [1, 2, 3, 4, 1], "tags": {"leisure": "park"}},
        {"type": "way", "id": 11, "nodes": [5, 6], "tags": {"highway": "residential"}},
    ]
    m = build_map(TEST_CITY, OsmData.from_overpass({"elements": elements}))
    box = city_box(TEST_CITY, LocalProjection(*TEST_CITY.center))
    bounds = m["city"]["bounds"]
    assert bounds[0] == pytest.approx(box[0], abs=0.1)  # not 24 km west
    assert box[0] - 0.1 <= bounds[0] and bounds[2] <= box[2] + 0.1
    assert box[1] - 0.1 <= bounds[1] and bounds[3] <= box[3] + 0.1
