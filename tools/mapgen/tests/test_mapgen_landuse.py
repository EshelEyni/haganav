import pytest

from mapgen.geometry import signed_area
from mapgen.landuse import KINDS, TAG_TO_KIND, extract_landuse, landuse_kind
from mapgen.osm import OsmData
from mapgen.projection import LocalProjection

PROJ = LocalProjection(32.0925, 34.9637)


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
    areas = extract_landuse(OsmData.from_overpass({"elements": elements}), PROJ)
    assert [a["kind"] for a in areas] == ["residential", "park"]
    for a in areas:
        assert signed_area([tuple(p) for p in a["polygon"]]) > 0
