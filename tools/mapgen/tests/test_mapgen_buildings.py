import pytest

from mapgen.buildings import extract_buildings, estimate_height
from mapgen.geometry import clean_ring, signed_area
from mapgen.osm import OsmData
from mapgen.projection import LocalProjection

PROJ = LocalProjection(32.0925, 34.9637)
# A ~44 x 38 m square, listed clockwise on purpose (1 -> 2 north, -> 3 east, -> 4 south).
NODES = {1: (32.0925, 34.9637), 2: (32.0929, 34.9637), 3: (32.0929, 34.9641), 4: (32.0925, 34.9641)}


def make_osm(ways=(), relations=()):
    elements = [{"type": "node", "id": i, "lat": la, "lon": lo} for i, (la, lo) in NODES.items()]
    elements += [{"type": "way", "id": w, "nodes": n, "tags": t} for w, n, t in ways]
    elements += [{"type": "relation", "id": r, "members": m, "tags": t} for r, m, t in relations]
    return OsmData.from_overpass({"elements": elements})


@pytest.mark.parametrize(
    "tags, height, source",
    [
        ({"building": "yes", "height": "12.5"}, 12.5, "tag"),
        ({"building": "yes", "building:height": "9"}, 9.0, "tag"),
        ({"building": "yes", "height": "20 m", "building:levels": "2"}, 20.0, "tag"),  # height wins
        ({"building": "yes", "building:levels": "4"}, 12.0, "levels"),
        ({"building": "yes", "building:levels": "4", "roof:levels": "1"}, 15.0, "levels"),
        ({"building": "apartments"}, 15.0, "kind"),
        ({"building": "garage"}, 3.0, "kind"),
        ({"building": "yes"}, 6.0, "default"),
        ({"building": "yes", "height": "0.5"}, 2.5, "tag"),  # clamped up
        ({"building": "yes", "height": "tall"}, 6.0, "default"),  # junk is ignored
        ({"building": "school", "height": "tall"}, 9.0, "kind"),  # junk, then the kind
    ],
)
def test_height_rules(tags, height, source):
    assert estimate_height(tags) == (pytest.approx(height), source)


@pytest.mark.parametrize(
    "tags, source",
    [
        ({"building": "yes", "height": "6"}, "tag"),
        ({"building": "yes", "building:levels": "2"}, "levels"),
        ({"building": "house"}, "kind"),
        ({"building": "yes"}, "default"),
    ],
)
def test_six_meters_from_any_source_keeps_its_source(tags, source):
    # A real 6 m building and the 6 m placeholder look the same by height.
    # Only height_source tells them apart, so the game can keep the real one.
    assert estimate_height(tags) == (6.0, source)


def test_buildings_carry_their_height_source():
    osm = make_osm(ways=[
        (10, [1, 2, 3, 4, 1], {"building": "yes", "building:levels": "2"}),
        (11, [1, 2, 3, 4, 1], {"building": "yes"}),
    ])
    first, second = extract_buildings(osm, PROJ)
    assert (first["height"], first["height_source"]) == (6.0, "levels")
    assert (second["height"], second["height_source"]) == (6.0, "default")


def test_footprint_is_ccw_without_closing_point():
    osm = make_osm(ways=[(10, [1, 2, 3, 4, 1], {"building": "yes"})])
    [b] = extract_buildings(osm, PROJ)
    ring = b["footprint"]
    assert len(ring) == 4
    assert ring[0] != ring[-1]
    assert signed_area([tuple(p) for p in ring]) > 0  # counter-clockwise


def test_open_ways_and_building_no_are_skipped():
    osm = make_osm(ways=[
        (10, [1, 2, 3], {"building": "yes"}),
        (11, [1, 2, 3, 4, 1], {"building": "no"}),
    ])
    assert extract_buildings(osm, PROJ) == []


def test_multipolygon_outer_ring_from_split_ways():
    osm = make_osm(
        ways=[(20, [1, 2, 3], {}), (21, [1, 4, 3], {})],  # second piece runs backwards
        relations=[(30, [{"type": "way", "ref": 20, "role": "outer"},
                         {"type": "way", "ref": 21, "role": "outer"}],
                    {"type": "multipolygon", "building": "school"})],
    )
    [b] = extract_buildings(osm, PROJ)
    assert b["osm_id"] == 30 and b["height"] == 9.0
    assert len(b["footprint"]) == 4


def test_clean_ring_drops_tiny_and_degenerate_shapes():
    assert clean_ring([(0, 0), (0.5, 0), (0.5, 0.5)]) is None  # 0.125 m²
    assert clean_ring([(0, 0), (10, 0), (0, 0)]) is None
    assert clean_ring([(0, 0), (10, 0), (10, 10), (0, 0)]) == [[0, 0], [10, 0], [10, 10]]


def _members(*refs_and_roles):
    return [{"type": "way", "ref": ref, "role": role} for ref, role in refs_and_roles]


def test_outer_rings_joins_pieces_in_any_direction():
    # Three pieces: 1-2, then 3-2 (backwards), then 3-4-1.
    osm = make_osm(ways=[(40, [1, 2], {}), (41, [3, 2], {}), (42, [3, 4, 1], {})])
    rings = osm.outer_rings({"members": _members((40, "outer"), (41, "outer"), (42, "outer"))})
    assert len(rings) == 1
    ring = rings[0]
    assert ring[0] == ring[-1]
    assert sorted(set(ring)) == [1, 2, 3, 4]


def test_outer_rings_ignores_inner_and_missing_ways_and_drops_open_rings():
    osm = make_osm(ways=[(50, [1, 2, 3, 4, 1], {}), (51, [1, 3], {}), (52, [2, 4], {})])
    relation = {"members": _members((50, "inner"), (99, "outer"), (51, "outer"), (52, "outer"))}
    # 50 is an inner ring, 99 is not in the data, and 51 + 52 never close.
    assert osm.outer_rings(relation) == []


def test_outer_rings_keeps_two_separate_closed_rings():
    osm = make_osm(ways=[(60, [1, 2, 3, 1], {}), (61, [1, 3, 4, 1], {})])
    rings = osm.outer_rings({"members": _members((60, "outer"), (61, "outer"))})
    assert len(rings) == 2
