from mapgen.graph import build_graph


def road(rid, nodes, points, oneway=False, drivable=True):
    return {"id": rid, "drivable": drivable, "oneway": oneway, "_nodes": nodes, "points": points}


def edge_set(graph):
    pts = graph["nodes"]
    return {(tuple(pts[e["from"]]), tuple(pts[e["to"]])) for e in graph["edges"]}


def test_cross_intersection_splits_roads():
    # A horizontal road 1-2-3 and a vertical road 4-2-5 cross at node 2.
    roads = [
        road(0, [1, 2, 3], [[0, 0], [10, 0], [20, 0]]),
        road(1, [4, 2, 5], [[10, -10], [10, 0], [10, 10]]),
    ]
    graph, stats = build_graph(roads)
    assert len(graph["nodes"]) == 5  # 4 ends + 1 intersection
    assert len(graph["edges"]) == 8  # 4 segments, both directions
    assert ((0, 0), (10, 0)) in edge_set(graph) and ((10, 0), (0, 0)) in edge_set(graph)
    assert all(e["length"] == 10.0 for e in graph["edges"])
    assert stats["components"] == 1


def test_middle_points_that_are_not_shared_are_not_nodes():
    roads = [road(0, [1, 2, 3], [[0, 0], [3, 4], [6, 8]])]
    graph, _ = build_graph(roads)
    assert len(graph["nodes"]) == 2
    assert graph["edges"][0]["length"] == 10.0  # length follows the bend


def test_oneway_gives_one_direction():
    roads = [road(0, [1, 2], [[0, 0], [5, 0]], oneway=True)]
    graph, _ = build_graph(roads)
    assert edge_set(graph) == {((0, 0), (5, 0))}


def test_footways_are_not_in_the_graph():
    roads = [
        road(0, [1, 2], [[0, 0], [5, 0]]),
        road(1, [2, 3], [[5, 0], [5, 5]], drivable=False),
    ]
    graph, _ = build_graph(roads)
    assert len(graph["nodes"]) == 2
    assert {e["road"] for e in graph["edges"]} == {0}


def test_small_islands_are_dropped():
    roads = [
        road(0, [1, 2, 3], [[0, 0], [10, 0], [20, 0]]),
        road(1, [3, 4], [[20, 0], [30, 0]]),
        road(2, [8, 9], [[500, 500], [510, 500]]),  # an island
    ]
    graph, stats = build_graph(roads)
    assert stats == {"components": 2, "dropped_nodes": 2}
    assert len(graph["nodes"]) == 3
    assert all(e["road"] in (0, 1) for e in graph["edges"])
    n = len(graph["nodes"])
    assert all(0 <= e["from"] < n and 0 <= e["to"] < n for e in graph["edges"])


def test_loop_road_closes_on_itself():
    roads = [road(0, [1, 2, 3, 1], [[0, 0], [10, 0], [10, 10], [0, 0]], oneway=True)]
    graph, _ = build_graph(roads)
    # The loop is split at its middle point, so it gives two real edges.
    assert len(graph["nodes"]) == 2
    assert len(graph["edges"]) == 2
    assert sum(e["length"] for e in graph["edges"]) == round(20 + 200**0.5, 1)
