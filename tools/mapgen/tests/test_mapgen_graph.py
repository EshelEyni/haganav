from mapgen.graph import build_graph, strong_parts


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
    # The two-way road 2-3-1 leads back to the start. Without it, the
    # one-way road would be a trap, and the graph would drop it.
    roads = [
        road(0, [1, 2], [[0, 0], [5, 0]], oneway=True),
        road(1, [2, 3, 1], [[5, 0], [5, 5], [0, 0]]),
    ]
    graph, _ = build_graph(roads)
    one_way = {"nodes": graph["nodes"], "edges": [e for e in graph["edges"] if e["road"] == 0]}
    assert edge_set(one_way) == {((0, 0), (5, 0))}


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


def test_two_way_loop_road_gives_edges_both_ways():
    roads = [road(0, [1, 2, 3, 1], [[0, 0], [10, 0], [10, 10], [0, 0]])]
    graph, _ = build_graph(roads)
    assert len(graph["nodes"]) == 2
    assert len(graph["edges"]) == 4  # two halves, both directions
    assert sum(e["length"] for e in graph["edges"]) == 2 * round(20 + 200**0.5, 1)
    assert reaches_every_node(graph)


def test_loop_road_meeting_a_road_at_its_first_node():
    # A one-way roundabout 1-2-3-4-1, and a two-way road from node 1 out to node 9.
    roads = [
        road(0, [1, 2, 3, 4, 1], [[0, 0], [10, 0], [10, 10], [0, 10], [0, 0]], oneway=True),
        road(1, [1, 9], [[0, 0], [-10, 0]]),
    ]
    graph, stats = build_graph(roads)
    # Node 1 (the shared first node), node 3 (the loop's middle) and node 9.
    assert sorted(map(tuple, graph["nodes"])) == [(-10, 0), (0, 0), (10, 10)]
    assert edge_set(graph) == {
        ((0, 0), (10, 10)),
        ((10, 10), (0, 0)),
        ((0, 0), (-10, 0)),
        ((-10, 0), (0, 0)),
    }
    assert all(e["length"] == 20.0 for e in graph["edges"] if e["road"] == 0)
    assert stats == {"components": 1, "dropped_nodes": 0}


def test_road_that_crosses_itself_keeps_its_loop():
    # The road goes 1 -> 2, loops 2 -> 3 -> 4 -> 2, then goes on to 5.
    # Node 2 appears twice, so the loop is a piece from node 2 back to node 2.
    roads = [
        road(
            0,
            [1, 2, 3, 4, 2, 5],
            [[0, 0], [10, 0], [20, 0], [20, 10], [10, 0], [10, -10]],
        )
    ]
    graph, _ = build_graph(roads)
    # The loop is split at its middle point (node 3), so it is not lost.
    assert sorted(map(tuple, graph["nodes"])) == [(0, 0), (10, -10), (10, 0), (20, 0)]
    assert ((10, 0), (20, 0)) in edge_set(graph) and ((20, 0), (10, 0)) in edge_set(graph)
    assert all(e["from"] != e["to"] for e in graph["edges"])
    middle = graph["nodes"].index([20, 0])
    loop = [e for e in graph["edges"] if middle in (e["from"], e["to"])]
    # Two halves, both directions. The halves add up to the loop's full length.
    assert len(loop) == 4
    assert sum(e["length"] for e in loop) == 2 * (10.0 + round(10 + 200**0.5, 1))
    assert len(graph["edges"]) == 8
    assert reaches_every_node(graph)


def test_one_way_traps_are_dropped():
    # A two-way main road 1-2-3, plus three one-way traps:
    # 2 -> 4 is a dead end with no way out, and 4 -> 6 leads further in.
    # 5 -> 3 is a start that no car can reach.
    roads = [
        road(0, [1, 2, 3], [[0, 0], [10, 0], [20, 0]]),
        road(1, [2, 4], [[10, 0], [10, 10]], oneway=True),
        road(2, [4, 6], [[10, 10], [10, 20]], oneway=True),
        road(3, [5, 3], [[20, -10], [20, 0]], oneway=True),
    ]
    graph, stats = build_graph(roads)
    assert graph["nodes"] == [[0, 0], [10, 0], [20, 0]]
    assert {e["road"] for e in graph["edges"]} == {0}
    assert len(graph["edges"]) == 4
    assert stats == {"components": 4, "dropped_nodes": 3}
    assert reaches_every_node(graph)


def test_dropped_nodes_keep_the_order_of_the_rest():
    # The trap road comes first, so its start gets node index 0 before the drop.
    roads = [
        road(0, [5, 2], [[10, -10], [10, 0]], oneway=True),
        road(1, [1, 2, 3], [[0, 0], [10, 0], [20, 0]]),
    ]
    graph, stats = build_graph(roads)
    # Before the drop: 5, 2, 1, 3. After it: 2, 1, 3, in the same order.
    assert graph["nodes"] == [[10, 0], [0, 0], [20, 0]]
    assert [(e["from"], e["to"]) for e in graph["edges"]] == [(1, 0), (0, 1), (0, 2), (2, 0)]
    assert stats["dropped_nodes"] == 1


def test_one_way_ring_is_kept_whole():
    # One-way streets that form a ring: each node can reach every other one.
    roads = [
        road(0, [1, 2], [[0, 0], [10, 0]], oneway=True),
        road(1, [2, 3], [[10, 0], [10, 10]], oneway=True),
        road(2, [3, 1], [[10, 10], [0, 0]], oneway=True),
    ]
    graph, stats = build_graph(roads)
    assert len(graph["nodes"]) == 3 and len(graph["edges"]) == 3
    assert stats == {"components": 1, "dropped_nodes": 0}


def test_tie_keeps_the_part_with_the_first_node():
    roads = [
        road(0, [1, 2], [[0, 0], [10, 0]]),
        road(1, [8, 9], [[500, 500], [510, 500]]),  # the same size
    ]
    graph, stats = build_graph(roads)
    assert graph["nodes"] == [[0, 0], [10, 0]]
    assert stats == {"components": 2, "dropped_nodes": 2}


def test_strong_parts_split_at_a_one_way_exit():
    # The ring 0 -> 1 -> 2 -> 0 is one part. The exit 2 -> 3 has no way back.
    edges = [{"from": a, "to": b} for a, b in [(0, 1), (1, 2), (2, 0), (2, 3)]]
    label = strong_parts(4, edges)
    assert label[0] == label[1] == label[2] != label[3]


def test_strong_parts_handle_a_long_ring():
    # A ring this long would break a recursive search (Python stops at
    # about 1000 nested calls). The search uses its own stack instead.
    n = 5000
    edges = [{"from": i, "to": (i + 1) % n} for i in range(n)]
    assert len(set(strong_parts(n, edges))) == 1


def reaches_every_node(graph):
    """True when every node can reach every other node along the edges.

    It searches forward and backward from node 0. If both searches reach
    every node, any node can get to node 0 and then on to any other node.
    """
    n = len(graph["nodes"])
    if n == 0:
        return True
    for forward in (True, False):
        links = [[] for _ in range(n)]
        for e in graph["edges"]:
            a, b = (e["from"], e["to"]) if forward else (e["to"], e["from"])
            links[a].append(b)
        seen, todo = {0}, [0]
        while todo:
            for nxt in links[todo.pop()]:
                if nxt not in seen:
                    seen.add(nxt)
                    todo.append(nxt)
        if len(seen) != n:
            return False
    return True
