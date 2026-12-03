"""Build a directed road graph for AI drivers and police.

Nodes sit at intersections (an OSM node shared by two or more drivable
roads, or used twice by one road) and at road ends. Each road is cut into
edges between consecutive graph nodes. A two-way road gives one edge each
way. Small islands (parts not connected to the main network) are dropped.
"""

from __future__ import annotations

from collections import Counter

from .geometry import polyline_length


def build_graph(roads: list[dict]) -> tuple[dict, dict]:
    """roads must still carry their private '_nodes' lists.

    Returns (graph, stats). graph matches the map format v1 'graph' object.
    """
    drivable = [r for r in roads if r["drivable"] and len(r.get("_nodes", [])) >= 2]

    # How often each OSM node appears across drivable roads.
    use_count: Counter[int] = Counter()
    for road in drivable:
        use_count.update(road["_nodes"])

    node_index: dict[int, int] = {}
    nodes: list[list[float]] = []

    def graph_node(osm_node: int, point: list[float]) -> int:
        if osm_node not in node_index:
            node_index[osm_node] = len(nodes)
            nodes.append(point)
        return node_index[osm_node]

    edges: list[dict] = []
    for road in drivable:
        ids, points = road["_nodes"], road["points"]
        last = len(ids) - 1
        # A closed road (a roundabout) starts and ends at the same node.
        # Splitting it in the middle keeps it from becoming a zero-length edge.
        forced = {last // 2} if ids[0] == ids[last] and last >= 2 else set()
        start = 0
        for i in range(1, last + 1):
            if i != last and use_count[ids[i]] < 2 and i not in forced:
                continue
            a = graph_node(ids[start], points[start])
            b = graph_node(ids[i], points[i])
            length = round(polyline_length([tuple(p) for p in points[start:i + 1]]), 1)
            if a != b:
                edges.append({"from": a, "to": b, "length": length, "road": road["id"]})
                if not road["oneway"]:
                    edges.append({"from": b, "to": a, "length": length, "road": road["id"]})
            start = i

    graph, stats = _keep_largest_component(nodes, edges)
    return graph, stats


def _keep_largest_component(nodes: list[list[float]], edges: list[dict]) -> tuple[dict, dict]:
    """Keep the largest weakly connected component and renumber the nodes."""
    parent = list(range(len(nodes)))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for e in edges:
        ra, rb = find(e["from"]), find(e["to"])
        if ra != rb:
            parent[ra] = rb

    sizes = Counter(find(i) for i in range(len(nodes)))
    if not sizes:
        return {"nodes": [], "edges": []}, {"components": 0, "dropped_nodes": 0}
    main_root, _ = sizes.most_common(1)[0]

    new_index: dict[int, int] = {}
    kept_nodes: list[list[float]] = []
    for i, point in enumerate(nodes):
        if find(i) == main_root:
            new_index[i] = len(kept_nodes)
            kept_nodes.append(point)
    kept_edges = [
        {**e, "from": new_index[e["from"]], "to": new_index[e["to"]]}
        for e in edges
        if e["from"] in new_index
    ]
    stats = {"components": len(sizes), "dropped_nodes": len(nodes) - len(kept_nodes)}
    return {"nodes": kept_nodes, "edges": kept_edges}, stats
