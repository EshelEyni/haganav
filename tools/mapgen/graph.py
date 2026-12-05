"""Build a directed road graph for AI drivers and police.

Nodes sit at intersections (an OSM node shared by two or more drivable
roads, or used twice by one road) and at road ends. Each road is cut into
edges between consecutive graph nodes. A two-way road gives one edge each
way.

Only the largest strongly connected part is kept. In it, a car can drive
from every node to every other node. So small islands are dropped, and so
are one-way traps: a one-way dead end that a car could drive into but never
leave, or a one-way start that no car could ever reach.
"""

from __future__ import annotations

from collections import Counter

from .geometry import polyline_length


def build_graph(roads: list[dict]) -> tuple[dict, dict]:
    """roads must still carry their private '_nodes' lists.

    Returns (graph, stats). graph matches the map format's 'graph' object.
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

    def add_edges(road: dict, a: int, b: int, piece: list[list[float]]) -> None:
        """Add the edge a -> b along the points in piece, and b -> a on a two-way road."""
        length = round(polyline_length([tuple(p) for p in piece]), 1)
        edges.append({"from": a, "to": b, "length": length, "road": road["id"]})
        if not road["oneway"]:
            edges.append({"from": b, "to": a, "length": length, "road": road["id"]})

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
            if a != b:
                add_edges(road, a, b, points[start:i + 1])
            elif i - start >= 2:
                # This piece leaves a node and comes back to it: the road
                # crosses itself. One edge from a node back to itself tells a
                # driver nothing, so split the piece in its middle, like a
                # closed road. Then the loop stays as two real edges.
                middle = (start + i) // 2
                m = graph_node(ids[middle], points[middle])
                add_edges(road, a, m, points[start:middle + 1])
                add_edges(road, m, b, points[middle:i + 1])
            start = i

    graph, stats = _keep_largest_strong_part(nodes, edges)
    return graph, stats


def strong_parts(node_count: int, edges: list[dict]) -> list[int]:
    """Label each node with its strongly connected part.

    Two nodes are in the same part when each one can reach the other along
    the edges. Returns one label per node. This is Kosaraju's algorithm.
    """
    out_links: list[list[int]] = [[] for _ in range(node_count)]
    in_links: list[list[int]] = [[] for _ in range(node_count)]
    for e in edges:
        out_links[e["from"]].append(e["to"])
        in_links[e["to"]].append(e["from"])

    # Pass 1: a depth-first search along the edges. A node goes into
    # 'finished' once the search has left all of its out-edges behind.
    # An explicit stack replaces recursion. A city has thousands of nodes,
    # and deep recursion would hit Python's recursion limit.
    finished: list[int] = []
    seen = [False] * node_count
    for root in range(node_count):
        if seen[root]:
            continue
        seen[root] = True
        stack = [(root, iter(out_links[root]))]
        while stack:
            node, links = stack[-1]
            for nxt in links:
                if not seen[nxt]:
                    seen[nxt] = True
                    stack.append((nxt, iter(out_links[nxt])))
                    break
            else:  # no unseen node is left after this one
                stack.pop()
                finished.append(node)

    # Pass 2: walk the edges backwards, starting from the node that finished
    # last. Each backward search reaches exactly one new strong part.
    label = [-1] * node_count
    parts = 0
    for root in reversed(finished):
        if label[root] != -1:
            continue
        label[root] = parts
        todo = [root]
        while todo:
            node = todo.pop()
            for prev in in_links[node]:
                if label[prev] == -1:
                    label[prev] = parts
                    todo.append(prev)
        parts += 1
    return label


def _keep_largest_strong_part(nodes: list[list[float]], edges: list[dict]) -> tuple[dict, dict]:
    """Keep the largest strongly connected part and renumber the nodes.

    Kept nodes keep their order, and so do kept edges.
    """
    label = strong_parts(len(nodes), edges)
    sizes = Counter(label)
    if not sizes:
        return {"nodes": [], "edges": []}, {"components": 0, "dropped_nodes": 0}
    # The biggest part wins. On a tie, the part with the lowest node index
    # wins, so the result is the same on every run.
    first_node: dict[int, int] = {}
    for i, part in enumerate(label):
        first_node.setdefault(part, i)
    main_part = max(sizes, key=lambda part: (sizes[part], -first_node[part]))

    new_index: dict[int, int] = {}
    kept_nodes: list[list[float]] = []
    for i, point in enumerate(nodes):
        if label[i] == main_part:
            new_index[i] = len(kept_nodes)
            kept_nodes.append(point)
    # An edge is kept only when both of its ends are kept. An edge from the
    # kept part into a dropped trap would lead a car out of the graph.
    kept_edges = [
        {**e, "from": new_index[e["from"]], "to": new_index[e["to"]]}
        for e in edges
        if e["from"] in new_index and e["to"] in new_index
    ]
    stats = {"components": len(sizes), "dropped_nodes": len(nodes) - len(kept_nodes)}
    return {"nodes": kept_nodes, "edges": kept_edges}, stats
