"""Build mission routes from directed, observable travel legs between poses."""

from interfaces import NORTH, SOUTH
from navigation import validate_route_steps


def build_mission_routes(plan, legs):
    """Compile EventNavigation routes for every reachable Mission transition.

    Mission starts at plan.home. Each (source, target) in legs identifies two
    poses with agreed headings. The final marker of a leg must establish the
    target pose, including when it becomes an intermediate checkpoint.

    Use a direct leg when available. Otherwise minimize the number of legs,
    breaking ties by pose ID. Missing coverage raises before any I/O.
    """
    if not hasattr(legs, "items"):
        raise ValueError("legs must map (source, target) pose pairs to steps")
    graph = {}
    for pair, steps in legs.items():
        if (not isinstance(pair, tuple) or len(pair) != 2
                or any(not isinstance(pose, str) or not pose for pose in pair)):
            raise ValueError("leg keys must be pairs of non-empty pose IDs")
        source, target = pair
        graph.setdefault(source, {})[target] = validate_route_steps(steps)

    routes = {}
    for source, target in _mission_transitions(plan):
        key = (source, target)
        if source != target and key not in routes:
            routes[key] = validate_route_steps(_shortest_steps(graph, source, target))
    return routes


def _mission_transitions(plan):
    # The number of deliveries can differ at the same pose after earlier skips.
    ready = {(plan.home, 0)}
    for pickup in plan.pickups:
        next_ready = set()
        depots = (plan.depot_for(pickup, NORTH), plan.depot_for(pickup, SOUTH))
        for source, completed in sorted(ready):
            yield source, pickup
            next_ready.add((pickup, completed))  # Empty or unclassified.
            for depot in depots:
                yield pickup, depot
                if completed + 1 >= plan.max_deliveries:
                    yield depot, plan.home
                else:
                    next_ready.add((depot, completed + 1))
        ready = next_ready
    for source, _ in sorted(ready):
        yield source, plan.home


def _shortest_steps(graph, source, target):
    if source in graph and target in graph[source]:
        return graph[source][target]

    # A parent per visited pose avoids copying entire paths into the queue.
    previous = {source: None}
    pending = [source]
    head = 0
    while head < len(pending) and target not in previous:
        current = pending[head]
        head += 1
        for neighbor in sorted(graph.get(current, ())):
            if neighbor not in previous:
                previous[neighbor] = current
                pending.append(neighbor)
    if target not in previous:
        raise ValueError("no symbolic route from %s to %s" % (source, target))

    path = []
    while target != source:
        parent = previous[target]
        path.append(graph[parent][target])
        target = parent
    return tuple(step for leg in reversed(path) for step in leg)
