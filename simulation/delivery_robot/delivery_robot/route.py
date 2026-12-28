"""The Route agent's brain: the cheapest way along the paths, with A*. No ROS in here."""
import heapq
import math


def project(p, a, b):
    """Return the point on the line a-b that is nearest to p."""
    ax, ay, bx, by = *a, *b
    long2 = (bx - ax) ** 2 + (by - ay) ** 2
    t = max(0.0, min(1.0, ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / long2)) if long2 else 0.0
    return ax + t * (bx - ax), ay + t * (by - ay)


class Streets:
    """The paths and doors of street.yaml."""

    def __init__(self, street):
        self.nodes = {name: tuple(p) for name, p in street['nodes'].items()}
        self.edges = {frozenset((a, b)): math.dist(self.nodes[a], self.nodes[b]) + extra
                      for a, b, extra in street['paths']}

    def nearest_edge(self, place):
        """Return the path (two names) that this place is on."""
        return min(self.edges, key=lambda e: math.dist(place, project(place, *(self.nodes[n] for n in sorted(e)))))

    def find(self, start, goal, blocked=()):
        """
        Return (points, names) from a place (x, y) to a named point, or (None, None).

        blocked holds (path, end): this path can't be used, and from the path itself you can't get to
        this end, because the thing in the way is on that side.
        """
        shut = {edge for edge, _ in blocked}
        here = self.nearest_edge(start)
        queue, best = [], {}
        for end in here:
            if (here, end) not in blocked:
                heapq.heappush(queue, (math.dist(start, self.nodes[end]) + self.guess(end, goal),
                                       math.dist(start, self.nodes[end]), end, [end]))
        while queue:
            _, cost, name, way = heapq.heappop(queue)
            if name == goal:
                points = [tuple(start)] + [self.nodes[n] for n in way]
                if len(points) > 1 and math.dist(points[0], points[1]) < 0.05:
                    points.pop(0)
                return points, way
            if best.get(name, math.inf) <= cost:
                continue
            best[name] = cost
            for edge, length in self.edges.items():
                if name in edge and edge not in shut:
                    (other,) = edge - {name}
                    heapq.heappush(queue, (cost + length + self.guess(other, goal), cost + length, other, way + [other]))
        return None, None

    def way_ahead(self, place, names):
        """Return (path, end): the path that this place is on, and the end that the route leads to."""
        edge = self.nearest_edge(place)
        on_route = [n for n in names if n in edge]
        return edge, on_route[-1] if on_route else names[0]

    def guess(self, name, goal):
        return math.dist(self.nodes[name], self.nodes[goal])
