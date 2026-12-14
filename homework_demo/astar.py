"""A* path planning on a grid over the course, plus picking the next point to fly to."""
import heapq
import math

from .course_map import is_safe, segment_is_safe

# Tuning
CELL = 0.2                    # m, grid resolution
EAST_RANGE = (-7.0, 7.0)      # m, area covered by the grid (the course bounds)
NORTH_RANGE = (-4.0, 16.0)
LOOKAHEAD_CELLS = 10          # how far along the path to look for a point the drone can fly
                              # straight to


MOVES = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]


class GridPlanner:
    def __init__(self):
        self.nx = round((EAST_RANGE[1] - EAST_RANGE[0]) / CELL) + 1
        self.ny = round((NORTH_RANGE[1] - NORTH_RANGE[0]) / CELL) + 1
        self.free = {(i, j) for i in range(self.nx) for j in range(self.ny)
                     if is_safe(self.cell_to_xy((i, j)))}

    # -- grid <-> metres --
    def cell_to_xy(self, c):
        return (EAST_RANGE[0] + c[0] * CELL, NORTH_RANGE[0] + c[1] * CELL)

    def xy_to_cell(self, p):
        i = round((p[0] - EAST_RANGE[0]) / CELL)
        j = round((p[1] - NORTH_RANGE[0]) / CELL)
        return (min(max(i, 0), self.nx - 1), min(max(j, 0), self.ny - 1))

    def nearest_free_cell(self, p):
        """The free cell closest to point p (p itself may be inside an obstacle's keep-out)."""
        c = self.xy_to_cell(p)
        if c in self.free:
            return c
        return min(self.free, key=lambda f: (f[0] - c[0]) ** 2 + (f[1] - c[1]) ** 2)

    # -- A* --
    def plan(self, start_xy, goal_xy):
        """Shortest path of free cells from start to goal, as a list of (east, north) points.
        Returns [] if there is no path."""
        start = self.nearest_free_cell(start_xy)
        goal = self.nearest_free_cell(goal_xy)
        #print(str(goal))
        def h(c):                                   # heuristic: straight-line distance to goal
            return CELL * math.hypot(c[0] - goal[0], c[1] - goal[1])

        open_list = [(h(start), start)]             # (cost so far + heuristic, cell)
        cost = {start: 0.0}
        parent = {start: None}
        while open_list:
            _, c = heapq.heappop(open_list)
            if c == goal:
                break
            for di, dj in MOVES:
                n = (c[0] + di, c[1] + dj)
                if n not in self.free:
                    continue
                if di and dj and ((c[0] + di, c[1]) not in self.free or (c[0], c[1] + dj) not in self.free):
                    continue                        # don't cut a corner diagonally
                new_cost = cost[c] + CELL * math.hypot(di, dj)
                if new_cost < cost.get(n, math.inf):
                    cost[n] = new_cost
                    parent[n] = c
                    heapq.heappush(open_list, (new_cost + h(n), n))
        if goal not in parent:
            return []

        path = []
        c = goal
        while c is not None:                        # walk back from the goal to the start
            path.append(self.cell_to_xy(c))
            c = parent[c]
        return path[::-1]


def next_point(path, drone_xy):
    """Point to fly to: the farthest path point (up to LOOKAHEAD_CELLS ahead) the drone can reach
    in a straight safe line. This smooths the grid's zig-zags without cutting corners."""
    if not path:
        return None
    k0 = min(range(len(path)), key=lambda k: math.dist(path[k], drone_xy))   # nearest path point
    # If the drone has drifted into a keep-out zone, no line from it is "safe": check the
    # lines from the nearest path point instead.
    start = drone_xy if is_safe(drone_xy) else path[k0]
    best = path[min(k0 + 1, len(path) - 1)]
    for p in path[k0 + 1:k0 + 1 + LOOKAHEAD_CELLS]:
        if not segment_is_safe(start, p):
            break
        best = p
    return best
