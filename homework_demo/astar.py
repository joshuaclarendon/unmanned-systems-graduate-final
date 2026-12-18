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
    
    def heading(self, x1, x2, y1, y2):
        """Finds the heading of the path between two points.
        
            Args:
                x1 (float): Eastward position 1.
                y1 (float): Northward position 1.
                x2 (float): Eastward position 2.
                y2 (float): Northward position 2.
        
            Returns:
                (float): Path heading (rad).
            """
        return math.atan2(y1-y2,x1-x2)
    
    def simplify_waypoints(self, path):
        """Removes redundant waypoints from a path. Primarily for plotting purposes.

        Args:
            x_waypoints (list): List of waypoints eastward coordinates.
            y_waypoints (list): List of waypoints northward coordinates.

        Returns:
            x_reduced, y_reduced (list): Lists of the reduced waypoints.
        """
    # Initialize loop variables.
        reduced_path = [path[0]]
        step_curr = path[0]
        step_temp = path[1]
        current_heading = self.heading(step_curr[0], step_temp[0], step_curr[1], step_temp[1])
        i = 2
        # Iterates over every waypoint.
        while i < len(path):
            step_temp = path[i]
            temp_heading = self.heading(step_curr[0], step_temp[0], step_curr[1], step_temp[1])
            # If a waypoint deviates off of the current heading, it is deemed 'necessary'
            # and added to the reduced waypoint lists.
            if temp_heading != current_heading or i == len(path)-1:
                current_heading = self.heading(path[i-1][0], step_temp[0], path[i-1][1], step_temp[1])
                step_curr = step_temp
                reduced_path.append(path[i-1])
            i = i+1
        reduced_path.append(path[len(path)-1])
        return reduced_path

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
        if len(path) > 3:
            path = self.simplify_waypoints(path[::-1])
        else:
            path = path[::-1]
        return path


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
