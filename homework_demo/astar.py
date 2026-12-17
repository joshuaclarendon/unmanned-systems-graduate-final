"""A* path planning on an 8-connected grid, plus choosing the next lookahead point.

Uses a Node object, integer dictionary keys, separate `visited` / `unvisited`
dictionaries, `min(..., key=...)` selection, nested neighbor loops, and
parent-index backtracking.
"""
import math

from .course_map import is_safe, segment_is_safe

# Tuning
CELL = 0.2                    # m, grid resolution
EAST_RANGE = (-7.0, 7.0)      # m, East bounds of the grid
NORTH_RANGE = (-4.0, 16.0)    # m, North bounds of the grid
LOOKAHEAD_CELLS = 10          # how far ahead along the path to look for a straight safe line


class Node:
    def __init__(self, x, y, cost, parent):
        self.x = x            # East (m)
        self.y = y            # North (m)
        self.cost = cost      # distance traveled from the start to this node (m)
        self.parent = parent  # integer index of the previous node (-1 for start)


def calc_node_index(col, row, num_cols):
    """Convert a 2D grid cell (col, row) into a single unique integer key."""
    return row * num_cols + col


def euclidean_heuristic(p1, p2):
    """Straight-line distance between two (east, north) points in meters."""
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


class GridPlanner:
    def __init__(self):
        self.xmin = EAST_RANGE[0]
        self.xmax = EAST_RANGE[1]
        self.ymin = NORTH_RANGE[0]
        self.ymax = NORTH_RANGE[1]

        self.nx = int(round((self.xmax - self.xmin) / CELL)) + 1
        self.ny = int(round((self.ymax - self.ymin) / CELL)) + 1

        # Precompute all safe grid cells once: dictionary mapping node_id -> (east, north)
        self.free_cells = {}
        for col in range(self.nx):
            for row in range(self.ny):
                point = self.cell_to_xy(col, row)
                if is_safe(point):
                    node_id = calc_node_index(col, row, self.nx)
                    self.free_cells[node_id] = point

    # -- grid <-> meters --
    def cell_to_xy(self, col, row):
        east = self.xmin + col * CELL
        north = self.ymin + row * CELL
        return (east, north)

    def xy_to_cell(self, point):
        col = int(round((point[0] - self.xmin) / CELL))
        row = int(round((point[1] - self.ymin) / CELL))

        # Clamp to stay inside the grid boundaries
        col = min(max(col, 0), self.nx - 1)
        row = min(max(row, 0), self.ny - 1)
        return (col, row)

    def nearest_free_cell(self, point):
        """Return (node_id, (east, north)) for the safe grid cell closest to `point`.
        Needed because the tag (or a drifted drone) may lie inside an obstacle's keep-out.
        """
        col, row = self.xy_to_cell(point)
        node_id = calc_node_index(col, row, self.nx)
        if node_id in self.free_cells:
            return node_id, self.free_cells[node_id]

        # Otherwise scan all safe cells and pick the closest one
        best_id = None
        best_dist = math.inf
        for free_id, free_point in self.free_cells.items():
            dist = euclidean_heuristic(point, free_point)
            if dist < best_dist:
                best_dist = dist
                best_id = free_id

        return best_id, self.free_cells[best_id]

    # -- A* --
    def plan(self, start_xy, goal_xy):
        """Shortest safe path from start_xy to goal_xy as a list of (east, north) points.
        Returns [] if no path exists.
        """
        visited = {}
        unvisited = {}

        # Snap start and goal to their nearest safe grid cells
        start_id, start_point = self.nearest_free_cell(start_xy)
        goal_id, goal_point = self.nearest_free_cell(goal_xy)

        start_node = Node(start_point[0], start_point[1], 0.0, -1)
        unvisited[start_id] = start_node

        # Cache heuristic values per node index so we don't recompute them
        h = {}

        def priority(index):
            if index not in h:
                n = unvisited[index]
                h[index] = euclidean_heuristic((n.x, n.y), goal_point)
            return unvisited[index].cost + h[index]

        while unvisited and goal_id not in visited:
            # Pick the unvisited node with the lowest (cost-so-far + heuristic)
            current_id = min(unvisited, key=priority)
            current_node = unvisited[current_id]

            visited[current_id] = current_node
            del unvisited[current_id]

            if current_id == goal_id:
                break

            # Recover the current cell's (col, row) from its integer index
            current_row = current_id // self.nx
            current_col = current_id % self.nx

            # Check all 8 neighboring grid cells
            for d_col in [-1, 0, 1]:
                for d_row in [-1, 0, 1]:
                    if d_col == 0 and d_row == 0:
                        continue

                    neighbor_col = current_col + d_col
                    neighbor_row = current_row + d_row

                    # Reject neighbors outside the grid bounds
                    if neighbor_col < 0 or neighbor_col >= self.nx:
                        continue
                    if neighbor_row < 0 or neighbor_row >= self.ny:
                        continue

                    candidate_id = calc_node_index(neighbor_col, neighbor_row, self.nx)

                    # Reject neighbors inside an obstacle's keep-out zone
                    if candidate_id not in self.free_cells:
                        continue

                    # Reject diagonal moves that would clip an obstacle corner
                    if d_col != 0 and d_row != 0:
                        side_a = calc_node_index(neighbor_col, current_row, self.nx)
                        side_b = calc_node_index(current_col, neighbor_row, self.nx)
                        if side_a not in self.free_cells or side_b not in self.free_cells:
                            continue

                    if candidate_id in visited:
                        continue

                    neighbor_x, neighbor_y = self.free_cells[candidate_id]
                    step_cost = CELL * math.hypot(d_col, d_row)
                    candidate = Node(neighbor_x, neighbor_y,
                                     current_node.cost + step_cost, current_id)

                    if candidate_id not in unvisited:
                        unvisited[candidate_id] = candidate
                    elif candidate.cost < unvisited[candidate_id].cost:
                        unvisited[candidate_id] = candidate

        if goal_id not in visited:
            return []

        # Walk backward from the goal through parent indices
        path = []
        current_id = goal_id
        while current_id != -1:
            current_node = visited[current_id]
            path.append((current_node.x, current_node.y))
            current_id = current_node.parent

        path.reverse()
        return path


def next_point(path, drone_xy):
    """Pick the farthest point along `path` (up to LOOKAHEAD_CELLS ahead) that the drone
    can fly straight to safely. Smooths grid zig-zags without cutting corners.
    """
    if not path:
        return None

    # Find the index k0 of the path point closest to the drone
    k0 = 0
    best_dist = math.inf
    for k in range(len(path)):
        dist = math.dist(path[k], drone_xy)
        if dist < best_dist:
            best_dist = dist
            k0 = k

    # If the drone drifted into a keep-out zone, check straight lines from path[k0]
    # instead of drone_xy (otherwise every line starting at drone_xy fails is_safe).
    if is_safe(drone_xy):
        start = drone_xy
    else:
        start = path[k0]

    # Default to the very next waypoint after k0
    next_index = min(k0 + 1, len(path) - 1)
    best = path[next_index]

    # Try looking further ahead along the path as long as the straight line stays safe
    end_index = min(k0 + 1 + LOOKAHEAD_CELLS, len(path))
    for k in range(k0 + 1, end_index):
        candidate_point = path[k]
        if not segment_is_safe(start, candidate_point):
            break
        best = candidate_point

    return best
