"""
Copied from webots_lab/maps/graduate.json 
"""
import math

# Tuning
HANDOFF = (0.0, 6.0)          # m, where the tag waits (east, north)
ALTITUDE = 2.0                # m, flight altitude
FOOTPRINT_RADIUS = 0.35       # m, drone size (from the map file)
REQUIRED_CLEARANCE = 0.25     # m, required gap between the footprint and any obstacle (graded)
SAFETY_MARGIN = 0.05          # m, our extra buffer on top of the required clearance

KEEP_OUT = FOOTPRINT_RADIUS + REQUIRED_CLEARANCE + SAFETY_MARGIN # total amount of margin we need

# Obstacles as (centre east, centre north, size east, size north). All are 3 m tall, so the
# drone at 2 m must go around them, and they block the camera's view of the tag behind them.
OBSTACLES = [
    (0.0, 2.5, 1.5, 0.7),
    (-2.0, 4.3, 1.0, 1.0),
    (-3.5, 1.5, 1.4, 0.9),
    (0.0, 9.0, 1.3, 1.1),
    (-2.5, 10.6, 1.0, 1.2),
    (3.2, 8.5, 0.9, 0.8),
]

RECTS = [(ce - se / 2, ce + se / 2, cn - sn / 2, cn + sn / 2) for ce, cn, se, sn in OBSTACLES] # convert to rectangles because monkey brain


def distance_to_obstacles(p):
    """Distance from point p = (east, north) to the nearest obstacle edge (0 inside one)."""
    best = math.inf
    for e0, e1, n0, n1 in RECTS:
        de = max(e0 - p[0], 0.0, p[0] - e1) # returning the highest value gives us our distance and direction
        dn = max(n0 - p[1], 0.0, p[1] - n1)
        best = min(best, math.hypot(de, dn)) # running minimum so we keep track of the closest distance
    return best

def is_safe(p):
    return distance_to_obstacles(p) >= KEEP_OUT  # return true (safe) if we have enough margin

def segment_is_safe(a, b, step=0.05):
    n = max(1, math.ceil(math.dist(a, b) / step)) # distance between points, divided into steps so we can check each point along the path
    for k in range(n + 1):
        frac = k / n                              # use this to step through each of the points
        east  = a[0] + (b[0] - a[0]) * frac       # section k along the segment
        north = a[1] + (b[1] - a[1]) * frac
        if not is_safe((east, north)):            # check is_safe every point along the segment
            return False
    return True
