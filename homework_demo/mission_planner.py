"""Path planner for the whole mission

  ROUTE  fly the A* path from takeoff to the handoff point
  HOLD   hover at the handoff until the tag is seen
  TRACK  follow the tag:
           tag in view and a straight safe line to it -> fly to the tag's estimated position,
                                                         with its estimated velocity as feedforward
           otherwise (tag hidden or an obstacle in between) -> A* around to where the
                                                         Kalman filter predicts the tag will be

Use:
    planner = MissionPlanner()
    planner.add_tag_fix(t, east, north)               # each time the tag is detected (ENU, m)
    target, feedforward = planner.step(t, drone_xy)   # every control cycle (e.g. 10 Hz)
target is the point to fly to (east, north) and feedforward is a velocity (east, north) for the
controller. planner.phase says which phase it is in.
"""
import math

import numpy as np

from .astar import GridPlanner, next_point
from .course_map import HANDOFF, segment_is_safe
from .tag_kalman import TagKalmanFilter

# Tuning 
HANDOFF_RADIUS = 0.25     # m, ROUTE ends when the drone is this close to the handoff
IN_VIEW_S = 0.5           # s, the tag counts as "in view" if it was detected this recently
REPLAN_S = 0.5            # s, how often A* is rerun while going around an obstacle
FEEDFORWARD_GAIN = 1.0    # times the tag's estimated velocity sent as feedforward (0 = none)
STOPPED_SPEED = 0.06      # m/s, below this the tag counts as stopped: no feedforward
DETOUR_LEAD_S = 2.0       # s, while going around an obstacle, aim at where the tag will be this
                          # far in the future (0 = aim at where it is now)
AHEAD_S = 1.0             # s, stop flying straight at the tag if it will be inside an
                          # obstacle's keep-out this soon (lets the drone slow down in time)
# 


class MissionPlanner:
    def __init__(self):
        self.grid = GridPlanner()
        self.kf = TagKalmanFilter()
        self.phase = "ROUTE"
        self.path = []                    # current A* path, list of (east, north)
        self.next_replan = 0.0

    def add_tag_fix(self, t, east, north):
        """The tag was seen at (east, north) at time t (seconds)."""
        self.kf.add_fix(t, east, north)

    def follow_path_to(self, drone, goal, t):
        """Next point along an A* path from the drone to goal (replanned every REPLAN_S)."""
        if t >= self.next_replan or not self.path:
            self.path = self.grid.plan(drone, goal)
            self.next_replan = t + REPLAN_S
        return next_point(self.path, drone) or drone

    def step(self, t, drone):
        """Where to fly now. drone = (east, north). Returns (target, feedforward)."""
        drone = (float(drone[0]), float(drone[1]))
        tag_in_view = self.kf.started() and t - self.kf.t < IN_VIEW_S
        target, feedforward = drone, (0.0, 0.0)
        tag, tag_vel = self.kf.estimate(t)
        tag_soon = tag + AHEAD_S * tag_vel
        if tag_in_view and segment_is_safe(drone, tag) and segment_is_safe(tag, tag_soon):
            target = tag                                   # straight to the tag
            if np.linalg.norm(tag_vel) > STOPPED_SPEED:
                feedforward = FEEDFORWARD_GAIN * tag_vel
            self.path = []
        else:
            goal = tag + DETOUR_LEAD_S * tag_vel
            target = self.follow_path_to(drone, goal, t)   # around the obstacle

        # if self.phase == "ROUTE":
        #     if not self.path:
        #         self.path = self.grid.plan(drone, HANDOFF)
        #     target = next_point(self.path, drone) or HANDOFF
        #     if math.dist(drone, HANDOFF) < HANDOFF_RADIUS:
        #         self.phase = "HOLD"

        # if self.phase == "HOLD":
        #     target = HANDOFF
        #     if tag_in_view:
        #         self.phase = "TRACK"

        # if self.phase == "TRACK":
        #     tag, tag_vel = self.kf.estimate(t)
        #     tag_soon = tag + AHEAD_S * tag_vel
        #     if tag_in_view and segment_is_safe(drone, tag) and segment_is_safe(tag, tag_soon):
        #         target = tag                                   # straight to the tag
        #         if np.linalg.norm(tag_vel) > STOPPED_SPEED:
        #             feedforward = FEEDFORWARD_GAIN * tag_vel
        #         self.path = []
        #     else:
        #         goal = tag + DETOUR_LEAD_S * tag_vel
        #         target = self.follow_path_to(drone, goal, t)   # around the obstacle

        return (float(target[0]), float(target[1])), (float(feedforward[0]), float(feedforward[1]))
