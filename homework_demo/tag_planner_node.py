"""ROS 2 node: wraps the path planner (mission_planner.py) for ROS.

Turns each tag detection into a ground position (tag_camera.py) and feeds it to the planner,
then publishes the planner's output every cycle. All planning logic is in mission_planner.py.

Subscribes  /mavros/local_position/pose   geometry_msgs/PoseStamped
            /tag_detections               apriltag_msgs/AprilTagDetectionArray
Publishes   /tracking/reference           nav_msgs/Odometry
              pose.position  = point to fly to (east, north, altitude)
              twist.linear   = feedforward velocity (east, north)
              child_frame_id = phase (ROUTE / HOLD / TRACK), for debugging
"""
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from .course_map import ALTITUDE
from .mission_planner import MissionPlanner
from .tag_camera import pixel_to_enu

try:
    from apriltag_msgs.msg import AprilTagDetectionArray
except ImportError:  # only available inside the course container
    AprilTagDetectionArray = None

# ---- Tuning ----------------------------------------------------------------------------------
TAG_ID = 0                # AprilTag id to follow
RATE_HZ = 10.0            # how often a new reference is published
POSE_MATCH_S = 0.1        # s, use the pose taken closest to the image time if within this
# ---------------------------------------------------------------------------------------------


def to_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class TagPlanner(Node):
    def __init__(self):
        super().__init__("tag_planner")
        self.planner = MissionPlanner()
        self.poses = deque(maxlen=50)     # recent (time, position, quaternion)
        self.phase = self.planner.phase

        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self.on_pose,
                                 qos_profile_sensor_data)
        if AprilTagDetectionArray is not None:
            self.create_subscription(AprilTagDetectionArray, "/tag_detections", self.on_detections,
                                     qos_profile_sensor_data)
        else:
            self.get_logger().error("apriltag_msgs not found: no tag detections")
        self.ref_pub = self.create_publisher(Odometry, "/tracking/reference", 10)
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info("Planner ready. Waiting for pose.")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.poses.append((to_seconds(msg.header.stamp), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))

    def on_detections(self, msg):
        if not self.poses:
            return
        t = to_seconds(msg.header.stamp)
        if abs(t - self.now()) > 1.0:             # image clock doesn't match ours: use arrival time
            t = self.now()
        for det in msg.detections:
            if det.id != TAG_ID:
                continue
            # pose closest in time to the image, so the drone's tilt matches the picture
            pose = min(self.poses, key=lambda s: abs(s[0] - t))
            if abs(pose[0] - t) > POSE_MATCH_S:
                pose = self.poses[-1]
            tag = pixel_to_enu(det.centre.x, det.centre.y, pose[1], pose[2])
            if tag is not None:
                if not self.planner.kf.started():
                    self.get_logger().info(f"Tag first seen at ({tag[0]:.2f}, {tag[1]:.2f})")
                self.planner.add_tag_fix(t, tag[0], tag[1])

    def tick(self):
        if not self.poses:
            return
        drone = self.poses[-1][1][:2]
        target, feedforward = self.planner.step(self.now(), drone)
        if self.planner.phase != self.phase:
            self.get_logger().info(f"{self.phase} -> {self.planner.phase}")
            self.phase = self.planner.phase

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.child_frame_id = self.phase
        msg.pose.pose.position.x = target[0]
        msg.pose.pose.position.y = target[1]
        msg.pose.pose.position.z = ALTITUDE
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = feedforward[0]
        msg.twist.twist.linear.y = feedforward[1]
        self.ref_pub.publish(msg)


def main():
    rclpy.init()
    node = TagPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
