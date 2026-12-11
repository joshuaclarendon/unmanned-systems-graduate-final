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
from apriltag_msgs.msg import AprilTagDetectionArray

from .course_map import ALTITUDE
from .mission_planner import MissionPlanner
from .tag_camera import pixel_to_enu

# ---- Tuning ----------------------------------------------------------------------------------
RATE_HZ = 10.0            # how often a new reference is published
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
        self.create_subscription(PoseStamped, "/april_tag/location", self.on_detections,
                                 10)
        self.ref_pub = self.create_publisher(Odometry, "/tracking/reference", 10)
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info("Planner ready. Waiting for pose.")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.poses.append((to_seconds(msg.header.stamp), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))

    def on_detections(self, msg):
        # if not self.poses or not msg.detections:
        #     return
        # det = msg.detections[0]                   # there is only one tag
        t = to_seconds(msg.header.stamp)
        # # pose closest in time to the image, so the drone's tilt matches the picture
        # pose = min(self.poses, key=lambda s: abs(s[0] - t))
        # tag = pixel_to_enu(det.centre.x, det.centre.y, pose[1], pose[2])
        if not self.planner.kf.started():
            self.get_logger().info(f"Tag first seen at ({msg.pose.position.x:.2f}, {msg.pose.position.y[1]:.2f})")
        self.planner.add_tag_fix(t, msg.pose.position.x, msg.pose.position.y[1][1])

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
