import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from apriltag_msgs.msg import AprilTagDetectionArray
from scipy.spatial.transform import Rotation as R
from homework_demo.tag_camera import pixel_to_enu

def hypoteneuse(error):
    return (error[0]**2 + error[1]**2)**0.5

class Camera(Node):
    def __init__(self, dist_change, starting_rel_pos=[0.,6.]):
        super().__init__("april_tag_pos")
        self.previous_pos = None
        self.dist_change = dist_change
        self.starting_rel_pos = starting_rel_pos
        self.current_pos = None
        self.first_detection = False
        self.first_pos = True
        self.drone_pos = None
        self.drone_quat = None
        self.camera_pub = self.create_publisher(
                        PoseStamped, "/april_tag/location", 10)
        self.curr_time = None
        self.starting_pos = None
        self.curr_pos_sub = self.create_subscription(
                                PoseStamped, "/mavros/mavros/local_position/pose", self.start_position, qos_profile_sensor_data)
        self.camera_sub = self.create_subscription(
                        AprilTagDetectionArray, "/tag_detections", self.detection, 10)
    
    def start_position(self, message):
        if message is None:
            return
        self.drone_pos = np.array([message.pose.position.x, message.pose.position.y, message.pose.position.z])
        self.drone_quat = np.array([message.pose.orientation.x, message.pose.orientation.y, message.pose.orientation.z, message.pose.orientation.w])
        if self.first_pos:
            self.first_pos = False
            self.starting_pos = [self.starting_rel_pos[0], self.starting_rel_pos[1]]
    
    def post_detection(self):
        new_message = PoseStamped()
        if self.current_pos is not None:
            if self.curr_time is not None:
                new_message.header.stamp = self.curr_time
            new_message.pose.position.x = self.current_pos[0]
            new_message.pose.position.y = self.current_pos[1]
            new_message.pose.position.z = 0.
            self.camera_pub.publish(new_message)
    
    def detection(self, message):
        #self.get_logger().info(str(message.detections))
        if message.detections == []:
            if not self.first_detection: 
                self.get_logger().info("Already started!")
                self.current_pos = self.starting_pos
            else:
                self.get_logger().info("Nothing yet!")
                self.current_pos = None
        else:
            instance = message.detections[0]
            prospective_pos = pixel_to_enu(u = instance.centre.x, v = instance.centre.y, drone_pos = self.drone_pos, drone_quat = self.drone_quat)
            prospective_time = message.header.stamp
            self.first_detection = True
            if self.previous_pos is None or hypoteneuse(prospective_pos-self.previous_pos) > self.dist_change:
                self.current_pos = prospective_pos
                self.curr_time = prospective_time
                self.get_logger().info(f"Tag last seen at ({self.current_pos[0]:.2f}, {self.current_pos[1]:.2f})")
            else:
                self.current_pos = self.previous_pos
                self.curr_time = self.prev_time
                self.get_logger().info(f"Tag hasn't moved from ({self.current_pos[0]:.2f}, {self.current_pos[1]:.2f})")
        
        self.previous_pos = self.current_pos
        self.prev_time = self.curr_time
        self.post_detection()


def run_camera_detector(dist_change):
    rclpy.init()
    node = Camera(dist_change=dist_change)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()