import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from apriltag_msgs.msg import AprilTagDetectionArray
from homework_demo.PID_controller import hypoteneuse
from homework_demo.rotations import rotation_matrix
from scipy.spatial.transform import Rotation as R

class Camera(Node):
    def __init__(self, dist_change, starting_rel_pos=[6,0]):
        super().__init__("april_tag_pos")
        self.previous_pos = None
        self.dist_change = dist_change
        self.starting_rel_pos = starting_rel_pos
        self.current_pos = None
        self.start_yet = False
        self.first_pos = True
        self.camera_pub = self.create_publisher(
                        PoseStamped, "/april_tag/location", 10)
        self.starting_pos = None
        self.curr_pos_sub = self.create_subscription(
                                PoseStamped, "/mavros/mavros/local_position/pose", self.start_position, qos_profile_sensor_data)
        self.camera_sub = self.create_subscription(
                        AprilTagDetectionArray, "/tag_detections", self.detection, 10)
    
    def start_position(self, message):
        if message is None:
            return
        if self.first_pos:
            self.first_pos = False
            self.starting_pos = [message.pose.position.x + self.starting_rel_pos[0], message.pose.position.y + self.starting_rel_pos[1]]
        r = R.from_quat([message.pose.orientation.x, message.pose.orientation.y, message.pose.orientation.z, message.pose.orientation.w])
        self.rot_mat = rotation_matrix(theta = r.as_euler()[0], x = message.pose.position.x, y = message.pose.position.y)
    
    def post_detection(self):
        new_message = PoseStamped()
        new_message.pose.position.x = self.current_pos[0]
        new_message.pose.position.y = self.current_pos[1]
        new_message.pose.position.z = 0.
        #self.get_logger().info("Position published!")
        self.camera_pub.publish(new_message)
    
    def detection(self, message):
        if message.detections == []:
            if self.start_yet: 
                #self.get_logger().info("Already started!")
                self.current_pos = self.previous_pos
            elif self.starting_pos is not None:
                #self.get_logger().info("Getting start position!")
                self.current_pos = self.starting_pos
                self.start_yet = True
            else:
                #self.get_logger().info("Nothing yet!")
                self.current_pos = None
        else:
            prospective_pos = self.rot_mat @ np.array([message.detections.centre.x, message.detections.centre.y])
            prospective_pos = prospective_pos[:-1]
            if self.previous_pos is None:
                self.current_pos = prospective_pos
            elif hypoteneuse(prospective_pos-self.previous_pos) > self.dist_change:
                self.current_pos = prospective_pos
            else:
                self.current_pos = self.previous_pos
        #self.get_logger().info(str(self.previous_pos))
        if self.current_pos == None:
            return
        else:
            self.previous_pos = self.current_pos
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