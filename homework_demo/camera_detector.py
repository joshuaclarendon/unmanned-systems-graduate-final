import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from apriltag_msgs.msg import AprilTagDetectionArray
from homework_demo.tag_camera import pixel_to_enu

def hypoteneuse(error)->float:
    """Calculates euler distance using the position error between two points

    Args:
        error (List): Position error between two points

    Returns:
        float: Euler's distance
    """
    return (error[0]**2 + error[1]**2)**0.5

class Camera(Node):
    """ROS2 Node Camera receives copter position from MAVROS and desired waypoint
    from the April Tag camera and calculates and publishes the real world position
    of any april tag's within view of the camera."""
    def __init__(self, min_change: float, starting_rel_pos=[0.,6.]):
        """Initialize Camera Node.

        Args:
            min_change (float): Minimum distance change of the April Tag for the node
            to update the April Tag position.
            starting_rel_pos (list, optional): Known starting position of April Tag
            in case it starts out of view of the camera. Defaults to [0.,6.].
        """
        
        # Initialize camera variables
        super().__init__("april_tag_pos")
        self.min_change = min_change
        self.starting_rel_pos = starting_rel_pos
        
        # Initialize subscription and publishing data as None or 0
        self.previous_pos = None
        self.current_pos = None
        self.first_detection = False
        self.first_first_detection = True
        self.first_pos = True
        self.drone_pos = None
        self.drone_quat = None
        self.curr_time = None
        self.starting_pos = None
        self.tag_in_view = True
        self.tag_has_moved = True
        self.tag_hasnt_moved = True
        
        # Initial message to terminal that Node has been started
        self.get_logger().info("April Tag camera ready. Waiting for first view.")
        
        # Initialize position and april tag camera subscription, and april tag position publisher
        self.camera_pub = self.create_publisher(
                        PoseStamped, "/april_tag/location", 10)
                            
        self.curr_pos_sub = self.create_subscription(
                                PoseStamped, "/mavros/mavros/local_position/pose", 
                                self.drone_position, qos_profile_sensor_data)
        
        self.camera_sub = self.create_subscription(
                        AprilTagDetectionArray, "/tag_detections", self.detection, 10)
    
    def drone_position(self, message: PoseStamped):
        """Subscription function parses current drone position information from 
        /mavros/mavros/local_position/pose into numpy arrays.
        Args:
            message (PoseStamped): Copter current position message
        """
        if message is None:
            return
        
        # Parses drone position information
        self.drone_pos = np.array([message.pose.position.x, message.pose.position.y, 
                                   message.pose.position.z])
        self.drone_quat = np.array([message.pose.orientation.x, message.pose.orientation.y, 
                                    message.pose.orientation.z, message.pose.orientation.w])
        
        # If this is the first received position message it also saves it as first position
        if self.first_pos:
            self.first_pos = False
            self.starting_pos = [self.starting_rel_pos[0], self.starting_rel_pos[1]]
    
    def post_detection(self):
        """Publisher function, parses April Tag position information into a PoseStamped()
        message and publishes it to /tag_detections.
        """
        
        # Only outputs April Tag position if there has been an April Tag detected
        if self.current_pos is not None:
            new_message = PoseStamped()
            if self.curr_time is not None:
                new_message.header.stamp = self.curr_time
            new_message.pose.position.x = self.current_pos[0]
            new_message.pose.position.y = self.current_pos[1]
            new_message.pose.position.z = 0.
            self.camera_pub.publish(new_message)
    
    def detection(self, message: AprilTagDetectionArray):
        """Calculates April Tag position.

        Args:
            message (AprilTagDetectionArray): April Tag position message
        """
        if message.detections == []:
            
            # If there is no April Tag detected, but an April Tag hasn't been detected yet
            # then the function knows we are at the start of the process and outputs the
            # known April Tag starting position as the April Tag position.
            if not self.first_detection:
                if self.first_first_detection:
                    self.get_logger().info(f"April Tag starting position at ({self.starting_rel_pos[0]:.2f}, {self.starting_rel_pos[1]:.2f})")
                    self.first_first_detection=False
                self.current_pos = self.starting_pos
                
            # If there is no April Tag detected, and an April Tag has been detected before
            # then the function does not output anything.
            else:
                if self.tag_in_view:
                    self.get_logger().info("Tag not in view.")
                self.current_pos = None
            self.tag_in_view = False
            
        # If an April Tag is detected...
        else:
            
            # Uses drone current position and quaternion to translate April Tag relative
            # position to global position
            instance = message.detections[0]
            prospective_pos = pixel_to_enu(u = instance.centre.x, v = instance.centre.y, drone_pos = self.drone_pos, drone_quat = self.drone_quat)
            prospective_time = message.header.stamp
            self.first_detection = True
            
            # Only updates the current April Tag position if the new position is greater than
            # self.min_change away from the previous detected position.
            if self.previous_pos is None or hypoteneuse(prospective_pos-self.previous_pos) > self.min_change:
                self.current_pos = prospective_pos
                self.curr_time = prospective_time
                if self.tag_has_moved:
                    self.get_logger().info(f"Tag last seen at ({self.current_pos[0]:.2f}, {self.current_pos[1]:.2f})")
                self.tag_has_moved = False
                self.tag_hasnt_moved = True
                
            # If April Tag position has not changed enough it just makes the current position
            # equal the previous position.
            else:
                self.current_pos = self.previous_pos
                self.curr_time = self.prev_time
                if self.tag_hasnt_moved:
                    self.get_logger().info(f"Tag hasn't moved from ({self.current_pos[0]:.2f}, {self.current_pos[1]:.2f})")
                self.tag_has_moved = True
                self.tag_hasnt_moved = False
            self.tag_in_view = True
        self.previous_pos = self.current_pos
        self.prev_time = self.curr_time
        self.post_detection()


def run_camera_detector(min_change: float):
    rclpy.init()
    node = Camera(min_change=min_change)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()