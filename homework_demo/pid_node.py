import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from homework_demo.camera_detector import hypoteneuse


class PIDController(Node):
    """ROS2 Node PIDController receives copter position from MAVROS and desired waypoint
    from /tracking/reference and calculates and publishes the required velocity to reach
    said waypoint using PID controller architecture."""

    def __init__(self, kp: float, ki: float, kd: float, vel_limit: float, dt: float, min_error: float):
        """Initialize PIDController Node.

        Args:
            kp (float): Proportional constant
            ki (float): Integral constant
            kd (float): Derivative constant
            limit (float): Velocity limit, (m/s)
            dt (float): Sampling time, (s)
            min_error (float): Minimum error, (m)
        """
        # Initialize controller variables
        super().__init__("pid_controller")
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.vel_limit = vel_limit
        self.min_error = min_error
        
        # Initialize subscription and publishing data as None or 0
        self.current_feedforward = None
        self.des_pos = None
        self.current_pos = None
        self.integral = 0.0
        self.previous_error = 0.0
        
        # Initial message to terminal that Node has been started
        self.get_logger().info("Position controller ready. Waiting for waypoint.")
        
        # Initialize position and waypoint subscription, and velocity publisher
        self.pose_feedback_sub = self.create_subscription(
                    PoseStamped,
                    "/mavros/mavros/local_position/pose",
                    self.position_parse,
                    qos_profile_sensor_data
                )
                
        self.waypoint_sub = self.create_subscription(
                            Odometry,
                            "/tracking/reference",
                            self.waypoint_parse,
                            10
                )
        
        self.velo_publish = self.create_publisher(
            TwistStamped, "/vehicle/cmd_vel_enu", 10
        )

        # Calls PID controller to update commanded velocity every self.dt
        self.create_timer(self.dt, self.update)
        
    def waypoint_parse(self, message: Odometry):
        """Subscription function parses desired position/waypoint information from 
        /tracking/reference into numpy arrays.

        Args:
            message (Odometry): Waypoint messages
        """
        if message is not None:
            self.current_feedforward = np.array([message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.linear.z])
            des_pos = np.array([message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z])
            
            # Prints desired position when it changes
            if des_pos is not self.des_pos:
                self.get_logger().info(f"Navigating to ({message.pose.pose.position.x:.2f}, {message.pose.pose.position.y:.2f})")
            self.des_pos = des_pos

    def position_parse(self, message: PoseStamped):
        """Subscription function parses current copter position information from 
        /mavros/mavros/local_position/pose into numpy arrays.

        Args:
            message (PoseStamped): Copter current position message
        """
        if message is not None:
            self.current_pos = np.array([message.pose.position.x, message.pose.position.y, message.pose.position.z])
    
    
    def update(self):
        """Publisher function, calculates velocity command from position error using
        PID controller architecture and publishes velocity command to /vehicle/cmd_vel_enu.
        """
        # If initial positions and waypoints have not been initialized, PID controller won't run
        if self.des_pos is None or self.current_pos is None or self.current_feedforward is None:
            return
        
        # Calculates error and only calculates new velocity command if error is greater than
        # self.min_error.
        error = self.des_pos - self.current_pos
        if hypoteneuse(error=error) >= self.min_error:
            self.integral += error * self.dt
            derivative = (error - self.previous_error) / self.dt
            output = self.kp * error + self.ki * self.integral - self.kd * derivative + self.current_feedforward
            output = np.clip(output, -self.vel_limit, self.vel_limit)
        else:
            output = [0.,0.,0.]
        self.previous_error = error
        
        # Publishes velocity command to /vehicle/cmd_vel_enu
        new_message = TwistStamped()
        new_message.twist.linear.x = output[0]
        new_message.twist.linear.y = output[1]
        new_message.twist.linear.z = output[2]
        self.velo_publish.publish(new_message)


def run_PID_pub(kp: float, ki: float, kd: float, vel_limit: float, dt: float, min_error: float):
    rclpy.init()
    controller = PIDController(kp, ki, kd, vel_limit, dt, min_error)
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

