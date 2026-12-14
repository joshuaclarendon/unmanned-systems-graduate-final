import math

import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from homework_demo.camera_detector import hypoteneuse


class PIDController(Node):
    """Basic single-axis PID controller."""

    def __init__(self, kp, ki, kd, limit, dt, min_error):
        super().__init__("pid_controller")
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.limit = limit
        self.min_error = min_error
        self.current_feedforward = None
        self.des_pos = None
        self.current_pos = None
        self.integral = 0.0
        self.previous_error = 0.0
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

        self.create_timer(self.dt, self.update)
        
    def waypoint_parse(self, message):
        if message is not None:
            #self.get_logger().info("Waypoint received: " + str(message.twist.twist.linear))
            self.current_feedforward = np.array([message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.linear.z])
            self.des_pos = np.array([message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z])

    def position_parse(self, message):
        if message is not None:
            #self.get_logger().info("Waypoint received: " + str(message.pose.position))
            self.current_pos = np.array([message.pose.position.x, message.pose.position.y, message.pose.position.z])
    
    
    def update(self):
        if self.des_pos is None or self.current_pos is None or self.current_feedforward is None:
            return
        error = self.des_pos - self.current_pos
        if hypoteneuse(error=error) >= self.min_error:
            self.integral += error * self.dt
            derivative = (error - self.previous_error) / self.dt
            output = self.kp * error + self.ki * self.integral - self.kd * derivative + self.current_feedforward
            output = np.clip(output, -self.limit, self.limit)
        else:
            output = [0.,0.,0.]
        self.previous_error = error
        new_message = TwistStamped()
        #self.get_logger().info("Waypoint received: " + str(output))
        new_message.twist.linear.x = output[0]
        new_message.twist.linear.y = output[1]
        new_message.twist.linear.z = output[2]
        self.velo_publish.publish(new_message)


def run_PID_pub(kp, ki, kd, limit, dt, min_error):
    rclpy.init()
    controller = PIDController(kp, ki, kd, limit, dt, min_error)
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

