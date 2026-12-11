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
        self.limit = limit
        self.min_error = min_error
        self.current_feedforward = None
        self.des_pos = None
        self.current_pos = None
        self.integral = 0.0
        self.previous_error = 0.0
        self.pose_feedback_sub = self.create_subscription(
                    PoseStamped,
                    "/mavros/local_position/pose",
                    self.position_parse,
                    10
                )
                
        self.waypoint_sub = self.create_subscription(
                            Odometry,
                            "/tracking/reference",
                            self.waypoint_parse,
                            10
                )
        
        self.velo_publish = self.create_publisher(
            TwistStamped, "/vehicle/cmd_vel_enu", qos_profile_sensor_data
        )

        self.create_timer(dt, self.update)
        
    def waypoint_parse(self, message):
        if message is not None:
            self.current_feedforward = [message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.linear.z]
            self.des_pos = [message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z]

    def position_parse(self, message):
        if message is not None:
            self.current_pos = [message.position.pose.x, message.position.pose.y, message.position.pose.z]
    
    
    def update(self):
        if self.des_pos is None or self.current_pos is None or self.current_feedforward is None:
            return
        error = self.des_pos - self.current_pos
        if hypoteneuse(error=error) >= self.min_error:
            self.integral += error * self.dt
            derivative = (error - self.previous_error) / self.dt
            output = self.kp * error + self.ki * self.integral + self.kd * derivative + self.current_feedforward
            output = np.clip(output, -self.limit, self.limit)
        else:
            output = [0,0,0]
        self.previous_error = error
        new_message = TwistStamped()
        new_message.twist.linear =  output
        self.velo_publish.publish(new_message)


class PIDController(Node):

    def __init__(self):
        super().__init__("pid_controller")

        # self.gravity = 9.81
        # self.max_angle = math.radians(20.0)
        # self.camera_width = 320
        # self.camera_height = 240
        # self.tag_id = 0

        # # Example gains only; these have not been tuned for the vehicle.
        # self.position_pid_x = PID(0.75, 0.0, 0.10, 1.0)
        # self.position_pid_y = PID(0.75, 0.0, 0.10, 1.0)
        # self.position_pid_z = PID(0.80, 0.0, 0.00, 0.35)

        # self.velocity_pid_x = PID(1.0, 0.0, 0.05, 3.0)
        # self.velocity_pid_y = PID(1.0, 0.0, 0.05, 3.0)
        # self.velocity_pid_z = PID(1.0, 0.0, 0.05, 3.0)

        # self.tag_pid_forward = PID(0.006, 0.0, 0.0, 0.45)
        # self.tag_pid_right = PID(0.006, 0.0, 0.0, 0.45)

        # self.desired_position = [0.0, 0.0, 2.0]
        # self.desired_velocity = [0.0, 0.0, 0.0]

        # self.actual_position = [0.0, 0.0, 0.0]
        # self.actual_velocity = [0.0, 0.0, 0.0]
        # self.current_yaw = 0.0
        
        # self.desired_position = None
        # self.desired_velocity = None
        
        # self.actual_position = None
        # self.actual_velocity = None
        # self.current_yaw = None

        # self.position_ready = False
        # self.velocity_ready = False
        # self.setpoint_ready = False

        # self.mode = "WAYPOINT"
        # self.tag_center = None
        # self.tag_time = None

        # These topics and message types are examples. Confirm them with
        # # your teammates and the actual ROS 2 package interfaces.
        # self.position_sub = self.create_subscription(
        #     PoseStamped,
        #     "/desired_position",
        #     self.position_command,
        #     10
        # )

        # self.velocity_sub = self.create_subscription(
        #     TwistStamped,
        #     "/desired_velocity",
        #     self.velocity_command,
        #     10
        # )

        self.pose_feedback_sub = self.create_subscription(
            PoseStamped,
            "/mavros/local_position/pose",
            self.position_feedback,
            10
        )
        
        self.pose_feedback_sub = self.create_subscription(
                    Odometry,
                    "/tracking/reference",
                    self.position_feedback,
                    10
        )

        # self.velocity_feedback_sub = self.create_subscription(
        #     TwistStamped,
        #     "/mavros/local_position/velocity_local",
        #     self.velocity_feedback,
        #     10
        # )

        # self.tag_sub = self.create_subscription(
        #     AprilTagDetectionArray,
        #     "/tag_detections",
        #     self.tag_callback,
        #     10
        # )

        # self.attitude_pub = self.create_publisher(
        #     AttitudeTarget,
        #     "/mavros/setpoint_raw/attitude",
        #     10
        # )

        self.last_control_time = self.get_clock().now()
        self.control_timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info("PID controller node started.")

    def position_command(self, msg):
        self.desired_position = [
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ]
        self.setpoint_ready = True

    def velocity_command(self, msg):
        self.desired_velocity = [
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z
        ]
        self.setpoint_ready = True

    def position_feedback(self, msg):
        
        self.current_yaw = math.atan2(sin_yaw, cos_yaw)

        self.position_ready = True

    def velocity_feedback(self, msg):
        self.actual_velocity = [
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z
        ]
        self.velocity_ready = True

    def tag_callback(self, msg):
        if self.mode != "TAG":
            return

        for detection in msg.detections:
            # AprilTag message fields vary by package. This assumed layout
            # must be checked against the installed message definition.
            if hasattr(detection, "id") and detection.id == self.tag_id:
                if hasattr(detection, "center"):
                    self.tag_center = (
                        float(detection.center.x),
                        float(detection.center.y)
                    )
                    self.tag_time = self.get_clock().now()
                    return

        self.tag_center = None
        self.tag_time = None

    def follow_tag(self):
        if self.tag_center is None or self.tag_time is None:
            return [0.0, 0.0, 0.0]

        now = self.get_clock().now()
        detection_age = (now - self.tag_time).nanoseconds / 1e9

        if detection_age > 0.30:
            return [0.0, 0.0, 0.0]

        tag_x, tag_y = self.tag_center
        center_x = self.camera_width / 2.0
        center_y = self.camera_height / 2.0

        error_x = tag_x - center_x
        error_y = tag_y - center_y

        if abs(error_x) < 3.0:
            error_x = 0.0
        if abs(error_y) < 3.0:
            error_y = 0.0

        forward_velocity = self.tag_pid_forward.update(-error_y, 0.05)
        right_velocity = self.tag_pid_right.update(error_x, 0.05)

        return [right_velocity, forward_velocity, 0.0]

    def calculate_attitude(self, ax, ay, az):
        yaw = self.current_yaw

        forward = ax * math.cos(yaw) + ay * math.sin(yaw)
        right = -ax * math.sin(yaw) + ay * math.cos(yaw)

        pitch = math.atan2(forward, self.gravity)
        roll = math.atan2(-right, self.gravity - az)

        roll = max(-self.max_angle, min(self.max_angle, roll))
        pitch = max(-self.max_angle, min(self.max_angle, pitch))

        desired_yaw = self.current_yaw
        return roll, pitch, desired_yaw

    def publish_attitude(self, roll, pitch, yaw):
        msg = AttitudeTarget()
        msg.type_mask = 7

        cr = math.cos(roll / 2.0)
        sr = math.sin(roll / 2.0)
        cp = math.cos(pitch / 2.0)
        sp = math.sin(pitch / 2.0)
        cy = math.cos(yaw / 2.0)
        sy = math.sin(yaw / 2.0)

        msg.orientation.w = cr * cp * cy + sr * sp * sy
        msg.orientation.x = sr * cp * cy - cr * sp * sy
        msg.orientation.y = cr * sp * cy + sr * cp * sy
        msg.orientation.z = cr * cp * sy - sr * sp * cy

        # Placeholder only: this is not a validated thrust/altitude controller.
        msg.thrust = 0.5
        self.attitude_pub.publish(msg)

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_control_time).nanoseconds / 1e9
        self.last_control_time = now

        if not (
            self.position_ready
            and self.velocity_ready
            and self.setpoint_ready
        ):
            return

        if self.mode == "TAG":
            commanded_velocity = self.follow_tag()
        else:
            position_error = [
                self.desired_position[i] - self.actual_position[i]
                for i in range(3)
            ]

            velocity_correction = [
                self.position_pid_x.update(position_error[0], dt),
                self.position_pid_y.update(position_error[1], dt),
                self.position_pid_z.update(position_error[2], dt)
            ]

            commanded_velocity = [
                self.desired_velocity[i] + velocity_correction[i]
                for i in range(3)
            ]

        velocity_error = [
            commanded_velocity[i] - self.actual_velocity[i]
            for i in range(3)
        ]

        acceleration = [
            self.velocity_pid_x.update(velocity_error[0], dt),
            self.velocity_pid_y.update(velocity_error[1], dt),
            self.velocity_pid_z.update(velocity_error[2], dt)
        ]

        roll, pitch, yaw = self.calculate_attitude(
            acceleration[0],
            acceleration[1],
            acceleration[2]
        )

        self.publish_attitude(roll, pitch, yaw)


def main(args=None):
    rclpy.init(args=args)
    controller = PIDController()

    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
