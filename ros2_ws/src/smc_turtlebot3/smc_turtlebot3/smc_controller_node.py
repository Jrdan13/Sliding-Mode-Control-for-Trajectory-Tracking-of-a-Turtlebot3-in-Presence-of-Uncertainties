"""ROS 2 adapter for the sliding-mode controller on TurtleBot3 Burger."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from smc_turtlebot3.smc_core import (
    ReferenceState,
    RobotState,
    SMCParameters,
    compute_smc,
)


def quaternion_to_yaw(q):
    sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
    cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(sin_yaw, cos_yaw)


class SMCControllerNode(Node):
    def __init__(self):
        super().__init__("smc_controller")

        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("trajectory", "line")
        self.declare_parameter("initial_x_error", 0.50)
        self.declare_parameter("linear_speed", 0.10)
        self.declare_parameter("circle_radius", 0.50)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("max_linear_speed", 0.22)
        self.declare_parameter("max_angular_speed", 2.0)
        self.declare_parameter("max_linear_acceleration", 0.50)
        self.declare_parameter("max_angular_acceleration", 2.0)
        self.declare_parameter("alpha_nom", 1.0)
        self.declare_parameter("beta_nom", 1.0)
        self.declare_parameter("boundary_layer", 0.05)
        self.declare_parameter("odom_timeout", 0.50)

        self.odom = None
        self.last_odom_wall_time = None
        self.start_time = None
        self.last_control_time = None
        self.reference_origin = None
        self.command_linear = 0.0
        self.command_angular = 0.0
        self.last_log_time = 0.0

        self.params = SMCParameters(
            alpha_nom=float(self.get_parameter("alpha_nom").value),
            beta_nom=float(self.get_parameter("beta_nom").value),
            boundary_layer=float(self.get_parameter("boundary_layer").value),
        )
        self.params.validate()

        self.publisher = self.create_publisher(
            Twist, str(self.get_parameter("cmd_vel_topic").value), 10
        )
        self.subscription = self.create_subscription(
            Odometry, str(self.get_parameter("odom_topic").value),
            self.odom_callback, 10
        )

        rate = float(self.get_parameter("control_rate").value)
        if rate <= 0.0:
            raise ValueError("control_rate must be positive")
        self.timer = self.create_timer(1.0 / rate, self.control_callback)
        self.get_logger().info("SMC controller started; waiting for odometry.")

    def odom_callback(self, msg):
        yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.odom = RobotState(
            x=msg.pose.pose.position.x,
            y=msg.pose.pose.position.y,
            theta=yaw,
            linear_velocity=msg.twist.twist.linear.x,
            angular_velocity=msg.twist.twist.angular.z,
        )
        self.last_odom_wall_time = time.monotonic()

        if self.reference_origin is None:
            offset = float(self.get_parameter("initial_x_error").value)
            self.reference_origin = (
                self.odom.x - offset * math.cos(yaw),
                self.odom.y - offset * math.sin(yaw),
                yaw,
            )
            self.start_time = self.get_clock().now()
            self.last_control_time = self.start_time
            self.command_linear = self.odom.linear_velocity
            self.command_angular = self.odom.angular_velocity
            self.get_logger().info(
                f"Reference initialized with longitudinal error {offset:.3f} m."
            )

    def make_reference(self, elapsed):
        x0, y0, theta0 = self.reference_origin
        speed = float(self.get_parameter("linear_speed").value)
        trajectory = str(self.get_parameter("trajectory").value).lower()

        if trajectory == "circle":
            radius = float(self.get_parameter("circle_radius").value)
            if radius <= 0.0:
                raise ValueError("circle_radius must be positive")
            omega = speed / radius
            phase = omega * elapsed
            x = x0 + radius * (math.sin(phase) * math.cos(theta0)
                               - (1.0 - math.cos(phase)) * math.sin(theta0))
            y = y0 + radius * (math.sin(phase) * math.sin(theta0)
                               + (1.0 - math.cos(phase)) * math.cos(theta0))
            theta = theta0 + phase
            return ReferenceState(
                x=x, y=y, theta=theta, linear_velocity=speed,
                angular_velocity=omega, linear_acceleration=0.0,
                angular_acceleration=0.0,
            )

        if trajectory != "line":
            raise ValueError("trajectory must be 'line' or 'circle'")

        return ReferenceState(
            x=x0 + speed * elapsed * math.cos(theta0),
            y=y0 + speed * elapsed * math.sin(theta0),
            theta=theta0,
            linear_velocity=speed,
            angular_velocity=0.0,
            linear_acceleration=0.0,
            angular_acceleration=0.0,
        )

    @staticmethod
    def clamp(value, limit):
        return max(-limit, min(limit, value))

    def publish_stop(self):
        msg = Twist()
        self.publisher.publish(msg)

    def control_callback(self):
        if self.odom is None or self.reference_origin is None:
            return

        timeout = float(self.get_parameter("odom_timeout").value)
        if (self.last_odom_wall_time is None
                or time.monotonic() - self.last_odom_wall_time > timeout):
            self.publish_stop()
            self.get_logger().warning("Odometry timeout: publishing zero velocity.")
            return

        now = self.get_clock().now()
        elapsed = (now - self.start_time).nanoseconds * 1e-9
        dt = (now - self.last_control_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        dt = min(dt, 0.1)
        self.last_control_time = now

        reference = self.make_reference(elapsed)
        try:
            output = compute_smc(self.odom, reference, self.params)
        except ValueError as exc:
            self.publish_stop()
            self.get_logger().error(f"SMC calculation stopped: {exc}")
            return

        max_linear_acc = float(self.get_parameter("max_linear_acceleration").value)
        max_angular_acc = float(self.get_parameter("max_angular_acceleration").value)
        linear_acc = self.clamp(output.linear_acceleration_command, max_linear_acc)
        angular_acc = self.clamp(output.angular_acceleration_command, max_angular_acc)

        self.command_linear += linear_acc * dt
        self.command_angular += angular_acc * dt
        self.command_linear = self.clamp(
            self.command_linear, float(self.get_parameter("max_linear_speed").value)
        )
        self.command_angular = self.clamp(
            self.command_angular, float(self.get_parameter("max_angular_speed").value)
        )

        cmd = Twist()
        cmd.linear.x = self.command_linear
        cmd.angular.z = self.command_angular
        self.publisher.publish(cmd)

        wall_now = time.monotonic()
        if wall_now - self.last_log_time >= 1.0:
            self.last_log_time = wall_now
            self.get_logger().info(
                f"ex={output.x_error:+.3f} m ey={output.y_error:+.3f} m "
                f"etheta={output.theta_error:+.3f} rad "
                f"s1={output.s_1:+.3f} s2={output.s_2:+.3f} "
                f"cmd=({self.command_linear:+.3f}, {self.command_angular:+.3f})"
            )

    def destroy_node(self):
        self.publish_stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SMCControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
