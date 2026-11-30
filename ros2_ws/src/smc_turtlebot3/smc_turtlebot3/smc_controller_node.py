"""ROS 2 implementation of the paper's SMC tracking experiment on TurtleBot3 Burger."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from smc_turtlebot3.data_logger import ExperimentLogger
from smc_turtlebot3.smc_core import (
    RobotState, SMCParameters, compute_smc, wrap_angle
)
from smc_turtlebot3.trajectory_generator import PaperTrajectoryGenerator


def quaternion_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class SMCControllerNode(Node):
    def __init__(self):
        super().__init__("smc_controller")
        defaults = {
            "odom_topic": "/odom", "cmd_vel_topic": "/cmd_vel",
            "trajectory": "trajectory_1", "initial_x_error": 0.50,
            "control_rate": 50.0, "alpha_nom": 1.0, "beta_nom": 1.0,
            "delta_alpha_max": 0.0, "delta_beta_max": 0.0,
            "boundary_layer": 0.05, "max_linear_speed": 0.22,
            "max_angular_speed": 2.0, "max_linear_acceleration": 0.50,
            "max_angular_acceleration": 2.0, "odom_timeout": 0.50,
            "results_dir": "results", "disturbance_enabled": False,
            "disturbance_delay": 10.0, "disturbance_duration": 0.25,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.trajectory_name = str(self.get_parameter("trajectory").value)
        self.generator = PaperTrajectoryGenerator(self.trajectory_name)
        self.params = SMCParameters(
            alpha_nom=float(self.get_parameter("alpha_nom").value),
            beta_nom=float(self.get_parameter("beta_nom").value),
            delta_alpha_max=float(self.get_parameter("delta_alpha_max").value),
            delta_beta_max=float(self.get_parameter("delta_beta_max").value),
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
        self.odom = None
        self.last_odom_wall = None
        self.origin = None
        self.start_time = None
        self.last_control_time = None
        self.command_v = 0.0
        self.command_w = 0.0
        self.logger = None
        self.finished = False
        rate = float(self.get_parameter("control_rate").value)
        if rate <= 0.0:
            raise ValueError("control_rate must be positive")
        self.timer = self.create_timer(1.0 / rate, self.control_callback)
        self.get_logger().info(
            f"SMC experiment ready: {self.trajectory_name}; waiting for /odom."
        )

    def odom_callback(self, msg):
        yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.odom = RobotState(
            x=msg.pose.pose.position.x, y=msg.pose.pose.position.y,
            theta=yaw, linear_velocity=msg.twist.twist.linear.x,
            angular_velocity=msg.twist.twist.angular.z,
        )
        self.last_odom_wall = time.monotonic()
        if self.origin is None:
            offset = float(self.get_parameter("initial_x_error").value)
            self.origin = (
                self.odom.x - offset * math.cos(yaw),
                self.odom.y - offset * math.sin(yaw),
                yaw,
            )
            self.start_time = self.get_clock().now()
            self.last_control_time = self.start_time
            self.command_v = self.odom.linear_velocity
            self.command_w = self.odom.angular_velocity
            self.logger = ExperimentLogger(
                self.trajectory_name,
                str(self.get_parameter("results_dir").value),
            )
            self.get_logger().info(
                f"Reference initialized; initial longitudinal offset={offset:.3f} m. "
                f"CSV: {self.logger.path}"
            )

    @staticmethod
    def clamp(value, limit):
        return max(-limit, min(limit, value))

    def publish_velocity(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.publisher.publish(msg)

    def make_world_reference(self, elapsed):
        local = self.generator.sample(elapsed)
        x0, y0, yaw0 = self.origin
        c, s = math.cos(yaw0), math.sin(yaw0)
        from smc_turtlebot3.smc_core import ReferenceState
        return ReferenceState(
            x=x0 + c * local.x - s * local.y,
            y=y0 + s * local.x + c * local.y,
            theta=wrap_angle(yaw0 + local.theta),
            linear_velocity=local.linear_velocity,
            angular_velocity=local.angular_velocity,
            linear_acceleration=local.linear_acceleration,
            angular_acceleration=local.angular_acceleration,
        )

    def control_callback(self):
        if self.odom is None or self.origin is None or self.finished:
            return
        timeout = float(self.get_parameter("odom_timeout").value)
        if self.last_odom_wall is None or time.monotonic() - self.last_odom_wall > timeout:
            self.publish_velocity(0.0, 0.0)
            self.get_logger().error("Odometry timeout; zero velocity commanded.")
            return

        now = self.get_clock().now()
        elapsed = (now - self.start_time).nanoseconds * 1e-9
        dt = (now - self.last_control_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        dt = min(dt, 0.05)
        self.last_control_time = now
        reference = self.make_world_reference(elapsed)
        try:
            output = compute_smc(self.odom, reference, self.params)
        except ValueError as exc:
            self.publish_velocity(0.0, 0.0)
            self.get_logger().error(f"SMC stopped: {exc}")
            return

        self.command_v += self.clamp(
            output.linear_acceleration_command,
            float(self.get_parameter("max_linear_acceleration").value)
        ) * dt
        self.command_w += self.clamp(
            output.angular_acceleration_command,
            float(self.get_parameter("max_angular_acceleration").value)
        ) * dt
        self.command_v = self.clamp(
            self.command_v, float(self.get_parameter("max_linear_speed").value)
        )
        self.command_w = self.clamp(
            self.command_w, float(self.get_parameter("max_angular_speed").value)
        )
        self.publish_velocity(self.command_v, self.command_w)

        self.logger.write(
            time_s=elapsed,
            disturbance_active=int(
                bool(self.get_parameter("disturbance_enabled").value)
                and float(self.get_parameter("disturbance_delay").value) <= elapsed
                <= float(self.get_parameter("disturbance_delay").value)
                + float(self.get_parameter("disturbance_duration").value)
            ),
            trajectory=self.trajectory_name,
            reference_x=reference.x, reference_y=reference.y,
            reference_theta=reference.theta, actual_x=self.odom.x,
            actual_y=self.odom.y, actual_theta=self.odom.theta,
            x_error=output.x_error, y_error=output.y_error,
            theta_error=output.theta_error, s1=output.s_1, s2=output.s_2,
            d1=output.d_1, d2=output.d_2, k1=output.k_1, k2=output.k_2,
            u1=output.u_1, u2=output.u_2,
            reference_v=reference.linear_velocity,
            reference_omega=reference.angular_velocity,
            command_v=self.command_v, command_omega=self.command_w,
        )

        if int(elapsed) != int(max(0.0, elapsed - dt)):
            self.get_logger().info(
                f"t={elapsed:5.1f}s | ex={output.x_error:+.3f} m "
                f"ey={output.y_error:+.3f} m | etheta={output.theta_error:+.3f} rad"
            )

        if elapsed >= self.generator.duration + 5.0:
            self.publish_velocity(0.0, 0.0)
            self.finished = True
            self.logger.close()
            self.get_logger().info(
                f"Experiment completed. Data saved to {self.logger.path}"
            )

    def destroy_node(self):
        self.publish_velocity(0.0, 0.0)
        if self.logger is not None:
            self.logger.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SMCControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
