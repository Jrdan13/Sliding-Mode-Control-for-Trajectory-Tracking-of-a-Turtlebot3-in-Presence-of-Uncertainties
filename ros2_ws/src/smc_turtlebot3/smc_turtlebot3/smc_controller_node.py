"""ROS 2 node applying the paper SMC acceleration law to TurtleBot3 Burger.

The SMC law computes dynamic acceleration channels from Eqs. (20)-(28).
Because the stock Gazebo Classic diff-drive plugin exposes Twist setpoints,
a documented acceleration-to-velocity integrator is used as the actuator
adapter. This is not direct wheel-torque actuation.
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_srvs.srv import Trigger

try:
    from geometry_msgs.msg import Point, Wrench
    from gazebo_msgs.srv import ApplyLinkWrench, LinkRequest
except ImportError:
    Point = None
    Wrench = None
    ApplyLinkWrench = None
    LinkRequest = None
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker
from rclpy.node import Node

from smc_turtlebot3.data_logger import ExperimentLogger
from smc_turtlebot3.smc_core import (
    ReferenceState, RobotState, SMCParameters, compute_smc, wrap_angle,
)
from smc_turtlebot3.trajectory_generator import PaperTrajectoryGenerator
from smc_turtlebot3.path_recovery import project_to_reference_path


def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SMCControllerNode(Node):
    def __init__(self):
        super().__init__("smc_controller")
        defaults = {
            "odom_topic": "/odom", "cmd_vel_topic": "/cmd_vel",
            "trajectory": "figure_eight", "initial_x_error": 0.50,
            "trajectory_speed_scale": 1.0, "trajectory_geometry_scale": 1.0,
            "live_path_publish_rate": 5.0, "live_path_max_poses": 3000,
            "control_rate": 30.0,
            "robot_mass": 1.145, "yaw_inertia": 0.0215,
            "wheel_radius": 0.033, "half_wheel_separation": 0.080,
            "delta_alpha_max": 0.0, "delta_beta_max": 0.0,
            "boundary_layer": 0.05,
            "max_linear_speed": 0.22, "max_angular_speed": 1.5,
            "max_linear_acceleration": 0.60, "max_angular_acceleration": 3.0,
            "odom_timeout": 0.50, "results_dir": "results",
            "enable_gazebo_disturbance": False,
            "manual_disturbance_marker_duration": 5.0,
            "auto_disturbance_threshold": 0.05,
            "auto_disturbance_marker_duration": 2.0,
            "disturbance_start": 10.0, "disturbance_duration": 0.75,
            "disturbance_model_name": "burger",
            "disturbance_link_name": "base_link",
            "disturbance_force_x": 0.0, "disturbance_force_y": 0.0,
            "disturbance_force_z": 0.0,
            "disturbance_torque_x": 0.0, "disturbance_torque_y": 0.0,
            "disturbance_torque_z": 0.12,
            "recovery_tolerance": 0.05, "recovery_heading_tolerance": 0.10,
            "recovery_trigger_position": 0.06, "recovery_trigger_heading": 0.30,
            "recovery_position_tolerance": 0.03,
            "recovery_timeout": 25.0,
            "recovery_episode_timeout": 60.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        mass = float(self.get_parameter("robot_mass").value)
        inertia = float(self.get_parameter("yaw_inertia").value)
        radius = float(self.get_parameter("wheel_radius").value)
        half_sep = float(self.get_parameter("half_wheel_separation").value)
        if min(mass, inertia, radius, half_sep) <= 0.0:
            raise ValueError("Burger mass, yaw inertia, wheel radius and half separation must be positive")

        alpha = 1.0 / (radius * mass)
        beta = half_sep / (radius * inertia)
        self.params = SMCParameters(
            alpha_nom=alpha, beta_nom=beta,
            delta_alpha_max=float(self.get_parameter("delta_alpha_max").value),
            delta_beta_max=float(self.get_parameter("delta_beta_max").value),
            boundary_layer=float(self.get_parameter("boundary_layer").value),
        )
        self.params.validate()
        self.get_logger().info(
            f"Burger model: m={mass:.4f} kg Izz={inertia:.5f} kg.m2 "
            f"R={radius:.3f} m L={half_sep:.3f} m | "
            f"alpha_nom={alpha:.3f} beta_nom={beta:.3f}"
        )

        self.trajectory_name = str(self.get_parameter("trajectory").value)
        self.generator = PaperTrajectoryGenerator(
            self.trajectory_name,
            speed_scale=float(self.get_parameter("trajectory_speed_scale").value),
            geometry_scale=float(self.get_parameter("trajectory_geometry_scale").value),
        )
        self.publisher = self.create_publisher(Twist, str(self.get_parameter("cmd_vel_topic").value), 10)
        self.reference_publisher = self.create_publisher(PoseStamped, "/smc/reference_pose", 10)
        self.follow_point_publisher = self.create_publisher(Marker, "/smc/follow_point", 10)
        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.reference_path_publisher = self.create_publisher(Path, "/smc/reference_path", path_qos)
        self.actual_path_publisher = self.create_publisher(Path, "/smc/actual_path", path_qos)
        self.actual_path = Path()
        self.last_actual_path_publish_ns = None
        self.disturbance_wait_last_log = None
        self.subscription = self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self.odom_callback, 10)
        self.state = None
        self.last_odom_wall = None
        self.origin = None
        self.initial_pose = None
        self.phase = "idle"
        self.trajectory_time = 0.0
        self.recovery_target_distance = None
        self.recovery_start_time = None
        self.recovery_episode_start = None
        self.recovery_attempts = 0
        self.recovery_stable_since = None
        self.resume_tracking_since = None
        self.resume_tracking_stable_since = None
        self.odom_stale = False
        self.start_time = None
        self.experiment_start_wall = None
        self.last_control_time = None
        self.started = False
        self.command_v = 0.0
        self.command_w = 0.0
        self.logger = None
        self.finished = False
        self.last_log_second = -1
        self.start_service = self.create_service(Trigger, "/smc/start", self.start_experiment)
        self.stop_service = self.create_service(Trigger, "/smc/stop", self.stop_experiment)
        self.mark_disturbance_service = self.create_service(
            Trigger, "/smc/mark_disturbance", self.mark_manual_disturbance
        )
        self.manual_disturbance_until = None
        self.manual_disturbance_count = 0
        self.last_auto_disturbance_wall = None
        self.auto_disturbance_latched = False
        self.enable_gazebo_disturbance = bool(
            self.get_parameter("enable_gazebo_disturbance").value
        )
        self.apply_wrench_client = None
        self.clear_wrenches_client = None
        if self.enable_gazebo_disturbance:
            if ApplyLinkWrench is None or LinkRequest is None:
                raise RuntimeError(
                    "Gazebo disturbance is enabled but gazebo_msgs is unavailable. "
                    "Disable enable_gazebo_disturbance on real hardware."
                )
            self.apply_wrench_client = self.create_client(
                ApplyLinkWrench, "/apply_link_wrench"
            )
            self.clear_wrenches_client = self.create_client(
                LinkRequest, "/clear_link_wrenches"
            )
        self.disturbance_triggered = False
        self.disturbance_pending = False
        self.disturbance_applied = False
        self.disturbance_clear_requested = False
        self.disturbance_service_success = False
        self.disturbance_start_elapsed = None
        rate = float(self.get_parameter("control_rate").value)
        if rate <= 0.0:
            raise ValueError("control_rate must be positive")
        self.timer = self.create_timer(1.0 / rate, self.control_callback)
        self.publish_velocity(0.0, 0.0)
        self.get_logger().info("SMC controller ready. Robot held stationary; call /smc/start to begin.")

    def odom_callback(self, msg):
        yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.state = RobotState(
            msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
            msg.twist.twist.linear.x, msg.twist.twist.angular.z,
        )
        self.last_odom_wall = time.monotonic()
        if self.initial_pose is None:
            self.initial_pose = (self.state.x, self.state.y, yaw)
            self.command_v = 0.0
            self.command_w = 0.0
            self.get_logger().info(
                f"Initial robot pose acquired: x={self.state.x:.3f}, "
                f"y={self.state.y:.3f}, yaw={yaw:.3f} rad."
            )

    def start_experiment(self, request, response):
        if self.state is None or self.initial_pose is None:
            response.success = False
            response.message = "Waiting for odometry; Gazebo pose is not available."
            return response
        if self.started:
            response.success = False
            response.message = "Experiment is already running."
            return response

        # Place the trajectory independently of the robot's current position.
        # Its first point is 0.50 m ahead of the initial robot pose by default.
        offset = float(self.get_parameter("initial_x_error").value)
        if offset <= 0.05:
            response.success = False
            response.message = "The acquisition offset must be greater than 0.05 m."
            return response
        x, y, yaw = self.initial_pose
        self.origin = (x + offset * math.cos(yaw), y + offset * math.sin(yaw), yaw)
        self.start_time = None
        self.experiment_start_wall = time.monotonic()
        self.trajectory_time = 0.0
        self.recovery_target_distance = None
        self.recovery_start_time = None
        self.recovery_attempts = 0
        self.recovery_stable_since = None
        self.resume_tracking_since = None
        self.resume_tracking_stable_since = None
        self.odom_stale = False
        self.last_control_time = self.get_clock().now()
        self.started = True
        self.finished = False
        self.phase = "acquiring"
        self.disturbance_triggered = False
        self.disturbance_pending = False
        self.disturbance_applied = False
        self.disturbance_clear_requested = False
        self.disturbance_service_success = False
        self.disturbance_start_elapsed = None
        self.disturbance_wait_last_log = None
        self.manual_disturbance_until = None
        self.manual_disturbance_count = 0
        self.last_auto_disturbance_wall = None
        self.auto_disturbance_latched = False
        self.command_v = 0.0
        self.command_w = 0.0
        self.logger = ExperimentLogger(self.trajectory_name, str(self.get_parameter("results_dir").value))
        self.actual_path = Path()
        self.actual_path.header.frame_id = "odom"
        initial_actual = PoseStamped()
        initial_actual.header.frame_id = "odom"
        initial_actual.header.stamp = self.get_clock().now().to_msg()
        initial_actual.pose.position.x = self.state.x
        initial_actual.pose.position.y = self.state.y
        initial_actual.pose.orientation.z = math.sin(self.state.theta / 2.0)
        initial_actual.pose.orientation.w = math.cos(self.state.theta / 2.0)
        self.actual_path.poses.append(initial_actual)
        self.actual_path.header.stamp = initial_actual.header.stamp
        self.actual_path_publisher.publish(self.actual_path)
        self.last_actual_path_publish_ns = initial_actual.header.stamp.sec * 1000000000 + initial_actual.header.stamp.nanosec
        reference_path = Path()
        reference_path.header.frame_id = "odom"
        reference_path.header.stamp = self.get_clock().now().to_msg()
        x0, y0, yaw0 = self.origin
        c, s = math.cos(yaw0), math.sin(yaw0)
        for px, py in self.generator.points:
            pose = PoseStamped()
            pose.header.frame_id = "odom"
            pose.pose.position.x = x0 + c * px - s * py
            pose.pose.position.y = y0 + s * px + c * py
            pose.pose.orientation.z = math.sin(yaw0 / 2.0)
            pose.pose.orientation.w = math.cos(yaw0 / 2.0)
            reference_path.poses.append(pose)
        self.reference_path_publisher.publish(reference_path)
        response.success = True
        response.message = f"Acquiring trajectory start point {offset:.2f} m ahead, then tracking {self.trajectory_name}. CSV: {self.logger.path}"
        self.get_logger().info(response.message)
        return response

    def stop_experiment(self, request, response):
        self.clear_physical_disturbance()
        self.started = False
        self.finished = True
        self.phase = "idle"
        self.command_v = 0.0
        self.command_w = 0.0
        self.publish_velocity(0.0, 0.0)
        if self.logger is not None:
            self.logger.close()
            self.logger = None
        response.success = True
        response.message = "Experiment stopped; zero velocity commanded."
        self.get_logger().info(response.message)
        return response

    def mark_manual_disturbance(self, request, response):
        if not self.started or self.finished:
            response.success = False
            response.message = "No active experiment; start the trajectory before marking a disturbance."
            return response
        duration = float(
            self.get_parameter("manual_disturbance_marker_duration").value
        )
        self.manual_disturbance_until = time.monotonic() + duration
        self.manual_disturbance_count += 1
        response.success = True
        response.message = (
            f"Manual physical disturbance #{self.manual_disturbance_count} marked "
            f"for {duration:.1f} s. Force magnitude is not measured by the robot."
        )
        self.get_logger().warning(response.message)
        return response

    def trigger_physical_disturbance(self, elapsed):
        if not self.enable_gazebo_disturbance:
            return
        if self.disturbance_triggered:
            return
        if not self.apply_wrench_client.service_is_ready():
            if (self.disturbance_wait_last_log is None
                    or elapsed - self.disturbance_wait_last_log >= 2.0):
                self.get_logger().warning(
                    "Waiting for Gazebo /apply_link_wrench; the scheduled disturbance will be retried."
                )
                self.disturbance_wait_last_log = elapsed
            return
        self.disturbance_triggered = True

        model_name = str(self.get_parameter("disturbance_model_name").value)
        link_name = str(self.get_parameter("disturbance_link_name").value)
        request = ApplyLinkWrench.Request()
        request.link_name = f"{model_name}::{link_name}"
        request.reference_frame = "world"
        request.reference_point = Point()
        request.wrench = Wrench()
        request.wrench.force.x = float(self.get_parameter("disturbance_force_x").value)
        request.wrench.force.y = float(self.get_parameter("disturbance_force_y").value)
        request.wrench.force.z = float(self.get_parameter("disturbance_force_z").value)
        request.wrench.torque.x = float(self.get_parameter("disturbance_torque_x").value)
        request.wrench.torque.y = float(self.get_parameter("disturbance_torque_y").value)
        request.wrench.torque.z = float(self.get_parameter("disturbance_torque_z").value)
        request.start_time.sec = 0
        request.start_time.nanosec = 0
        duration = float(self.get_parameter("disturbance_duration").value)
        request.duration.sec = int(duration)
        request.duration.nanosec = int((duration - int(duration)) * 1e9)
        self.disturbance_pending = True
        self.get_logger().info(
            f"Applying Gazebo world-frame wrench to {request.link_name}: "
            f"Fx={request.wrench.force.x:.3f} N, Fy={request.wrench.force.y:.3f} N, "
            f"Fz={request.wrench.force.z:.3f} N, "
            f"Tz={request.wrench.torque.z:.3f} Nm for {duration:.2f} s."
        )
        future = self.apply_wrench_client.call_async(request)
        future.add_done_callback(self.on_wrench_applied)

    def on_wrench_applied(self, future):
        self.disturbance_pending = False
        try:
            result = future.result()
            self.disturbance_service_success = bool(result.success)
            self.disturbance_applied = bool(result.success)
            if result.success:
                self.disturbance_start_elapsed = self.trajectory_time
                self.get_logger().info(
                    f"Gazebo accepted physical disturbance: {result.status_message}"
                )
                if self.phase == "recovery":
                    self.clear_physical_disturbance()
            else:
                self.get_logger().error(
                    f"Gazebo rejected physical disturbance: {result.status_message}"
                )
        except Exception as exc:
            self.disturbance_service_success = False
            self.disturbance_applied = False
            self.get_logger().error(f"Gazebo wrench service call failed: {exc}")

    def clear_physical_disturbance(self):
        if not self.enable_gazebo_disturbance:
            return
        if not self.disturbance_applied or self.disturbance_clear_requested:
            return
        if not self.clear_wrenches_client.service_is_ready():
            self.get_logger().warning(
                "Gazebo /clear_link_wrenches is unavailable; the finite-duration wrench will expire automatically."
            )
            self.disturbance_clear_requested = True
            return
        model_name = str(self.get_parameter("disturbance_model_name").value)
        link_name = str(self.get_parameter("disturbance_link_name").value)
        request = LinkRequest.Request()
        request.link_name = f"{model_name}::{link_name}"
        self.clear_wrenches_client.call_async(request)
        self.disturbance_clear_requested = True
        self.disturbance_applied = False
        self.get_logger().info(f"Cleared Gazebo link wrenches on {request.link_name}.")

    @staticmethod
    def clamp(value, limit):
        return max(-limit, min(limit, value))

    def publish_velocity(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.publisher.publish(msg)

    def publish_live_tracking_pose(self, now, reference_x, reference_y, reference_theta):
        """Publish the current reference pose and a bounded, durable live robot trail."""
        reference_msg = PoseStamped()
        reference_msg.header.stamp = now.to_msg()
        reference_msg.header.frame_id = "odom"
        reference_msg.pose.position.x = float(reference_x)
        reference_msg.pose.position.y = float(reference_y)
        reference_msg.pose.orientation.z = math.sin(reference_theta / 2.0)
        reference_msg.pose.orientation.w = math.cos(reference_theta / 2.0)
        self.reference_publisher.publish(reference_msg)

        # The red sphere is the virtual point currently followed by the robot.
        # It follows the reference clock and freezes during recovery.
        follow_marker = Marker()
        follow_marker.header.stamp = now.to_msg()
        follow_marker.header.frame_id = "odom"
        follow_marker.ns = "smc_reference"
        follow_marker.id = 0
        follow_marker.type = Marker.SPHERE
        follow_marker.action = Marker.ADD
        follow_marker.pose = reference_msg.pose
        follow_marker.scale.x = 0.14
        follow_marker.scale.y = 0.14
        follow_marker.scale.z = 0.14
        follow_marker.color.r = 1.0
        follow_marker.color.g = 0.0
        follow_marker.color.b = 0.0
        follow_marker.color.a = 1.0
        self.follow_point_publisher.publish(follow_marker)

        rate = max(1.0, float(self.get_parameter("live_path_publish_rate").value))
        period_ns = int(1e9 / rate)
        now_ns = now.nanoseconds
        if (self.last_actual_path_publish_ns is None
                or now_ns - self.last_actual_path_publish_ns >= period_ns):
            actual_pose = PoseStamped()
            actual_pose.header.stamp = now.to_msg()
            actual_pose.header.frame_id = "odom"
            actual_pose.pose.position.x = self.state.x
            actual_pose.pose.position.y = self.state.y
            actual_pose.pose.orientation.z = math.sin(self.state.theta / 2.0)
            actual_pose.pose.orientation.w = math.cos(self.state.theta / 2.0)
            self.actual_path.header.frame_id = "odom"
            self.actual_path.header.stamp = now.to_msg()
            self.actual_path.poses.append(actual_pose)
            max_poses = max(100, int(self.get_parameter("live_path_max_poses").value))
            if len(self.actual_path.poses) > max_poses:
                self.actual_path.poses = self.actual_path.poses[::2]
            self.actual_path_publisher.publish(self.actual_path)
            self.last_actual_path_publish_ns = now_ns

    def reference_at(self, elapsed):
        local = self.generator.sample(elapsed)
        x0, y0, yaw0 = self.origin
        c, s = math.cos(yaw0), math.sin(yaw0)
        return ReferenceState(
            x=x0 + c * local.x - s * local.y,
            y=y0 + s * local.x + c * local.y,
            theta=wrap_angle(yaw0 + local.theta),
            linear_velocity=local.linear_velocity,
            angular_velocity=local.angular_velocity,
            linear_acceleration=local.linear_acceleration,
            angular_acceleration=local.angular_acceleration,
        )


    def path_pose_at_distance(self, distance):
        local_x, local_y, local_heading, _ = self.generator._path_at_distance(distance)
        x0, y0, yaw0 = self.origin
        c, s = math.cos(yaw0), math.sin(yaw0)
        return (
            x0 + c * local_x - s * local_y,
            y0 + s * local_x + c * local_y,
            wrap_angle(yaw0 + local_heading),
        )

    def time_at_distance(self, distance):
        target = max(0.0, min(self.generator.length, float(distance)))
        low, high = 0.0, self.generator.duration
        for _ in range(45):
            middle = 0.5 * (low + high)
            if self.generator._distance_at_time(middle) < target:
                low = middle
            else:
                high = middle
        return 0.5 * (low + high)

    def find_recovery_target(self):
        """Project onto the nearby forward path branch without jumping across loops."""
        current_s = self.generator._distance_at_time(self.trajectory_time)
        projected_s, projected_distance = project_to_reference_path(
            self.generator,
            self.state.x,
            self.state.y,
            self.state.theta,
            self.origin,
            current_s,
        )
        target_offset = (
            0.12 if projected_s < self.generator.length - 0.12 else 0.0
        )
        target_s = min(self.generator.length, projected_s + target_offset)
        self.get_logger().info(
            f"Recovery projection: lateral_distance={projected_distance:.3f} m, "
            f"projected_s={projected_s:.3f} m, target_s={target_s:.3f} m."
        )
        return target_s

    def begin_recovery(self, now, position_error, heading_error):
        self.recovery_attempts += 1
        self.clear_physical_disturbance()
        self.recovery_target_distance = self.find_recovery_target()
        self.recovery_start_time = now
        self.recovery_episode_start = now
        self.recovery_stable_since = None
        self.resume_tracking_since = None
        self.resume_tracking_stable_since = None
        self.phase = "recovery"
        self.command_v = 0.0
        self.command_w = 0.0
        self.publish_velocity(0.0, 0.0)
        self.get_logger().warning(
            f"TRACKING -> RECOVERY #{self.recovery_attempts}: "
            f"position_error={position_error:.3f} m, "
            f"heading_error={heading_error:.3f} rad, "
            f"target_s={self.recovery_target_distance:.3f} m. "
            "Reference clock paused; global path projection enabled."
        )
        return True

    def run_recovery(self, now):
        elapsed_recovery = (now - self.recovery_start_time).nanoseconds * 1e-9
        episode_elapsed = (
            now - self.recovery_episode_start
        ).nanoseconds * 1e-9
        episode_timeout = float(
            self.get_parameter("recovery_episode_timeout").value
        )
        if episode_elapsed > episode_timeout:
            self.started = False
            self.finished = True
            self.phase = "idle"
            self.command_v = 0.0
            self.command_w = 0.0
            self.publish_velocity(0.0, 0.0)
            if self.logger is not None:
                self.logger.close()
                self.logger = None
            self.get_logger().error(
                f"Recovery safety timeout after {episode_timeout:.1f} s. "
                "Robot stopped; inspect the path and hardware before restarting."
            )
            return

        timeout = float(self.get_parameter("recovery_timeout").value)
        if elapsed_recovery > timeout:
            # Do not abandon the experiment after one unsuccessful approach.
            # Re-project from the robot's current pose and try a fresh path
            # target while keeping the reference clock frozen.
            self.recovery_target_distance = self.find_recovery_target()
            self.recovery_start_time = now
            self.recovery_stable_since = None
            self.command_v = 0.0
            self.command_w = 0.0
            self.publish_velocity(0.0, 0.0)
            self.get_logger().warning(
                f"Recovery approach exceeded {timeout:.1f} s; "
                f"replanning toward path distance {self.recovery_target_distance:.3f} m."
            )
            return

        target_x, target_y, target_heading = self.path_pose_at_distance(
            self.recovery_target_distance
        )
        dx, dy = target_x - self.state.x, target_y - self.state.y
        distance = math.hypot(dx, dy)
        position_tolerance = float(
            self.get_parameter("recovery_position_tolerance").value
        )
        if distance > position_tolerance:
            desired_heading = math.atan2(dy, dx)
        else:
            desired_heading = target_heading
        heading_error = wrap_angle(desired_heading - self.state.theta)

        if distance > position_tolerance:
            max_v = min(0.12, float(self.get_parameter("max_linear_speed").value))
            self.command_v = min(max_v, 0.35 * distance) * max(
                0.0, math.cos(heading_error)
            )
            if abs(heading_error) > 0.65:
                self.command_v = 0.0
            self.command_w = self.clamp(2.2 * heading_error, 0.75)
        else:
            self.command_v = 0.0
            self.command_w = self.clamp(1.4 * heading_error, 0.45)

        self.publish_velocity(self.command_v, self.command_w)

        ref_dx, ref_dy = self.state.x - target_x, self.state.y - target_y
        c, sn = math.cos(target_heading), math.sin(target_heading)
        x_error = c * ref_dx + sn * ref_dy
        y_error = -sn * ref_dx + c * ref_dy
        theta_error = wrap_angle(self.state.theta - target_heading)
        self.publish_live_tracking_pose(now, target_x, target_y, target_heading)

        if self.logger is not None:
            self.logger.write(
                time_s=self.trajectory_time,
                experiment_time_s=(time.monotonic() - self.experiment_start_wall),
                trajectory_time_s=self.trajectory_time,
                phase="recovery",
                recovery_attempt=self.recovery_attempts,
                trajectory_progress_s=self.generator._distance_at_time(self.trajectory_time),
                recovery_target_s=self.recovery_target_distance,
                recovery_distance_m=distance,
                recovery_elapsed_s=elapsed_recovery,
                disturbance_active=int(
                    self.manual_disturbance_until is not None
                    and time.monotonic() <= self.manual_disturbance_until
                ), disturbance_force_x=0.0,
                disturbance_force_y=0.0, disturbance_force_z=0.0,
                disturbance_torque_x=0.0, disturbance_torque_y=0.0,
                disturbance_torque_z=0.0,
                actual_linear_velocity=self.state.linear_velocity,
                actual_angular_velocity=self.state.angular_velocity,
                disturbance_service_success=int(self.disturbance_service_success),
                nominal_command_v=self.command_v, nominal_command_omega=self.command_w,
                trajectory=self.trajectory_name,
                reference_x=target_x, reference_y=target_y,
                reference_theta=target_heading,
                actual_x=self.state.x, actual_y=self.state.y,
                actual_theta=self.state.theta, x_error=x_error,
                y_error=y_error, theta_error=theta_error,
                s1=float("nan"), s2=float("nan"),
                d1=float("nan"), d2=float("nan"),
                k1=float("nan"), k2=float("nan"),
                u1=float("nan"), u2=float("nan"),
                reference_v=0.0, reference_omega=0.0,
                command_v=self.command_v, command_omega=self.command_w,
            )

        recovery_ready = (
            distance <= position_tolerance
            and abs(wrap_angle(target_heading - self.state.theta)) <=
                float(self.get_parameter("recovery_heading_tolerance").value)
            and abs(self.state.linear_velocity) < 0.035
            and abs(self.state.angular_velocity) < 0.07
        )
        if recovery_ready:
            if self.recovery_stable_since is None:
                self.recovery_stable_since = now
            stable_duration = (now - self.recovery_stable_since).nanoseconds * 1e-9
        else:
            self.recovery_stable_since = None
            stable_duration = 0.0

        # Require a settled pose for several consecutive control cycles.
        # This prevents TRACKING/RECOVERY chatter at the same position threshold.
        if recovery_ready and stable_duration >= 0.50:
            self.trajectory_time = self.time_at_distance(self.recovery_target_distance)
            resume_reference = self.reference_at(self.trajectory_time)
            self.phase = "tracking"
            self.recovery_target_distance = None
            self.recovery_start_time = None
            self.recovery_episode_start = None
            self.recovery_stable_since = None
            self.resume_tracking_since = now
            self.resume_tracking_stable_since = None

            # Bumpless transfer: initialize the velocity adapter at the
            # reference feedforward instead of zero. The reference clock will
            # be synchronized to measured forward speed until the robot has
            # settled into the resumed motion.
            if self.trajectory_time >= self.generator.duration - 1e-3:
                self.command_v = 0.0
                self.command_w = 0.0
            else:
                self.command_v = self.clamp(
                    resume_reference.linear_velocity,
                    float(self.get_parameter("max_linear_speed").value),
                )
                self.command_w = self.clamp(
                    resume_reference.angular_velocity,
                    float(self.get_parameter("max_angular_speed").value),
                )
            self.last_control_time = now
            self.get_logger().info(
                f"RECOVERY -> TRACKING: reference reacquired and settled at "
                f"path distance {self.generator._distance_at_time(self.trajectory_time):.3f} m. "
                "SMC tracking resumed."
            )

    def control_callback(self):
        if self.state is None:
            self.publish_velocity(0.0, 0.0)
            return
        if not self.started or self.finished:
            self.publish_velocity(0.0, 0.0)
            return
        odom_timed_out = (
            self.last_odom_wall is None
            or time.monotonic() - self.last_odom_wall
                > float(self.get_parameter("odom_timeout").value)
        )
        if odom_timed_out:
            if not self.odom_stale:
                self.get_logger().error(
                    "Odometry timeout; commanding zero velocity until feedback returns."
                )
            self.odom_stale = True
            self.command_v = 0.0
            self.command_w = 0.0
            self.publish_velocity(0.0, 0.0)
            return

        now = self.get_clock().now()
        if self.odom_stale:
            self.odom_stale = False
            self.last_control_time = now
            if self.phase == "tracking":
                recovery_reference = self.reference_at(
                    min(self.trajectory_time, self.generator.duration)
                )
                position_error = math.hypot(
                    self.state.x - recovery_reference.x,
                    self.state.y - recovery_reference.y,
                )
                heading_error = abs(wrap_angle(
                    self.state.theta - recovery_reference.theta
                ))
                self.begin_recovery(now, position_error, heading_error)
                self.run_recovery(now)
                return
            if self.phase == "recovery":
                self.recovery_start_time = now
                self.recovery_stable_since = None
                self.command_v = 0.0
                self.command_w = 0.0
                return

        dt = (now - self.last_control_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        dt = min(dt, 0.1)
        self.last_control_time = now

        if self.phase == "recovery":
            self.run_recovery(now)
            return

        if self.phase == "acquiring":
            dx = self.origin[0] - self.state.x
            dy = self.origin[1] - self.state.y
            distance = math.hypot(dx, dy)
            target_heading = math.atan2(dy, dx)
            heading_error = wrap_angle(target_heading - self.state.theta)

            # Drive gently to the separate path entry point. Turn first when
            # the target is not in front; reduce forward speed while misaligned.
            if distance <= 0.045 and abs(heading_error) <= 0.10:
                self.phase = "tracking"
                self.start_time = now
                self.last_control_time = now
                self.command_v = 0.0
                self.command_w = 0.0
                self.get_logger().info(
                    "Trajectory entry point reached. Starting SMC tracking now."
                )
                return

            max_v = min(0.12, float(self.get_parameter("max_linear_speed").value))
            max_w = min(0.8, float(self.get_parameter("max_angular_speed").value))
            self.command_w = self.clamp(1.8 * heading_error, max_w)
            alignment = max(0.0, math.cos(heading_error))
            self.command_v = min(max_v, 0.45 * distance) * alignment
            if abs(heading_error) > 0.45:
                self.command_v = 0.0
            self.publish_velocity(self.command_v, self.command_w)
            self.publish_live_tracking_pose(
                now, self.origin[0], self.origin[1], self.origin[2]
            )

            return

        # After recovery, synchronize reference progress with measured
        # forward motion. This prevents the path clock from running away while
        # the Gazebo velocity loop accelerates from a stationary reacquisition.
        progress_scale = 1.0
        if self.resume_tracking_since is not None:
            resume_elapsed = (now - self.resume_tracking_since).nanoseconds * 1e-9
            resume_reference = self.reference_at(self.trajectory_time)
            target_speed = abs(resume_reference.linear_velocity)
            if target_speed > 0.04:
                progress_scale = max(
                    0.0, min(1.0, self.state.linear_velocity / target_speed)
                )
            else:
                progress_scale = 1.0

            if progress_scale >= 0.85:
                if self.resume_tracking_stable_since is None:
                    self.resume_tracking_stable_since = now
                stable_resume = (
                    now - self.resume_tracking_stable_since
                ).nanoseconds * 1e-9
                if stable_resume >= 0.35:
                    self.resume_tracking_since = None
                    self.resume_tracking_stable_since = None
                    progress_scale = 1.0
                    self.get_logger().info(
                        "Recovery handoff complete: measured speed synchronized with reference."
                    )
            else:
                self.resume_tracking_stable_since = None

            if self.resume_tracking_since is not None and resume_elapsed > 8.0:
                reference = self.reference_at(self.trajectory_time)
                position_error = math.hypot(
                    self.state.x - reference.x, self.state.y - reference.y
                )
                heading_error = abs(wrap_angle(
                    self.state.theta - reference.theta
                ))
                self.get_logger().warning(
                    "Post-recovery motion did not synchronize within 8.0 s; "
                    "re-entering path recovery."
                )
                self.begin_recovery(now, position_error, heading_error)
                self.run_recovery(now)
                return

        self.trajectory_time += dt * progress_scale
        elapsed = self.trajectory_time
        trajectory_finished = elapsed >= self.generator.duration
        if trajectory_finished:
            final_elapsed = self.generator.duration
            if elapsed - final_elapsed > float(self.get_parameter("recovery_timeout").value):
                self.publish_velocity(0.0, 0.0)
                self.command_v = 0.0
                self.command_w = 0.0
                self.started = False
                self.finished = True
                self.phase = "idle"
                if self.logger is not None:
                    self.logger.close()
                    self.logger = None
                self.get_logger().error("Recovery timeout: robot stopped for safety; final reference point was not reached.")
                return
            reference = self.reference_at(final_elapsed)
            reference = ReferenceState(
                x=reference.x, y=reference.y, theta=reference.theta,
                linear_velocity=0.0, angular_velocity=0.0,
                linear_acceleration=0.0, angular_acceleration=0.0,
            )
        else:
            reference = self.reference_at(elapsed)

        if not trajectory_finished and self.resume_tracking_since is not None:
            # Apply the same time scaling to reference derivatives as to the
            # path clock, so the SMC sees a dynamically consistent reference.
            reference = ReferenceState(
                x=reference.x,
                y=reference.y,
                theta=reference.theta,
                linear_velocity=reference.linear_velocity * progress_scale,
                angular_velocity=reference.angular_velocity * progress_scale,
                linear_acceleration=reference.linear_acceleration * progress_scale * progress_scale,
                angular_acceleration=reference.angular_acceleration * progress_scale * progress_scale,
            )

        position_error = math.hypot(self.state.x - reference.x, self.state.y - reference.y)
        heading_error = abs(wrap_angle(self.state.theta - reference.theta))
        auto_threshold = float(self.get_parameter("auto_disturbance_threshold").value)
        auto_heading_threshold = float(
            self.get_parameter("recovery_trigger_heading").value
        )
        wall_now = time.monotonic()
        marker_duration = float(
            self.get_parameter("auto_disturbance_marker_duration").value
        )
        disturbance_detected = (
            position_error >= auto_threshold
            or heading_error >= auto_heading_threshold
        )
        if disturbance_detected and not self.auto_disturbance_latched:
            self.manual_disturbance_until = wall_now + marker_duration
            self.manual_disturbance_count += 1
            self.last_auto_disturbance_wall = wall_now
            self.auto_disturbance_latched = True
            self.get_logger().warning(
                f"ODOMETRY DISTURBANCE DETECTED #{self.manual_disturbance_count}: "
                f"position_error={position_error:.3f} m, "
                f"heading_error={heading_error:.3f} rad. "
                "Event marked from odometry; external force is not measured."
            )
        elif (
            position_error < 0.5 * auto_threshold
            and heading_error < 0.5 * auto_heading_threshold
        ):
            self.auto_disturbance_latched = False

        trigger_position = float(self.get_parameter("recovery_trigger_position").value)
        trigger_heading = float(self.get_parameter("recovery_trigger_heading").value)
        if (position_error >= trigger_position or heading_error >= trigger_heading):
            if self.begin_recovery(now, position_error, heading_error):
                self.run_recovery(now)
            return

        self.publish_live_tracking_pose(now, reference.x, reference.y, reference.theta)

        try:
            smc = compute_smc(self.state, reference, self.params)
        except ValueError as exc:
            self.started = False
            self.finished = True
            self.phase = "idle"
            self.command_v = 0.0
            self.command_w = 0.0
            self.publish_velocity(0.0, 0.0)
            if self.logger is not None:
                self.logger.close()
                self.logger = None
            self.get_logger().error(f"Experiment aborted by SMC validity limit: {exc}")
            return

        # At the end of the reference trajectory, use a dedicated pose
        # regulator instead of integrating the SMC acceleration. This avoids
        # carrying the previous cruise velocity into the final-point hold.
        if trajectory_finished:
            dx_final = reference.x - self.state.x
            dy_final = reference.y - self.state.y
            distance_final = math.hypot(dx_final, dy_final)
            final_heading_error = wrap_angle(reference.theta - self.state.theta)
            position_tolerance = float(self.get_parameter("recovery_tolerance").value)
            heading_tolerance = float(self.get_parameter("recovery_heading_tolerance").value)

            if distance_final > position_tolerance:
                target_heading = math.atan2(dy_final, dx_final)
                heading_error = wrap_angle(target_heading - self.state.theta)
                self.command_w = self.clamp(1.8 * heading_error, 0.55)
                if abs(heading_error) > 0.45:
                    self.command_v = 0.0
                else:
                    self.command_v = min(0.10, 0.65 * distance_final) * max(0.0, math.cos(heading_error))
            else:
                self.command_v = 0.0
                self.command_w = self.clamp(1.5 * final_heading_error, 0.45)

            if distance_final <= position_tolerance and abs(final_heading_error) <= heading_tolerance:
                self.command_v = 0.0
                self.command_w = 0.0

            if self.logger is not None:
                error_dx = self.state.x - reference.x
                error_dy = self.state.y - reference.y
                ref_c, ref_s = math.cos(reference.theta), math.sin(reference.theta)
                final_x_error = ref_c * error_dx + ref_s * error_dy
                final_y_error = -ref_s * error_dx + ref_c * error_dy
                self.logger.write(
                    time_s=elapsed,
                    experiment_time_s=(time.monotonic() - self.experiment_start_wall),
                    trajectory_time_s=elapsed,
                    phase="finalizing",
                    recovery_attempt=self.recovery_attempts,
                    trajectory_progress_s=self.generator.length,
                    recovery_target_s=float("nan"),
                    recovery_distance_m=float("nan"),
                    recovery_elapsed_s=float("nan"),
                    disturbance_active=0,
                    disturbance_force_x=0.0, disturbance_force_y=0.0,
                    disturbance_force_z=0.0, disturbance_torque_x=0.0,
                    disturbance_torque_y=0.0, disturbance_torque_z=0.0,
                    actual_linear_velocity=self.state.linear_velocity,
                    actual_angular_velocity=self.state.angular_velocity,
                    disturbance_service_success=int(self.disturbance_service_success),
                    nominal_command_v=self.command_v,
                    nominal_command_omega=self.command_w,
                    trajectory=self.trajectory_name,
                    reference_x=reference.x, reference_y=reference.y,
                    reference_theta=reference.theta,
                    actual_x=self.state.x, actual_y=self.state.y,
                    actual_theta=self.state.theta,
                    x_error=final_x_error, y_error=final_y_error,
                    theta_error=wrap_angle(self.state.theta - reference.theta),
                    s1=float("nan"), s2=float("nan"),
                    d1=float("nan"), d2=float("nan"),
                    k1=float("nan"), k2=float("nan"),
                    u1=float("nan"), u2=float("nan"),
                    reference_v=0.0, reference_omega=0.0,
                    command_v=self.command_v, command_omega=self.command_w,
                )

            self.publish_velocity(self.command_v, self.command_w)
            if (distance_final <= position_tolerance
                    and abs(final_heading_error) <= heading_tolerance
                    and abs(self.state.linear_velocity) < 0.04
                    and abs(self.state.angular_velocity) < 0.08):
                self.started = False
                self.finished = True
                self.phase = "idle"
                if self.logger is not None:
                    self.logger.close()
                    self.logger = None
                self.get_logger().info(
                    f"Trajectory completed and robot stopped: "
                    f"position_error={distance_final:.3f} m, "
                    f"heading_error={final_heading_error:.3f} rad."
                )
            return

        # Acceleration-to-velocity adapter for the stock Gazebo diff-drive
        # plugin. The SMC law produces body accelerations, while /cmd_vel
        # accepts velocity setpoints, so integrate the acceleration into
        # persistent velocity references. Measured odometry remains the
        # feedback state used by the SMC law.
        a_v = self.clamp(
            smc.linear_acceleration_command,
            float(self.get_parameter("max_linear_acceleration").value),
        )
        a_w = self.clamp(
            smc.angular_acceleration_command,
            float(self.get_parameter("max_angular_acceleration").value),
        )
        self.command_v = self.clamp(
            self.command_v + a_v * dt,
            float(self.get_parameter("max_linear_speed").value),
        )
        self.command_w = self.clamp(
            self.command_w + a_w * dt,
            float(self.get_parameter("max_angular_speed").value),
        )
        disturbance_start = float(self.get_parameter("disturbance_start").value)
        disturbance_duration = float(self.get_parameter("disturbance_duration").value)
        if (self.enable_gazebo_disturbance
                and elapsed >= disturbance_start
                and not self.disturbance_triggered):
            self.trigger_physical_disturbance(elapsed)
        if (self.disturbance_applied and self.disturbance_start_elapsed is not None
                and elapsed >= self.disturbance_start_elapsed + disturbance_duration):
            self.clear_physical_disturbance()

        # The controller output remains untouched: the perturbation acts on
        # the simulated robot body through Gazebo's ApplyLinkWrench service.
        applied_v = self.command_v
        applied_w = self.command_w
        self.publish_velocity(applied_v, applied_w)
        disturbance_active = int(
            (self.disturbance_applied and self.disturbance_start_elapsed is not None
             and self.disturbance_start_elapsed <= elapsed
             < self.disturbance_start_elapsed + disturbance_duration)
            or (self.manual_disturbance_until is not None
                and time.monotonic() <= self.manual_disturbance_until)
        )
        disturbance_force_x = float(self.get_parameter("disturbance_force_x").value) if disturbance_active else 0.0
        disturbance_force_y = float(self.get_parameter("disturbance_force_y").value) if disturbance_active else 0.0
        disturbance_force_z = float(self.get_parameter("disturbance_force_z").value) if disturbance_active else 0.0
        disturbance_torque_x = float(self.get_parameter("disturbance_torque_x").value) if disturbance_active else 0.0
        disturbance_torque_y = float(self.get_parameter("disturbance_torque_y").value) if disturbance_active else 0.0
        disturbance_torque_z = float(self.get_parameter("disturbance_torque_z").value) if disturbance_active else 0.0

        self.logger.write(
            time_s=elapsed,
            experiment_time_s=(time.monotonic() - self.experiment_start_wall),
            trajectory_time_s=elapsed,
            phase="tracking",
            recovery_attempt=self.recovery_attempts,
            trajectory_progress_s=self.generator._distance_at_time(elapsed),
            recovery_target_s=float("nan"),
            recovery_distance_m=float("nan"),
            recovery_elapsed_s=float("nan"),
            disturbance_active=disturbance_active,
            disturbance_force_x=disturbance_force_x,
            disturbance_force_y=disturbance_force_y,
            disturbance_force_z=disturbance_force_z,
            disturbance_torque_x=disturbance_torque_x,
            disturbance_torque_y=disturbance_torque_y,
            disturbance_torque_z=disturbance_torque_z,
            actual_linear_velocity=self.state.linear_velocity,
            actual_angular_velocity=self.state.angular_velocity,
            disturbance_service_success=int(self.disturbance_service_success),
            nominal_command_v=self.command_v, nominal_command_omega=self.command_w,
            trajectory=self.trajectory_name,
            reference_x=reference.x, reference_y=reference.y, reference_theta=reference.theta,
            actual_x=self.state.x, actual_y=self.state.y, actual_theta=self.state.theta,
            x_error=smc.x_error, y_error=smc.y_error, theta_error=smc.theta_error,
            s1=smc.s_1, s2=smc.s_2, d1=smc.d_1, d2=smc.d_2,
            k1=smc.k_1, k2=smc.k_2, u1=smc.u_1, u2=smc.u_2,
            reference_v=reference.linear_velocity, reference_omega=reference.angular_velocity,
            command_v=applied_v, command_omega=applied_w,
        )

        second = int(elapsed)
        if second > self.last_log_second:
            self.last_log_second = second
            self.get_logger().info(
                f"t={elapsed:5.1f}s | xe={smc.x_error:+.3f} "
                f"ye={smc.y_error:+.3f} thetae={smc.theta_error:+.3f} "
                f"| s1={smc.s_1:+.3f} s2={smc.s_2:+.3f} "
                f"| v={self.command_v:+.3f} w={self.command_w:+.3f}"
            )

        if trajectory_finished:
            final_position_error = math.hypot(reference.x - self.state.x, reference.y - self.state.y)
            final_heading_error = abs(wrap_angle(reference.theta - self.state.theta))
            if (final_position_error <= float(self.get_parameter("recovery_tolerance").value)
                    and final_heading_error <= float(self.get_parameter("recovery_heading_tolerance").value)
                    and abs(self.state.linear_velocity) < 0.04
                    and abs(self.state.angular_velocity) < 0.08):
                self.publish_velocity(0.0, 0.0)
                self.started = False
                self.finished = True
                self.phase = "idle"
                if self.logger is not None:
                    self.logger.close()
                    self.logger = None
                self.get_logger().info(
                    f"Trajectory completed and final point recovered: "
                    f"position_error={final_position_error:.3f} m, "
                    f"heading_error={final_heading_error:.3f} rad."
                )
                return

        # The experiment ends after the final reference point is reached.

    def destroy_node(self):
        # Shutdown may already have invalidated the ROS context (Ctrl+C).
        # Cleanup must not publish through a destroyed publisher/context.
        try:
            if rclpy.ok():
                self.clear_physical_disturbance()
                self.publish_velocity(0.0, 0.0)
        except Exception:
            pass
        if self.logger is not None:
            self.logger.close()
            self.logger = None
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
