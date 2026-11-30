"""ROS 2 trajectory-tracking controller for TurtleBot3 Burger.

The paper's torque-level SMC is retained for diagnostic signals. Because Burger
accepts velocity setpoints, a kinematic tracking adapter (with recovery mode)
converts the reference and pose errors to bounded cmd_vel commands.
"""
import math
import time
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from smc_turtlebot3.data_logger import ExperimentLogger
from smc_turtlebot3.smc_core import RobotState, SMCParameters, compute_smc, wrap_angle
from smc_turtlebot3.trajectory_generator import PaperTrajectoryGenerator


def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SMCControllerNode(Node):
    def __init__(self):
        super().__init__("smc_controller")
        defaults = {
            "odom_topic": "/odom", "cmd_vel_topic": "/cmd_vel",
            "trajectory": "trajectory_1", "initial_x_error": 0.50,
            "control_rate": 50.0, "alpha_nom": 1.0, "beta_nom": 1.0,
            "delta_alpha_max": 0.0, "delta_beta_max": 0.0,
            "boundary_layer": 0.05, "max_linear_speed": 0.22,
            "max_reverse_speed": 0.08, "max_angular_speed": 1.5,
            "max_linear_acceleration": 0.35, "max_angular_acceleration": 2.0,
            "odom_timeout": 0.50, "results_dir": "results",
            "kx": 0.8, "ky": 1.5, "k_theta": 2.2,
            "recovery_angle": 1.20,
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
        self.publisher = self.create_publisher(Twist, str(self.get_parameter("cmd_vel_topic").value), 10)
        self.subscription = self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self.odom_callback, 10)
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
        self.get_logger().info("Velocity tracking adapter ready; waiting for odometry.")

    def odom_callback(self, msg):
        yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.odom = RobotState(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
                               msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.last_odom_wall = time.monotonic()
        if self.origin is None:
            offset = float(self.get_parameter("initial_x_error").value)
            self.origin = (self.odom.x - offset * math.cos(yaw),
                           self.odom.y - offset * math.sin(yaw), yaw)
            self.start_time = self.get_clock().now()
            self.last_control_time = self.start_time
            self.logger = ExperimentLogger(self.trajectory_name, str(self.get_parameter("results_dir").value))
            self.get_logger().info(f"Reference initialized; initial longitudinal offset={offset:.3f} m. CSV: {self.logger.path}")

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
        return ReferenceState(x=x0 + c * local.x - s * local.y,
            y=y0 + s * local.x + c * local.y, theta=wrap_angle(yaw0 + local.theta),
            linear_velocity=local.linear_velocity, angular_velocity=local.angular_velocity,
            linear_acceleration=local.linear_acceleration, angular_acceleration=local.angular_acceleration)

    def diagnostic(self, reference):
        """SMC diagnostics, with finite sliding surfaces even during recovery."""
        try:
            return compute_smc(self.odom, reference, self.params)
        except ValueError:
            dx, dy = self.odom.x-reference.x, self.odom.y-reference.y
            c, s = math.cos(reference.theta), math.sin(reference.theta)
            ex, ey = c*dx+s*dy, -s*dx+c*dy
            et = wrap_angle(self.odom.theta-reference.theta)
            exdot = self.odom.linear_velocity*math.cos(et)+reference.angular_velocity*ey-reference.linear_velocity
            eydot = self.odom.linear_velocity*math.sin(et)-reference.angular_velocity*ex
            etdot = self.odom.angular_velocity-reference.angular_velocity
            s1 = exdot+self.params.gamma_1*ex
            s2 = etdot+self.params.gamma_2*et+self.params.gamma_0*(1 if et>0 else -1 if et<0 else 0)*abs(ey)
            return SimpleNamespace(x_error=ex,y_error=ey,theta_error=et,x_error_rate=exdot,
                y_error_rate=eydot,theta_error_rate=etdot,s_1=s1,s_2=s2,d_1=0.0,d_2=0.0,
                k_1=0.0,k_2=0.0,u_1=0.0,u_2=0.0,
                linear_acceleration_command=0.0,angular_acceleration_command=0.0)

    def control_callback(self):
        if self.odom is None or self.origin is None or self.finished:
            return
        timeout = float(self.get_parameter("odom_timeout").value)
        if self.last_odom_wall is None or time.monotonic()-self.last_odom_wall > timeout:
            self.publish_velocity(0.0,0.0)
            self.get_logger().error("Odometry timeout; zero velocity commanded.")
            return
        now = self.get_clock().now()
        elapsed = (now-self.start_time).nanoseconds*1e-9
        dt = (now-self.last_control_time).nanoseconds*1e-9
        if dt <= 0.0:
            return
        dt=min(dt,0.05)
        self.last_control_time=now
        ref=self.make_world_reference(elapsed)
        out=self.diagnostic(ref)
        ex,ey,eth=out.x_error,out.y_error,out.theta_error

        # Recovery: rotate toward path tangent first, without translating.
        recovery_threshold=float(self.get_parameter("recovery_angle").value)
        if abs(eth) > recovery_threshold:
            v_target=0.0
            w_target=self.clamp(-float(self.get_parameter("k_theta").value)*eth,
                               float(self.get_parameter("max_angular_speed").value))
        else:
            # Robot-minus-reference errors: feedback signs are negative.
            v_target=ref.linear_velocity*math.cos(eth)-float(self.get_parameter("kx").value)*ex
            v_target=self.clamp(v_target,float(self.get_parameter("max_linear_speed").value))
            v_target=max(-float(self.get_parameter("max_reverse_speed").value),v_target)
            # Lateral correction scales with reference speed; heading correction
            # remains active near zero speed to orient the robot at path start.
            w_target=ref.angular_velocity-float(self.get_parameter("ky").value)*ref.linear_velocity*ey-float(self.get_parameter("k_theta").value)*eth
            w_target=self.clamp(w_target,float(self.get_parameter("max_angular_speed").value))

        # Rate-limit velocity setpoints to avoid command steps / wheel slip.
        dv=float(self.get_parameter("max_linear_acceleration").value)*dt
        dw=float(self.get_parameter("max_angular_acceleration").value)*dt
        self.command_v += self.clamp(v_target-self.command_v,dv)
        self.command_w += self.clamp(w_target-self.command_w,dw)
        self.publish_velocity(self.command_v,self.command_w)

        self.logger.write(time_s=elapsed, disturbance_active=0, trajectory=self.trajectory_name,
            reference_x=ref.x,reference_y=ref.y,reference_theta=ref.theta,
            actual_x=self.odom.x,actual_y=self.odom.y,actual_theta=self.odom.theta,
            x_error=ex,y_error=ey,theta_error=eth,s1=out.s_1,s2=out.s_2,
            d1=out.d_1,d2=out.d_2,k1=out.k_1,k2=out.k_2,u1=out.u_1,u2=out.u_2,
            reference_v=ref.linear_velocity,reference_omega=ref.angular_velocity,
            command_v=self.command_v,command_omega=self.command_w)
        if int(elapsed)!=int(max(0.0,elapsed-dt)):
            mode="RECOVERY" if abs(eth)>recovery_threshold else "TRACK"
            self.get_logger().info(f"t={elapsed:5.1f}s | {mode} | ex={ex:+.3f} ey={ey:+.3f} eθ={eth:+.3f} | v={self.command_v:+.2f} ω={self.command_w:+.2f}")
        if elapsed>=self.generator.duration+5.0:
            self.publish_velocity(0.0,0.0)
            self.finished=True
            self.logger.close()
            self.get_logger().info(f"Experiment completed. Data saved to {self.logger.path}")

    def destroy_node(self):
        self.publish_velocity(0.0,0.0)
        if self.logger is not None:
            self.logger.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node=SMCControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    main()
