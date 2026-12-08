"""Apply one bounded world-frame wrench to the simulated Burger."""
import rclpy
from gazebo_msgs.srv import ApplyLinkWrench
from geometry_msgs.msg import Point, Wrench
from rclpy.node import Node


class DisturbanceNode(Node):
    def __init__(self):
        super().__init__("smc_disturbance")
        self.declare_parameter("link_name", "burger::base_link")
        self.declare_parameter("reference_frame", "world")
        self.declare_parameter("delay", 10.0)
        self.declare_parameter("duration", 0.75)
        self.declare_parameter("force_x", 0.0)
        self.declare_parameter("force_y", 0.0)
        self.declare_parameter("force_z", 0.0)
        self.declare_parameter("torque_x", 0.0)
        self.declare_parameter("torque_y", 0.0)
        self.declare_parameter("torque_z", 0.12)
        self.declare_parameter("service", "/apply_link_wrench")
        self.client = self.create_client(
            ApplyLinkWrench, str(self.get_parameter("service").value)
        )
        self.trigger_time = self.get_clock().now()
        self.sent = False
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info("Gazebo link-wrench disturbance node armed.")

    def tick(self):
        if self.sent:
            return
        delay = float(self.get_parameter("delay").value)
        elapsed = (self.get_clock().now() - self.trigger_time).nanoseconds * 1e-9
        if elapsed < delay:
            return
        if not self.client.service_is_ready():
            if not self.client.wait_for_service(timeout_sec=0.0):
                self.get_logger().warning("Waiting for /apply_link_wrench.")
                return

        request = ApplyLinkWrench.Request()
        request.link_name = str(self.get_parameter("link_name").value)
        request.reference_frame = str(self.get_parameter("reference_frame").value)
        request.reference_point = Point()
        request.wrench = Wrench()
        for axis in ("x", "y", "z"):
            setattr(
                request.wrench.force,
                axis,
                float(self.get_parameter(f"force_{axis}").value),
            )
            setattr(
                request.wrench.torque,
                axis,
                float(self.get_parameter(f"torque_{axis}").value),
            )
        request.start_time.sec = 0
        request.start_time.nanosec = 0
        duration = float(self.get_parameter("duration").value)
        if duration <= 0.0:
            self.get_logger().error("Disturbance duration must be positive.")
            self.sent = True
            return
        request.duration.sec = int(duration)
        request.duration.nanosec = int((duration - int(duration)) * 1e9)

        future = self.client.call_async(request)
        future.add_done_callback(self.on_response)
        self.sent = True
        self.get_logger().info(
            f"Applying world-frame wrench to {request.link_name}: "
            f"Fx={request.wrench.force.x:.3f} N, "
            f"Fy={request.wrench.force.y:.3f} N, "
            f"Fz={request.wrench.force.z:.3f} N, "
            f"Tz={request.wrench.torque.z:.3f} Nm, duration={duration:.3f} s."
        )

    def on_response(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info(
                    f"Gazebo accepted the disturbance: {response.status_message}"
                )
            else:
                self.get_logger().error(
                    f"Gazebo rejected disturbance: {response.status_message}"
                )
        except Exception as exc:
            self.get_logger().error(f"Disturbance service call failed: {exc}")


def main(args=None):
    rclpy.init(args=args)
    node = DisturbanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
