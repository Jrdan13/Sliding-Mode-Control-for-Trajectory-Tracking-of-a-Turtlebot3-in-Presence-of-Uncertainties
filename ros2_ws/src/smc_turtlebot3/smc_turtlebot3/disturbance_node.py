"""Apply one bounded physical wrench to the simulated Burger (project extension)."""
import rclpy
from gazebo_msgs.srv import ApplyBodyWrench
from geometry_msgs.msg import Wrench
from rclpy.node import Node


class DisturbanceNode(Node):
    def __init__(self):
        super().__init__("smc_disturbance")
        self.declare_parameter("body_name", "burger::base_link")
        self.declare_parameter("delay", 10.0)
        self.declare_parameter("duration", 0.25)
        self.declare_parameter("force_x", 1.0)
        self.declare_parameter("force_y", 0.0)
        self.declare_parameter("torque_z", 0.0)
        self.declare_parameter("service", "/apply_body_wrench")
        self.client = self.create_client(
            ApplyBodyWrench, str(self.get_parameter("service").value)
        )
        self.trigger_time = self.get_clock().now()
        self.sent = False
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info("Disturbance node armed.")

    def tick(self):
        if self.sent:
            return
        delay = float(self.get_parameter("delay").value)
        elapsed = (self.get_clock().now() - self.trigger_time).nanoseconds * 1e-9
        if elapsed < delay:
            return
        if not self.client.service_is_ready():
            if not self.client.wait_for_service(timeout_sec=0.0):
                self.get_logger().warning("Waiting for /apply_body_wrench.")
                return
        request = ApplyBodyWrench.Request()
        request.body_name = str(self.get_parameter("body_name").value)
        request.reference_frame = "world"
        request.wrench = Wrench()
        request.wrench.force.x = float(self.get_parameter("force_x").value)
        request.wrench.force.y = float(self.get_parameter("force_y").value)
        request.wrench.torque.z = float(self.get_parameter("torque_z").value)
        duration = float(self.get_parameter("duration").value)
        request.duration.sec = int(duration)
        request.duration.nanosec = int((duration - int(duration)) * 1e9)
        future = self.client.call_async(request)
        future.add_done_callback(self.on_response)
        self.sent = True
        self.get_logger().info(
            f"Applying wrench to {request.body_name}: "
            f"Fx={request.wrench.force.x:.3f} N, "
            f"Fy={request.wrench.force.y:.3f} N, "
            f"Tz={request.wrench.torque.z:.3f} Nm, duration={duration:.3f} s."
        )

    def on_response(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info("Gazebo accepted the disturbance.")
            else:
                self.get_logger().error(f"Gazebo rejected disturbance: {response.status_message}")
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
