#!/usr/bin/env python3
"""Live 2D view of the real TurtleBot3 pose and controller reference."""
import math

import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LiveRobotViewer(Node):
    def __init__(self):
        super().__init__("smc_live_robot_viewer")
        self.actual_x = []
        self.actual_y = []
        self.reference_x = []
        self.reference_y = []
        self.robot_pose = None
        self.reference_pose = None
        self.create_subscription(Odometry, "/odom", self.odom_callback, 20)
        self.create_subscription(PoseStamped, "/smc/reference_pose", self.reference_callback, 20)

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.robot_pose = (p.x, p.y, yaw)
        self.actual_x.append(p.x)
        self.actual_y.append(p.y)

    def reference_callback(self, msg):
        p = msg.pose.position
        yaw = yaw_from_quaternion(msg.pose.orientation)
        self.reference_pose = (p.x, p.y, yaw)
        self.reference_x.append(p.x)
        self.reference_y.append(p.y)


def robot_triangle(x, y, yaw, length=0.28, width=0.19):
    points = [(length * 0.65, 0.0), (-length * 0.35, width / 2.0),
              (-length * 0.35, -width / 2.0)]
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def main(args=None):
    rclpy.init(args=args)
    node = LiveRobotViewer()

    plt.ion()
    fig, ax = plt.subplots(figsize=(9, 8))
    fig.canvas.manager.set_window_title("TurtleBot3 — Live trajectory tracking")
    ax.set_title("LIVE ROBOT TRACKING — Gazebo odometry")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.grid(True)
    ax.set_aspect("equal", adjustable="datalim")
    ref_line, = ax.plot([], [], "--", linewidth=1.6, label="Reference trajectory")
    actual_line, = ax.plot([], [], "-", linewidth=2.0, label="Actual robot path")
    ref_marker, = ax.plot([], [], "o", markersize=7, label="Reference position")
    robot_patch = Polygon([(0, 0), (0, 0), (0, 0)], closed=True, label="Robot")
    ax.add_patch(robot_patch)
    status = ax.text(0.02, 0.98, "Waiting for ROS odometry...", transform=ax.transAxes,
                     va="top", bbox={"facecolor": "white", "alpha": 0.8})
    ax.legend(loc="best")

    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.reference_x:
                ref_line.set_data(node.reference_x, node.reference_y)
            if node.actual_x:
                actual_line.set_data(node.actual_x, node.actual_y)
            if node.reference_pose:
                rx, ry, _ = node.reference_pose
                ref_marker.set_data([rx], [ry])
            if node.robot_pose:
                x, y, yaw = node.robot_pose
                robot_patch.set_xy(robot_triangle(x, y, yaw))
                status.set_text(f"Robot: x={x:.2f} m  y={y:.2f} m  yaw={yaw:.2f} rad")
            ax.relim()
            ax.autoscale_view()
            ax.set_aspect("equal", adjustable="datalim")
            fig.canvas.draw_idle()
            plt.pause(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        plt.close(fig)


if __name__ == "__main__":
    main()
