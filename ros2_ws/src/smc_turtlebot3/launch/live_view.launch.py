"""Launch RViz2 with the live robot and trajectory displays."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("smc_turtlebot3")
    rviz_config = os.path.join(package_share, "rviz", "live_tracking.rviz")
    return LaunchDescription([
        Node(
            package="rviz2",
            executable="rviz2",
            name="smc_live_tracking_view",
            arguments=["-d", rviz_config],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )
    ])
