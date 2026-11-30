"""Launch the empty TurtleBot3 world and SMC experiment."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = get_package_share_directory("turtlebot3_gazebo")
    trajectory = LaunchConfiguration("trajectory")
    initial_error = LaunchConfiguration("initial_x_error")
    empty_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "empty_world.launch.py")
        )
    )
    controller = Node(
        package="smc_turtlebot3",
        executable="smc_controller",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "trajectory": trajectory,
            "initial_x_error": initial_error,
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("trajectory", default_value="trajectory_1"),
        DeclareLaunchArgument("initial_x_error", default_value="0.50"),
        SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger"),
        empty_world,
        controller,
    ])
