"""Launch the SMC controller against a physical TurtleBot3.

Start turtlebot3_bringup/robot.launch.py on the robot first. This launch file
does not start Gazebo and never requests Gazebo wrench disturbances.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory("smc_turtlebot3")
    trajectory = LaunchConfiguration("trajectory")
    initial_error = LaunchConfiguration("initial_x_error")
    speed_scale = LaunchConfiguration("trajectory_speed_scale")
    geometry_scale = LaunchConfiguration("trajectory_geometry_scale")
    launch_rviz = LaunchConfiguration("launch_rviz")
    rviz_config = os.path.join(package_share, "rviz", "live_tracking.rviz")

    controller = Node(
        package="smc_turtlebot3",
        executable="smc_controller",
        name="smc_controller",
        output="screen",
        parameters=[
            os.path.join(package_share, "config", "real_robot.yaml"),
            {
                "use_sim_time": False,
                "trajectory": trajectory,
                "initial_x_error": ParameterValue(initial_error, value_type=float),
                "trajectory_speed_scale": ParameterValue(speed_scale, value_type=float),
                "trajectory_geometry_scale": ParameterValue(geometry_scale, value_type=float),
                "enable_gazebo_disturbance": False,
            },
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="smc_live_tracking_view",
        arguments=["-d", rviz_config],
        output="screen",
        parameters=[{"use_sim_time": False}],
        condition=IfCondition(launch_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument("trajectory", default_value="figure_eight"),
        DeclareLaunchArgument("initial_x_error", default_value="0.15"),
        DeclareLaunchArgument("trajectory_speed_scale", default_value="0.45"),
        DeclareLaunchArgument("trajectory_geometry_scale", default_value="0.40"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        controller,
        rviz,
    ])
