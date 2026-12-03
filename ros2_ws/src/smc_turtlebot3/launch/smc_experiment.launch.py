"""Launch Gazebo and the paper-SMC experiment with optional disturbance."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = get_package_share_directory("turtlebot3_gazebo")
    package_share = get_package_share_directory("smc_turtlebot3")
    trajectory = LaunchConfiguration("trajectory")
    initial_error = LaunchConfiguration("initial_x_error")
    enable_disturbance = LaunchConfiguration("enable_disturbance")
    enable_dashboard = LaunchConfiguration("enable_dashboard")
    delta_alpha = LaunchConfiguration("delta_alpha_max")
    delta_beta = LaunchConfiguration("delta_beta_max")
    empty_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_share, "launch", "empty_world.launch.py"))
    )
    dashboard = Node(
        package="smc_turtlebot3", executable="live_dashboard", output="screen",
        arguments=["results", trajectory, initial_error],
        condition=IfCondition(enable_dashboard),
    )
    controller = Node(
        package="smc_turtlebot3", executable="smc_controller", output="screen",
        parameters=[
            os.path.join(package_share, "config", "controller.yaml"),
            {
                "trajectory": trajectory,
                "initial_x_error": ParameterValue(initial_error, value_type=float),
                "delta_alpha_max": ParameterValue(delta_alpha, value_type=float),
                "delta_beta_max": ParameterValue(delta_beta, value_type=float),
                "use_sim_time": True,
                "enable_gazebo_disturbance": False,
            },
        ],
    )
    disturbance = Node(
        package="smc_turtlebot3", executable="smc_disturbance", output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(enable_disturbance),
    )
    return LaunchDescription([
        DeclareLaunchArgument("trajectory", default_value="figure_eight"),
        DeclareLaunchArgument("initial_x_error", default_value="0.50"),
        DeclareLaunchArgument("enable_disturbance", default_value="false"),
        DeclareLaunchArgument("enable_dashboard", default_value="false"),
        DeclareLaunchArgument("delta_alpha_max", default_value="0.0"),
        DeclareLaunchArgument("delta_beta_max", default_value="0.0"),
        SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger"),
        empty_world, controller, dashboard, disturbance,
    ])
