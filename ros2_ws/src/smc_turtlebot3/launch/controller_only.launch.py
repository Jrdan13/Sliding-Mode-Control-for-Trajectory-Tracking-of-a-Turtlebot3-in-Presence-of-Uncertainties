"""Launch only the SMC controller; Gazebo must already be running."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory("smc_turtlebot3")
    trajectory = LaunchConfiguration("trajectory")
    initial_error = LaunchConfiguration("initial_x_error")
    delta_alpha = LaunchConfiguration("delta_alpha_max")
    delta_beta = LaunchConfiguration("delta_beta_max")
    enable_disturbance = LaunchConfiguration("enable_disturbance")

    controller = Node(
        package="smc_turtlebot3",
        executable="smc_controller",
        output="screen",
        parameters=[
            os.path.join(package_share, "config", "controller.yaml"),
            {
                "trajectory": trajectory,
                "initial_x_error": ParameterValue(initial_error, value_type=float),
                "delta_alpha_max": ParameterValue(delta_alpha, value_type=float),
                "delta_beta_max": ParameterValue(delta_beta, value_type=float),
                "use_sim_time": True,
                "enable_gazebo_disturbance": ParameterValue(
                    enable_disturbance, value_type=bool
                ),
            },
        ],
    )
    return LaunchDescription([
        DeclareLaunchArgument("trajectory", default_value="figure_eight"),
        DeclareLaunchArgument("initial_x_error", default_value="0.50"),
        DeclareLaunchArgument("delta_alpha_max", default_value="0.0"),
        DeclareLaunchArgument("delta_beta_max", default_value="0.0"),
        DeclareLaunchArgument("enable_disturbance", default_value="true"),
        controller,
    ])
