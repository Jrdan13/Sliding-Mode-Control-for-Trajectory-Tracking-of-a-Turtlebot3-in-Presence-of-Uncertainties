from glob import glob
from setuptools import find_packages, setup

package_name = "smc_turtlebot3"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/analysis", glob("analysis/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Project Maintainer",
    maintainer_email="maintainer@example.com",
    description="Paper-based sliding-mode trajectory tracking experiments for TurtleBot3 Burger.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "smc_controller = smc_turtlebot3.smc_controller_node:main",
            "smc_disturbance = smc_turtlebot3.disturbance_node:main",
            "live_dashboard = smc_turtlebot3.live_dashboard:main",
            "live_robot_viewer = smc_turtlebot3.live_robot_viewer:main",
        ],
    },
)
