"""Start the STS3215 driver. `use_fake_bus:=true` runs it without hardware."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory("sts3215_ros2"), "config", "so101.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_fake_bus", default_value="false"),
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
        Node(
            package="sts3215_ros2",
            executable="driver_node",
            name="sts3215_driver",
            output="screen",
            parameters=[
                config,
                {
                    "use_fake_bus": ParameterValue(LaunchConfiguration("use_fake_bus"), value_type=bool),
                    "port": LaunchConfiguration("port"),
                },
            ],
        ),
    ])
