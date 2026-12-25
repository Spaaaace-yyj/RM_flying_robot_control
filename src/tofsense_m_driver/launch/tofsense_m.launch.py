import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    params = [LaunchConfiguration("config_file").perform(context)]

    for name, convert in (
        ("serial_port", str),
        ("baud_rate", int),
        ("output_mode", str),
        ("frame_id", str),
        ("module_id", int),
        ("query_rate_hz", float),
    ):
        text = LaunchConfiguration(name).perform(context)
        if text != "":
            params.append({name: convert(text)})

    return [
        Node(
            package="tofsense_m_driver",
            executable="tofsense_m_node",
            name="tofsense_m",
            output="screen",
            parameters=params,
        )
    ]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("tofsense_m_driver"), "config", "tofsense_m.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="YAML parameter file for tofsense_m_node",
            ),
            DeclareLaunchArgument(
                "serial_port",
                default_value="",
                description="Serial device, e.g. /dev/ttyUSB0 (empty: use config file)",
            ),
            DeclareLaunchArgument(
                "baud_rate",
                default_value="",
                description="UART baud rate (empty: use config file)",
            ),
            DeclareLaunchArgument(
                "output_mode",
                default_value="",
                description="active or inquire (empty: use config file)",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="",
                description="ROS frame_id (empty: use config file)",
            ),
            DeclareLaunchArgument(
                "module_id",
                default_value="",
                description="Query-mode module id, 0-255 (empty: use config file)",
            ),
            DeclareLaunchArgument(
                "query_rate_hz",
                default_value="",
                description="Query-mode rate in Hz (empty: use config file)",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
