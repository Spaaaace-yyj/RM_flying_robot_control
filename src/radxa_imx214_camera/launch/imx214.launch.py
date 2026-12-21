from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def start_camera(context):
    path = Path(LaunchConfiguration("params_file").perform(context)).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f"IMX214 parameter file does not exist: {path}")
    return [Node(
        package="radxa_imx214_camera",
        executable="camera_node",
        name="imx214",
        parameters=[str(path)],
        output="screen",
    )]


def generate_launch_description():
    default_file = PathJoinSubstitution([
        FindPackageShare("radxa_imx214_camera"), "config", "imx214.yaml",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_file,
                              description="ROS 2 parameter YAML for /imx214"),
        OpaqueFunction(function=start_camera),
    ])
