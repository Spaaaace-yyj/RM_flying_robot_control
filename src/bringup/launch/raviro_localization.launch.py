"""Run only the RAVIRO estimator with the calibrated aircraft configuration.

Start D435, radxa_imx214_camera and the PX4 IMU bridge independently.
This launch does not start an FCU, arm the aircraft, or change localization
feedback. The existing VINS launch is unchanged.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("raviro")
    config = LaunchConfiguration("config_file")
    level = LaunchConfiguration("log_level")
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution(
                [share, "config", "rm_flying_robot.yaml"]),
            description="RAVIRO ROS 2 YAML with aircraft calibration"),
        DeclareLaunchArgument("log_level", default_value="info"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [share, "launch", "raviro.launch.py"])),
            launch_arguments={"config": config, "log_level": level}.items()),
    ])
