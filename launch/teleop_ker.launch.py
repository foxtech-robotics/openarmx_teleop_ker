from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_hampel", default_value="false"),
        DeclareLaunchArgument("publish_gripper", default_value="true"),
        DeclareLaunchArgument(
            "connection", default_value="usb",
            choices=["usb", "wifi"],
            description="KER transport: usb (default) or wifi",
        ),
        DeclareLaunchArgument(
            "wifi_host", default_value="openarm-ker.local",
            description="KER Wi-Fi hostname or IPv4 address",
        ),
        DeclareLaunchArgument("wifi_port", default_value="19090"),
        DeclareLaunchArgument("wifi_connect_timeout", default_value="3.0"),
        DeclareLaunchArgument("wifi_socket_timeout", default_value="0.02"),
        DeclareLaunchArgument("wifi_diagnostics_period", default_value="5.0"),
        DeclareLaunchArgument(
            "robot",
            default_value="openarm_2.0",
            description="Config filename stem under the package config directory",
        ),
        DeclareLaunchArgument(
            "config_file",
            default_value="",
            description="Absolute YAML path; takes precedence over robot",
        ),
        Node(
            package="openarmx_teleop_ker",
            executable="openarmx_teleop_ker",
            name="openarmx_teleop_ker",
            output="screen",
            parameters=[{
                "use_hampel": LaunchConfiguration("use_hampel"),
                "publish_gripper": LaunchConfiguration("publish_gripper"),
                "connection": LaunchConfiguration("connection"),
                "wifi_host": LaunchConfiguration("wifi_host"),
                "wifi_port": LaunchConfiguration("wifi_port"),
                "wifi_connect_timeout": LaunchConfiguration("wifi_connect_timeout"),
                "wifi_socket_timeout": LaunchConfiguration("wifi_socket_timeout"),
                "wifi_diagnostics_period": LaunchConfiguration("wifi_diagnostics_period"),
                "robot": LaunchConfiguration("robot"),
                "config_file": LaunchConfiguration("config_file"),
            }],
        ),
    ])
