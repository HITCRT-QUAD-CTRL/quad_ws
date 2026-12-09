import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("imu"),
        "config",
        "imu.yaml",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "enable_listener",
            default_value="false",
            description="是否启动 IMU 调试监听节点"),

        Node(
            package="imu",
            executable="imu_node",
            name="imu_node",
            namespace="quad",
            parameters=[config],
            output="screen",
        ),
        Node(
            package="imu",
            executable="imu_listener",
            name="imu_listener",
            namespace="quad",
            condition=IfCondition(LaunchConfiguration("enable_listener")),
            output="screen",
        ),
    ])
