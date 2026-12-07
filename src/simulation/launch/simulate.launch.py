import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("simulate"),
        'config',
        'simulate_cfg.yaml'
    )

    # config = '/home/guo/HITCRT_QUAD/mjsim_ws/src/config/simulate_cfg.yaml'
    return LaunchDescription([
        DeclareLaunchArgument("start_keyframe", default_value="lying"),
        DeclareLaunchArgument("start_paused", default_value="false"),
        Node(
            package="simulate",
            executable="simulate_node",
            name="sim",
            namespace="quad",
            parameters=[
                config,
                {"start_keyframe": LaunchConfiguration("start_keyframe"),
                 "start_paused": ParameterValue(
                    LaunchConfiguration("start_paused"), value_type=bool),
                },
            ],
        ),
    ])
