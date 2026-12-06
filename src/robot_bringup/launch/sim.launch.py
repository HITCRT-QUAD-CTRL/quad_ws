import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("robot_bringup")
    posture_cfg = os.path.join(bringup_share, "config", "posture.yaml")
    rl_cfg = os.path.join(bringup_share, "config", "rl.yaml")
    sim_bridge_cfg = os.path.join(bringup_share, "config", "sim_bridge.yaml")
    policy_cfg = os.path.join(
        get_package_share_directory("inference_pc"), "config", "policy.yaml")

    # 复用 ctrl_sim 的 MuJoCo launch（节点自带 namespace "quad"）
    simulate_share = get_package_share_directory("simulate")
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(simulate_share, "launch", "simulate.launch.py")),
        launch_arguments={
            "start_keyframe": LaunchConfiguration("start_keyframe"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("start_sim")),
    )

    has_pygame = importlib.util.find_spec("pygame") is not None
    if not has_pygame:
        print("[robot_bringup] pygame 未安装，手柄节点将被跳过"
              "(sudo apt install python3-pygame)")

    joystick_condition = IfCondition(PythonExpression([
        f"'{has_pygame}' == 'True' and '",
        LaunchConfiguration("enable_joystick"),
        "' == 'true'",
    ]))

    posture_node = Node(
        package="posture_controller",
        executable="pos_control_node",
        name="pos_control_node",
        namespace="quad",
        output="screen",
        parameters=[posture_cfg],
    )

    rl_node = Node(
        package="rl_controller",
        executable="rl_control_node",
        name="rl_control_node",
        namespace="quad",
        output="screen",
        parameters=[rl_cfg],
    )

    sim_bridge_node = Node(
        package="sim_bridge",
        executable="joint_control_node",
        name="joint_control_node",
        namespace="quad",
        output="screen",
        parameters=[sim_bridge_cfg],
        condition=IfCondition(LaunchConfiguration("enable_sim_bridge")),
    )

    inference_node = Node(
        package="inference_pc",
        executable="policy_runner_pc",
        name="policy_runner_pc",
        namespace="quad",
        output="screen",
        parameters=[
            policy_cfg,
            {"model_path": LaunchConfiguration("policy_path")},
        ],
    )

    state_machine_node = Node(
        package="state_machine",
        executable="state_machine",
        name="state_machine",
        namespace="quad",
        output="screen",
    )

    joystick_pub_node = Node(
        package="joystick_command",
        executable="joystick_input_node",
        name="joy_pub",
        namespace="quad",
        output="screen",
        condition=joystick_condition,
    )

    joystick_handler_node = Node(
        package="joystick_command",
        executable="joystick_handler_node",
        name="joy_handler",
        namespace="quad",
        output="screen",
        condition=joystick_condition,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "start_keyframe", default_value="home",
            description="MuJoCo 起始关键帧,RL 测试用 home(站姿)"),
        DeclareLaunchArgument(
            "start_sim", default_value="true",
            description="是否启动 MuJoCo(仿真分机运行时设 false)"),
        DeclareLaunchArgument(
            "enable_joystick", default_value="true",
            description="是否启动手柄节点(需要 pygame)"),
        DeclareLaunchArgument(
            "enable_sim_bridge", default_value="true",
            description="是否启动仿真 PD 桥；实机联调时设 false"),
        DeclareLaunchArgument(
            "policy_path", default_value="",
            description="空 = inference_pc 包内 models/policy.onnx"),

        sim_launch,
        posture_node,
        rl_node,
        sim_bridge_node,
        inference_node,
        state_machine_node,
        joystick_pub_node,
        joystick_handler_node,
    ])
