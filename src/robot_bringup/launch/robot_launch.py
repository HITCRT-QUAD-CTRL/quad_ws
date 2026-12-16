import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("robot_bringup")
    posture_cfg = os.path.join(bringup_share, "config", "posture.yaml")
    rl_cfg = os.path.join(bringup_share, "config", "rl.yaml")
    sim_bridge_cfg = os.path.join(bringup_share, "config", "sim_bridge.yaml")
    policy_cfg = os.path.join(
        get_package_share_directory("inference_pc"), "config", "policy.yaml")
    inference_rknn_cfg = os.path.join(
        get_package_share_directory("inference_rknn"),
        "config", "inference_rknn.yaml")
    imu_cfg = os.path.join(
        get_package_share_directory("imu"), "config", "imu.yaml")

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

    joint_motors_node = Node(
        package="joint_motors",
        executable="joint_motors_node",
        name="joint_motors_node",
        namespace="quad",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_joint_motors")),
    )

    joint_motors_im6014_node = Node(
        package="joint_motors_im6014",
        executable="joint_motors_im6014_node",
        name="joint_motors_im6014_node",
        namespace="quad",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_joint_motors_im6014")),
    )

    joint_motors_m8010_node = Node(
        package="joint_motors_m8010",
        executable="joint_motors_m8010_node",
        name="joint_motors_m8010_node",
        namespace="quad",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_joint_motors_m8010")),
    )

    inference_pc_node = Node(
        package="inference_pc",
        executable="policy_runner_pc",
        name="policy_runner_pc",
        namespace="quad",
        output="screen",
        parameters=[
            policy_cfg,
            {"model_path": LaunchConfiguration("policy_path")},
        ],
        condition=IfCondition(LaunchConfiguration("enable_pc_inference")),
    )

    inference_rknn_node = Node(
        package="inference_rknn",
        executable="inference_rknn_node",
        name="inference_rknn_node",
        namespace="quad",
        output="screen",
        parameters=[inference_rknn_cfg],
        condition=IfCondition(LaunchConfiguration("enable_rknn_inference")),
    )

    imu_node = Node(
        package="imu",
        executable="imu_node",
        name="imu_node",
        namespace="quad",
        output="screen",
        parameters=[imu_cfg],
        condition=IfCondition(LaunchConfiguration("enable_imu")),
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
            "enable_joystick", default_value="true",
            description="是否启动手柄节点(需要 pygame)"),
        DeclareLaunchArgument(
            "enable_sim_bridge", default_value="true",
            description="是否启动仿真 PD 桥；实机联调时设 false"),
        DeclareLaunchArgument(
            "enable_joint_motors", default_value="false",
            description="是否启用实机电机节点"),
        DeclareLaunchArgument(
            "enable_joint_motors_im6014", default_value="false",
            description="是否启用 IM6014 串口电机节点"),
        DeclareLaunchArgument(
            "enable_joint_motors_m8010", default_value="false",
            description="是否启用 M8010-6 四路 RS485 串口电机节点"),
        DeclareLaunchArgument(
            "enable_imu", default_value="false",
            description="是否启用实机 IMU 串口节点"),
        DeclareLaunchArgument(
            "enable_pc_inference", default_value="true",
            description="是否启动 PC ONNX 推理节点"),
        DeclareLaunchArgument(
            "enable_rknn_inference", default_value="false",
            description="是否启动板端 RKNN 推理节点"),
        DeclareLaunchArgument(
            "policy_path", default_value="",
            description="空 = inference_pc 包内 models/policy.onnx"),

        posture_node,
        rl_node,
        sim_bridge_node,
        joint_motors_node,
        joint_motors_im6014_node,
        joint_motors_m8010_node,
        imu_node,
        inference_pc_node,
        inference_rknn_node,
        state_machine_node,
        joystick_pub_node,
        joystick_handler_node,
    ])
