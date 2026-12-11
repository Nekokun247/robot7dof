"""
robot.launch.py - MoveIt2 + node cầu nối + scene_tools (C++), KHÔNG có ros2_control.

    ros2 launch robot7dof_bridge robot.launch.py sim:=true                 # robot ảo trong node cầu nối
    ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyUSB0        # robot thật

Không chạy cùng lúc với demo.launch.py (cả hai cùng mở arm_controller/follow_joint_trajectory).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (generate_move_group_launch, generate_moveit_rviz_launch,
                                           generate_rsp_launch, generate_static_virtual_joint_tfs_launch)


def generate_launch_description():
    mc = MoveItConfigsBuilder("robot7dof", package_name="robot7dof_moveit_config").to_moveit_configs()

    args = [
        DeclareLaunchArgument("sim", default_value="false", description="true = robot ảo, không cần cổng UART"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0", description="cổng UART nối STM32 (USART1)"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("params", default_value=PathJoinSubstitution(
            [FindPackageShare("robot7dof_bridge"), "config", "bridge.yaml"]), description="file tham số của node"),
    ]

    bridge = Node(
        package="robot7dof_bridge", executable="bridge", name="robot_bridge", output="screen",
        parameters=[LaunchConfiguration("params"), {
            "sim": ParameterValue(LaunchConfiguration("sim"), value_type=bool),
            "port": LaunchConfiguration("port"),
        }],
    )

    # robot7dof_scene_tools (C++): khoảng cách mesh thật + kiểm tra va chạm hàng loạt trên Planning Scene của MoveIt
    scene_tools = Node(
        package="robot7dof_scene_tools", executable="scene_tools", name="scene_tools", output="screen",
        parameters=[mc.robot_description, mc.robot_description_semantic, mc.robot_description_kinematics,
                    mc.joint_limits],
    )

    ld = LaunchDescription(args + [bridge, scene_tools])
    for part in (generate_static_virtual_joint_tfs_launch(mc), generate_rsp_launch(mc),
                 generate_move_group_launch(mc)):
        for e in part.entities:
            ld.add_action(e)
    ld.add_action(GroupAction(actions=list(generate_moveit_rviz_launch(mc).entities), scoped=False,
                              condition=IfCondition(LaunchConfiguration("rviz"))))
    return ld
