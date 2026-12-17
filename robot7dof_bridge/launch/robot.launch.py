"""
robot.launch.py - MoveIt2 + node cầu nối + scene_tools (C++), KHÔNG có ros2_control.

    ros2 launch robot7dof_bridge robot.launch.py sim:=true                 # robot ảo trong node cầu nối
    ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyUSB0        # robot thật
    ros2 launch robot7dof_bridge robot.launch.py workcell:=false           # không hiện khung + camera

Không chạy cùng lúc với demo.launch.py (cả hai cùng mở arm_controller/follow_joint_trajectory).

Khung camera + camera (workcell:=true, mặc định): giống gazebo.launch.py, lấy từ robot7dof_gazebo
(urdf/workcell.urdf.xacro, mesh CAD meshes/cam_frame_alu.stl + meshes/cam_head_black.stl, toạ độ world).
Chạy bằng một robot_state_publisher thứ hai trong namespace "workcell" (/workcell/robot_description) để MoveIt,
scene_tools và robot_state_publisher chính GIỮ NGUYÊN mô tả robot (không phải sửa SRDF). RViz hiện mesh qua
display "Khung camera" (config/robot.rviz). TF thêm: world -> cam_frame -> cam_design_link (vị trí camera theo CAD).
Khung chỉ để HIỂN THỊ: MoveIt chưa kiểm va chạm với nó (Gazebo có hộp cam_* trong Planning Scene, robot thật thì chưa).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (generate_move_group_launch, generate_moveit_rviz_launch,
                                           generate_rsp_launch, generate_static_virtual_joint_tfs_launch)


def workcell(context):
    """robot_state_publisher cho khung + camera (mesh CAD). Không có robot7dof_gazebo thì bỏ qua, báo một dòng."""
    if context.launch_configurations.get("workcell", "true").lower() not in ("1", "true", "yes"):
        return []
    try:
        share = get_package_share_directory("robot7dof_gazebo")
    except PackageNotFoundError:
        return [LogInfo(msg="workcell: chưa build robot7dof_gazebo -> không hiện khung camera")]
    import xacro
    desc = xacro.process_file(os.path.join(share, "urdf", "workcell.urdf.xacro"),
                              mappings={"robot": "false"}).toxml()
    return [Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
                 namespace="workcell", output="log", parameters=[{"robot_description": desc}])]


def generate_launch_description():
    mc = MoveItConfigsBuilder("robot7dof", package_name="robot7dof_moveit_config").to_moveit_configs()

    args = [
        DeclareLaunchArgument("sim", default_value="false", description="true = robot ảo, không cần cổng UART"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0", description="cổng UART nối STM32 (USART1)"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("workcell", default_value="true",
                              description="true = hiện khung + camera theo CAD (mesh của robot7dof_gazebo)"),
        # khai báo TRƯỚC phần RViz của MoveIt nên mặc định này thắng moveit.rviz; vẫn đổi được bằng rviz_config:=...
        DeclareLaunchArgument("rviz_config", default_value=PathJoinSubstitution(
            [FindPackageShare("robot7dof_bridge"), "config", "robot.rviz"]),
            description="moveit.rviz + display 'Khung camera'"),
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

    ld = LaunchDescription(args + [bridge, scene_tools, OpaqueFunction(function=workcell)])
    for part in (generate_static_virtual_joint_tfs_launch(mc), generate_rsp_launch(mc),
                 generate_move_group_launch(mc)):
        for e in part.entities:
            ld.add_action(e)
    ld.add_action(GroupAction(actions=list(generate_moveit_rviz_launch(mc).entities), scoped=False,
                              condition=IfCondition(LaunchConfiguration("rviz"))))
    return ld
