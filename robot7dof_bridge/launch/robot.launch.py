"""
robot.launch.py - MoveIt2 + node cầu nối + scene_tools (C++), KHÔNG có ros2_control.

    ros2 launch robot7dof_bridge robot.launch.py sim:=true                 # robot ảo trong node cầu nối
    ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyUSB0        # robot thật
    ros2 launch robot7dof_bridge robot.launch.py workcell:=false           # chỉ robot, không có khung camera
    ros2 launch robot7dof_bridge robot.launch.py sim:=true vision:=true    # robot ảo + vật cản camera (dyn_obstacle_sim)

unity:=true: chạy kèm cổng nối Unity (unity_endpoint), khỏi mở thêm terminal.

vision (auto | true | false): chạy kèm vision_scene_sync (/obstacles/json -> Planning Scene). auto = bật với robot thật,
tắt với sim:=true — nếu bật mà không có camera, /vision_scene_sync/status báo ok = false và pick_place (--vision-gate
auto) sẽ chặn chuyển động. Tham số riêng: vision_params:=<file yaml> (mặc định: giá trị trong vision_scene_sync.py).
Camera + obstacle_detector vẫn chạy bằng robot7dof_vision camera.launch.py (máy có camera).

Không chạy cùng lúc với demo.launch.py (cả hai cùng mở arm_controller/follow_joint_trajectory).

Khung camera + camera (workcell:=true, mặc định) nằm TRONG mô tả robot của MoveIt (robot7dof_moveit_config/config/
robot7dof.urdf.xacro -> robot7dof_description/urdf/camera_frame.xacro): hình = mesh CAD, va chạm = bao lồi từng chi
tiết của mesh đó. Nhờ vậy move_group (OMPL), scene_tools, geom.py (CBF-QP, kiểm đường) đều tránh khung như tránh
một khâu đứng yên của robot, và khung không bị xoá khi pick_place nạp cảnh mới. RViz (MotionPlanning) và TF
(world -> cam_frame -> cam_design_link) có khung qua robot_state_publisher như mọi khâu khác.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (generate_move_group_launch, generate_moveit_rviz_launch,
                                           generate_rsp_launch, generate_static_virtual_joint_tfs_launch)


def setup(context):
    wc = context.launch_configurations.get("workcell", "true").lower() in ("1", "true", "yes")
    mc = (MoveItConfigsBuilder("robot7dof", package_name="robot7dof_moveit_config")
          .robot_description(mappings={"sim_mode": "mock", "camera_frame": "true" if wc else "false"})
          .to_moveit_configs())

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

    # Các node phục vụ màn hình Unity: chết thì tự mở lại. Không áp dụng cho bridge: phần điều khiển robot dừng thì phải có người xem
    again = dict(respawn=True, respawn_delay=2.0)

    # khoảng cách robot – vật cản cho bản sao số Unity; chỉ tính khi có node nghe /robot/clearance
    hmi_monitor = Node(package="robot7dof_bridge", executable="hmi_monitor", name="hmi_monitor", output="screen", **again)

    # nhận lệnh vận hành từ Unity (FK, IK, Home, tay kẹp, chạy chu trình...), trả lời từng lệnh; tham số: config/hmi.yaml
    hmi_gateway = Node(package="robot7dof_bridge", executable="hmi_gateway", name=None, output="screen",
                       parameters=[LaunchConfiguration("hmi_params")], **again)

    # ghi từng chu trình thành một phiên và phát lại cho Unity (topic /replay/...), xem twin_recorder.py
    recorder = Node(package="robot7dof_bridge", executable="twin_recorder", name="twin_recorder", output="screen", **again)

    out = [bridge, scene_tools, hmi_monitor, hmi_gateway, recorder]
    if context.launch_configurations.get("unity", "false").lower() in ("1", "true", "yes"):
        out.append(Node(package="robot7dof_bridge", executable="unity_endpoint", output="screen", **again))

    vis = context.launch_configurations.get("vision", "auto").lower()
    sim = context.launch_configurations.get("sim", "false").lower() in ("1", "true", "yes")
    if vis in ("1", "true", "yes") or (vis == "auto" and not sim):
        vp = context.launch_configurations.get("vision_params", "")
        out.append(Node(package="robot7dof_bridge", executable="vision_scene_sync", name="vision_scene_sync",
                        output="screen", parameters=[vp] if vp else []))

    for part in (generate_static_virtual_joint_tfs_launch(mc), generate_rsp_launch(mc),
                 generate_move_group_launch(mc)):
        out += list(part.entities)
    out.append(GroupAction(actions=list(generate_moveit_rviz_launch(mc).entities), scoped=False,
                           condition=IfCondition(LaunchConfiguration("rviz"))))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false", description="true = robot ảo, không cần cổng UART"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0", description="cổng UART nối STM32 (USART1)"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("workcell", default_value="true",
                              description="true = khung + camera theo CAD trong mô tả robot (hiện + kiểm va chạm)"),
        DeclareLaunchArgument("vision", default_value="auto",
                              description="vision_scene_sync: auto (bật với robot thật, tắt với sim) | true | false"),
        DeclareLaunchArgument("unity", default_value="false", description="true = chạy kèm unity_endpoint (cổng nối màn hình Unity, 10000)"),
        DeclareLaunchArgument("vision_params", default_value="", description="file yaml tham số vision_scene_sync"),
        DeclareLaunchArgument("params", default_value=PathJoinSubstitution(
            [FindPackageShare("robot7dof_bridge"), "config", "bridge.yaml"]), description="file tham số của node"),
        DeclareLaunchArgument("hmi_params", default_value=PathJoinSubstitution(
            [FindPackageShare("robot7dof_bridge"), "config", "hmi.yaml"]), description="file tham số của hmi_gateway"),
        OpaqueFunction(function=setup),
    ])
