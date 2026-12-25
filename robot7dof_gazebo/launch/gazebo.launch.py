"""Gazebo (Harmonic) + MoveIt + scene_tools cho robot 7 bậc: thay cho robot.launch.py sim:=true.

    ros2 launch robot7dof_gazebo gazebo.launch.py                       # có giao diện Gazebo và RViz
    ros2 launch robot7dof_gazebo gazebo.launch.py gui:=false rviz:=false   # chạy nền (máy yếu / chạy hàng loạt)
    ros2 launch robot7dof_gazebo gazebo.launch.py cam_z:=650   # dời camera ảo (mm, hệ world); mesh khung không dời theo
    ros2 launch robot7dof_gazebo gazebo.launch.py workcell:=false   # không vẽ mesh khung (hiện hộp bao thay thế)

Khác robot.launch.py sim:=true ở chỗ: không có node cầu nối; robot do gz_ros2_control điều khiển (cùng tên
arm_controller/follow_joint_trajectory); /robot/stop do stop_shim cung cấp; có camera độ sâu ảo
(/camera/color/image_raw, /camera/depth/image_raw 16UC1 mm, /camera/color/camera_info); vật cản trong Gazebo
được scene_sync đồng bộ sang Planning Scene. Mọi node của MoveIt chạy theo đồng hồ mô phỏng (use_sim_time).
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

WORLD = "workcell"


def setup(context):
    a = {k: context.launch_configurations[k] for k in
         ("gui", "rviz", "moveit", "grasp_assist", "workcell", "cam_x", "cam_y", "cam_z", "depth_noise")}
    on = lambda k: a[k].lower() in ("1", "true", "yes")  # noqa: E731
    share = get_package_share_directory("robot7dof_gazebo")
    from robot7dof_gazebo.world import make_world

    cam = (float(a["cam_x"]), float(a["cam_y"]), float(a["cam_z"]))
    world_file = "/tmp/robot7dof_workcell.sdf"
    with open(world_file, "w") as f:
        f.write(make_world(cam, WORLD, float(a["depth_noise"]), frame_visible=not on("workcell")))

    # Gazebo cần tìm được mesh "package://robot7dof_description/meshes/..."
    res = os.pathsep.join(
        [os.path.dirname(get_package_share_directory(p)) for p in ("robot7dof_description", "robot7dof_gazebo")]
        + [os.environ.get("GZ_SIM_RESOURCE_PATH", "")])

    controllers = os.path.join(share, "config", "controllers.yaml")
    xacro_file = os.path.join(share, "urdf", "robot_gz.urdf.xacro")
    # MoveIt: chỉ robot (khung camera kiểm va chạm qua hộp cam_* trong Planning Scene, không phải sửa SRDF).
    # robot_state_publisher + Gazebo: trạm đầy đủ (robot + khung camera mesh) khi workcell:=true.
    mc = (MoveItConfigsBuilder("robot7dof", package_name="robot7dof_moveit_config")
          .robot_description(file_path=xacro_file, mappings={"sim_mode": "gazebo", "controllers": controllers,
                                                             "workcell": "false"})
          .to_moveit_configs())
    import xacro
    full_desc = {"robot_description": xacro.process_file(
        xacro_file, mappings={"sim_mode": "gazebo", "controllers": controllers,
                              "workcell": "true" if on("workcell") else "false"}).toxml()}
    sim_time = {"use_sim_time": True}

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch",
                                                   "gz_sim.launch.py")),
        launch_arguments={"gz_args": ("-r " if on("gui") else "-r -s ") + world_file,
                          "on_exit_shutdown": "true"}.items())
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="log",
               parameters=[full_desc, sim_time])
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-world", WORLD, "-topic", "robot_description", "-name", "robot7dof"])
    ctrl = Node(package="controller_manager", executable="spawner", output="screen",
                arguments=["joint_state_broadcaster", "arm_controller", "gripper_controller",
                           "--controller-manager-timeout", "60"], parameters=[sim_time])
    w = f"/world/{WORLD}"
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="log",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                   "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                   "/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
                   "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                   f"{w}/create@ros_gz_interfaces/srv/SpawnEntity",
                   f"{w}/remove@ros_gz_interfaces/srv/DeleteEntity",
                   f"{w}/set_pose@ros_gz_interfaces/srv/SetEntityPose"],
        remappings=[("/camera/image", "/camera/color/image_raw"),
                    ("/camera/depth_image", "/camera/depth/image_raw_m"),
                    ("/camera/camera_info", "/camera/color/camera_info")])
    # Tư thế model (kèm tên) không đi qua cầu nối vì bản đổi Pose_V -> TFMessage bỏ mất tên;
    # scene_sync và gz_scene đọc thẳng /world/workcell/pose/info (xem gzpose.py).
    # TF camera: world -> camera_link (đúng tư thế model camera trong world) -> camera_color_optical_frame.
    # Trên robot thật, world -> camera_link do bước hiệu chuẩn giai đoạn 6 phát (camera_tf.launch.py).
    tf_cam = Node(package="tf2_ros", executable="static_transform_publisher", output="log",
                  arguments=["--x", str(cam[0] / 1000), "--y", str(cam[1] / 1000), "--z", str(cam[2] / 1000),
                             "--roll", "0", "--pitch", str(math.pi / 2), "--yaw", str(math.pi / 2),
                             "--frame-id", "world", "--child-frame-id", "camera_link"], parameters=[sim_time])
    tf_opt = Node(package="tf2_ros", executable="static_transform_publisher", output="log",
                  arguments=["--roll", str(-math.pi / 2), "--pitch", "0", "--yaw", str(-math.pi / 2),
                             "--frame-id", "camera_link", "--child-frame-id", "camera_color_optical_frame"],
                  parameters=[sim_time])
    nodes = [SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", res), gz, rsp, spawn, bridge, tf_cam, tf_opt,
             RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[ctrl])),
             Node(package="robot7dof_gazebo", executable="depth_mm", output="log"),
             Node(package="robot7dof_gazebo", executable="stop_shim", output="log"),
             Node(package="robot7dof_gazebo", executable="scene_sync", output="screen",
                  parameters=[{"world": WORLD}])]
    if on("moveit"):
        nodes += [
            Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                 parameters=[mc.to_dict(), sim_time]),
            Node(package="robot7dof_scene_tools", executable="scene_tools", name="scene_tools", output="screen",
                 parameters=[mc.robot_description, mc.robot_description_semantic, mc.robot_description_kinematics,
                             mc.joint_limits, sim_time]),
            Node(package="robot7dof_bridge", executable="hmi_monitor", name="hmi_monitor", output="screen",
                 parameters=[sim_time]),
            Node(package="robot7dof_bridge", executable="hmi_gateway", output="screen",
                 parameters=[os.path.join(get_package_share_directory("robot7dof_bridge"), "config", "hmi.yaml"), sim_time]),
            Node(package="robot7dof_bridge", executable="twin_recorder", name="twin_recorder", output="screen"),
        ]
        if on("grasp_assist"):
            nodes.append(Node(package="robot7dof_gazebo", executable="grasp_assist", output="screen",
                              parameters=[{"world": WORLD}, sim_time]))
    if on("rviz"):
        rv = os.path.join(get_package_share_directory("robot7dof_moveit_config"), "config", "moveit.rviz")
        nodes.append(Node(package="rviz2", executable="rviz2", output="log", arguments=["-d", rv],
                          parameters=[mc.robot_description, mc.robot_description_semantic,
                                      mc.robot_description_kinematics, mc.planning_pipelines, mc.joint_limits,
                                      sim_time]))
    return nodes


def generate_launch_description():
    d = DeclareLaunchArgument
    return LaunchDescription([
        d("gui", default_value="true", description="false = Gazebo chạy nền, không cửa sổ"),
        d("rviz", default_value="true"),
        d("moveit", default_value="true", description="false = chỉ Gazebo + camera (thử giai đoạn 6)"),
        d("grasp_assist", default_value="true",
          description="true = vật gắn vào tay trong Planning Scene đi theo tay trong Gazebo (xem grasp_assist.py)"),
        d("workcell", default_value="true", description="true = hiện khung camera theo CAD (meshes/cam_frame.STL)"),
        d("cam_x", default_value="393.13"), d("cam_y", default_value="250"), d("cam_z", default_value="706.6",
          description="gốc camera = giữa mặt kính (mm, hệ world), theo CAD"),
        d("depth_noise", default_value="0.0015", description="độ lệch chuẩn nhiễu độ sâu (m)"),
        OpaqueFunction(function=setup),
    ])
