"""Phát TF tĩnh world -> camera_link từ file kết quả hiệu chuẩn.

    ros2 launch robot7dof_vision camera_tf.launch.py [calib:=~/.ros/robot7dof_vision/camera_world.yaml]
"""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT = os.path.expanduser("~/.ros/robot7dof_vision/camera_world.yaml")


def make_tf(context):
    path = os.path.expanduser(LaunchConfiguration("calib").perform(context))
    if not os.path.isfile(path):
        return [LogInfo(msg=f"[camera_tf] CHƯA CÓ {path}: chạy camera_calib trước. Không phát TF.")]
    with open(path, encoding="utf-8") as f:
        c = yaml.safe_load(f)["camera_world"]
    x, y, z = (str(v) for v in c["xyz_m"])
    qx, qy, qz, qw = (str(v) for v in c["quat_xyzw"])
    return [
        LogInfo(msg=f"[camera_tf] {c['parent']} -> {c['child']} từ {path}"),
        Node(package="tf2_ros", executable="static_transform_publisher", name="camera_world_tf",
             arguments=["--x", x, "--y", y, "--z", z, "--qx", qx, "--qy", qy, "--qz", qz, "--qw", qw,
                        "--frame-id", c["parent"], "--child-frame-id", c["child"]]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("calib", default_value=DEFAULT),
        OpaqueFunction(function=make_tf),
    ])
