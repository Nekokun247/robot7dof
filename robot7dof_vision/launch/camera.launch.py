"""Camera Orbbec Gemini Max (SV1301S_U3) với cấu hình đã chốt sau Phần A của giai đoạn 6.

    ros2 launch robot7dof_vision camera.launch.py

Mặc định chạy:
  driver   ảnh màu 640x480@30 MJPG, độ sâu 640x400@30 Y11 căn theo ảnh màu (ra 640x480),
           tự phơi sáng (trần 330 để giữ 30 fps) + tự cân bằng trắng, tắt IR,
           tắt NoiseRemovalFilter của SDK (xóa mặt trên vật cao và hẹp)
  depth_filter   hiệu chỉnh độ sâu (inv_offset) + lọc -> /camera/depth_filtered/image_raw
  color_enhance  chuẩn hóa màu theo mảng giấy trắng -> /camera/color_enhanced/image_raw
  camera_tf      TF world -> camera_link (khi đã hiệu chuẩn ở Phần B)
Tắt từng phần: filter:=false enhance:=false tf:=false. Mở giao diện xem: view:=true. Mọi tham số trong PASS đổi được từ dòng lệnh.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

PASS = ["color_width", "color_height", "color_fps", "color_format",
        "depth_width", "depth_height", "depth_fps", "depth_format",
        "enable_color_auto_exposure", "color_exposure", "color_gain",
        "enable_color_auto_white_balance", "color_white_balance",
        "color_ae_max_exposure", "color_ae_max_gain",
        "enable_soft_filter", "soft_filter_max_diff", "soft_filter_speckle_size", "enable_laser",
        "enable_noise_removal_filter", "noise_removal_filter_min_diff", "noise_removal_filter_max_size"]
# Mặc định của dự án. NoiseRemovalFilter của SDK xóa mặt trên của vật cao và hẹp (hộp 3 cm x 104 mm
# lúc thấy lúc không), nên tắt; nhiễu đốm do node depth_filter xử lý (lọc điểm bay + trung vị).
DEFAULTS = {
    "color_width": "640", "color_height": "480", "color_fps": "30", "color_format": "MJPG",
    "depth_width": "640", "depth_height": "400", "depth_fps": "30", "depth_format": "Y11",
    "enable_color_auto_exposure": "true", "color_ae_max_exposure": "330",
    "enable_color_auto_white_balance": "true",
    "enable_noise_removal_filter": "false",
}
# Tham số mà file launch Orbbec (gemini_e) không khai báo: đặt thẳng vào node camera lúc khởi động
# bằng SetParameter (áp cho mọi node trong nhóm include), không qua launch argument.
NODE_PARAMS = ["enable_noise_removal_filter", "noise_removal_filter_min_diff",
               "noise_removal_filter_max_size", "enable_soft_filter", "soft_filter_max_diff",
               "soft_filter_speckle_size"]


def typed(v):
    if v.lower() in ("true", "false"):
        return v.lower() == "true"
    try:
        return int(v)
    except ValueError:
        return v


def include_orbbec(context):
    name = LaunchConfiguration("orbbec_launch").perform(context)
    path = os.path.join(get_package_share_directory("orbbec_camera"), "launch", name)
    args = {
        "depth_registration": "true",
        "enable_point_cloud": LaunchConfiguration("point_cloud").perform(context),
        "enable_colored_point_cloud": "false",
        "enable_ir": "false",          # Gemini SV1301S_U3: IR 640x480 không có, không cần IR
    }
    pid = LaunchConfiguration("product_id").perform(context)
    if pid:
        args["product_id"] = pid
    for k in PASS:
        v = LaunchConfiguration(k).perform(context)
        if v:
            args[k] = v
    sets = [SetParameter(name=k, value=typed(args[k])) for k in NODE_PARAMS if k in args]
    return [GroupAction(sets + [IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                                         launch_arguments=args.items())])]


def generate_launch_description():
    here = get_package_share_directory("robot7dof_vision")
    return LaunchDescription(
        [DeclareLaunchArgument("orbbec_launch", default_value="gemini_e.launch.py"),
         DeclareLaunchArgument("product_id", default_value="0x0614"),
         DeclareLaunchArgument("point_cloud", default_value="false"),
         DeclareLaunchArgument("tf", default_value="true"),
         DeclareLaunchArgument("filter", default_value="true"),
         DeclareLaunchArgument("enhance", default_value="true"),
         DeclareLaunchArgument("view", default_value="false"),
         DeclareLaunchArgument("enhance_params",
                               default_value=os.path.join(here, "config", "color_enhance.yaml")),
         DeclareLaunchArgument("filter_params",
                               default_value=os.path.join(here, "config", "depth_filter.yaml"))]
        + [DeclareLaunchArgument(k, default_value=DEFAULTS.get(k, "")) for k in PASS]
        + [OpaqueFunction(function=include_orbbec),
           IncludeLaunchDescription(
               PythonLaunchDescriptionSource(os.path.join(here, "launch", "camera_tf.launch.py")),
               condition=IfCondition(LaunchConfiguration("tf"))),
           Node(package="robot7dof_vision", executable="depth_filter", name="depth_filter",
                parameters=[LaunchConfiguration("filter_params")],
                condition=IfCondition(LaunchConfiguration("filter"))),
           Node(package="robot7dof_vision", executable="color_enhance", name="color_enhance",
                parameters=[LaunchConfiguration("enhance_params")],
                condition=IfCondition(LaunchConfiguration("enhance"))),
           Node(package="robot7dof_vision", executable="camera_view", name="camera_view",
                condition=IfCondition(LaunchConfiguration("view")))]
    )
