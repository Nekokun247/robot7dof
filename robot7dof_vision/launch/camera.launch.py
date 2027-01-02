"""Camera Orbbec Gemini Max (SV1301S_U3) với cấu hình đã chốt của giai đoạn 6.

    ros2 launch robot7dof_vision camera.launch.py                 # profile:=hd (căn độ sâu bằng phần mềm)
    ros2 launch robot7dof_vision camera.launch.py profile:=vga    # cấu hình cũ 640x480 (driver tự căn)

profile  hd : ảnh màu 1280x720@30 MJPG, độ sâu 1280x800@30 Y12
              (Y11 chỉ cho các mức độ sâu cách nhau 3 mm ở 0.7 m; Y12 mịn hơn, đo 13/12)
         vga: ảnh màu 640x480@30 MJPG,  độ sâu 640x400@30 Y11
align    hw : driver căn ảnh độ sâu theo ảnh màu (depth_registration), không tốn CPU máy tính
         sw : driver gửi ảnh độ sâu gốc, node depth_filter tự căn bằng phần mềm (DepthRegistrarFast)
         mặc định theo profile: hd -> sw (driver v1 không căn được 1280x800 -> 1280x720, thử 13/12),
         vga -> hw. Ảnh màu 1280x720 không có thông số nội từ driver: các node đọc
         color_intrinsics_1280x720.yaml (~/.ros/robot7dof_vision/ trước, rồi config/ của gói).
Các phần khác:
  driver         tự phơi sáng (trần 330 để giữ 30 fps) + tự cân bằng trắng, tắt IR,
                 tắt NoiseRemovalFilter của SDK (xóa mặt trên vật cao và hẹp)
  depth_filter   [căn ảnh] + hiệu chỉnh inv_offset + lọc -> /camera/depth_filtered/image_raw (cùng cỡ ảnh màu)
  color_enhance  chuẩn hóa màu theo mảng giấy trắng -> /camera/color_enhanced/image_raw
                 (config/color_enhance_<profile>.yaml; ref_roi chọn riêng cho từng profile bằng pick_roi)
  camera_tf      TF world -> camera_link (khi đã hiệu chuẩn ở Phần B)
Tắt từng phần: filter:=false enhance:=false tf:=false. Mở giao diện xem: view:=true.
Phát hiện vật cản (cần ảnh nền từ capture_background): obstacles:=true. Mặc định chạy LÀN NHANH: node thứ hai
depth_filter_fast giảm mẫu ảnh độ sâu gốc fast_decimate lần (mặc định 2: HD 1280x800 -> 640x400, ~1.5 mm/px ở 70 cm)
rồi căn + lọc -> /camera/depth_fast/image_raw; obstacle_detector đọc luồng này ở 30 Hz (ảnh nền HD tự suy ra).
Luồng HD (/camera/depth_filtered) vẫn phục vụ YOLO / đo vật gắp. fast_decimate:=1 = cách cũ (vật cản đọc luồng HD).
Tiết kiệm CPU (v0.3.1): luồng HD tự nghỉ khi không node nào nhận nó, và khi đã có làn nhanh thì chạy tối đa hd_rate khung/giây
(mặc định 15, bằng nhịp YOLO; 0 = theo camera). camera_view xem ảnh độ sâu của làn nhanh, để riêng việc xem không kéo luồng HD
chạy; cần xem / chụp độ sâu HD thì view_hd:=true.
Tự bù trôi độ sâu theo mặt ván: auto_offset:=true (mặc định), xem depth_filter.
Nhận dạng vật gắp bằng YOLO-seg: yolo:=true (yolo_model:=<đường dẫn>; trống = ~/.ros/robot7dof_vision/yolo/
best.engine hoặc best.pt). Chạy cùng obstacles:=true thì vật gắp không bị coi là vật cản.
Mọi tham số trong PASS (độ phân giải, phơi sáng...) vẫn đổi được từ dòng lệnh và thắng profile.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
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
PROFILES = {
    "hd": {"color_width": "1280", "color_height": "720", "color_fps": "30", "color_format": "MJPG",
           "depth_width": "1280", "depth_height": "800", "depth_fps": "30", "depth_format": "Y12"},
    "vga": {"color_width": "640", "color_height": "480", "color_fps": "30", "color_format": "MJPG",
            "depth_width": "640", "depth_height": "400", "depth_fps": "30", "depth_format": "Y11"},
}
# inv_offset (hiệu chỉnh độ sâu, A7) đo riêng cho từng chế độ độ sâu: 640x400 ngày 13/12 = 0.0841,
# 1280x800: 0.08907 (13/12, đo bằng hộp) -> 0.07700 (14/12, chỉnh lại khi hiệu chuẩn Phần B, đã kiểm chứng).
# Truyền inv_offset:=<số> để ghi đè. Đổi giá trị này thì phải chụp lại ảnh nền (capture_background).
INV_OFFSET = {"hd": 0.07700, "vga": 0.0841}
# Mặc định chung. NoiseRemovalFilter của SDK xóa mặt trên của vật cao và hẹp (hộp 3 cm x 104 mm
# lúc thấy lúc không), nên tắt; nhiễu đốm do node depth_filter xử lý (lọc điểm bay + trung vị).
COMMON = {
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
        try:
            return float(v)
        except ValueError:
            return v


def dds_buffer_warning(need=8 * 1024 * 1024):
    """Ảnh HD 2-2.8 MB/khung đi qua UDP: bộ đệm nhận mặc định của Linux (208 KB) làm rơi khung (đo 25/12: 30 Hz còn 9-17 Hz)."""
    try:
        with open("/proc/sys/net/core/rmem_max") as f:
            v = int(f.read())
    except (OSError, ValueError):
        return []
    if v >= need:
        return []
    return [LogInfo(msg=f"[camera] CẢNH BÁO: net.core.rmem_max = {v} byte quá nhỏ cho ảnh HD, sẽ rơi khung. Sửa một lần: "
                        "echo net.core.rmem_max=33554432 | sudo tee /etc/sysctl.d/60-ros-camera.conf && sudo sysctl --system")]


def setup(context):
    here = get_package_share_directory("robot7dof_vision")
    lc = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    profile = lc("profile")
    align = lc("align") or ("sw" if profile == "hd" else "hw")
    if profile not in PROFILES:
        raise RuntimeError(f"profile phải là {list(PROFILES)}, nhận '{profile}'")
    if align not in ("hw", "sw"):
        raise RuntimeError(f"align phải là hw hoặc sw, nhận '{align}'")

    k_fast = int(lc("fast_decimate") or "2")
    fast = lc("obstacles") == "true" and k_fast > 1
    dynamic = lc("dynamic_obstacles") == "true"
    v049 = lc("vision_v049") == "true"
    v0410 = lc("vision_v0410") == "true"
    v0411 = lc("vision_v0411") == "true"
    v0412 = lc("vision_v0412") == "true"
    v0413 = lc("vision_v0413") == "true"
    v0414 = lc("vision_v0414") == "true"
    v0415 = lc("vision_v0415") == "true"
    v0416 = lc("vision_v0416") == "true"
    v0417 = lc("vision_v0417") == "true"
    v0418 = lc("vision_v0418") == "true"
    v0419 = lc("vision_v0419") == "true"
    v0421 = lc("vision_v0421") == "true"
    v0422 = lc("vision_v0422") == "true"
    if v0422 and not v0421:
        raise RuntimeError("vision_v0422 requires vision_v0421")
    v0420 = lc("vision_v0420") == "true"
    if v0421 and not v0420:
        raise RuntimeError("vision_v0421 requires vision_v0420")
    if v0420 and not v0419:
        raise RuntimeError("vision_v0420 requires vision_v0419")
    if v0419 and not v0418:
        raise RuntimeError("vision_v0419 requires vision_v0418")
    if v0418 and not v0417:
        raise RuntimeError("vision_v0418 requires vision_v0417")
    if v0417 and not v0416:
        raise RuntimeError("vision_v0417 requires vision_v0416")
    if v0416 and not v0415:
        raise RuntimeError("vision_v0416 requires vision_v0415")
    if v0415 and not v0414:
        raise RuntimeError("vision_v0415 requires vision_v0414")
    if v0414 and (not v0413 or not fast):
        raise RuntimeError("vision_v0414 requires vision_v0413 and fast obstacles")
    if lc("vision_evidence_dir") and not v0413:
        raise RuntimeError("vision_evidence_dir requires vision_v0413:=true")
    if v0413 and (not v0412 or lc("yolo") != "true"):
        raise RuntimeError("vision_v0413 requires vision_v0412:=true and yolo:=true")
    if v0412 and not v0411:
        raise RuntimeError("vision_v0412 requires vision_v0411:=true")
    if v0411 and not v0410:
        raise RuntimeError("vision_v0411 requires vision_v0410:=true")
    if v0410 and (not v049 or lc("enhance") != "true"):
        raise RuntimeError("vision_v0410 requires vision_v049:=true enhance:=true")
    if v049 and (not dynamic or lc("vision_v048") != "true"):
        raise RuntimeError("vision_v049 requires dynamic_obstacles:=true vision_v048:=true")
    if dynamic and align != "sw":
        raise RuntimeError("dynamic_obstacles requires align:=sw")
    isolated = dynamic or lc("depth_isolated") == "true"
    shared = isolated or lc("depth_shared_ingress") == "true"
    if isolated and lc("capture_guard") != "true":
        raise RuntimeError("depth_isolated requires capture_guard:=true")
    # Limit nested native pools only in the opt-in vision processes.
    worker_env = {k: "1" for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS",
                                    "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS")} if isolated else {}
    notices = []
    custom = lc("vision_dds_rx_xml").strip()
    env = getattr(context, "environment", os.environ)
    if custom and lc("vision_dds_rx") != "true":
        raise RuntimeError("vision_dds_rx_xml requires vision_dds_rx:=true")
    if lc("vision_dds_rx") == "true":
        mode = "bundled"
        if env.get("RMW_IMPLEMENTATION") != "rmw_cyclonedds_cpp":
            mode = "skipped_rmw"
            notices.append(LogInfo(msg="vision_dds_rx skipped: set RMW_IMPLEMENTATION=rmw_cyclonedds_cpp explicitly"))
        elif custom:
            profile_path = Path(custom).expanduser().resolve()
            if not profile_path.is_file():
                raise RuntimeError(f"Missing vision_dds_rx_xml file: {profile_path}")
            worker_env["CYCLONEDDS_URI"] = profile_path.as_uri()
            mode = "custom"
            notices.append(LogInfo(msg="Vision workers only: using explicit Cyclone DDS XML"))
        elif env.get("CYCLONEDDS_URI"):
            mode = "skipped_existing"
            notices.append(LogInfo(msg="vision_dds_rx skipped: preserving existing CYCLONEDDS_URI"))
        else:
            worker_env["CYCLONEDDS_URI"] = Path(here, "config", "cyclone_vision_rx.xml").as_uri()
            notices.append(LogInfo(msg="Vision workers only: requesting Cyclone DDS 16 MiB receive buffers"))
        worker_env["ROBOT7DOF_VISION_DDS_RX"] = mode
    if shared and (lc("filter") != "true" or not fast):
        raise RuntimeError("depth_shared_ingress requires filter:=true obstacles:=true fast_decimate>1")
    live_guard = lc("capture_guard") == "true"
    def guard(in_s, out_s):
        return {"input_max_age_s": in_s if live_guard else 0.0,
                "output_max_age_s": out_s if live_guard else 0.0}          # có làn nhanh cho vật cản

    # ---- driver Orbbec
    path = os.path.join(get_package_share_directory("orbbec_camera"), "launch", lc("orbbec_launch"))
    args = {
        "depth_registration": "true" if align == "hw" else "false",
        "enable_point_cloud": lc("point_cloud"),
        "enable_colored_point_cloud": "false",
        "enable_ir": "false",          # IR 640x480 không có trên camera này, dự án không cần IR
    }
    if lc("product_id"):
        args["product_id"] = lc("product_id")
    args.update(PROFILES[profile])
    args.update(COMMON)
    # OrbbecSDK_ROS2 pinned 0ea4ab6: gemini_e declares these CSV and
    # image-QoS arguments. Keep existing publisher QoS for the control run.
    image_qos = lc("camera_image_qos").lower()
    if image_qos not in ("default", "sensor_data"):
        raise RuntimeError("camera_image_qos requires default or sensor_data")
    args.update(color_qos=image_qos, depth_qos=image_qos)
    csv_path = lc("camera_timestamp_csv")
    if csv_path:
        csv_path = os.path.abspath(os.path.expanduser(csv_path))
        if os.path.exists(csv_path):
            raise RuntimeError(f"camera timestamp CSV already exists: {csv_path}")
        if not os.path.isdir(os.path.dirname(csv_path)):
            raise RuntimeError("create the camera timestamp CSV parent directory first")
        args.update(enable_frame_timestamp_csv="true", frame_timestamp_csv_file=csv_path)
    for k in PASS:                     # tham số truyền tay thắng profile
        if lc(k):
            args[k] = lc(k)
    sets = [SetParameter(name=k, value=typed(args[k])) for k in NODE_PARAMS if k in args]
    actions = [GroupAction(sets + [IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                                            launch_arguments=args.items())])]

    # ---- TF world -> camera (Phần B)
    if lc("tf") == "true":
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(here, "launch", "camera_tf.launch.py"))))

    # ---- lọc độ sâu (+ căn bằng phần mềm khi align:=sw)
    if shared:
        actions.append(Node(package="robot7dof_vision", executable="depth_pipeline", name="depth_pipeline", additional_env=worker_env,
                            parameters=[dict(isolated=isolated, dynamic_obstacles=dynamic, band_schedstat_every=int(lc("band_schedstat_every")), vision_v0422=v0422, vision_v0421=v0421, vision_v0420=v0420, vision_v0419=v0419, vision_v0418=v0418, vision_v0417=v0417, vision_v0416=v0416, vision_v0415=v0415, vision_v0414=v0414, vision_v0412=v0412, vision_v0411=v0411, vision_v049=v049, vision_v0410=v0410,
                                             vision_v048=lc("vision_v048") == "true", filter_config=lc("filter_params"), register=align == "sw",
                                             inv_offset=float(lc("inv_offset")) if lc("inv_offset") else INV_OFFSET[profile],
                                             auto_offset=lc("auto_offset") == "true", hd_rate=float(lc("hd_rate")),
                                             hd_threads=max(1, int(lc("hd_threads"))) if lc("hd_threads") else (3 if isolated else -1),
                                             fast_threads=max(1, int(lc("fast_threads"))), fast_decimate=k_fast,
                                             capture_guard=live_guard)]))
    elif lc("filter") == "true":
        over = {"register": align == "sw",
                "inv_offset": float(lc("inv_offset")) if lc("inv_offset") else INV_OFFSET[profile],
                "auto_offset": lc("auto_offset") == "true",
                "max_hz": float(lc("hd_rate")) if fast else 0.0,
                **guard(0.15, 0.22), "filter_reserve_s": 0.025 if live_guard else 0.0}
        if lc("hd_threads"):
            over["threads"] = max(1, int(lc("hd_threads")))
        actions.append(Node(package="robot7dof_vision", executable="depth_filter", name="depth_filter",
                            additional_env=worker_env, parameters=[lc("filter_params"), over]))

    # ---- chuẩn hóa màu
    if lc("enhance") == "true":
        ep = lc("enhance_params") or os.path.join(here, "config", f"color_enhance_{profile}.yaml")
        if dynamic and lc("vision_v048") == "true":
            ep = [ep, {"cv_threads": 1, "vision_v049": v049, "vision_v0410": v0410, "vision_v0414": v0414, "vision_v0417": v0417, "vision_v0416": v0416, "vision_v0415": v0415}]
        else:
            ep = [ep]
        actions.append(Node(package="robot7dof_vision", executable="color_enhance", name="color_enhance", additional_env=worker_env,
                            parameters=[*ep, {**guard(0.12, 0.16), "adaptive_color": isolated, "max_hz": float(lc("color_rate"))}], respawn=True, respawn_delay=1.0))      # node này chết là YOLO mất ảnh

    # ---- phát hiện vật cản (cần ảnh nền: capture_background)
    if lc("obstacles") == "true":
        k = k_fast
        od = {}
        if k > 1:
            over = {"register": align == "sw", "decimate": k, "threads": max(1, int(lc("fast_threads"))),
                    "inv_offset": float(lc("inv_offset")) if lc("inv_offset") else INV_OFFSET[profile],
                    "auto_offset": lc("auto_offset") == "true",
                    "output": "/camera/depth_fast/image_raw", "output_info": "/camera/depth_fast/camera_info",
                    "aligned_output": "/camera/depth_fast_aligned/image_raw",
                    **guard(0.10, 0.15), "filter_reserve_s": 0.012 if live_guard else 0.0}
            if not shared:
                actions.append(Node(package="robot7dof_vision", executable="depth_filter", name="depth_filter_fast",
                                    additional_env=worker_env, parameters=[lc("filter_params"), over]))
            od = {"depth_topic": "/camera/depth_fast/image_raw", "rate_hz": 30.0}
        if v0410:
            od["vision_v0410"] = True
            od["vision_v0411"] = v0411
            od["vision_v0414"] = v0414
            od["vision_v0417"] = v0417
            od["vision_v0422"] = v0422
            od["vision_v0421"] = v0421
            od["vision_v0420"] = v0420
            od["vision_v0419"] = v0419
            od["vision_v0418"] = v0418
            od["vision_v0416"] = v0416
            od["vision_v0415"] = v0415
            od["vision_v0413"] = v0413
            od["vision_v0412"] = v0412
        actions.append(Node(package="robot7dof_vision", executable="obstacle_detector", name="obstacle_detector", additional_env=worker_env,
                            parameters=[od]))

    # ---- nhận dạng vật gắp (YOLO-seg + độ sâu)
    if lc("yolo") == "true":
        yp = {"model": lc("yolo_model")} if lc("yolo_model") else {}
        if isolated:
            yp["limit_rgb_fallback"] = True
        if v049:
            yp.update(vision_v0417=v0417, vision_v0416=v0416, vision_v0415=v0415, vision_v0414=v0414, vision_v0413=v0413, vision_v0412=v0412, vision_v0411=v0411, vision_v049=True, vision_v0410=v0410, debug_jpeg_hz=5.0)
        if lc("vision_evidence_dir"):
            yp["vision_evidence_dir"] = lc("vision_evidence_dir")
        if v0412 and lc("yolo_fresh_pairing") != "false":
            # HD often precedes enhanced RGB. Permit one more color interval
            # for a missing or poorly aligned match, still wake on arrival.
            yp["pair_grace_s"] = .080
        if lc("yolo_backend"):
            yp["model_backend"] = lc("yolo_backend")
        if lc("yolo_fresh_pairing") == "false":
            yp["pair_preferred_dt_s"] = 0.0
            yp["inference_start_max_age_s"] = 0.0
        if lc("yolo_overlap"):
            yp["pipeline_overlap"] = lc("yolo_overlap") == "true"
        if lc("enhance") != "true":                              # không có ảnh đã chuẩn hóa thì nhận dạng trên ảnh gốc
            yp["color_topic"] = "/camera/color/image_raw"
        actions.append(Node(package="robot7dof_vision", executable="yolo_detector", name="yolo_detector", additional_env=worker_env,
                            parameters=([lc("yolo_params")] if lc("yolo_params") else []) + [yp]))

    # ---- giao diện xem
    if lc("view") == "true":
        vp = {"filtered_topic": "/camera/depth_fast/image_raw"} if fast and lc("view_hd") != "true" else {}
        actions.append(Node(package="robot7dof_vision", executable="camera_view", name="camera_view", parameters=[vp]))
    return dds_buffer_warning() + notices + actions


def generate_launch_description():
    here = get_package_share_directory("robot7dof_vision")
    return LaunchDescription(
        [DeclareLaunchArgument("profile", default_value="hd", description="hd | vga"),
         DeclareLaunchArgument("align", default_value="", description="hw | sw; trống = theo profile"),
         DeclareLaunchArgument("orbbec_launch", default_value="gemini_e.launch.py"),
         DeclareLaunchArgument("camera_image_qos", default_value="default",
                               description="default (control) | sensor_data (A/B; best effort raw image publishers)"),
         DeclareLaunchArgument("camera_timestamp_csv", default_value="",
                               description="optional new file for pinned Orbbec SDK frame/publish timestamp CSV"),
         DeclareLaunchArgument("product_id", default_value="0x0614"),
         DeclareLaunchArgument("point_cloud", default_value="false"),
         DeclareLaunchArgument("tf", default_value="true"),
         DeclareLaunchArgument("filter", default_value="true"),
         DeclareLaunchArgument("enhance", default_value="true"),
         DeclareLaunchArgument("view", default_value="false"),
         DeclareLaunchArgument("obstacles", default_value="false"),
         DeclareLaunchArgument("vision_evidence_dir", default_value="",
                               description="Optional directory for anomalous hop frames"),
         DeclareLaunchArgument("vision_v0422", default_value="false", choices=["true", "false"],
                               description="T29 consecutive track evidence and bounded Fast stall relief"),
         DeclareLaunchArgument("vision_v0421", default_value="false", choices=["true", "false"],
                               description="T28 deadline-aware Fast trials and full-view tracking"),
         DeclareLaunchArgument("vision_v0420", default_value="false", choices=["true", "false"],
                               description="T27 bounded pressure recovery and edge tracking"),
         DeclareLaunchArgument("vision_v0419", default_value="false", choices=["true", "false"],
                               description="T26 Fast recovery and conservative dynamic reassociation"),
         DeclareLaunchArgument("vision_v0418", default_value="false", choices=["true", "false"],
                               description="T25 obstacle evidence, motion and Fast pressure guards"),
         DeclareLaunchArgument("vision_v0417", default_value="false", choices=["true", "false"],
                               description="T24 unified HD cadence and deadline-aware Fast/Obstacle"),
         DeclareLaunchArgument("vision_v0416", default_value="false", choices=["true", "false"],
                               description="T23 deadline pressure, bounded diagnostics and tracking"),
         DeclareLaunchArgument("band_schedstat_every", default_value="8",
                               description="T23: sample per-band Linux runqueue every N frames; 0 disables"),
         DeclareLaunchArgument("vision_v0415", default_value="false", choices=["true", "false"],
                               description="T22 depth scheduling, RGB-D evidence and tracking"),
         DeclareLaunchArgument("vision_v0414", default_value="false", choices=["true", "false"],
                               description="Early Fast priority, obstacle reassociation and scheduler diagnostics"),
         DeclareLaunchArgument("vision_v0413", default_value="false", choices=["true", "false"],
                               description="Known hop geometry and consecutive target observations"),
         DeclareLaunchArgument("vision_v0412", default_value="false", choices=["true", "false"],
                               description="T19 Fast recovery and RGB-D synchronization"),
         DeclareLaunchArgument("vision_v0411", default_value="false", choices=["true", "false"],
                               description="T18 Fast priority and bounded inference pacing"),
         DeclareLaunchArgument("vision_v0410", default_value="false", choices=["true", "false"],
                               description="T17: bounded RAW preview, depth and target optimizations on v0.4.9"),
         DeclareLaunchArgument("vision_v049", default_value="false", choices=["true", "false"],
                               description="Balanced Fast/HD/color scheduling and native 2x decimation"),
         DeclareLaunchArgument("vision_dds_rx_xml", default_value="",
                               description="Explicit worker-only Cyclone DDS XML file, overrides inherited URI"),
         DeclareLaunchArgument("vision_dds_rx", default_value="false", choices=["true", "false"],
                               description="Request larger Cyclone DDS receive buffers for vision workers only"),
         DeclareLaunchArgument("vision_v048", default_value="true", choices=["true", "false"],
                               description="Native spatial filtering and Fast window feedback in dynamic mode"),
         DeclareLaunchArgument("dynamic_obstacles", default_value="false", choices=["true", "false"],
                               description="v0.4.7 isolated native projection and additional load shedding"),
         DeclareLaunchArgument("depth_isolated", default_value="false", choices=["true", "false"],
                               description="v0.4.6 single raw subscription, independent executors and adaptive HD budget"),
         DeclareLaunchArgument("depth_shared_ingress", default_value="false",
                               description="experimental A/B: one raw depth subscription, independent HD/Fast lanes"),
         DeclareLaunchArgument("fast_decimate", default_value="2",
                               description="làn nhanh cho vật cản: giảm mẫu độ sâu k lần (1 = đọc luồng HD như cũ)"),
         DeclareLaunchArgument("yolo", default_value="false"),
         DeclareLaunchArgument("yolo_model", default_value="", description="explicit model path"),
         DeclareLaunchArgument("yolo_backend", default_value="", description="auto | pt | trt; empty = node default auto"),
         DeclareLaunchArgument("capture_guard", default_value="true",
                               description="live image deadlines before heavy processing; false for replay/A-B"),
         DeclareLaunchArgument("color_rate", default_value="0",
                               description="optional color enhancement cap; 0 = full camera rate"),
         DeclareLaunchArgument("yolo_fresh_pairing", default_value="true",
                               description="false restores v0.4.2 pairing and disables inference admission budget"),
         DeclareLaunchArgument("yolo_overlap", default_value="",
                               description="true/false override; trống = YAML/mặc định true"),
         DeclareLaunchArgument("yolo_params", default_value="",
                               description="file yaml tham số yolo_detector (conf, round_circ, min_grip_mm ...)"),
         DeclareLaunchArgument("auto_offset", default_value="true", description="tự bù trôi độ sâu theo mặt ván"),
         DeclareLaunchArgument("hd_rate", default_value="15",
                               description="trần khung/giây của luồng độ sâu HD khi đã có làn nhanh (0 = theo camera)"),
         DeclareLaunchArgument("hd_threads", default_value="",
                               description="trống = YAML/mặc định 4; số dải HD để benchmark CPU"),
         DeclareLaunchArgument("fast_threads", default_value="2",
                               description="số dải Fast để benchmark CPU"),
         DeclareLaunchArgument("view_hd", default_value="false",
                               description="camera_view xem độ sâu HD thay cho làn nhanh"),
         DeclareLaunchArgument("inv_offset", default_value="",
                               description="ghi đè inv_offset theo profile (INV_OFFSET)"),
         DeclareLaunchArgument("enhance_params", default_value="",
                               description="mặc định config/color_enhance_<profile>.yaml"),
         DeclareLaunchArgument("filter_params",
                               default_value=os.path.join(here, "config", "depth_filter.yaml"))]
        + [DeclareLaunchArgument(k, default_value="") for k in PASS]
        + [OpaqueFunction(function=setup)]
    )
