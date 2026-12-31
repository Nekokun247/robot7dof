"""Tiện ích ROS 2 dùng chung (không dùng cv_bridge để tránh xung đột phiên bản OpenCV/numpy)."""
import array
import os
import threading
import time

import numpy as np

from .vision_core import depth_to_meters

DATA_DIR = os.path.expanduser("~/.ros/robot7dof_vision")


def image_to_numpy(msg):
    """sensor_msgs/Image -> numpy. Ảnh màu trả về BGR uint8."""
    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ("rgb8", "bgr8"):
        a = buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return a[:, :, ::-1].copy() if enc == "rgb8" else a.copy()
    if enc in ("mono8", "8uc1"):
        return buf.reshape(msg.height, msg.step)[:, :msg.width].copy()
    if enc in ("16uc1", "mono16"):
        a = np.frombuffer(msg.data, dtype=np.dtype("<u2") if not msg.is_bigendian else np.dtype(">u2"))
        return a.reshape(msg.height, msg.step // 2)[:, :msg.width].copy()
    if enc == "32fc1":
        a = np.frombuffer(msg.data, dtype=np.float32)
        return a.reshape(msg.height, msg.step // 4)[:, :msg.width].copy()
    if enc in ("yuyv", "yuv422_yuy2"):
        import cv2
        a = buf.reshape(msg.height, msg.step)[:, :msg.width * 2].reshape(msg.height, msg.width, 2)
        return cv2.cvtColor(a, cv2.COLOR_YUV2BGR_YUYV)
    raise ValueError(f"chưa hỗ trợ encoding '{msg.encoding}'")


def color_view(msg):
    """Ảnh màu không sao chép: (mảng HxWx3 uint8 theo đúng thứ tự kênh của msg, 'rgb8' | 'bgr8').
    Mảng chỉ đọc (trỏ thẳng vào bộ đệm của msg)."""
    enc = msg.encoding.lower()
    if enc not in ("rgb8", "bgr8"):
        return image_to_numpy(msg), "bgr8"
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    return buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3), enc


def depth16_view(msg):
    """Ảnh độ sâu 16UC1 (mm) không sao chép, chỉ đọc."""
    dt = np.dtype(">u2") if msg.is_bigendian else np.dtype("<u2")
    a = np.frombuffer(msg.data, dtype=dt).reshape(msg.height, msg.step // 2)[:, :msg.width]
    return a if dt == np.dtype("<u2") else a.astype(np.uint16)


def array_to_msg(arr, encoding, header, *, direct=False):
    """numpy -> sensor_msgs/Image (bgr8, rgb8, 16UC1, mono8), giữ header."""
    from sensor_msgs.msg import Image
    a = np.ascontiguousarray(arr)
    msg = Image()
    msg.header = header
    msg.height, msg.width = a.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = int(a.strides[0])
    if direct:
        # ROS accepts an owned uint8 array directly. Never alias a reused buffer.
        data = array.array("B")
        if a.size:
            data.frombytes(memoryview(a).cast("B"))
        msg.data = data
    else:
        msg.data = a.tobytes()
    return msg


def depth_msg_to_m(msg):
    enc = "16UC1" if msg.encoding.lower() in ("16uc1", "mono16") else msg.encoding.upper()
    return depth_to_meters(image_to_numpy(msg), enc)


def depth_bias_signature(folder=DATA_DIR):
    """Dấu nhận dạng các bản đồ hiệu chỉnh depth_bias_*.yaml đang có (rỗng nếu chưa có). Lưu kèm ảnh nền: chạy lại
    depth_flatfield mà quên chụp lại nền thì mặt ván sai HÌNH DẠNG, tự bù trôi (chỉ dịch cả tấm) không sửa được."""
    import glob
    import hashlib
    h = hashlib.sha1()
    files = sorted(glob.glob(os.path.join(folder, "depth_bias_*.yaml")))
    for f in files:
        with open(f, "rb") as fh:
            h.update(os.path.basename(f).encode() + b"\0" + fh.read())
    return h.hexdigest()[:12] if files else ""


_INTR_CACHE = {}


def load_intrinsics(width, height):
    """Thông số nội từ file YAML (định dạng camera_calibration của ROS) cho ảnh width x height, hoặc None.

    Tìm theo thứ tự: ~/.ros/robot7dof_vision/color_intrinsics_<w>x<h>.yaml (kết quả hiệu chuẩn của bạn),
    rồi config/color_intrinsics_<w>x<h>.yaml trong gói (giá trị ước lượng đi kèm)."""
    key = (int(width), int(height))
    if key in _INTR_CACHE:
        return _INTR_CACHE[key]
    import yaml
    name = f"color_intrinsics_{key[0]}x{key[1]}.yaml"
    paths = [os.path.join(DATA_DIR, name)]
    try:
        from ament_index_python.packages import get_package_share_directory
        paths.append(os.path.join(get_package_share_directory("robot7dof_vision"), "config", name))
    except Exception:  # noqa: BLE001 - chạy ngoài ROS (kiểm thử)
        paths.append(os.path.join(os.path.dirname(__file__), "..", "config", name))
    res = None
    for p in paths:
        if os.path.isfile(p):
            with open(p, encoding="utf-8") as f:
                y = yaml.safe_load(f)
            K = np.array(y["camera_matrix"]["data"], float).reshape(3, 3)
            D = np.array(y["distortion_coefficients"]["data"], float)
            res = (K, D, p)
            break
    _INTR_CACHE[key] = res
    return res


def camera_info_KD(info):
    """(K, D) từ CameraInfo. Driver Orbbec v1 gửi K toàn 0 cho ảnh màu 1280x720 (không có thông số nội
    cho chế độ này): khi đó lấy từ file color_intrinsics_<w>x<h>.yaml (xem load_intrinsics)."""
    K = np.array(info.k, dtype=float).reshape(3, 3)
    D = np.array(info.d, dtype=float) if len(info.d) else np.zeros(5)
    if K[0, 0] <= 0 or not np.all(np.isfinite(K)):
        f = load_intrinsics(info.width, info.height)
        if f is not None:
            if not getattr(camera_info_KD, "_said", set()).__contains__(f[2]):
                print(f"[robot7dof_vision] camera_info {info.width}x{info.height} không có thông số nội, "
                      f"dùng {f[2]}", flush=True)
                camera_info_KD._said = getattr(camera_info_KD, "_said", set()) | {f[2]}
            return f[0].copy(), f[1].copy()
    return K, D


def fixed_camera_info(info):
    """Bản sao CameraInfo với K, D, P đã điền (khi driver gửi K toàn 0)."""
    import copy
    K, D = camera_info_KD(info)
    out = copy.deepcopy(info)
    out.k = [float(x) for x in K.ravel()]
    out.d = [float(x) for x in D.ravel()]
    out.distortion_model = info.distortion_model or "plumb_bob"
    out.p = [float(K[0, 0]), 0.0, float(K[0, 2]), 0.0, 0.0, float(K[1, 1]), float(K[1, 2]), 0.0, 0.0, 0.0, 1.0, 0.0]
    return out


def scale_camera_info(info, k):
    """CameraInfo cho ảnh giảm mẫu k lần (khối k×k -> 1 điểm): fx, fy chia k; tâm (c + 0.5)/k − 0.5; D giữ nguyên."""
    import copy
    if k <= 1:
        return info
    out = fixed_camera_info(info)
    K = scale_K(np.array(out.k, float).reshape(3, 3), k)
    out.width, out.height = info.width // k, info.height // k
    out.k = [float(x) for x in K.ravel()]
    out.p = [float(K[0, 0]), 0.0, float(K[0, 2]), 0.0, 0.0, float(K[1, 1]), float(K[1, 2]), 0.0, 0.0, 0.0, 1.0, 0.0]
    out.roi = copy.deepcopy(info.roi)
    return out


def scale_K(K, k):
    K = np.array(K, float).copy()
    if k > 1:
        K[0, 0] /= k
        K[1, 1] /= k
        K[0, 2] = (K[0, 2] + 0.5) / k - 0.5
        K[1, 2] = (K[1, 2] + 0.5) / k - 0.5
    return K


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def spin_in_thread(node):
    from rclpy.executors import MultiThreadedExecutor
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    return ex, t


def lookup_T(buffer, target, source, timeout_s=3.0):
    """TF: biến đổi điểm từ hệ `source` sang hệ `target` (4x4), hoặc None."""
    from rclpy.time import Time
    from .geometry import tf_msg_to_T
    t_end = time.time() + timeout_s
    while time.time() < t_end:
        try:
            tf = buffer.lookup_transform(target, source, Time())
            return tf_msg_to_T(tf.transform)
        except Exception:  # tf2 chưa có dữ liệu
            time.sleep(0.1)
    return None


def wait_until(pred, timeout_s, step=0.05):
    t_end = time.time() + timeout_s
    while time.time() < t_end:
        if pred():
            return True
        time.sleep(step)
    return False


def depth_m_to_msg(depth_m, header):
    """Ảnh độ sâu (m) -> sensor_msgs/Image 16UC1 (mm), giữ header gốc."""
    from sensor_msgs.msg import Image
    mm = np.clip(np.round(depth_m * 1000.0), 0, 65535).astype(np.uint16)
    msg = Image()
    msg.header = header
    msg.height, msg.width = mm.shape
    msg.encoding = "16UC1"
    msg.is_bigendian = 0
    msg.step = msg.width * 2
    msg.data = mm.tobytes()
    return msg


def bgr_to_msg(bgr, header):
    from sensor_msgs.msg import Image
    msg = Image()
    msg.header = header
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(bgr).tobytes()
    return msg


def stop_spin(ex, thread):
    """Dừng executor và chờ luồng spin kết thúc trước khi destroy_node (tránh lỗi 'Destroyable')."""
    try:
        ex.shutdown(timeout_sec=1.0)
    except TypeError:
        ex.shutdown()
    thread.join(timeout=2.0)

def protect_startup_profile(node, extra=()):
    """Register only after startup parameter declarations (Jazzy calls on-set
    callbacks during declaration). Never report success for an inactive profile.
    """
    from rcl_interfaces.msg import SetParametersResult

    def check(params):
        for prm in params:
            if prm.name.startswith("vision_v") or prm.name in extra:
                return SetParametersResult(successful=False, reason=f"{prm.name}: restart node")
        return SetParametersResult(successful=True)

    node.add_on_set_parameters_callback(check)
