"""Tiện ích ROS 2 dùng chung (không dùng cv_bridge để tránh xung đột phiên bản OpenCV/numpy)."""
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


def array_to_msg(arr, encoding, header):
    """numpy -> sensor_msgs/Image (bgr8, rgb8, 16UC1, mono8), giữ header."""
    from sensor_msgs.msg import Image
    a = np.ascontiguousarray(arr)
    msg = Image()
    msg.header = header
    msg.height, msg.width = a.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = int(a.strides[0])
    msg.data = a.tobytes()
    return msg


def depth_msg_to_m(msg):
    enc = "16UC1" if msg.encoding.lower() in ("16uc1", "mono16") else msg.encoding.upper()
    return depth_to_meters(image_to_numpy(msg), enc)


def camera_info_KD(info):
    K = np.array(info.k, dtype=float).reshape(3, 3)
    D = np.array(info.d, dtype=float) if len(info.d) else np.zeros(5)
    return K, D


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
