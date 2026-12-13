"""Nạp ultralytics cho các node ROS.

`ros2 run` chạy script bằng Python hệ thống (/usr/bin/python3), nên dù đã `source ~/venvs/yolo/bin/activate`
vẫn không thấy gói cài trong môi trường ảo. Hàm này thử import bình thường; nếu không được, thêm site-packages
của môi trường ảo (biến VIRTUAL_ENV, YOLO_VENV, rồi ~/venvs/yolo) vào CUỐI sys.path: numpy, OpenCV của hệ thống
(mà ROS dùng) vẫn được ưu tiên, còn torch, ultralytics lấy từ môi trường ảo.
"""
import glob
import os
import sys


def import_yolo():
    try:
        from ultralytics import YOLO
        return YOLO
    except ImportError:
        pass
    tried = []
    for venv in (os.environ.get("YOLO_VENV"), os.environ.get("VIRTUAL_ENV"), os.path.expanduser("~/venvs/yolo")):
        if not venv:
            continue
        ver = f"python{sys.version_info.major}.{sys.version_info.minor}"
        for sp in glob.glob(os.path.join(venv, "lib", ver, "site-packages")):
            tried.append(sp)
            if sp not in sys.path:
                sys.path.append(sp)
        try:
            from ultralytics import YOLO
            return YOLO
        except ImportError:
            continue
    raise ImportError("không nạp được ultralytics (đã thử: " + (", ".join(tried) or "không thấy môi trường ảo") +
                      "). Cài theo tài liệu YOLO bước 3 vào ~/venvs/yolo, hoặc đặt YOLO_VENV=<đường dẫn venv>")
