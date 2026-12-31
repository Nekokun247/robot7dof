"""YOLO GIẢ cho kiểm thử: "nhận dạng" bằng cách tách màu đỏ trên ảnh của fake_camera, trả về đúng kiểu kết quả của ultralytics mà
yolo_detector dùng. Bật bằng PYTHONPATH=<thư mục này>/.. (test/sim). FAKE_YOLO_CLASS: tên lớp (mặc định "khoi"; vision_v0413 chỉ nhận "hop")."""
import os

import cv2
import numpy as np


class _T:
    def __init__(self, a):
        self.a = np.asarray(a)

    def cpu(self):
        return self

    def numpy(self):
        return self.a


class _Obj:
    pass


class YOLO:
    names = {0: os.environ.get("FAKE_YOLO_CLASS", "khoi")}

    def __init__(self, path, task=None):
        pass

    def predict(self, bgr, **kw):
        m = ((bgr[:, :, 2] > 150) & (bgr[:, :, 0] < 90)).astype(np.uint8)
        cs = [c.reshape(-1, 2).astype(np.float32) for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
              if cv2.contourArea(c) > 300]
        r = _Obj()
        r.names = self.names
        r.masks = _Obj() if cs else None
        if cs:
            r.masks.xy = cs
        r.boxes = _Obj()
        r.boxes.cls, r.boxes.conf = _T(np.zeros(len(cs))), _T(np.full(len(cs), 0.9))
        return [r]
