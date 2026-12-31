#!/usr/bin/env python3
"""Camera Orbbec GIẢ để thử cả chuỗi node khi không có camera thật (không cài vào gói, chạy thẳng bằng python3).

    python3 fake_camera.py '{"drift": 0.077, "boxes": [[400,275,30,30,50,0,"target"], [330,120,60,40,80,20,"obs"]]}'

Phát như driver thật, profile hd: /camera/color/image_raw 1280x720 (camera_info K toàn 0), /camera/depth/image_raw 1280x800 16UC1 THÔ
(chưa căn, 1/z lệch "drift"), camera_info, TF tĩnh world -> camera_link -> hai hệ quang học. Có /robot_description + TF của robot thì vẽ
robot: đen, KHÔNG có độ sâu, che mọi thứ phía dưới. Vật "target" được vẽ đỏ trên ảnh màu; khi /task/state báo "held" thì vật gắp đi theo
tool_link. Đổi cảnh lúc đang chạy: phát JSON cùng dạng (chỉ các khóa cần đổi) lên /fake/scene.
"""
import array
import json
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
from robot7dof_vision.geometry import R_to_quat, make_T, tf_msg_to_T  # noqa: E402
from robot7dof_vision.robot_mask import RobotMasker  # noqa: E402

KD = np.array([[957.0, 0, 641.3], [0, 957.0, 394.0], [0, 0, 1]])
KC = np.array([[907.6, 0, 645.8], [0, 907.6, 366.4], [0, 0, 1]])
T_WC = make_T(np.array([[0, 1.0, 0], [1.0, 0, 0], [0, 0, -1.0]]), [0.393, 0.250, 0.7066])      # world <- ảnh màu (nhìn thẳng xuống)
T_CD = make_T(None, [-0.010, -0.0001, -0.0007])                                                # ảnh màu <- ảnh độ sâu (đo 13/12)
BOARD = (300, 250, 600, 500)


def rays(K, shape):
    vv, uu = np.mgrid[0:shape[0], 0:shape[1]].astype(np.float32)
    return (uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1]


class FakeCamera(Node):
    def __init__(self, scene):
        super().__init__("fake_camera")
        self.scene = {"drift": 0.077, "fps": 10.0, "noise": 1.0, "boxes": [], "robot": True, "board_z": 0.0}
        self.scene.update(scene)
        self.lock = threading.Lock()
        self.rng = np.random.default_rng(0)
        self.rd = rays(KD, (800, 1280))
        self.T_wd = T_WC @ T_CD
        n = [cv2.GaussianBlur(self.rng.normal(0, 1, (800, 1280)).astype(np.float32), (0, 0), 1.2) for _ in range(5)]
        self.noise = [a / a.std() for a in n]
        self.holes = [self.rng.random((800, 1280)) < 0.01 for _ in range(5)]
        self.masks = None
        self.held = None
        self.key, self.static = None, None
        self.pc = self.create_publisher(Image, "/camera/color/image_raw", qos_profile_sensor_data)
        self.pd = self.create_publisher(Image, "/camera/depth/image_raw", qos_profile_sensor_data)
        self.pci = self.create_publisher(CameraInfo, "/camera/color/camera_info", qos_profile_sensor_data)
        self.pdi = self.create_publisher(CameraInfo, "/camera/depth/camera_info", qos_profile_sensor_data)
        self.create_subscription(String, "/fake/scene", self.on_scene, 5)
        self.create_subscription(String, "/task/state", self.on_task, 5)
        self.create_subscription(String, "/robot_description", self.on_urdf, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.br = StaticTransformBroadcaster(self)
        self.br.sendTransform(([] if os.environ.get("FAKE_NOTF") else [self.tfmsg("world", "camera_link", T_WC)]) + [self.tfmsg("camera_link", "camera_color_optical_frame", np.eye(4)),
                               self.tfmsg("camera_link", "camera_depth_optical_frame", T_CD)])
        self.n = 0
        self.last = 0.0
        self.create_timer(0.005, self.tick)

    def tfmsg(self, a, b, T):
        m = TransformStamped()
        m.header.frame_id, m.child_frame_id = a, b
        m.header.stamp = self.get_clock().now().to_msg()
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, T[:3, 3])
        q = R_to_quat(T[:3, :3])
        m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = map(float, q)
        return m

    def on_scene(self, m):
        d = json.loads(m.data)                            # {"add": [[...]]} / {"del": [[x, y]]}: thêm, bớt vật mà không đụng tới vật đang cầm
        add, rm = d.pop("add", []), d.pop("del", [])
        self.scene.update(d)
        self.scene["boxes"] = [b for b in self.scene["boxes"] if not any(np.hypot(b[0] - x, b[1] - y) < 5 for x, y in rm)] + add

    def on_task(self, m):
        d = json.loads(m.data)
        held = d.get("held")
        if held and not self.held:                         # vừa kẹp: vật gắp = "target" gần tool nhất
            p = self.look("world", "tool_link")
            if p is not None:
                tg = [b for b in self.scene["boxes"] if b[6] == "target"]
                if tg:
                    self.grab = min(tg, key=lambda b: np.hypot(b[0] - p[0, 3] * 1000, b[1] - p[1, 3] * 1000))
                    self.rel = [self.grab[0] / 1000 - p[0, 3], self.grab[1] / 1000 - p[1, 3], self.grab[4] / 1000 - p[2, 3]]
        if self.held and not held and getattr(self, "grab", None) is not None:
            p = self.look("world", "tool_link")
            if p is not None:
                self.grab[0], self.grab[1] = (p[0, 3] + self.rel[0]) * 1000, (p[1, 3] + self.rel[1]) * 1000
            self.grab = None
        self.held = held

    def on_urdf(self, m):
        if self.masks is None and m.data:
            kw = dict(pad_m=0.0, dilate_px=0, front_clear=False, trail_frames=0, lead_s=0.0)
            self.masks = (RobotMasker.from_urdf(m.data, KD, np.zeros(5), **kw), RobotMasker.from_urdf(m.data, KC, np.zeros(5), **kw))

    def look(self, a, b):
        try:
            return tf_msg_to_T(self.tf.lookup_transform(a, b, Time()).transform)
        except Exception:  # noqa: BLE001
            return None

    def boxes(self):
        out = []
        for b in self.scene["boxes"]:
            lift = 0.0
            b2 = list(b)
            if self.held and getattr(self, "grab", None) is b:
                p = self.look("world", "tool_link")
                if p is not None:
                    b2[0], b2[1] = (p[0, 3] + self.rel[0]) * 1000, (p[1, 3] + self.rel[1]) * 1000
                    lift = (p[2, 3] + self.rel[2]) * 1000 - b[4]
            out.append((b2, lift))
        return out

    def render(self, boxes):
        o = self.T_wd[:3, 3] * 1000.0                      # nhìn thẳng xuống: X = ox + ry·z, Y = oy + rx·z
        rx, ry = self.rd
        h0 = float(o[2]) - self.scene["board_z"]
        z = np.full((800, 1280), h0 + 18.0, np.float32)
        for (cx, cy, dx, dy, h, yaw, _), lift in [((BOARD[0], BOARD[1], BOARD[2], BOARD[3], 0.0, 0.0, ""), 0.0)] + boxes:
            zz = h0 - h - lift
            X, Y = o[0] + ry * zz - cx, o[1] + rx * zz - cy
            c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
            z[(np.abs(X * c + Y * s) <= dx / 2) & (np.abs(-X * s + Y * c) <= dy / 2) & (zz < z)] = zz
        return z

    def color(self, boxes):
        img = np.full((720, 1280, 3), 120, np.uint8)
        for (cx, cy, dx, dy, h, yaw, kind), lift in boxes:
            c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
            P = [(cx + a * dx / 2 * c - b * dy / 2 * s, cy + a * dx / 2 * s + b * dy / 2 * c, e) for a in (-1, 1) for b in (-1, 1)
                 for e in (lift, lift + h)]
            q = [((y - 250) / (706.6 - e) * KC[0, 0] + KC[0, 2], (x - 393) / (706.6 - e) * KC[1, 1] + KC[1, 2]) for x, y, e in P]
            hull = cv2.convexHull(np.rint(np.asarray(q, np.float32)).astype(np.int32))
            cv2.fillConvexPoly(img, hull, (200, 30, 30) if kind == "target" else (60, 90, 60))
        for i, (x, y) in self.scene.get("markers", {}).items():          # marker DICT_4X4_50 cạnh 37.5 mm nằm trên ván, nền giấy trắng
            d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            m = np.full((180, 180), 255, np.uint8)
            m[30:150, 30:150] = (cv2.aruco.generateImageMarker if hasattr(cv2.aruco, "generateImageMarker") else
                                 cv2.aruco.drawMarker)(d, int(i), 120)
            k = 37.5 / 120.0 / 706.6 * KC[0, 0]
            u, v = (y - 250) / 706.6 * KC[0, 0] + KC[0, 2], (x - 393) / 706.6 * KC[1, 1] + KC[1, 2]
            A = np.float32([[k, 0, u - 89.5 * k], [0, k, v - 89.5 * k]])
            w = cv2.warpAffine(np.full_like(m, 255), A, (1280, 720)) > 127
            img[w] = cv2.warpAffine(m, A, (1280, 720), flags=cv2.INTER_AREA)[w][:, None]
        return img

    def tick(self):
        t = time.monotonic()
        if t - self.last < 1.0 / float(self.scene["fps"]):
            return
        self.last = t
        bx = self.boxes()
        key = json.dumps([bx, self.scene["board_z"], self.scene.get("markers")])
        if key != self.key:
            self.key, self.static = key, (self.render(bx), self.color(bx))
        z, img = self.static[0], self.static[1].copy()
        raw = 1000.0 / (1000.0 / z + float(self.scene["drift"])) + float(self.scene["noise"]) * self.noise[self.n % 5]
        raw = np.rint(raw).astype(np.uint16)
        raw[self.holes[self.n % 5]] = 0
        # Lúc "chụp" = lúc lấy góc khớp để vẽ robot: vẽ nền xong mới lấy, để tuổi ảnh không gồm thời gian vẽ mà mặt nạ robot vẫn khớp với ảnh.
        stamp = self.get_clock().now().to_msg()
        if self.masks and self.scene["robot"]:
            for mk, frame, a in ((self.masks[0], "camera_depth_optical_frame", raw), (self.masks[1], "camera_color_optical_frame", img)):
                tfs = {ln: self.look(frame, ln) for ln in mk.link_names}
                m, _ = mk.mask(a.shape[:2], {k: v for k, v in tfs.items() if v is not None})
                if m is not None:
                    a[m] = 0
        for arr, enc, frame, pub, K, pi in ((img, "rgb8", "camera_color_optical_frame", self.pc, np.zeros((3, 3)), self.pci),
                                            (raw, "16UC1", "camera_depth_optical_frame", self.pd, KD, self.pdi)):
            m = Image()
            m.header.stamp, m.header.frame_id = stamp, frame
            m.height, m.width = arr.shape[:2]
            m.encoding, m.step = enc, arr.strides[0]
            m.data = array.array("B", arr.tobytes())
            pub.publish(m)
            i = CameraInfo()
            i.header, i.height, i.width, i.distortion_model = m.header, m.height, m.width, "plumb_bob"
            i.k = [float(v) for v in K.ravel()]
            i.d = [0.0] * 5
            pi.publish(i)
        self.n += 1


def main():
    rclpy.init()
    n = FakeCamera(json.loads(sys.argv[1]) if len(sys.argv) > 1 else {})
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
