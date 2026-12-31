"""An toàn cho pick_place, tách riêng để kiểm thử không cần MoveIt.

  - Fail: lỗi dừng chu trình gắp-thả (pick_place bắt và in "DỪNG").
  - VisionGate: chặn chuyển động khi luồng vật cản camera không còn tươi (/vision_scene_sync/status).
  - ghost_overlap_frac: nhận diện khối cam_obs_* là bóng mờ của chính vật gắp theo độ chồng đáy (không theo tâm).
"""
import math
import time

import numpy as np


STOP_TAG = "ĐÃ NHẬN LỆNH STOP"      # đầu câu trả lời của /robot/ready khi robot đang bị giữ sau STOP
STOP_EXIT = 3                       # mã thoát của pick_place khi dừng vì STOP


class Fail(Exception):
    pass


class Stopped(Exception):
    """Người dùng đã gọi /robot/stop. CỐ Ý không kế thừa Fail / RuntimeError: các nhánh "thử lại" bắt hai loại đó, mà sau STOP thì
    không được thử lại gì cả (24/12: pick_place coi STOP là lỗi quỹ đạo, tự chọn lại tư thế rồi chạy tiếp)."""


def ghost_overlap_frac(oc, osz, oyaw_deg, tc, tsz, tyaw_deg, margin_mm=8.0, max_extra_mm=45.0, n=9):
    """Tỷ lệ đáy hình chữ nhật (oc, osz, oyaw) nằm trong đáy vật gắp (tc, tsz, tyaw) nới margin_mm (lưới n x n điểm).
    Trả 0 nếu khối to hơn vật quá max_extra_mm theo cạnh dài (không thể là bóng mờ của vật)."""
    if max(osz[0], osz[1]) > max(tsz[0], tsz[1]) + max_extra_mm:
        return 0.0
    u = (np.arange(n) + 0.5) / n - 0.5
    gx, gy = np.meshgrid(u * float(osz[0]), u * float(osz[1]))
    a = math.radians(oyaw_deg)
    px = oc[0] + gx * math.cos(a) - gy * math.sin(a)
    py = oc[1] + gx * math.sin(a) + gy * math.cos(a)
    b = math.radians(tyaw_deg)
    dx, dy = px - tc[0], py - tc[1]
    lx = dx * math.cos(b) + dy * math.sin(b)
    ly = -dx * math.sin(b) + dy * math.cos(b)
    inside = (np.abs(lx) <= tsz[0] / 2.0 + margin_mm) & (np.abs(ly) <= tsz[1] / 2.0 + margin_mm)
    return float(inside.mean())


class VisionGate:
    """Chặn chuyển động khi luồng vật cản từ camera không còn tươi (/vision_scene_sync/status, ok = false).

    mode: "off" | "on" (bắt buộc có vision_scene_sync) | "auto" (bật nếu lúc khởi động thấy vision_scene_sync).
    Khi mất luồng, Planning Scene vẫn giữ vật cản cũ nhưng không còn thấy vật cản MỚI: robot không được đi tiếp.
    Gọi require() trước mỗi bước chuyển động; chờ tối đa wait_s cho ok trở lại rồi mới báo Fail."""

    TOPIC = "/vision_scene_sync/status"

    def __init__(self):
        self.mode = "off"
        self.enabled = False
        self.wait_s = 3.0
        self.max_age_s = 1.0       # status phát ~5 Hz: quá 1 s không có tin = vision_scene_sync đã dừng
        self.last = None           # dict status gần nhất
        self.t_last = 0.0          # time.monotonic() lúc nhận
        self.n_blocked = 0
        self.wait_since = None    # time.time() lúc require() bắt đầu chờ; None = không chờ (để hiển thị)

    def setup(self, node, mode="auto", wait_s=3.0):
        import json
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        self.mode, self.wait_s = mode, float(wait_s)
        self.node = node
        if mode == "off":
            return

        def cb(msg):
            try:
                self.last = json.loads(msg.data)
                self.t_last = time.monotonic()
            except ValueError:
                pass

        node.create_subscription(
            String, self.TOPIC, cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        if mode == "on":
            self.enabled = True
        else:
            t_end = time.monotonic() + 1.0
            while time.monotonic() < t_end and self.last is None and node.count_publishers(self.TOPIC) == 0:
                time.sleep(0.05)
            self.enabled = self.last is not None or node.count_publishers(self.TOPIC) > 0
        print("giám sát luồng vật cản camera: " + (
            f"BẬT ({self.TOPIC}, dừng nếu không tươi quá {self.wait_s:.1f} s)" if self.enabled
            else "tắt (không thấy vision_scene_sync; chỉ dùng vật cản trong scene.yaml)"))

    def state(self):
        """(ok, lý do)."""
        if not self.enabled:
            return True, ""
        # Luồng nhận tin thay self.last bất cứ lúc nào: chụp lại MỘT bản rồi mới xét, kẻo nửa đầu xét tin này, nửa sau xét tin khác.
        # Đọc t_last trước (cb ghi last trước): lệch nhau thì chỉ có thể nghĩ tin cũ hơn thật, không bao giờ mới hơn thật.
        t_last = self.t_last
        last = self.last
        if not isinstance(last, dict):
            return False, "chưa nhận được trạng thái từ vision_scene_sync"
        age = time.monotonic() - t_last
        if age > self.max_age_s:
            return False, f"vision_scene_sync im lặng {age:.1f} s"
        if not last.get("ok", False):
            a = last.get("age_s", -1)
            why = "Planning Scene chưa áp dụng được" if not last.get("scene_ok", False) else (
                f"luồng /obstacles/json cũ {a:.1f} s" if a >= 0 else "chưa có /obstacles/json")
            return False, why
        if "status_stamp" in last:
            from robot7dof_bridge.vision_freshness import capture_age_s
            status_age = capture_age_s(last["status_stamp"], self.node.get_clock().now().nanoseconds * 1e-9)
            try:
                ages = (float(last["age_s"]), float(last["applied_capture_age_s"]))
                reported = max(ages)
                limit = float(last["fresh_s"])
                if (status_age is None or not all(math.isfinite(a) and a >= 0 for a in ages) or not math.isfinite(limit)
                        or reported < 0.0 or limit <= 0.0 or reported + max(status_age, age) > limit):
                    return False, "trạng thái Planning Scene/ảnh đã quá hạn"
            except (KeyError, TypeError, ValueError):
                return False, "trạng thái freshness không hợp lệ"
        return True, ""

    def require(self, what=""):
        ok, why = self.state()
        if ok:
            return
        self.n_blocked += 1
        print(f"  CHỜ thị giác trước '{what}': {why} ...")
        t_end = time.monotonic() + self.wait_s
        self.wait_since = time.time()
        try:
            while time.monotonic() < t_end:
                time.sleep(0.05)
                ok, why = self.state()
                if ok:
                    print("  thị giác đã tươi lại, đi tiếp")
                    return
        finally:
            self.wait_since = None
        raise Fail(f"dừng vì thị giác không sẵn sàng ({why}) trước bước '{what}'")
