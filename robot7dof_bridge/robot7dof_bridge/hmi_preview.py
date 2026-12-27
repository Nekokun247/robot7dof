"""Xem trước tư thế đích FK / IK cho bản sao số: hmi_gateway tính, Unity vẽ robot bóng mờ. Robot KHÔNG chuyển động.

  /hmi/preview        <- {"id": "p7", "kind": "FK" | "IK", "q": [7 góc, độ], "xyz": [mm], "rpy": [độ]}
  /hmi/preview_reply  -> {"id", "ok", "code", "detail", "q": [độ], "d_mm", "links": [{"n": tên khâu, "p": [m], "r": [x, y, z, w]}]}
     ok = false mà vẫn có links: tới được nhưng va chạm (GOAL_COLLISION) -> vẽ bóng mờ màu đỏ.
     links rỗng: không có tư thế nào để vẽ (NO_IK, JOINT_LIMIT, BUSY...).
     d_mm: khoảng cách nhỏ nhất tới vật cản tại đích; -1 = không có vật nào trong tầm đo.

Kéo thanh trượt sinh rất nhiều yêu cầu: chỉ tính yêu cầu MỚI NHẤT, các yêu cầu đến trong lúc đang tính bị bỏ qua.
Nghiệm IK đã cho người vận hành xem được giữ lại, lệnh IK sau đó dùng đúng nghiệm này: robot tới đúng tư thế đã thấy trên màn hình."""
from __future__ import annotations

import json
import math
import threading
import time

import numpy as np

SAME_MM, SAME_DEG, KEEP_S = 0.05, 0.05, 120.0
MOVED_RAD = math.radians(1.0)            # robot đã rời tư thế lúc giải IK: chọn nhánh lại từ đầu


class Preview:
    """`robot`: busy() -> mã hoặc "", limits(q_deg) -> q rad (ném Refuse), ik(xyz, rpy) -> (q, va chạm) , check(q) -> (hợp lệ, cặp chạm, d m hoặc None),
    links(q) -> [(tên, p, quat)], arm_q()."""

    def __init__(self, robot, send, refuse):
        self.robot, self.send, self.refuse = robot, send, refuse
        self.cv, self.slot, self.kept = threading.Condition(), None, None

    def ask(self, raw):
        try:
            d = json.loads(raw)
            d["id"], d["kind"] = str(d["id"]), str(d["kind"])
        except (ValueError, KeyError, TypeError):
            return
        with self.cv:
            self.slot = d
            self.cv.notify()

    def loop(self):
        while True:
            with self.cv:
                while self.slot is None:
                    self.cv.wait()
                d, self.slot = self.slot, None
            self.send(self.answer(d))

    def answer(self, d):
        r = dict(id=d["id"], ok=False, code="", detail="", q=[], d_mm=-1.0, links=[])
        try:
            busy = self.robot.busy()
            if busy:
                return dict(r, code=busy)
            if d["kind"] == "FK":
                q = self.robot.limits(d)
            else:
                q = self._ik(d)
                if q is None:
                    return dict(r, code="NO_IK")
            ok, pair, dist = self.robot.check(q)
            r.update(ok=bool(ok), code="" if ok else "GOAL_COLLISION", detail="" if ok else str(pair).replace(" chạm ", " – "),
                     q=[round(math.degrees(float(v)), 2) for v in q], d_mm=-1.0 if dist is None else round(1000 * float(dist), 1),
                     links=[dict(n=n, p=[round(float(v), 5) for v in p], r=[round(float(v), 6) for v in o]) for n, p, o in self.robot.links(q)])
        except self.refuse as e:
            r.update(code=e.code, detail=e.detail)
        except Exception as e:                                   # noqa: BLE001 - xem trước hỏng không được làm hỏng phần nhận lệnh
            r.update(ok=False, code="SOFTWARE", links=[], detail="")
            print(f"xem trước tư thế: {type(e).__name__}: {e}")
        return r

    def _ik(self, d):
        xyz, rpy = self.robot.pose(d)
        q = self.recall(xyz, rpy)
        if q is None:
            q = self.robot.ik(xyz, rpy)
            if q is not None:
                self.kept = (np.array(xyz), np.array(rpy), np.array(q), self.robot.arm_q(), time.monotonic())
        return q

    def recall(self, xyz, rpy):
        """Nghiệm đã xem trước cho đúng đích này, hoặc None. Đích cũ quá lâu hoặc robot đã rời chỗ thì bỏ."""
        k = self.kept
        if k is None or time.monotonic() - k[4] > KEEP_S:
            return None
        same = np.max(np.abs(k[0] - xyz)) <= SAME_MM and np.max(np.abs(k[1] - rpy)) <= SAME_DEG
        return k[2] if same and np.max(np.abs(k[3] - self.robot.arm_q())) <= MOVED_RAD else None
