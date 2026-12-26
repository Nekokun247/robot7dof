"""Thời gian chu trình gắp thả: DỰ TÍNH và THỰC TẾ, từng bước và cả chu trình (không phụ thuộc ROS).

Mỗi lần chạy có vật, chỗ thả và vật cản khác nhau, nên dự tính KHÔNG lấy thời gian của các lần chạy trước. Nó tính từ quỹ đạo của
chính lần chạy này:
    một bước = thời lượng quỹ đạo của bước đó + phần trễ cố định của hệ
Bước chưa có quỹ đạo thì chưa có dự tính (-1), không điền số đoán. "Dự tính" cả chu trình (est0) chốt ngay khi mọi bước còn lại đã có
quỹ đạo: lúc kẹp vật, vì khi đó pick_place mới lập đường tới chỗ thả. "Còn lại" cập nhật liên tục.

Phần trễ cố định là đặc tính của hệ (chờ lập đường, bridge làm mượt, chờ robot đứng yên, thời gian đóng mở tay kẹp), không phụ thuộc vật
ở đâu, nên được hiệu chỉnh từ CAL_N lần chạy gần nhất của MỌI kịch bản trên cùng loại robot (thật / ảo) và cùng kiểu chạy. Chưa có lần
nào thì dùng bảng STAGES (đo với robot ảo).

Mỗi chu trình ghi một dòng JSON vào ~/robot7dof_logs/cycles.jsonl (đổi bằng ROBOT7DOF_CYCLE_LOG): vừa để hiệu chỉnh, vừa là số liệu báo cáo.

Chỉ để theo dõi: mọi hàm công khai nuốt lỗi của chính nó, không bao giờ được làm dừng pick_place.
"""
from __future__ import annotations

import functools
import json
import os
import re
import statistics
import threading
import time
from collections import deque
from pathlib import Path

from robot7dof_bridge.hmi_reason import code_of

STAGES = [                       # (khoá, nhãn, trễ trước chuyển động s, trễ sau quỹ đạo s); trễ sau = None: bước tay kẹp, không có quỹ đạo tay máy
    ("open", "Mở kẹp", 1.03, None),
    ("approach", "Tới điểm chờ", 0.6, 0.77),
    ("descend", "Tiến vào vật", 0.03, 0.76),
    ("close", "Kẹp vật", 1.25, None),
    ("lift", "Nhấc vật", 0.03, 0.56),
    ("carry", "Mang vật đi", 0.04, 0.58),
    ("lower", "Hạ vật", 0.03, 0.76),
    ("release", "Nhả vật", 1.03, None),
    ("retreat", "Rút tay", 0.2, 0.57),
    ("home", "Về 0", 0.23, 1.1),
]
KEYS = [s[0] for s in STAGES]
LABEL = {s[0]: s[1] for s in STAGES}
CAL_N = 10


def log_path() -> Path:
    return Path(os.environ.get("ROBOT7DOF_CYCLE_LOG") or Path.home() / "robot7dof_logs" / "cycles.jsonl").expanduser()


def _safe(f):
    @functools.wraps(f)
    def g(self, *a, **k):
        try:
            with self._lock:
                return f(self, *a, **k)
        except Exception as e:                                   # noqa: BLE001 - chỉ là đồng hồ, không được làm hỏng chu trình
            self.last_error = f"{f.__name__}: {type(e).__name__}: {e}"
            return None
    return g


def cal_key(mode: str) -> str:
    """Phần của mode_key quyết định độ trễ: robot thật / ảo và kiểu chạy. Tốc độ và kịch bản đã nằm trong quỹ đạo."""
    p = str(mode).split("|")
    return "|".join([p[0], re.sub(r"[0-9.]+$", "", p[3]) if len(p) > 3 else ""])


def load_lags(path, mode: str, n: int = CAL_N) -> dict:
    """{bước: [(trễ trước, trễ sau)]} của n chu trình đạt gần nhất cùng cal_key. Dòng hỏng (mất điện lúc ghi) bị bỏ qua."""
    rows = deque(maxlen=n)
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                try:
                    r = json.loads(line)
                    if not (r.get("ok") and r.get("learn", True) and cal_key(r["mode"]) == cal_key(mode)):
                        continue
                    row = {}
                    for k, s in r["stages"].items():
                        p = s.get("plan0", s.get("plan"))
                        # chạy lại giữa chừng (n > 1) thì trễ không còn là của hệ; riêng Về 0 có thêm đoạn chỉnh cuối là bình thường
                        if (s.get("n", 0) == 1 or (k == "home" and s["n"] == 2)) and p is not None and s.get("move") is not None:
                            row[k] = (max(0.0, float(s["act"]) - float(s["move"])), float(s["move"]) - float(p))
                        elif not s.get("n"):
                            row[k] = (float(s["act"]), None)
                    rows.append(row)
                except (ValueError, AttributeError, KeyError, TypeError):
                    continue
    except OSError:
        return {}
    return {k: [r[k] for r in rows if k in r] for k in KEYS}


class CycleTimer:
    def __init__(self, path=None, clock=time.monotonic):
        self._lock = threading.RLock()
        self.path = Path(path) if path else log_path()
        self.clock = clock
        self.last_error = None
        self.on_change = None                # gọi (không tham số) khi đổi bước / bắt đầu / kết thúc
        self.state = "IDLE"
        self.t_msg = self.clock()
        self._reset()

    def _reset(self):
        self.obj, self.mode, self.task, self.why = "", "", "", ""
        self.paused = self.interrupted = False
        self.run, self.runs, self.learn = 1, 1, True
        self.t0 = self.t_stage = self.t_end = None
        self.cur = None
        self.actual, self.plan_s, self.plan0, self.move_s, self.n_motion = {}, {}, {}, {}, {}      # plan0: quỹ đạo đầu tiên của bước
        self.pre, self.post = {}, {}         # trễ trước / sau của từng bước
        self.est = {}                        # dự tính đã chốt của từng bước (chỉ bước đã có quỹ đạo)
        self.est0 = None                     # dự tính cả chu trình, chốt khi lần đầu biết đủ
        self._t_motion, self._p_motion = None, None

    def _emit(self):
        if self.on_change is not None:
            self.on_change()

    # ------------------------------------------------------------ ghi nhận
    @_safe
    def detecting(self, run=1, runs=1):
        """Đang khoá vật bằng camera: chưa tính vào thời gian chu trình (phụ thuộc người đặt vật)."""
        self._reset()
        self.state, self.run, self.runs, self.t0 = "DETECT", run, runs, self.clock()
        self._emit()

    @_safe
    def begin(self, obj, mode, run=1, runs=1, learn=True, task=""):
        self._reset()
        self.task = str(task)
        self.obj, self.mode, self.run, self.runs, self.learn = str(obj), str(mode), int(run), int(runs), bool(learn)
        lags = load_lags(self.path, self.mode)
        for key, _, pre, post in STAGES:
            v = [x for x in lags.get(key, []) if (x[1] is None) == (post is None)]
            self.pre[key] = statistics.median(x[0] for x in v) if v else pre
            self.post[key] = None if post is None else (statistics.median(x[1] for x in v) if v else post)
            if post is None:
                self.est[key] = self.pre[key]
        self.t0 = self.t_stage = self.clock()
        self.state = "RUN"
        self._emit()

    @_safe
    def stage(self, key):
        if self.state != "RUN" or key not in LABEL or key == self.cur:
            return
        now = self.clock()
        self._close_stage(now)
        self.cur, self.t_stage = key, now
        self._emit()

    def _close_stage(self, now):
        self._motion_end(now)
        if self.cur is not None:
            self.actual[self.cur] = self.actual.get(self.cur, 0.0) + now - self.t_stage

    @_safe
    def plan_ahead(self, key, seconds):
        """Đã biết thời lượng quỹ đạo của một bước CHƯA chạy (gọi lại được khi có đường tốt hơn)."""
        if self.state == "RUN" and key in LABEL and key not in self.actual and not self.n_motion.get(key) and seconds is not None and seconds >= 0:
            self._set_plan(key, float(seconds))
            self._lock_total()

    def _set_plan(self, key, seconds, moving=False):
        """moving: robot bắt đầu chạy ngay lúc này, nên thời gian đã chờ (tìm tư thế, lập đường) là số thật, không cần đoán."""
        self.plan_s[key] = seconds
        waited = self.clock() - self.t_stage if key == self.cur else 0.0
        self.est[key] = max(0.0, (waited if moving else max(self.pre[key], waited)) + seconds + (self.post[key] or 0.0))

    def _lock_total(self):
        if self.est0 is None:
            now = self.clock()
            r = self._remaining(now)
            if r is not None:
                self.est0 = now - self.t0 + r

    @_safe
    def motion_begin(self, seconds):
        if self.state != "RUN" or self.cur is None:
            return
        n = self.n_motion.get(self.cur, 0)
        if n == 0:
            self._set_plan(self.cur, float(seconds), moving=True)
            self.plan0[self.cur] = float(seconds)
        else:                                                    # chạy lại sau khi bị chặn: dự tính của bước giữ như lúc đầu
            self.plan_s[self.cur] += float(seconds)
        self.n_motion[self.cur] = n + 1
        self._t_motion, self._p_motion = self.clock(), float(seconds)
        self._lock_total()

    @_safe
    def motion_end(self):
        self._motion_end(self.clock())

    def _motion_end(self, now):
        if self._t_motion is not None:
            self.move_s[self.cur] = self.move_s.get(self.cur, 0.0) + now - self._t_motion
            self._t_motion = self._p_motion = None

    @_safe
    def pause(self, on):
        """Người vận hành tạm dừng: chu trình này không dùng để hiệu chỉnh, và không so với dự tính."""
        self.paused = bool(on)
        if on:
            self.learn, self.interrupted = False, True
        self._emit()

    @_safe
    def blocked(self):
        """Robot phải đứng lại vì vật cản: như tạm dừng, không hiệu chỉnh theo chu trình này và không so với dự tính."""
        self.learn, self.interrupted = False, True

    @_safe
    def end(self, ok, why=""):
        if self.state != "RUN":
            return
        now = self.clock()
        self._close_stage(now)
        self.t_end, self.state, self.why = now, "DONE" if ok else "FAIL", str(why or "")
        try:
            self._write(ok)
        finally:
            self._emit()

    def _write(self, ok):
        st = {}
        for k, a in self.actual.items():
            st[k] = dict(est=self._r(self.est.get(k)), act=round(a, 3), plan=self._r(self.plan_s.get(k)), plan0=self._r(self.plan0.get(k)), move=self._r(self.move_s.get(k)),
                         n=self.n_motion.get(k, 0))
        row = dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), ok=bool(ok), why=self.why, obj=self.obj, mode=self.mode, task=self.task, learn=self.learn,
                   run=self.run, runs=self.runs, est=self._r(self.est0), act=round(self.t_end - self.t0, 3), stages=st)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.path, "a", encoding="utf-8") as f:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")

    @staticmethod
    def _r(v):
        return None if v is None else round(v, 3)

    # ------------------------------------------------------------ đọc ra
    def _remaining(self, now):
        """Số giây còn lại; None khi còn bước chưa có quỹ đạo."""
        i = KEYS.index(self.cur) if self.cur else -1
        if any(k not in self.est for k in KEYS[i + 1:]):
            return None
        fut = sum(self.est[k] for k in KEYS[i + 1:])
        if self.cur is None:
            return fut
        if self._t_motion is not None:
            return fut + max(0.0, self._p_motion + (self.post[self.cur] or 0.0) - (now - self._t_motion))
        if self.n_motion.get(self.cur):                          # đã chạy xong quỹ đạo của bước, đang chuyển bước
            return fut
        return None if self.cur not in self.est else fut + max(0.0, self.est[self.cur] - (now - self.t_stage))

    @_safe
    def snapshot(self) -> dict:
        """Mọi trường luôn có mặt; số chưa biết = -1 (JsonUtility của Unity đọc null thành 0)."""
        now = self.clock()
        o = dict(state=self.state, obj=self.obj, run=self.run, runs=self.runs, stage=KEYS.index(self.cur) if self.cur else -1,
                 label=LABEL.get(self.cur, ""), elapsed=0.0, est0=-1.0, remain=-1.0,
                 why=self.why, code=code_of(self.why), paused=self.paused,
                 interrupted=self.interrupted, stages=[])
        if self.t0 is not None:
            o["elapsed"] = round((self.t_end or now) - self.t0, 2)
        if self.state in ("IDLE", "DETECT"):
            return o
        if self.est0 is not None:
            o["est0"] = round(self.est0, 1)
        r = self._remaining(now) if self.state == "RUN" else 0.0
        o["remain"] = -1.0 if r is None else round(r, 1)
        for k in KEYS:
            act = self.actual.get(k)
            if k == self.cur and self.state == "RUN":
                act = now - self.t_stage
            o["stages"].append(dict(label=LABEL[k], est=round(self.est.get(k, -1.0), 1), act=-1.0 if act is None else round(act, 1)))
        return o
