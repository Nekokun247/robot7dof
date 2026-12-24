"""Thời gian chu trình gắp thả: DỰ TÍNH và THỰC TẾ, từng bước và cả chu trình (không phụ thuộc ROS).

Dự tính của một bước, lấy nguồn tốt nhất đang có:
  1. plan    : đã lập được đường của bước đó -> thời lượng quỹ đạo x tỉ số (thực tế / thời lượng) + phần ngoài chuyển động
  2. history : trung vị HIST_N chu trình đạt gần nhất CÙNG việc (kịch bản + loại vật) và CÙNG chế độ (robot thật/ảo, luật đi, tốc độ)
  3. default : bảng DEFAULT_S co theo tốc độ — chỉ dùng cho lần chạy đầu tiên, sai số lớn
Con số "dự tính" để so sánh (est0) được CHỐT lúc bắt đầu chu trình, không sửa về sau. "còn lại" thì cập nhật liên tục.

Mỗi chu trình ghi một dòng JSON vào ~/robot7dof_logs/cycles.jsonl (đổi bằng ROBOT7DOF_CYCLE_LOG): vừa là lịch sử cho lần
dự tính sau, vừa là số liệu cho báo cáo.

Chỉ để theo dõi: mọi hàm công khai nuốt lỗi của chính nó, không bao giờ được làm dừng pick_place.
"""
from __future__ import annotations

import functools
import json
import os
import statistics
import threading
import time
from collections import deque
from pathlib import Path

from robot7dof_bridge.hmi_reason import code_of

STAGES = [                       # (khoá, nhãn, dự tính mặc định s, thuộc nhóm tốc độ, phần ngoài chuyển động mặc định s)
    ("open", "Mở kẹp", 0.8, None, 0.8),
    ("approach", "Tới điểm chờ", 6.0, "far", 1.5),
    ("descend", "Tiến vào vật", 4.0, "slow", 0.4),
    ("close", "Kẹp vật", 1.2, None, 1.2),
    ("lift", "Nhấc vật", 3.8, "slow", 0.3),
    ("carry", "Mang vật đi", 6.0, "far", 1.0),
    ("lower", "Hạ vật", 4.0, "slow", 0.4),
    ("release", "Nhả vật", 1.0, None, 1.0),
    ("retreat", "Rút tay", 3.8, "slow", 0.3),
    ("home", "Về 0", 5.5, "far", 1.0),
]
KEYS = [s[0] for s in STAGES]
LABEL = {s[0]: s[1] for s in STAGES}
REF_SPEED = {"far": 0.5, "slow": 0.2}        # tốc độ ứng với DEFAULT_S (đo 12/12 với robot ảo, kịch bản S01..S08)
RATIO_DEFAULT = 1.2                          # bridge làm mượt quỹ đạo dài thêm khoảng 20 % (đo 12/12)
HIST_N = 10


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


def load_history(path, key: str, n: int = HIST_N, task: str = "") -> list:
    """n chu trình ĐẠT gần nhất có cùng chế độ và cùng việc. Dòng hỏng (mất điện lúc ghi) bị bỏ qua."""
    out = deque(maxlen=n)
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                try:
                    r = json.loads(line)
                    if r.get("ok") and r.get("learn", True) and r.get("mode") == key and r.get("task", "") == task and float(r["act"]) > 0 \
                            and all(float(s["act"]) >= 0 for s in r["stages"].values()):
                        out.append(r)
                except (ValueError, AttributeError, KeyError, TypeError):
                    continue
    except OSError:
        return []
    return list(out)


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
        self.actual, self.plan_s, self.move_s, self.n_motion = {}, {}, {}, {}
        self.base, self.basis, self.hist_n, self.avg = {}, "default", 0, None
        self.over, self.ratio = {}, RATIO_DEFAULT
        self.est0 = None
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
    def begin(self, obj, mode, speed=0.5, speed_slow=0.2, run=1, runs=1, learn=True, task=""):
        self._reset()
        self.task = str(task)
        self.obj, self.mode, self.run, self.runs, self.learn = str(obj), str(mode), int(run), int(runs), bool(learn)
        hist = load_history(self.path, self.mode, task=self.task)
        self.hist_n = len(hist)
        k_sp = {"far": REF_SPEED["far"] / max(0.05, float(speed)), "slow": REF_SPEED["slow"] / max(0.02, float(speed_slow))}
        for key, _, t_def, grp, over in STAGES:
            v = [h["stages"][key]["act"] for h in hist if key in h["stages"]]
            self.base[key] = statistics.median(v) if v else over + (t_def - over) * k_sp.get(grp, 1.0)
            o = [h["stages"][key]["act"] - h["stages"][key]["move"] for h in hist
                 if key in h["stages"] and h["stages"][key].get("move") is not None and h["stages"][key].get("n") == 1]
            self.over[key] = max(0.0, statistics.median(o)) if o else over
        r = [s["move"] / s["plan"] for h in hist for s in h["stages"].values()
             if s.get("n") == 1 and s.get("move") and (s.get("plan") or 0) > 0.3]
        if r:
            self.ratio = min(3.0, max(0.5, statistics.median(r)))
        if hist:
            self.basis = "history"
            self.avg = statistics.mean(h["act"] for h in hist)
        self.est0 = sum(self.base.values())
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
        """Đã biết thời lượng quỹ đạo của một bước SẮP chạy."""
        if self.state == "RUN" and key in LABEL and key not in self.actual and seconds is not None and seconds >= 0:
            self.plan_s[key] = float(seconds)

    @_safe
    def motion_begin(self, seconds):
        if self.state != "RUN" or self.cur is None:
            return
        n = self.n_motion.get(self.cur, 0)
        self.plan_s[self.cur] = float(seconds) + (self.plan_s.get(self.cur, 0.0) if n else 0.0)
        self.n_motion[self.cur] = n + 1
        self._t_motion, self._p_motion = self.clock(), float(seconds)

    @_safe
    def motion_end(self):
        self._motion_end(self.clock())

    def _motion_end(self, now):
        if self._t_motion is not None:
            self.move_s[self.cur] = self.move_s.get(self.cur, 0.0) + now - self._t_motion
            self._t_motion = self._p_motion = None

    @_safe
    def pause(self, on):
        """Người vận hành tạm dừng: chu trình này không dùng làm lịch sử dự tính nữa."""
        self.paused = bool(on)
        if on:
            self.learn, self.interrupted = False, True
        self._emit()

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
            st[k] = dict(est=round(self.base[k], 3), act=round(a, 3), plan=self._r(self.plan_s.get(k)), move=self._r(self.move_s.get(k)),
                         n=self.n_motion.get(k, 0))
        row = dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), ok=bool(ok), why=self.why, obj=self.obj, mode=self.mode, task=self.task, learn=self.learn,
                   run=self.run, runs=self.runs, est=round(self.est0, 3), act=round(self.t_end - self.t0, 3), basis=self.basis,
                   hist_n=self.hist_n, stages=st)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.path, "a", encoding="utf-8") as f:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")

    @staticmethod
    def _r(v):
        return None if v is None else round(v, 3)

    # ------------------------------------------------------------ đọc ra
    def _est(self, key):
        """Dự tính mới nhất của một bước chưa xong."""
        if key in self.plan_s:
            return self.over[key] + self.ratio * self.plan_s[key]
        return self.base[key]

    def _remaining(self, now):
        i = KEYS.index(self.cur) if self.cur else -1
        fut = sum(self._est(k) for k in KEYS[i + 1:])
        if self.cur is None:
            return fut
        if self._t_motion is not None:
            return fut + max(0.0, self.ratio * self._p_motion - (now - self._t_motion))
        return fut + max(0.0, self._est(self.cur) - (now - self.t_stage))

    @_safe
    def snapshot(self) -> dict:
        """Mọi trường luôn có mặt; số chưa biết = -1 (JsonUtility của Unity đọc null thành 0)."""
        now = self.clock()
        o = dict(state=self.state, obj=self.obj, run=self.run, runs=self.runs, stage=KEYS.index(self.cur) if self.cur else -1,
                 label=LABEL.get(self.cur, ""), elapsed=0.0, est0=-1.0, remain=-1.0, basis=self.basis, hist_n=self.hist_n,
                 avg=-1.0 if self.avg is None else round(self.avg, 1), why=self.why, code=code_of(self.why), paused=self.paused,
                 interrupted=self.interrupted, stages=[])
        if self.t0 is not None:
            o["elapsed"] = round((self.t_end or now) - self.t0, 2)
        if self.est0 is None:
            return o
        o["est0"] = round(self.est0, 1)
        o["remain"] = round(self._remaining(now), 1) if self.state == "RUN" else 0.0
        for k in KEYS:
            act = self.actual.get(k)
            if k == self.cur and self.state == "RUN":
                act = now - self.t_stage
            o["stages"].append(dict(label=LABEL[k], est=round(self.base[k], 1), act=-1.0 if act is None else round(act, 1)))
        return o
