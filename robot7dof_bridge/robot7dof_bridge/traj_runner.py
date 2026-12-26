#!/usr/bin/env python3
"""
traj_runner.py - gửi một quỹ đạo đã lập (trajectory.Trajectory) xuống STM32.

StreamRunner: QUỸ ĐẠO CÓ BỘ ĐỆM TRÊN MCU
  1. STREAM_SETUP: tốc độ / gia tốc của driver cho cả quỹ đạo (F1). TRAJ_BEGIN(dt): MCU chuẩn bị bộ đệm 64 điểm.
  2. Gửi trước các điểm đã lấy mẫu đều dt (3 điểm / khung, có số thứ tự), giữ bộ đệm MCU
     luôn có khoảng AHEAD_S giây điểm chờ. Lệnh gripper đi kèm đúng điểm của nó.
  3. MCU tự phát từng điểm đúng nhịp dt (vTaskDelayUntil): 6 lệnh FC + 1 lệnh FF, không phụ thuộc giờ giấc của
     Windows / WSL / USB.
  4. Gửi hết -> TRAJ_END: MCU phát nốt bộ đệm rồi dừng, hiệu chỉnh J7 một lần ở đích.
  Mất kết nối giữa chừng: MCU hết điểm thì đứng yên tại điểm cuối (STARVED), không chạy lung tung.

OnlineRunner: phiên mở liên tục cho bộ điều khiển trực tuyến, điểm đặt được đẩy ngay vào bộ đệm ngắn.
"""
from __future__ import annotations

import threading
import time
from typing import Callable, Optional

import numpy as np

from pc_tool import link_stats, link_stats_text, why_rejected, why_stopped
from trajectory import Trajectory

DRIVER_VEL_FACTOR = 1.3      # vmax driver = 1.3 x đỉnh vận tốc của quỹ đạo
DRIVER_ACC_FACTOR = 3.0      # gia tốc driver = 3 x gia tốc trong bảng khớp
# v0.31 (firmware >= v0.31): MCU làm mượt điểm và gửi đích trước theo quãng hãm v²/2a. 0 / 0 = tắt, chạy y như v0.30.
DRIVER_SMOOTH = 0            # nửa cửa sổ làm mượt, 0..4 điểm
DRIVER_LEAD_PCT = 0          # 0..120 %, 100 = đúng quãng hãm
DRIVER_ACC_MIN_FACTOR = 1.0  # khi gửi đích trước: gia tốc F1 mỗi khớp = ACC_MARGIN x đỉnh gia tốc quỹ đạo, không dưới mức này x bảng
ACC_MARGIN = 1.5
NEED_V031 = "bridge.yaml bật driver_smooth / driver_lead_pct nhưng firmware trên STM32 cũ hơn v0.31: hãy nạp firmware v0.31."


def driver_acc(traj) -> np.ndarray:
    """Gia tốc F1 (°/s² khớp) của J1..J6 cho một quỹ đạo nạp trước."""
    top = traj.limits.amax[:6] * DRIVER_ACC_FACTOR
    if DRIVER_LEAD_PCT <= 0:                     # không gửi trước: gia tốc thấp làm robot tụt lại nhiều hơn, giữ như cũ
        return top
    low = np.minimum(traj.limits.amax[:6] * DRIVER_ACC_MIN_FACTOR, top)
    return np.clip(traj.peaks()[1][:6] * ACC_MARGIN, low, top)


def shape_args() -> tuple:
    """Hai tham số thêm của TRAJ_BEGIN; rỗng khi tắt, để vẫn chạy với firmware cũ."""
    return (int(DRIVER_SMOOTH), int(DRIVER_LEAD_PCT)) if DRIVER_SMOOTH or DRIVER_LEAD_PCT else ()


# ===================================================================== quỹ đạo có bộ đệm (v0.14)
AHEAD_S = 1.10               # luôn giữ ~1.1 s điểm chờ trong bộ đệm MCU (64 điểm = 1.28 s ở 20 ms):
                             # máy tính / USB khựng tới ~1 s robot vẫn chạy bình thường
COMM_TIMEOUT_S = 0.15        # chờ mỗi câu trả lời (bình thường < 10 ms); quá thì gửi lại ngay
ONLINE_TIMEOUT_S = 0.05      # như trên, trong phiên trực tuyến. MCU tự dừng khi không nghe máy tính quá SERVO_WD_MS (300 ms): đứt 200 ms cộng khoảng nghỉ
#                              giữa hai lần hỏi (50 ms) cộng nhịp gửi lại thưa (60 ms) là sát 300, robot có lúc tự dừng dù đường truyền đã có lại
ONLINE_POLL_S = 0.03         # hết điểm để gửi thì hỏi trạng thái mỗi chừng này
COMM_GIVEUP_S = 3.0          # mất liên lạc liên tục quá 3 s mới bỏ (MCU tự dừng ở điểm cuối đã nhận)
PAUSE_LOG_S = 0.35           # v0.32.1: vòng gửi điểm đứng lâu hơn mức này (> 2 x COMM_TIMEOUT_S) là máy tính khựng, ghi vào kết quả
PATIENCE_S = 1.5             # v0.32: bị từ chối vì lý do có thể tự hết thì thử lại chừng này rồi mới báo lỗi
TRANSIENT = ("ERR_OFFLINE", "ERR_BUSY", "TIMEOUT")   # driver / J7 vừa im lặng, hàng đợi đầy, mất trả lời. Chưa homing, đang homing,
#                              vượt giới hạn, sai tham số: báo ngay, chờ thêm không giúp gì
PREFILL = 8                  # MCU bắt đầu chạy khi có đủ 8 điểm (160 ms)
TRAJ_STATE = ["IDLE", "FILL", "RUN", "STARVED", "DONE", "ABORTED"]


def safe_stop(link) -> bool:
    """Gửi STOP; False nếu MCU không xác nhận (không ném lỗi, để luồng gọi còn báo được kết quả)."""
    try:
        return link.stop()[0] == "OK"
    except Exception:                                # noqa: BLE001
        return False


def open_session(link, setup, begin, stopped=lambda: False, patience_s: Optional[float] = None):
    """v0.32: STREAM_SETUP (setup) rồi TRAJ_BEGIN (begin), thử lại cả cặp khi lý do từ chối có thể tự hết.
    Chưa điểm nào được gửi nên làm lại từ đầu không ảnh hưởng gì. Trả về (trạng thái, tên lệnh, info của TRAJ_BEGIN, số lần thử lại)."""
    t_end = time.perf_counter() + (PATIENCE_S if patience_s is None else patience_s)
    n = 0
    while True:
        what, info = "STREAM_SETUP", None
        try:
            st = setup()[0]
            if st == "OK":
                what = "TRAJ_BEGIN"
                st, info = begin()
        except TimeoutError:
            st = "TIMEOUT"
        if st not in TRANSIENT or stopped() or time.perf_counter() >= t_end:
            return st, what, info, n
        n += 1
        time.sleep(0.05)


class StreamRunner(threading.Thread):
    """Gửi quỹ đạo vào bộ đệm của MCU; MCU tự phát đúng nhịp."""

    def __init__(self, link, traj: Trajectory, dt: float = 0.02,
                 on_progress: Optional[Callable[[float, float], None]] = None,
                 on_done: Optional[Callable[[bool, str], None]] = None,
                 ahead_s: float = AHEAD_S, prefill: int = PREFILL):
        super().__init__(daemon=True)
        self.link, self.traj = link, traj
        self.dt_ms = max(10, min(100, int(round(dt * 1000))))
        self.dt = self.dt_ms / 1000.0
        self.on_progress, self.on_done = on_progress, on_done
        self.ahead_s, self.prefill = ahead_s, prefill
        self.final_status: Optional[dict] = None     # TRAJ_STATUS lúc xong
        self._stop_evt = threading.Event()
        self.max_late_ms = 0.0                 # giữ cho tương thích (giờ giấc do MCU lo)
        self.underruns = 0
        self.resends = 0
        self.pauses, self.pause_max_s = 0, 0.0   # v0.32.1: máy tính khựng (vòng gửi điểm đứng > PAUSE_LOG_S)
        self.pause_fill = None                # số điểm MCU còn trong bộ đệm ngay sau lần khựng, ít nhất
        self.start_retries = 0                # v0.32: số lần phải mở phiên lại vì bị từ chối tạm thời
        self._ho_req = None                   # v0.22: yêu cầu chuyển giao (keep, end) từ luồng khác
        self._ho_evt = threading.Event()
        self.handoff_info = None

    def stop(self):
        self._stop_evt.set()

    def handoff(self, keep: int, end: bool, timeout: float = 1.0):
        """v0.22 TRAJ_TRIM: cắt bộ đệm MCU còn keep điểm. end=False: phiên vẫn mở để điều khiển trực tuyến gửi tiếp
        (robot KHÔNG dừng); end=True: robot dừng êm dọc đường sau keep điểm. Runner kết thúc với ok=False
        ("chuyển giao"), KHÔNG gửi lệnh dừng. Trả về dict của TRAJ_TRIM hoặc None (firmware cũ / không trả lời)."""
        self._ho_evt.clear()
        self._ho_req = (int(max(0, keep)), bool(end))
        if not self._ho_evt.wait(timeout):
            return None
        return self.handoff_info

    def _do_handoff(self):
        keep, end = self._ho_req
        self._ho_req = None
        info = None
        L = self.link
        if hasattr(L, "traj_trim"):
            for _ in range(3):
                try:
                    st, d = L.traj_trim(keep, end, timeout=COMM_TIMEOUT_S)
                except TimeoutError:
                    continue
                if st == "OK" and d is not None:
                    info = dict(d, dt_ms=self.dt_ms, end=end)
                break
        self.handoff_info = info
        self._ho_evt.set()
        return info

    def _finish(self, ok: bool, msg: str):
        if self.on_done:
            self.on_done(ok, msg)

    def _points(self):
        """Lấy mẫu quỹ đạo + gắn lệnh gripper vào điểm đầu tiên có t >= thời điểm sự kiện."""
        t, q, _, _ = self.traj.sample(self.dt)
        grip = np.zeros(len(t), dtype=int)
        for te, kind, us in sorted(self.traj.events):
            if kind == "gripper":
                k = int(np.searchsorted(t, te - 1e-9))
                grip[min(k, len(t) - 1)] = int(us)
        return t, q, grip

    def run(self):
        L = self.link
        t, q, grip = self._points()
        n = len(t)
        stats0 = link_stats(L)
        try:
            vpk, _, _, _ = self.traj.peaks()             # F1 cho từng driver
            vel = np.clip(vpk[:6] * DRIVER_VEL_FACTOR, 1.0, self.traj.limits.vmax[:6])
            acc = driver_acc(self.traj)
            st, what, info, self.start_retries = open_session(
                L, lambda: L.stream_setup(list(vel), list(acc)), lambda: L.traj_begin(self.dt_ms, self.prefill, *shape_args()),
                self._stop_evt.is_set)
        except Exception as e:                       # noqa: BLE001
            return self._finish(False, f"TRAJ_BEGIN lỗi: {e}")
        if self._stop_evt.is_set():                  # người dùng dừng trong lúc còn đang mở phiên
            safe_stop(L)
            return self._finish(False, "Đã dừng tại t = 0.00 s")
        if st == "TIMEOUT":
            return self._finish(False, f"{what} lỗi: không có phản hồi từ MCU trong {PATIENCE_S} s")
        if st != "OK" and what == "STREAM_SETUP":
            return self._finish(False, f"STREAM_SETUP bị từ chối: {st}{why_rejected(L)}")
        if st == "ERR_LEN" and shape_args():
            return self._finish(False, f"TRAJ_BEGIN: {NEED_V031}")
        if st != "OK":
            return self._finish(False, f"TRAJ_BEGIN bị từ chối: {st}{why_rejected(L)}")
        per = (info or {}).get("per_frame", 3) or 3
        ahead = max(self.prefill + 2, int(round(self.ahead_s / self.dt)))

        idx, played, ended, state = 0, 0, False, 1
        last_prog = -1
        self.comm_retries = 0
        fail_since = [None]
        t_loop, after_pause = time.perf_counter(), False

        def seen(sh):
            """Sau một lần khựng: bộ đệm MCU còn bao nhiêu (câu trả lời đầu tiên có số liệu)."""
            nonlocal after_pause
            if after_pause and sh and "fill" in sh:
                after_pause = False
                self.pause_fill = sh["fill"] if self.pause_fill is None else min(self.pause_fill, sh["fill"])

        def call(fn, *a):
            """Gọi lệnh có trả lời; mất trả lời thì báo None để vòng lặp gửi lại (các lệnh TRAJ_* gửi lại
            không sao: điểm có số thứ tự, MCU bỏ điểm trùng). Chỉ bỏ cuộc khi mất liên lạc > COMM_GIVEUP_S."""
            try:
                r = fn(*a, timeout=COMM_TIMEOUT_S)
                fail_since[0] = None
                return r
            except TimeoutError:
                self.comm_retries += 1
                now = time.perf_counter()
                if fail_since[0] is None:
                    fail_since[0] = now
                elif now - fail_since[0] > COMM_GIVEUP_S:
                    raise TimeoutError(f"mất liên lạc với MCU quá {COMM_GIVEUP_S:.0f} s") from None
                return None
        try:
            r = call(L.traj_status)                  # v0.32.2: MCU đếm hụt điểm từ lúc khởi động, chỉ báo phần của quỹ đạo này
            under0 = (r[1] or {}).get("underruns", 0) if r else None
            t_loop = time.perf_counter()
            while True:
                now = time.perf_counter()
                if now - t_loop > PAUSE_LOG_S:
                    self.pauses, self.pause_max_s, after_pause = self.pauses + 1, max(self.pause_max_s, now - t_loop), True
                t_loop = now
                if self._stop_evt.is_set():
                    L.stop()
                    return self._finish(False, f"Đã dừng tại t = {played * self.dt:.2f} s")
                if self._ho_req is not None:
                    info = self._do_handoff()
                    if info is not None:
                        if info["end"]:                            # dừng êm: chờ MCU phát nốt điểm giữ lại
                            t_end = time.perf_counter() + 3.0
                            while time.perf_counter() < t_end:
                                r = call(L.traj_status)
                                if r and r[1] and r[1]["state"] in (0, 4, 5):
                                    break
                                time.sleep(self.dt)
                        return self._finish(False, f"chuyển giao cho điều khiển trực tuyến tại t = "
                                                   f"{info['played'] * self.dt:.2f} s (giữ {info['kept']} điểm)")

                if idx < n and idx - played < ahead:
                    k = min(per, n - idx)
                    pts = [(q[i], grip[i]) for i in range(idx, idx + k)]
                    r = call(L.traj_points, idx, pts)
                    if r is None:
                        continue                               # mất trả lời: gửi lại đúng các điểm này
                    st, sh = r
                    if sh is None:
                        L.stop()
                        return self._finish(False, f"TRAJ_POINTS: không có trả lời ({st})")
                    played, state = sh["played"], sh["state"]
                    seen(dict(sh, fill=sh["fill"] - max(0, sh["next_index"] - idx)) if "fill" in sh else None)   # chưa kể điểm vừa gửi
                    if st == "OK" or st == "ERR_BUSY":
                        idx = sh["next_index"]
                        if st == "ERR_BUSY":
                            time.sleep(self.dt)
                    elif st == "ERR_PARAM" and state in (1, 2, 3):
                        idx = sh["next_index"]                 # MCU thiếu điểm: gửi lại từ chỗ nó chờ
                        self.resends += 1
                    else:
                        L.stop()
                        why = "điểm vượt giới hạn / nhảy quá xa" if st == "ERR_LIMIT" else st
                        return self._finish(False, f"MCU từ chối điểm {idx} (t = {t[idx]:.2f} s): {why}")
                else:
                    if idx >= n and not ended:
                        r = call(L.traj_end)
                        if r is None:
                            continue
                        st, sh = r
                        if st != "OK" and not (sh and sh.get("state") == 4):   # đã DONE: END trước đó đã tới
                            L.stop()
                            return self._finish(False, f"TRAJ_END bị từ chối: {st}")
                        ended = True
                    time.sleep(self.dt)
                    r = call(L.traj_status)
                    if r is None:
                        continue
                    st, ss = r
                    if ss is None:
                        continue
                    played, state = ss["played"], ss["state"]
                    seen(ss)
                    under0 = ss["underruns"] if under0 is None else under0
                    self.underruns = ss["underruns"] - under0
                    if state == 4:                                  # DONE
                        self.final_status = ss
                        break
                    if state in (0, 5):                             # IDLE / ABORTED: bị huỷ bên MCU
                        return self._finish(False, f"Quỹ đạo bị huỷ trên MCU tại t = {played * self.dt:.2f} s"
                                                   f"{why_stopped(L)}")

                if self.on_progress and played != last_prog:
                    last_prog = played
                    self.on_progress(min(played * self.dt, self.traj.duration), self.traj.duration)
        except Exception as e:                                       # noqa: BLE001
            try:
                L.stop()
            except Exception:                                        # noqa: BLE001
                pass
            return self._finish(False, f"Lỗi liên lạc: {e}")

        if self.on_progress:
            self.on_progress(self.traj.duration, self.traj.duration)
        extra = f", hụt điểm {self.underruns} lần" if self.underruns else ""
        extra += f", gửi lại {self.resends} lần" if self.resends else ""
        extra += f", mất trả lời {self.comm_retries} lần (đã gửi lại)" if self.comm_retries else ""
        if self.pauses:
            left = "" if self.pause_fill is None else f", bộ đệm MCU lúc đó còn {max(0, self.pause_fill) * self.dt_ms} ms"
            extra += f", MÁY TÍNH KHỰNG {self.pauses} lần (lâu nhất {self.pause_max_s * 1000:.0f} ms{left})"
        extra += f", mở phiên lại {self.start_retries} lần" if self.start_retries else ""
        extra += link_stats_text(L, stats0)
        fs = self.final_status or {}
        if "tx_fail" in fs:
            extra += f"\n   MCU: nhịp trễ {fs['late_ticks']}, lỗi gửi CAN {fs['tx_fail']}"
        self._finish(True, f"Xong {self.traj.duration:.2f} s, {n} điểm, MCU phát đúng nhịp {self.dt_ms} ms{extra}")


# ============================================================================ giai đoạn 3: điểm đặt trực tuyến
SERVO_DT_MS = 10             # chu kỳ phát điểm của MCU khi điều khiển trực tuyến (100 Hz)
SERVO_PREFILL = 2            # MCU bắt đầu phát khi có 2 điểm (20 ms)
SERVO_IDLE_S = 0.25          # không có điểm mới quá lâu: TRAJ_END (MCU phát nốt bộ đệm rồi đứng yên)
SERVO_WD_MS = 300            # firmware ≥ v0.21: mất liên lạc PC quá 300 ms giữa phiên -> MCU tự dừng có điều khiển. v0.32: 150 -> 300:
#                              150 đúng bằng COMM_TIMEOUT_S nên MẤT MỘT GÓI là hết hạn, phiên bị huỷ. Hết điểm (~80 ms) thì
#                              robot đã đứng yên tại điểm cuối rồi, watchdog chỉ quyết định khi nào bỏ hẳn phiên


class OnlineRunner(threading.Thread):
    """Phiên TRAJ_* mở liên tục cho bộ điều khiển trực tuyến (CBF-QP 100 Hz): mỗi điểm đặt từ máy tính được đẩy ngay
    vào bộ đệm MCU, bộ đệm chỉ giữ vài điểm (độ trễ = số điểm chờ × dt ≈ 30–50 ms thay cho ~1.1 s của StreamRunner).

    Không còn điểm mới (máy tính treo, node chết): MCU hết điểm thì đứng yên tại điểm cuối (STARVED) — tương đương dừng
    loại 2; quá SERVO_IDLE_S thì gửi TRAJ_END. Firmware ≥ v0.21 còn tự dừng có điều khiển khi mất liên lạc
    (PC_TRAJ_WATCHDOG_MS) kể cả khi bộ đệm còn điểm.
    status(): lead = số điểm đang chờ trong MCU (next_index − played), dùng để bộ điều khiển canh nhịp."""

    def __init__(self, link, vmax_dps, amax_dps2, dt_ms: int = SERVO_DT_MS, prefill: int = SERVO_PREFILL,
                 idle_s: float = SERVO_IDLE_S, on_done: Optional[Callable[[bool, str], None]] = None, acc_factor: Optional[float] = None,
                 adopt: Optional[dict] = None, acc_dps2: float = 0.0):
        super().__init__(daemon=True)
        self.link = link
        self.adopt = adopt                   # v0.22: tiếp quản phiên TRAJ của quỹ đạo nạp trước (sau TRAJ_TRIM)
        if adopt is not None:
            dt_ms = adopt["dt_ms"]
        self.dt_ms = max(10, min(100, int(dt_ms)))
        self.dt = self.dt_ms / 1000.0
        self.prefill, self.idle_s = int(prefill), float(idle_s)
        self.vmax, self.amax = np.asarray(vmax_dps, float), np.asarray(amax_dps2, float)
        self.on_done = on_done
        self.acc_factor = DRIVER_ACC_FACTOR if acc_factor is None else float(acc_factor)
        self.acc_dps2 = float(acc_dps2 or 0.0)   # > 0: gia tốc F1 chung (°/s²) thay cho hệ số x bảng khớp
        self._q = []                         # điểm chờ gửi: (q°, gripper_us)
        self._cv = threading.Condition()
        self._stop_evt = threading.Event()
        self._t_last_push = time.perf_counter()
        self._st = {"state": 0, "next_index": 0, "played": 0, "lead": 0, "underruns": 0, "sent": 0, "alive": True,
                    "begun": False, "err": ""}
        self.ending = False
        self._vlim = 100                     # % giới hạn tốc độ an toàn (SLS) muốn đặt trên MCU
        self._vlim_sent = 100
        self._under0 = 0
        self._halts0 = 0
        self._t_ok = 0.0
        self.safety_fw = False               # firmware có SAFETY_CFG (v0.21)

    # ---------------- giao diện cho bridge
    def set_vlim(self, pct: int):
        """Tầng SSM yêu cầu giới hạn tốc độ trên MCU (SLS, firmware ≥ v0.21): 5..100 %."""
        self._vlim = int(min(100, max(5, pct)))
    def push(self, q_deg, grip_us: int = 0):
        with self._cv:
            if self.ending:
                return False
            self._q.append((np.asarray(q_deg, float).copy(), int(grip_us or 0)))
            self._t_last_push = time.perf_counter()
            self._cv.notify()
        return True

    def status(self):
        with self._cv:
            return dict(self._st, queued=len(self._q))

    def stop(self):
        self._stop_evt.set()
        with self._cv:
            self._cv.notify()

    @staticmethod
    def _ask(fn, *a):
        """Lệnh gửi lại được (đọc, TRAJ_END, SAFETY_CFG): một lần mất trả lời không làm hỏng phiên."""
        t_end = time.perf_counter() + COMM_GIVEUP_S
        while True:
            try:
                return fn(*a, timeout=COMM_TIMEOUT_S)
            except TimeoutError:
                if time.perf_counter() >= t_end:
                    raise

    def _why_closed(self) -> str:
        """Phiên bị MCU tự đóng: watchdog liên lạc, hoặc firmware tự dừng (driver mất nguồn...)."""
        try:
            _, sf = self.link.safety_cfg(timeout=COMM_TIMEOUT_S)
            if sf and sf["halts"] != self._halts0:
                return f"MCU đã tự dừng robot vì không nhận được gì từ máy tính quá {SERVO_WD_MS} ms"
        except Exception:                                       # noqa: BLE001 - chỉ để giải thích
            pass
        return why_stopped(self.link).strip(" ()")

    def _upd(self, sh):
        if sh:
            with self._cv:
                self._st.update(state=sh.get("state", 0), next_index=sh.get("next_index", 0),
                                played=sh.get("played", 0))
                # lead = số điểm còn chờ trong MCU. Dùng "fill" của MCU khi có: sau khi MCU tự dừng (watchdog) hay cắt bộ
                # đệm, next_index − played không còn đúng (điểm bị bỏ không tính là đã phát) -> bộ điều khiển tưởng bộ
                # đệm đầy mãi và ngừng gửi điểm. Phiên đã kết thúc (DONE/ABORTED): 0.
                if self._st["state"] not in (1, 2, 3):
                    self._st["lead"] = 0
                elif "fill" in sh:
                    self._st["lead"] = int(sh["fill"])
                else:
                    self._st["lead"] = max(0, self._st["next_index"] - self._st["played"])
                if "underruns" in sh:                       # MCU đếm từ lúc khởi động: chỉ báo phần của phiên này
                    self._st["underruns"] = sh["underruns"] - self._under0

    def _finish(self, ok, msg):
        with self._cv:
            self._st["alive"] = False
            self._st["err"] = "" if ok else msg
            self.ending = True
            left = len(self._q)
        print(f"[online] phiên đóng ({'ok' if ok else 'LỖI'}): {msg}; đã gửi {self._st.get('sent')} điểm, "
              f"còn {left} điểm chưa gửi, MCU {self._st.get('state')}", flush=True)
        if self.on_done:
            self.on_done(ok, msg)

    def run(self):
        L = self.link
        idx = 0
        info = None
        if self.adopt is not None:                              # phiên đang chạy: không STREAM_SETUP / TRAJ_BEGIN
            idx = int(self.adopt["next_index"])
            self._upd(self.adopt)
        else:
            try:
                acc = self.amax[:6] * (3.0 if self.acc_dps2 > 0 else self.acc_factor)      # F1: trần của driver cho mọi điểm
                if self.acc_dps2 > 0:
                    acc = np.minimum(acc, self.acc_dps2)
                st, what, info, _ = open_session(
                    L, lambda: L.stream_setup(list(self.vmax[:6]), list(acc)),
                    lambda: L.traj_begin(self.dt_ms, self.prefill, *shape_args()), self._stop_evt.is_set)
                if self._stop_evt.is_set():
                    L.stop()
                    return self._finish(False, "đã dừng")
                if st == "TIMEOUT":
                    return self._finish(False, f"{what} lỗi: không có phản hồi từ MCU trong {PATIENCE_S} s")
                if st != "OK" and what == "STREAM_SETUP":
                    return self._finish(False, f"STREAM_SETUP bị từ chối: {st}{why_rejected(L)}")
                if st == "ERR_LEN" and shape_args():
                    return self._finish(False, f"TRAJ_BEGIN: {NEED_V031}")
                if st != "OK":
                    return self._finish(False, f"TRAJ_BEGIN bị từ chối: {st}{why_rejected(L)}")
                self._under0 = (self._ask(L.traj_status)[1] or {}).get("underruns", 0)
            except Exception as e:                              # noqa: BLE001
                return self._finish(False, f"TRAJ_BEGIN lỗi: {e}")
        with self._cv:
            self._st["begun"] = True
        if hasattr(L, "safety_cfg"):                            # v0.21: watchdog liên lạc + cờ trực tuyến
            try:
                st, sf = self._ask(L.safety_cfg, SERVO_WD_MS, 100, 1)
                self.safety_fw = st == "OK"
                self._halts0 = (sf or {}).get("halts", 0)
            except Exception:                                   # noqa: BLE001 - firmware cũ: bỏ qua
                self.safety_fw = False
        per = (info or {}).get("per_frame", 3) or 3
        last_poll = 0.0
        self._t_ok = time.perf_counter()
        try:
            while not self._stop_evt.is_set():
                if time.perf_counter() - self._t_ok > COMM_GIVEUP_S:
                    raise TimeoutError(f"mất liên lạc với MCU quá {COMM_GIVEUP_S:.0f} s")
                with self._cv:
                    if not self._q:
                        self._cv.wait(timeout=self.dt / 2)
                    pts = self._q[:per]
                    idle = time.perf_counter() - self._t_last_push
                if self.safety_fw and self._vlim != self._vlim_sent:
                    try:
                        if L.safety_cfg(SERVO_WD_MS, self._vlim, 1, timeout=ONLINE_TIMEOUT_S)[0] == "OK":
                            self._vlim_sent = self._vlim
                    except TimeoutError:
                        pass
                if pts:
                    try:
                        st, sh = L.traj_points(idx, pts, timeout=ONLINE_TIMEOUT_S)
                    except TimeoutError:                        # mất trả lời: gửi lại (MCU bỏ điểm trùng)
                        continue
                    self._t_ok = time.perf_counter()
                    if st in ("OK", "ERR_BUSY"):
                        n_ok = (sh or {}).get("next_index", idx + len(pts)) - idx
                        with self._cv:
                            del self._q[:max(0, min(n_ok, len(pts)))]
                            self._st["sent"] += max(0, n_ok)
                        idx += max(0, n_ok)
                        self._upd(sh)
                        if st == "ERR_BUSY":
                            time.sleep(self.dt)
                    elif st == "ERR_PARAM" and sh and sh.get("state") in (1, 2, 3):
                        idx = sh["next_index"]                   # MCU thiếu điểm: gửi lại từ chỗ nó chờ
                        self._upd(sh)
                    else:
                        why = "điểm vượt giới hạn / nhảy quá xa" if st == "ERR_LIMIT" else st
                        if st == "ERR_PARAM":                    # MCU đã tự kết thúc phiên: nói rõ vì sao thay cho mã lỗi
                            why = self._why_closed() or why
                        L.stop()
                        return self._finish(False, f"MCU từ chối điểm trực tuyến {idx}: {why}")
                    continue
                now = time.perf_counter()
                if idle > self.idle_s:                          # hết điểm: kết thúc phiên
                    with self._cv:
                        # kiểm lại TRONG khoá rồi mới đặt cờ: điểm của đoạn kế tiếp có thể vừa tới sau lần đọc ở đầu
                        # vòng (khe nghỉ giữa hai đoạn ~ idle_s). Trước đây điểm đó lọt vào phiên đang đóng và bị mất
                        # (robot dừng thiếu đích / MCU từ chối ERR_PARAM) — gặp khi bỏ chờ đứng yên giữa các đoạn, 17/12
                        if self._q or time.perf_counter() - self._t_last_push <= self.idle_s:
                            continue
                        self.ending = True
                    self._ask(L.traj_end)
                    t_end = time.perf_counter() + 2.0
                    while time.perf_counter() < t_end:
                        st, ss = self._ask(L.traj_status)
                        self._upd(ss)
                        if ss and ss["state"] in (0, 4, 5):
                            break
                        time.sleep(self.dt)
                    return self._finish(True, f"phiên trực tuyến xong: {self._st['sent']} điểm, "
                                              f"hụt điểm {self._st['underruns']} lần")
                if now - last_poll > ONLINE_POLL_S:                      # vẫn cập nhật lead khi đang chờ điểm
                    last_poll = now
                    try:
                        st, ss = L.traj_status(timeout=ONLINE_TIMEOUT_S)
                    except TimeoutError:
                        continue
                    self._t_ok = time.perf_counter()
                    self._upd(ss)
                    if ss and ss["state"] in (0, 5):
                        return self._finish(False, f"phiên trực tuyến bị huỷ trên MCU{why_stopped(L)}")
            L.stop()
            return self._finish(False, "đã dừng")
        except Exception as e:                                  # noqa: BLE001
            try:
                L.stop()
            except Exception:                                   # noqa: BLE001
                pass
            return self._finish(False, f"lỗi liên lạc (trực tuyến): {e}")
