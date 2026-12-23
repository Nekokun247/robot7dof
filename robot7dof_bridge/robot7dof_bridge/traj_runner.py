#!/usr/bin/env python3
"""
traj_runner.py - gửi một quỹ đạo đã lập (trajectory.Trajectory) xuống STM32.

StreamRunner (mặc định, firmware >= v0.14): QUỸ ĐẠO CÓ BỘ ĐỆM TRÊN MCU
  1. TRAJ_BEGIN(dt): MCU chuẩn bị bộ đệm 64 điểm.
  2. Gửi trước các điểm đã lấy mẫu đều dt (3 điểm / khung, có số thứ tự), giữ bộ đệm MCU
     luôn có khoảng AHEAD_S giây điểm chờ. Lệnh gripper đi kèm đúng điểm của nó.
  3. MCU tự phát từng điểm đúng nhịp dt (vTaskDelayUntil) - không còn phụ thuộc giờ giấc của
     Windows / WSL / USB. v0.15 (chế độ 1): mỗi khớp bước nhận FB với đích ở trước ~100 ms trên
     quỹ đạo và tốc độ tích phân chính xác + bù theo vị trí đọc về, nên motor chạy liền mạch,
     không tới đích rồi phanh ở từng điểm như v0.14 (chế độ 0).
  4. Gửi hết -> TRAJ_END: MCU phát nốt bộ đệm rồi dừng, hiệu chỉnh J7 một lần ở đích.
  Mất kết nối giữa chừng: MCU hết điểm thì đứng yên tại điểm cuối (STARVED), không chạy lung tung.

LegacyStreamRunner (firmware cũ): PC canh giờ, gửi STREAM_POINT mỗi dt (F1 + FC).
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
GRIPPER_MOVE_MS = 400
# v0.31 (firmware >= v0.31, chế độ 3): MCU làm mượt điểm và gửi đích trước theo quãng hãm v²/2a. 0 / 0 = tắt, chạy y như v0.30.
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


def shape_args(mode) -> tuple:
    """Hai tham số thêm của TRAJ_BEGIN; rỗng khi tắt, để vẫn chạy với firmware cũ."""
    return (int(DRIVER_SMOOTH), int(DRIVER_LEAD_PCT)) if mode == 3 and (DRIVER_SMOOTH or DRIVER_LEAD_PCT) else ()


def sleep_until(t_target: float):
    """Ngủ tới thời điểm perf_counter() = t_target, sai số < 1 ms."""
    while True:
        r = t_target - time.perf_counter()
        if r <= 0:
            return
        if r > 0.003:
            time.sleep(r - 0.002)


class LegacyStreamRunner(threading.Thread):
    def __init__(self, link, traj: Trajectory, dt: float = 0.02,
                 on_progress: Optional[Callable[[float, float], None]] = None,
                 on_done: Optional[Callable[[bool, str], None]] = None):
        super().__init__(daemon=True)
        self.link, self.traj, self.dt = link, traj, dt
        self.on_progress, self.on_done = on_progress, on_done
        self._stop_evt = threading.Event()
        self.max_late_ms = 0.0
        self.late_ms = []

    def stop(self):
        self._stop_evt.set()

    def _finish(self, ok: bool, msg: str):
        if self.on_done:
            self.on_done(ok, msg)

    def run(self):
        tr, dt = self.traj, self.dt
        t, q, _, _ = tr.sample(dt)
        vpk, _, _, _ = tr.peaks()
        lim = tr.limits

        vel = np.clip(vpk[:6] * DRIVER_VEL_FACTOR, 1.0, lim.vmax[:6])
        acc = lim.amax[:6] * DRIVER_ACC_FACTOR
        try:
            st = self.link.stream_setup(list(vel), list(acc))[0]
        except Exception as e:                       # noqa: BLE001
            return self._finish(False, f"STREAM_SETUP lỗi: {e}")
        if st != "OK":
            return self._finish(False, f"STREAM_SETUP bị từ chối: {st}{why_rejected(self.link)}")

        self.link.post_errors.clear()
        events = sorted(tr.events)
        ev = 0
        j7_ms = int(round(dt * 1000))
        t0 = time.perf_counter() + 0.05
        n = len(t)

        for i in range(n):
            if self._stop_evt.is_set():
                self.link.stop()
                return self._finish(False, f"Đã dừng tại t = {t[i]:.2f} s")
            target = t0 + t[i]
            sleep_until(target)
            late = (time.perf_counter() - target) * 1000.0
            self.max_late_ms = max(self.max_late_ms, late)
            self.late_ms.append(late)

            self.link.post_stream_point(q[i], j7_ms)
            while ev < len(events) and events[ev][0] <= t[i] + 1e-9:
                _, kind, us = events[ev]
                if kind == "gripper":
                    self.link.post_servo_move(1, us, GRIPPER_MOVE_MS)
                ev += 1

            if self.link.post_errors:
                name, status = self.link.post_errors[0]
                if self._stop_evt.is_set():          # STOP từ người dùng huỷ stream -> lỗi là bình thường
                    return self._finish(False, f"Đã dừng tại t = {t[i]:.2f} s")
                self.link.stop()
                return self._finish(False, f"MCU từ chối {name}: {status} tại t = {t[i]:.2f} s")
            if self.on_progress and (i % 5 == 0 or i == n - 1):
                self.on_progress(t[i], tr.duration)

        p99 = float(np.percentile(self.late_ms, 99)) if self.late_ms else 0.0
        self._finish(True, f"Xong {tr.duration:.2f} s, {n} điểm, trễ nhịp: 99% < {p99:.1f} ms, "
                           f"lớn nhất {self.max_late_ms:.1f} ms")


# ===================================================================== quỹ đạo có bộ đệm (v0.14)
AHEAD_S = 1.10               # luôn giữ ~1.1 s điểm chờ trong bộ đệm MCU (64 điểm = 1.28 s ở 20 ms):
                             # máy tính / USB khựng tới ~1 s robot vẫn chạy bình thường
COMM_TIMEOUT_S = 0.15        # chờ mỗi câu trả lời (bình thường < 10 ms); quá thì gửi lại ngay
COMM_GIVEUP_S = 3.0          # mất liên lạc liên tục quá 3 s mới bỏ (MCU tự dừng ở điểm cuối đã nhận)
PAUSE_LOG_S = 0.35           # v0.32.1: vòng gửi điểm đứng lâu hơn mức này (> 2 x COMM_TIMEOUT_S) là máy tính khựng, ghi vào kết quả
PATIENCE_S = 1.5             # v0.32: bị từ chối vì lý do có thể tự hết thì thử lại chừng này rồi mới báo lỗi
TRANSIENT = ("ERR_OFFLINE", "ERR_BUSY", "TIMEOUT")   # driver / J7 vừa im lặng, hàng đợi đầy, mất trả lời. Chưa homing, đang homing,
#                              vượt giới hạn, sai tham số: báo ngay, chờ thêm không giúp gì
PREFILL = 8                  # MCU bắt đầu chạy khi có đủ 8 điểm (160 ms, > cửa sổ nhìn trước 100 ms)
VEL_GAIN_X100 = 0            # chỉ chế độ 0 (v0.14): 0 = mặc định firmware 110
MODE_DEFAULT = 3             # v0.16: 3 = F1/FC như v0.13, MCU canh nhịp (mặc định); 0/1/2 = các cách dùng FB/FD
FB_PCT_DEFAULT = 60          # bù vòng kín theo vị trí đọc về (%)
MODE_NAMES = {0: "FB v0.14", 1: "FB nhìn trước", 2: "FD nhìn trước", 3: "F1/FC như v0.13"}
TRAJ_STATE = ["IDLE", "FILL", "RUN", "STARVED", "DONE", "ABORTED"]


def safe_stop(link) -> bool:
    """Gửi STOP; False nếu MCU không xác nhận (không ném lỗi, để luồng gọi còn báo được kết quả)."""
    try:
        return link.stop()[0] == "OK"
    except Exception:                                # noqa: BLE001
        return False


def open_session(link, setup, begin, stopped=lambda: False, patience_s: Optional[float] = None):
    """v0.32: STREAM_SETUP (setup, có thể None) rồi TRAJ_BEGIN (begin), thử lại cả cặp khi lý do từ chối có thể tự hết.
    Chưa điểm nào được gửi nên làm lại từ đầu không ảnh hưởng gì. Trả về (trạng thái, tên lệnh, info của TRAJ_BEGIN, số lần thử lại)."""
    t_end = time.perf_counter() + (PATIENCE_S if patience_s is None else patience_s)
    n = 0
    while True:
        what, info = "STREAM_SETUP", None
        try:
            st = setup()[0] if setup is not None else "OK"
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
    """Gửi quỹ đạo vào bộ đệm của MCU; MCU tự phát đúng nhịp. Cùng giao diện với LegacyStreamRunner."""

    def __init__(self, link, traj: Trajectory, dt: float = 0.02,
                 on_progress: Optional[Callable[[float, float], None]] = None,
                 on_done: Optional[Callable[[bool, str], None]] = None,
                 ahead_s: float = AHEAD_S, prefill: int = PREFILL, gain_x100: int = VEL_GAIN_X100,
                 mode: Optional[int] = MODE_DEFAULT, look: int = 0, fb_pct: int = FB_PCT_DEFAULT):
        super().__init__(daemon=True)
        self.link, self.traj = link, traj
        self.dt_ms = max(10, min(100, int(round(dt * 1000))))
        self.dt = self.dt_ms / 1000.0
        self.on_progress, self.on_done = on_progress, on_done
        self.ahead_s, self.prefill, self.gain = ahead_s, prefill, gain_x100
        self.mode, self.look, self.fb_pct = mode, look, fb_pct
        self.final_status: Optional[dict] = None     # TRAJ_STATUS lúc xong (thống kê bám quỹ đạo của MCU)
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
                    info = dict(d, dt_ms=self.dt_ms, mode=self.mode, end=end)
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
            setup = None
            if self.mode == 3:                       # F1 cho từng driver, tính y như v0.13
                vpk, _, _, _ = self.traj.peaks()
                lim = self.traj.limits
                vel = np.clip(vpk[:6] * DRIVER_VEL_FACTOR, 1.0, lim.vmax[:6])
                acc = driver_acc(self.traj)
                setup = lambda: L.stream_setup(list(vel), list(acc))               # noqa: E731
            st, what, info, self.start_retries = open_session(
                L, setup, lambda: L.traj_begin(self.dt_ms, self.prefill, self.gain, self.mode, self.look, self.fb_pct,
                                               *shape_args(self.mode)), self._stop_evt.is_set)
        except Exception as e:                       # noqa: BLE001
            return self._finish(False, f"TRAJ_BEGIN lỗi: {e}")
        if self._stop_evt.is_set():                  # người dùng dừng trong lúc còn đang mở phiên
            safe_stop(L)
            return self._finish(False, "Đã dừng tại t = 0.00 s")
        if st == "TIMEOUT":
            return self._finish(False, f"{what} lỗi: không có phản hồi từ MCU trong {PATIENCE_S} s")
        if st != "OK" and what == "STREAM_SETUP":
            return self._finish(False, f"STREAM_SETUP bị từ chối: {st}{why_rejected(L)}")
        if st == "ERR_PARAM" and self.mode == 3:
            return self._finish(False, "TRAJ_BEGIN: firmware chưa có chế độ 3 (F1/FC do MCU canh nhịp). "
                                       "Hãy nạp firmware v0.16.")
        if st == "ERR_LEN" and shape_args(self.mode):
            return self._finish(False, f"TRAJ_BEGIN: {NEED_V031}")
        if st == "ERR_LEN" and self.mode is not None:
            return self._finish(False, "TRAJ_BEGIN: firmware trên STM32 cũ hơn v0.15, chưa có chọn chế độ phát. "
                                       "Hãy nạp firmware v0.15.")
        if st != "OK":
            return self._finish(False, f"TRAJ_BEGIN bị từ chối: {st}"
                                       f"{why_rejected(L) or ' (firmware < v0.14? robot chưa sẵn sàng?)'}")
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
        if fs.get("mode") == 3:
            extra += f"\n   [F1/FC như v0.13, MCU canh nhịp] nhịp trễ {fs['late_ticks']}, lỗi gửi CAN {fs['tx_fail']}"
        elif "mode" in fs:
            extra += (f"\n   [{MODE_NAMES.get(fs['mode'], fs['mode'])}, nhìn trước {fs['look']} điểm, bù {fs['fb_pct']}%] "
                      f"MCU đo sai lệch lớn nhất {fs['max_err_deg']:.2f}° (J{fs['max_err_joint']}), "
                      f"bù {fs['fb_count']} lần, chạm trần tốc độ {fs['vcap_count']} lần, nhịp trễ {fs['late_ticks']}, "
                      f"lỗi gửi CAN {fs['tx_fail']}")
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
                 idle_s: float = SERVO_IDLE_S, mode: Optional[int] = MODE_DEFAULT,
                 on_done: Optional[Callable[[bool, str], None]] = None, acc_factor: Optional[float] = None,
                 adopt: Optional[dict] = None, acc_dps2: float = 0.0):
        super().__init__(daemon=True)
        self.link = link
        self.adopt = adopt                   # v0.22: tiếp quản phiên TRAJ của quỹ đạo nạp trước (sau TRAJ_TRIM)
        if adopt is not None:
            dt_ms, mode = adopt["dt_ms"], adopt.get("mode", mode)
        self.dt_ms = max(10, min(100, int(dt_ms)))
        self.dt = self.dt_ms / 1000.0
        self.prefill, self.idle_s, self.mode = int(prefill), float(idle_s), mode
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
                setup = None
                if self.mode == 3:                              # F1: tốc độ / gia tốc tối đa của driver cho mọi điểm
                    acc = self.amax[:6] * (3.0 if self.acc_dps2 > 0 else self.acc_factor)
                    if self.acc_dps2 > 0:
                        acc = np.minimum(acc, self.acc_dps2)
                    setup = lambda: L.stream_setup(list(self.vmax[:6]), list(acc))   # noqa: E731
                st, what, info, _ = open_session(
                    L, setup, lambda: L.traj_begin(self.dt_ms, self.prefill, 0, self.mode, 0, FB_PCT_DEFAULT, *shape_args(self.mode)),
                    self._stop_evt.is_set)
                if self._stop_evt.is_set():
                    L.stop()
                    return self._finish(False, "đã dừng")
                if st == "TIMEOUT":
                    return self._finish(False, f"{what} lỗi: không có phản hồi từ MCU trong {PATIENCE_S} s")
                if st != "OK" and what == "STREAM_SETUP":
                    return self._finish(False, f"STREAM_SETUP bị từ chối: {st}{why_rejected(L)}")
                if st == "ERR_LEN" and shape_args(self.mode):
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
                        if L.safety_cfg(SERVO_WD_MS, self._vlim, 1, timeout=COMM_TIMEOUT_S)[0] == "OK":
                            self._vlim_sent = self._vlim
                    except TimeoutError:
                        pass
                if pts:
                    try:
                        st, sh = L.traj_points(idx, pts, timeout=COMM_TIMEOUT_S)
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
                if now - last_poll > 0.05:                      # vẫn cập nhật lead khi đang chờ điểm
                    last_poll = now
                    try:
                        st, ss = L.traj_status(timeout=COMM_TIMEOUT_S)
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
