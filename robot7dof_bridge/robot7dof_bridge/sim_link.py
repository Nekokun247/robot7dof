#!/usr/bin/env python3
"""
sim_link.py - robot ẢO có cùng giao diện với pc_tool.RobotLink.

Dùng để thử giao diện và quỹ đạo khi chưa cắm robot. Mô phỏng ở 100 Hz:
  - mỗi khớp chạy về đích với vận tốc/gia tốc giới hạn (giống driver bám vị trí),
  - homing (thứ tự J4, J6, J2, J1, J3, J5), về 0, stream, movesync, gripper,
  - gửi telemetry 50 ms với ĐÚNG định dạng 64 byte của firmware.
"""
from __future__ import annotations

import struct
import threading
import time

import numpy as np

from trajectory import JointLimits, NUM_JOINTS

EVT_TELEMETRY, EVT_ZDT_RESP, EVT_SERVO_RESP, EVT_ZDT_STATUS, EVT_HOME_SEQ = 0xC0, 0xC1, 0xC2, 0xC3, 0xC4
J7_MECH_ZERO_US = 1470       # robot ảo: vị trí 0 thật của J7 ứng với xung 1470 (chưa hiệu chỉnh PSCK)
HOME_ORDER = [3, 5, 1, 0, 2, 4]
GEAR = [50, 50, 50, 30, 15, 15]


class SimLink:
    def __init__(self):
        lim = JointLimits.default()
        self.vmax = lim.vmax.copy()
        self.amax = lim.amax.copy() * 3.0
        self.qmin, self.qmax = lim.qmin, lim.qmax
        self.rng = rng = np.random.default_rng(1)
        self.q = np.round(rng.uniform(-5, 5, NUM_JOINTS), 2)     # lệch nhẹ như lúc vừa cấp nguồn
        self.q[6] = 0.0
        self.v = np.zeros(NUM_JOINTS)
        self.target = self.q.copy()
        self.vcap = self.vmax.copy()
        self.grip = 1800.0                                   # firmware v0.18: khởi động ở "bình thường" (1800 µs)
        self.grip_target = 1800.0
        self.grip_cmd = 1800
        self.grip_obj = None                                 # robot ảo: vật đang kẹp chặn gripper ở xung này
        self.homed = False
        self.require_homed = False                           # True: từ chối quỹ đạo khi chưa homing như firmware >= v0.29
        self._rej = [0, 0, 0, 0, 0.0]                        # MOTION_STATUS: n, act, reason, joints, lúc
        self._t0 = time.time()
        self.seq_busy = False
        self.parking = False
        self.stream_ready = False
        # quỹ đạo có bộ đệm (TRAJ_*): giả lập bộ đệm 64 điểm + phát lại đúng nhịp như firmware v0.14
        self.tj_state, self.tj_buf, self.tj_next, self.tj_played = 0, [], 0, 0
        self.tj_end, self.tj_gen, self.tj_dt, self.tj_under, self.tj_prefill = False, 0, 0.02, 0, 5
        self.tj_last = None
        self.tj_cmd_t = 0.0                                  # v0.30: lúc phát điểm gần nhất
        self.tj_lock = threading.Lock()
        self.reached = 0
        self.post_errors = []
        self.on_event = None
        self._abort = threading.Event()
        self._lock = threading.Lock()
        self._run = True
        self._tlm_ms = 50
        # --- mô hình driver từng motor (cho homing_tool) ---
        self.fwd = 0
        self.mot_ccw = [0, 0, 0, 1, 0, 1]                    # driver J4, J6 đặt Dir = CCW (chỉ ảnh hưởng 1A)
        # servo J7: q[6] = góc THẬT của khớp; servo đọc về raw = MECH_ZERO + q/0.135 - cal, nhiễu ±5 us
        self.j7_cal = 0                                      # bù trong servo (PSCK đặt lại)
        self.grip_cal = 0.0                                  # gripper: vị trí cơ khí = xung lệnh + grip_cal
        self.j7_torque = True
        self._last_srv = 0.0
        self.hp = [dict(mode=3, dir=0, speed=30, timeout=10000, sl_rpm=300, sl_ma=800, sl_ms=60, pot=0)
                   for _ in range(6)]
        self.oflags = [0x03] * 6
        self.last = [(0, 0)] * 6
        self.homed_mask = 0
        self.fd_pending = set()
        self.sw = np.round(rng.uniform(-8, 8, 6), 2)         # vị trí công tắc home (góc khớp)
        self._home_abort = [threading.Event() for _ in range(6)]
        threading.Thread(target=self._sim, daemon=True).start()

    # ------------------------------------------------------------ mô phỏng
    def _sim(self):
        dt, last_tlm = 0.01, 0.0
        while self._run:
            with self._lock:
                err = self.target - self.q
                # bám vị trí: vận tốc mong muốn giới hạn bởi vcap và quãng hãm a
                v_des = np.sign(err) * np.minimum(self.vcap, np.sqrt(2 * self.amax * np.abs(err)))
                dv = np.clip(v_des - self.v, -self.amax * dt, self.amax * dt)
                self.v += dv
                step = self.v * dt
                over = np.abs(step) >= np.abs(err)
                self.q = np.where(over, self.target, self.q + step)
                self.v = np.where(over, 0.0, self.v)
                gt = self.grip_target
                if self.grip_obj is not None and gt > self.grip_obj:
                    gt = self.grip_obj                       # có vật: đóng tới đó thì dừng
                self.grip += np.clip(gt - self.grip, -40, 40)
                done_fd = []
                for j in range(6):
                    if over[j] and abs(err[j]) > 0:
                        self.reached |= 1 << j
                    if j in self.fd_pending and abs(self.q[j] - self.target[j]) < 1e-9:
                        self.fd_pending.discard(j)
                        self.last[j] = (0xFD, 0x9F)
                        done_fd.append(j)
            for j in done_fd:
                self._emit(EVT_ZDT_STATUS, bytes([j + 1, 0xFD, 0x9F]))
            now = time.time()
            if self.fwd & 2 and now - self._last_srv >= 0.05:     # firmware đọc PRAD J7 mỗi 50 ms
                self._last_srv = now
                self._emit(EVT_SERVO_RESP, f"#000P{self._j7_prad():04d}!".encode())
                self._emit(EVT_SERVO_RESP, f"#001P{self._grip_prad():04d}!".encode())
            if self._tlm_ms and now - last_tlm >= self._tlm_ms / 1000.0:
                last_tlm = now
                self._emit(EVT_TELEMETRY, self._telemetry())
            time.sleep(dt)

    def _telemetry(self) -> bytes:
        sys_flags = (0x01 if self.stream_ready else 0) | (0x20 if self.seq_busy else 0) | \
                    (0x40 if self.homed else 0) | (0x80 if self.parking else 0)
        p = struct.pack("<IBBBB", int(time.time() * 1000) & 0xFFFFFFFF, 0xFF, sys_flags,
                        self.reached, (0x3F if self.homed else 0) | self.homed_mask)
        for j in range(6):
            p += struct.pack("<iBBBB", int(round(self.q[j] * 100)), 0x01, self.oflags[j], *self.last[j])
        pwm0 = int(np.median([self._j7_prad() for _ in range(5)]))      # firmware: trung vị
        p += struct.pack("<iHH", int(round((pwm0 - 1500) * 13.5)), pwm0, self._grip_prad())
        p += struct.pack("<BBHIIHBB", self.tj_state, len(self.tj_buf), min(self.tj_under, 0xFFFF),
                         self.tj_played, self.tj_next, pwm0, 2, 0x03)          # phần mở rộng v0.14
        p += struct.pack("<BHB", self._grip_state(), self.grip_cmd, self._motion()[0] | self._motion()[1] << 4)   # v0.18 / v0.29
        ca = int((time.time() - self.tj_cmd_t) * 1000) if self.tj_state in (2, 3, 4) else 255
        p += bytes([0] * 7 + [min(max(ca, 0), 255)])         # v0.30: vị trí của robot ảo luôn mới; ms từ điểm quỹ đạo gần nhất
        return p

    # ---- v0.29: trạng thái chuyển động (motion_gate.h)
    def _motion(self):
        """(trạng thái, vì sao quỹ đạo chưa chạy được)"""
        if self.seq_busy:
            return (4 if self.parking else 3), 1
        need = self.require_homed and not self.homed
        return (6 if self.tj_state in (1, 2, 3) else 2 if need else 5), (5 if need else 0)

    def _reject(self, act):
        """None nếu được phép, ngược lại mã trả lời như firmware (và ghi lại lý do)."""
        why = self._motion()[1]
        if not why:
            return None
        self._rej = [self._rej[0] + 1, act, why, 0x3F if why == 5 else 0, time.time()]
        return "ERR_HOMING" if why == 1 else "ERR_NOT_HOMED"

    def motion_status(self, timeout=0.5):
        from pc_tool import parse_motion_status
        st, why = self._motion()
        n, act, rr, rj, t = self._rej
        up = int((time.time() - self._t0) * 1000)
        h = 0x3F if self.homed else 0
        return "OK", parse_motion_status(struct.pack("<BBBI5B2BH3BIH2BI", 1, 29, 0, up, st, h, 0x3F, h, 0, why,
                                                     0x3F if why == 5 else 0, n, act, rr, rj,
                                                     int(max(t - self._t0, 0.0) * 1000), 0, 0, 0, 0))

    def traj_report(self, timeout=0.5):
        return "ERR_UNKNOWN", None                           # robot ảo không có driver để đo sai số bám

    def rec_info(self, op=0, timeout=0.5):
        return "ERR_UNKNOWN", None

    def _grip_state(self) -> int:
        pos = self.grip - self.grip_cal
        if abs(self.grip_target - self.grip) > 1 and (self.grip_obj is None or self.grip < self.grip_obj - 1):
            return 1                                                        # đang chạy
        err = self.grip_cmd - pos
        if abs(err) <= 25:
            return {1500: 2, 2300: 3, 1800: 4}.get(self.grip_cmd, 6)
        return 5 if err > 40 else 7

    # v0.19: cấu hình servo khi chạy (robot ảo chỉ lưu lại, không mô phỏng echo / bù)
    _servo_cfg = dict(period_ms=100, lead_ms=200, t_ms=0, trim_mask=3, trim_tol_us=3, trim_max_us=15, flags=3)

    def servo_cfg(self, **changes):
        c = dict(self._servo_cfg)
        if "echo" in changes:
            c["flags"] = (c["flags"] & ~1) | (1 if changes.pop("echo") else 0)
        if "learn" in changes:
            c["flags"] = (c["flags"] & ~2) | (2 if changes.pop("learn") else 0)
        c.update({k: int(v) for k, v in changes.items() if v is not None})
        self._servo_cfg = c
        d = dict(c, echo_ok=0, echo_bad=0, resend=0, trims=0, trim_blocked=0, read_timeouts=0, uart_err=0,
                 echo_on=1, bias_us=dict(j7_down=0, j7_up=0, grip_down=0, grip_up=0))
        return "OK", d

    def gripper(self, state, t_ms=0):
        k = {"open": 0, "close": 1, "normal": 2}[state] if isinstance(state, str) else int(state)
        if k > 2:
            return "ERR_PARAM", b""
        return self.servo_move(1, (1500, 2300, 1800)[k], t_ms or 400)

    def _emit(self, cmd, payload: bytes):
        if self.on_event:
            self.on_event(cmd, payload)

    def _home_evt(self, st, j=0, err=0):
        self._emit(EVT_HOME_SEQ, bytes([st, j, err]))

    def _wait_joint(self, j, timeout=20.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self._abort.is_set():
                return False
            with self._lock:
                if abs(self.q[j] - self.target[j]) < 1e-6:
                    return True
            time.sleep(0.02)
        return False

    def _homing(self):
        self.seq_busy, self.homed = True, False
        self._home_evt(1)
        time.sleep(1.0)
        for j in HOME_ORDER:
            if self._abort.is_set():
                break
            self._home_evt(2, j + 1)
            with self._lock:
                self.vcap[j] = 15.0
                self.target[j] = 0.0
            ok = self._wait_joint(j)
            with self._lock:
                self.vcap[j] = self.vmax[j]
            if not ok:
                break
            self._home_evt(4, j + 1)
            self._home_evt(5, j + 1)
        else:
            self.homed = True
            self._home_evt(6)
            self.seq_busy = False
            return
        with self._lock:
            self.target = self.q.copy()
        self._home_evt(8, 0)
        self.seq_busy = False

    def _park(self):
        self.seq_busy, self.parking = True, True
        self._home_evt(9)
        for j in list(range(6)) + [6]:
            if self._abort.is_set():
                break
            if abs(self.q[j]) > 0.1:
                self._home_evt(10, j + 1)
                with self._lock:
                    self.vcap[j] = self.vmax[j] * 0.3
                    self.target[j] = 0.0
                self._wait_joint(j)
                with self._lock:
                    self.vcap[j] = self.vmax[j]
            self._home_evt(5, j + 1)
        self._home_evt(11 if not self._abort.is_set() else 8)
        self.seq_busy = self.parking = False

    # ------------------------------------------------------------ API giống RobotLink
    def close(self):
        self._run = False

    def ping(self):
        return "OK", {"fw": "sim", "drivers": [999] * 6}

    def state(self):
        from pc_tool import parse_telemetry
        return "OK", parse_telemetry(self._telemetry())

    def telemetry(self, ms):
        self._tlm_ms = ms
        return "OK", b""

    def enable(self, mask, en):
        return "OK", b""

    def clear_protect(self, mask=0x3F):
        return "OK", b""

    def set_zero(self, mask):
        with self._lock:
            for j in range(6):
                if mask & (1 << j):
                    self.q[j] = self.target[j] = 0.0
        return "OK", b""

    def stop(self, mask=0xFF):
        self._abort.set()
        for j in range(6):
            if mask >> j & 1:
                self._home_abort[j].set()
        with self._lock:
            self.fd_pending.clear()
            self.target = self.q.copy()
            self.v[:] = 0
            self.stream_ready = False
        with self.tj_lock:
            if self.tj_state in (1, 2, 3):
                self.tj_state = 5
            self.tj_gen += 1
        threading.Timer(0.3, self._abort.clear).start()
        return "OK", b""

    # ------------------------------------------------------------ TRAJ_* (firmware v0.14)
    def _tj_short(self):
        return dict(state=self.tj_state, fill=len(self.tj_buf), next_index=self.tj_next, played=self.tj_played)

    def traj_begin(self, dt_ms=20, prefill=5, gain_x100=0, mode=None, look=0, fb_pct=None, smooth=0, lead_pct=0):
        bad = self._reject(1)
        if bad:
            return bad, None
        if not 10 <= dt_ms <= 100 or not 1 <= prefill <= 32:
            return "ERR_PARAM", None
        if mode is not None and (mode > 3 or look > 16 or (fb_pct or 0) > 100):
            return "ERR_PARAM", None
        if (smooth or lead_pct) and (mode != 3 or smooth > 4 or lead_pct > 120 or not smooth):
            return "ERR_PARAM", None                         # v0.31; robot ảo bám lý tưởng nên chỉ kiểm tham số
        self.tj_mode = 1 if mode is None else int(mode)
        self.tj_look = int(look) or (int((100 + dt_ms - 1) // dt_ms) + 1)
        self.tj_fb = 60 if fb_pct is None else int(fb_pct)
        with self.tj_lock:
            self.tj_gen += 1
            self.tj_state, self.tj_buf, self.tj_next, self.tj_played = 1, [], 0, 0
            self.tj_end, self.tj_dt, self.tj_prefill, self.tj_last = False, dt_ms / 1000.0, prefill, None
            self.tj_wd, self.tj_vlim, self.tj_flags, self.tj_sent = 0, 100, 0, None
            self.tj_rate = self.tj_rate_tgt = self.tj_rate_step = 1.0       # v0.23: BEGIN đặt lại 1000 ‰
            gen = self.tj_gen
        threading.Thread(target=self._tj_play, args=(gen,), daemon=True).start()
        return "OK", dict(capacity=64, per_frame=3)

    def _j7_now(self):
        return (self._j7_prad() - 1500) * 0.135

    def traj_points(self, first_index, points, timeout=0.5):
        self.t_rx = time.time()                              # v0.21: mốc khung cuối từ PC (watchdog)
        with self.tj_lock:
            if self.tj_state not in (1, 2, 3) or self.tj_end:
                return "ERR_PARAM", self._tj_short()
            if first_index > self.tj_next:
                return "ERR_PARAM", self._tj_short()
            st = "OK"
            new, last = [], self.tj_last                     # v0.32: kiểm cả gói rồi mới nhận, như Traj_Push
            for i, (q_in, g) in enumerate(points):
                if first_index + i < self.tj_next:
                    continue
                q = np.asarray(q_in, float)
                if last is not None:
                    bad = np.abs(q - last) > self.vmax[:7] * self.tj_dt * 1.5 + 0.02
                else:
                    ref = np.r_[self.q[:6], self._j7_now()]
                    bad = np.abs(q - ref) > np.r_[[3.0] * 6, 5.0]
                if not self._check(q) or bad.any():
                    return "ERR_LIMIT", self._tj_short()
                new.append((q.copy(), int(g or 0)))
                last = q
            for k, (q, g) in enumerate(new):
                if len(self.tj_buf) >= 64:
                    st = "ERR_BUSY" if k == 0 else "OK"
                    break
                self.tj_buf.append((q, g))
                self.tj_last = q.copy()
                self.tj_next += 1
            return st, self._tj_short()

    def safety_cfg(self, wd_ms=None, vlim_pct=100, flags=0, timeout=0.5):
        """Giả lập v0.21: watchdog liên lạc + giới hạn tốc độ (SLS) trong phiên TRAJ."""
        self.t_rx = time.time()                              # v0.21: mốc khung cuối từ PC (watchdog)
        with self.tj_lock:
            if wd_ms is not None:
                if self.tj_state not in (1, 2, 3):
                    return "ERR_PARAM", None
                if (wd_ms and not 50 <= wd_ms <= 2000) or not 5 <= vlim_pct <= 100:
                    return "ERR_PARAM", None
                self.tj_wd, self.tj_vlim, self.tj_flags = int(wd_ms), int(vlim_pct), int(flags)
            return "OK", dict(wd_ms=getattr(self, "tj_wd", 0), vlim_pct=getattr(self, "tj_vlim", 100),
                              flags=getattr(self, "tj_flags", 0), halts=getattr(self, "tj_halts", 0),
                              reason=getattr(self, "tj_halt_reason", 0), sls_ticks=getattr(self, "tj_sls", 0))

    def traj_trim(self, keep, end=False, timeout=0.5):
        """Giả lập v0.22 TRAJ_TRIM: bỏ các điểm chờ sau keep điểm kế tiếp, phiên vẫn mở."""
        self.t_rx = time.time()
        with self.tj_lock:
            if self.tj_state not in (1, 2, 3):
                return "ERR_PARAM", None
            k = min(int(keep), len(self.tj_buf))
            drop = len(self.tj_buf) - k
            del self.tj_buf[k:]
            self.tj_next -= drop
            sent = getattr(self, "tj_sent", None)
            if k >= 1:
                self.tj_last = self.tj_buf[-1][0].copy()
            elif sent is not None:
                self.tj_last = np.asarray(sent, float).copy()
            else:
                self.tj_last = None
            last = self.tj_last if self.tj_last is not None else np.r_[self.q[:6], self._j7_now()]
            if k >= 2:
                prev = self.tj_buf[-2][0]
            elif k == 1 and sent is not None:
                prev = sent
            else:
                prev = last
            self.tj_end = bool(end)
            d = self._tj_short()
            d.update(kept=k, q_last=[float(v) for v in last], q_prev=[float(v) for v in prev])
            return "OK", d

    def traj_scale(self, permille=None, ramp_ms=0, timeout=0.5):
        """Giả lập v0.23 TRAJ_SCALE (xem pc_tool.traj_scale)."""
        self.t_rx = time.time()
        with self.tj_lock:
            st = "OK"
            if permille is not None:
                if not 0 <= int(permille) <= 1000 or not 0 <= int(ramp_ms) <= 10000 or self.tj_state not in (1, 2, 3):
                    st = "ERR_PARAM"
                else:
                    dt = getattr(self, "tj_dt", 0.02)
                    self.tj_rate_step = 1.0 if int(ramp_ms) == 0 else max(dt / (int(ramp_ms) / 1000.0), 1e-6)
                    self.tj_rate_tgt = int(permille) / 1000.0
            d = self._tj_short()
            d.update(rate=round(getattr(self, "tj_rate", 1.0) * 1000), target=round(getattr(self, "tj_rate_tgt", 1.0) * 1000))
            return st, d

    def traj_end(self, timeout=0.5):
        self.t_rx = time.time()                              # v0.21: mốc khung cuối từ PC (watchdog)
        with self.tj_lock:
            if self.tj_state not in (1, 2, 3):
                return "ERR_PARAM", self._tj_short()
            self.tj_end = True
            return "OK", self._tj_short()

    def traj_status(self, timeout=0.5):
        self.t_rx = time.time()                              # v0.21: mốc khung cuối từ PC (watchdog)
        with self.tj_lock:
            d = self._tj_short()
        d.update(capacity=64, dt_ms=int(self.tj_dt * 1000), underruns=self.tj_under, late_ticks=0,
                 mode=getattr(self, "tj_mode", 1), look=getattr(self, "tj_look", 6), fb_pct=getattr(self, "tj_fb", 60),
                 max_err_deg=0.0, max_err_joint=1, fb_count=0, vcap_count=0, last_err_deg=[0.0] * 6, tx_fail=0)
        d.update(getattr(self, "tj_stats", {}))
        return "OK", d

    def _tj_play(self, gen):
        while True:                                          # FILL: chờ đủ điểm đệm
            with self.tj_lock:
                if self.tj_gen != gen or self.tj_state != 1:
                    return
                if len(self.tj_buf) >= self.tj_prefill or (self.tj_end and self.tj_buf):
                    self.tj_state = 2
                    break
                if self.tj_end and not self.tj_buf:
                    self.tj_state = 4
                    return
            time.sleep(0.005)
        t_next = time.perf_counter()
        mode = getattr(self, "tj_mode", 1)
        look = max(1, getattr(self, "tj_look", 6))
        fb = getattr(self, "tj_fb", 60) / 100.0
        with self._lock:
            s_int = self.q[:6].copy()                        # vị trí ước lượng (như robot.c v0.15)
        bucket = np.zeros(6)
        last_fb = time.perf_counter()
        last_q = None
        cur, frac = None, 0.0
        emax, ej, nfb = 0.0, 0, 0
        while True:                                          # RUN: phát đúng nhịp dt
            with self.tj_lock:
                if self.tj_gen != gen or self.tj_state not in (2, 3):
                    return
                wd = getattr(self, "tj_wd", 0)                   # v0.21: watchdog liên lạc -> dừng có điều khiển
                if wd and not self.tj_end and time.time() - getattr(self, "t_rx", time.time()) > wd / 1000.0:
                    self.tj_buf, self.tj_end = [], True
                    self.tj_halts, self.tj_halt_reason = getattr(self, "tj_halts", 0) + 1, 1
                # v0.23 TRAJ_SCALE: hệ số thời gian r tiến về đích theo dốc; chỉ số nguồn tăng r mỗi nhịp, điểm ra nội
                # suy giữa điểm vừa lấy (cur) và điểm kế tiếp. r = 1: y hệt v0.22.
                r, tgt, stp = self.tj_rate, self.tj_rate_tgt, self.tj_rate_step
                r = min(tgt, r + stp) if r < tgt else max(tgt, r - stp)
                self.tj_rate = r
                if self.tj_end and r == 0.0 and tgt == 0.0:          # END + đã dừng hẳn trên đường: xong
                    self.tj_state = 4
                    return
                popped, q = False, None
                if cur is None:
                    if self.tj_buf:
                        cur, frac, popped = self.tj_buf.pop(0), 0.0, True
                else:
                    if frac < 1.0 - 1e-12:                   # v0.30.1: đang chờ điểm (frac = 1) thì không cộng thêm
                        frac += r
                    if frac >= 1.0 - 1e-12 and self.tj_buf:
                        cur, frac, popped = self.tj_buf.pop(0), max(0.0, frac - 1.0), True
                progress = cur is not None and frac < 1.0 - 1e-12
                if progress:
                    q, g = cur[0].copy(), (cur[1] if popped else 0)
                    if frac > 1e-12:
                        if self.tj_buf:
                            q = q + (self.tj_buf[0][0] - cur[0]) * frac
                        elif not popped:
                            q = None                             # điểm kế tiếp chưa có / vừa bị cắt: giữ
                    scaled = r < 1.0 or tgt < 1.0
                    win = [] if scaled else [p for p, _ in self.tj_buf[:look - 1]]
                    if q is not None:
                        self.tj_state = 2
                    self.tj_played += int(popped)
                elif cur is not None:
                    frac = 1.0
                if progress:
                    pass
                elif self.tj_end:
                    if mode in (1, 2) and last_q is not None:     # chốt đúng điểm cuối (Robot_TrajFinish)
                        with self._lock:
                            self.target[:6] = last_q[:6]
                            self.vcap[:6] = np.maximum(self.vcap[:6], 10.0)
                    self.tj_state = 4
                    return
                else:
                    if self.tj_state == 2:
                        self.tj_state, self.tj_under = 3, self.tj_under + 1
                    q = None
            if q is not None:
                vl = getattr(self, "tj_vlim", 100)               # v0.21: SLS — kéo điểm về vlim% x vmax x dt
                if self.tj_sent is not None and (vl < 100 or getattr(self, "tj_flags", 0) & 1):
                    lim = self.vmax[:7] * self.tj_dt * vl / 100.0 + 0.01
                    qc = np.clip(q, self.tj_sent - lim, self.tj_sent + lim)
                    if np.any(qc != q):
                        self.tj_sls = getattr(self, "tj_sls", 0) + 1
                    q = qc
                self.tj_sent = np.asarray(q, float).copy()
                self.tj_cmd_t = time.time()
                last_q = q
                with self._lock:
                    if mode == 3:                            # F1/FC như v0.13: đích = điểm này, tốc độ F1
                        self.target[:6] = q[:6]
                    elif mode == 0:                          # v0.14: đích = điểm này, tốc độ x1.1
                        step = np.abs(q[:6] - self.target[:6])
                        self.vcap[:6] = np.maximum(step / self.tj_dt * 1.1, 0.5)
                        self.target[:6] = q[:6]
                    else:                                    # v0.15: nhìn trước + tích phân + bù
                        now = time.perf_counter()
                        if fb > 0 and now - last_fb > 0.06:
                            last_fb = now
                            err = s_int - self.q[:6]
                            e = np.abs(err)
                            if e.max() > emax:
                                emax, ej = float(e.max()), int(e.argmax())
                            ok = (e > 0.03) & (e < 5.0)
                            bucket = np.where(ok, err * fb, 0.0)
                            nfb += int(ok.any())
                        take = bucket / 4.0
                        bucket -= take
                        s_int -= take
                        D = q[:6] - s_int
                        v = np.abs(D) / self.tj_dt
                        pts = np.array([q[:6]] + [p[:6] for p in win])
                        tgt = np.where(D > 0, pts.max(axis=0), pts.min(axis=0))
                        tgt = np.where(v < 1e-4, q[:6], tgt)
                        adv = np.minimum(v * self.tj_dt, np.abs(tgt - s_int))
                        s_int += np.sign(tgt - s_int) * adv
                        self.vcap[:6] = np.maximum(v, 0.01)
                        self.target[:6] = tgt
                        self.tj_stats = dict(max_err_deg=round(emax, 2), max_err_joint=ej + 1, fb_count=nfb)
                    self.target[6] = ((1500 + q[6] / 0.135) + self.j7_cal - J7_MECH_ZERO_US) * 0.135
                if g:
                    self.servo_move(1, g, 400)
            t_next += self.tj_dt
            time.sleep(max(0.0, t_next - time.perf_counter()))

    def home_seq(self, action="start"):
        if action == "abort":
            return self.stop()
        if self.seq_busy:
            return "ERR_HOMING", b""
        if action == "park":
            if not self.homed:
                return "ERR_NOT_HOMED", b""
            threading.Thread(target=self._park, daemon=True).start()
        else:
            threading.Thread(target=self._homing, daemon=True).start()
        return "OK", b""

    def _check(self, deg):
        deg = np.asarray(deg, float)
        return bool(np.all(deg >= self.qmin - 1e-9) and np.all(deg <= self.qmax + 1e-9))

    def move_sync(self, deg, speed_pct=100, min_time_ms=0, mask=0x7F):
        if self.seq_busy:
            return "ERR_HOMING", None
        if not self._check(deg):
            return "ERR_LIMIT", None
        deg = np.asarray(deg, float)
        with self._lock:
            sel = np.array([(mask >> j) & 1 for j in range(NUM_JOINTS)], bool)
            d = np.abs(deg - self.q) * sel
            v = self.vmax * speed_pct / 100.0
            T = max(float((d / v).max()) * 1.5, min_time_ms / 1000.0, 0.05)
            self.vcap = np.where(sel, np.maximum(d / T * 1.5, 0.1), self.vmax)
            self.target = np.where(sel, deg, self.target)
            self.reached &= ~int(sum(1 << j for j in range(6) if sel[j]))
            self.stream_ready = False
        return "OK", int(T * 1000)

    def move_joints(self, deg, vel_dps=None, acc_dps2=None, mask=0x7F):
        st, _ = self.move_sync(deg, 100, 0, mask)
        return st, b""

    def stream_setup(self, vel_dps, acc_dps2):
        bad = self._reject(1)
        if bad:
            return bad, b""
        with self._lock:
            self.vcap[:6] = np.minimum(np.asarray(vel_dps, float), self.vmax[:6])
            self.vcap[6] = self.vmax[6]
            self.stream_ready = True
        return "OK", b""

    def post_stream_point(self, deg, j7_time_ms=0):
        if not self.stream_ready:
            self.post_errors.append(("STREAM_POINT", "ERR_PARAM"))
            return
        if not self._check(deg):
            self.post_errors.append(("STREAM_POINT", "ERR_LIMIT"))
            return
        with self._lock:
            self.target = np.asarray(deg, float).copy()

    def _j7_prad(self) -> int:
        raw = J7_MECH_ZERO_US + self.q[6] / 0.135 - self.j7_cal
        return int(round(raw + self.rng.uniform(-5, 5)))

    def _grip_prad(self) -> int:
        return int(round(self.grip - self.grip_cal + self.rng.uniform(-4, 4)))

    def servo_move(self, sid, pwm, t_ms):
        if sid == 1 and not 1500 <= pwm <= 2300:
            return "ERR_LIMIT", b""
        if sid == 1:
            self.grip_target = float(pwm) + self.grip_cal
            self.grip_cmd = int(pwm)
        else:
            self.j7_torque = True
            with self._lock:
                self.target[6] = (pwm + self.j7_cal - J7_MECH_ZERO_US) * 0.135
        return "OK", b""

    def servo_torque(self, sid, on):
        if sid == 0:
            self.j7_torque = bool(on)
        return "OK", b""

    def servo_raw(self, text):
        if text.startswith("#001PSCK!"):
            self.grip_cal = self.grip - 1500                      # vị trí hiện tại đọc về = 1500
        elif text.startswith("#001PRAD!") and self.fwd & 2:
            self._emit(EVT_SERVO_RESP, f"#001P{self._grip_prad():04d}!".encode())
        elif text.startswith("#000PSCK!"):
            self.j7_cal = J7_MECH_ZERO_US + self.q[6] / 0.135 - 1500      # vị trí hiện tại đọc về = 1500
        elif text.startswith("#000PRAD!") and self.fwd & 2:
            self._emit(EVT_SERVO_RESP, f"#000P{self._j7_prad():04d}!".encode())
        return "OK", b""

    # ------------------------------------------------------------ lệnh từng driver (homing_tool)
    def forward(self, flags):
        self.fwd = flags
        return "OK", b""

    def _home_one(self, j):
        hp, ab = self.hp[j], self._home_abort[j]
        self.oflags[j], self.last[j] = 0x07, (0x9A, 0x02)
        with self._lock:
            self.vcap[j] = hp["speed"] * 6.0 / GEAR[j]
            self.target[j] = self.sw[j]
        t0 = time.time()
        while time.time() - t0 < hp["timeout"] / 1000.0:
            if ab.is_set():
                self.oflags[j] = 0x03
                return
            with self._lock:
                if abs(self.q[j] - self.target[j]) < 1e-9:
                    self.q[j] = self.target[j] = 0.0           # driver đặt gốc toạ độ tại điểm home
                    self.vcap[j] = self.vmax[j]
                    break
            time.sleep(0.02)
        else:
            with self._lock:
                self.target[j] = self.q[j]
                self.vcap[j] = self.vmax[j]
            self.oflags[j], self.last[j] = 0x0B, (0x9A, 0x9E)
            self._emit(EVT_ZDT_STATUS, bytes([j + 1, 0x9A, 0x9E]))
            return
        self.sw[j] = 0.0
        self.oflags[j], self.last[j] = 0x03, (0x9A, 0x9F)
        self.homed_mask |= 1 << j
        self._emit(EVT_ZDT_STATUS, bytes([j + 1, 0x9A, 0x9F]))

    def home(self, mask, mode):
        if self.seq_busy:
            return "ERR_HOMING", b""
        for j in range(6):
            if mask >> j & 1:
                self.homed_mask &= ~(1 << j)
                self._home_abort[j].clear()
                threading.Thread(target=self._home_one, args=(j,), daemon=True).start()
        return "OK", b""

    def zdt_raw(self, addr, data: bytes):
        j = addr - 1
        if not 0 <= j < 6 or not data:
            return "OK", b""
        code = data[0]
        if code == 0xFD and len(data) >= 14:
            d, _acc, _dec, v10, pos, mode = struct.unpack(">BHHHIB", data[1:13])
            deg = (-pos if d else pos) / 100.0 / GEAR[j]          # FD: chiều tuyệt đối
            with self._lock:
                self.vcap[j] = max(v10 / 10.0 * 6.0 / GEAR[j], 0.01)
                self.target[j] = self.q[j] + deg if mode == 2 else (self.target[j] + deg if mode == 0 else deg)
                self.fd_pending.add(j)
            self.last[j] = (0xFD, 0x02)
        elif code == 0x1A:
            if self.fwd & 1:
                self._emit(EVT_ZDT_RESP, bytes([addr, 0x1A, 0x05 | (0x10 if self.mot_ccw[j] else 0), 0x6B]))
        elif code == 0x9C:
            self._home_abort[j].set()
        elif code == 0x22:
            h = self.hp[j]
            if self.fwd & 1:
                self._emit(EVT_ZDT_RESP, bytes([addr]) + struct.pack(
                    ">BBBHIHHHBB", 0x22, h["mode"], h["dir"], h["speed"], h["timeout"], h["sl_rpm"],
                    h["sl_ma"], h["sl_ms"], h["pot"], 0x6B))
        elif code == 0x4C and len(data) >= 18:
            _ae, _store, mode, d, spd, tmo, rpm, ma, ms, pot = struct.unpack(">BBBBHIHHHB", data[1:18])
            self.hp[j] = dict(mode=mode, dir=d, speed=spd, timeout=tmo, sl_rpm=rpm, sl_ma=ma, sl_ms=ms, pot=pot)
        return "OK", b""

    def post_servo_move(self, sid, pwm, t_ms):
        st, _ = self.servo_move(sid, pwm, t_ms)
        if st != "OK":
            self.post_errors.append(("SERVO_MOVE", st))
