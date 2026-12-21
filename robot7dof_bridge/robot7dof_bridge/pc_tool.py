#!/usr/bin/env python3
"""
pc_tool.py - công cụ thử giao thức PC <-> STM32G474 của cánh tay robot 7 DOF.

Cài đặt:  pip install pyserial
Baud mặc định: DEFAULT_BAUD (460800 từ firmware v0.24; firmware cũ hơn dùng 921600: thêm --baud 921600).
Ví dụ:
  python pc_tool.py COM5 ping
  python pc_tool.py COM5 linkdiag                    # v0.24: lỗi UART/khung/CAN, nhịp quỹ đạo, tuổi vị trí
  python pc_tool.py COM5 monitor                     # in telemetry + sự kiện
  python pc_tool.py COM5 enable 0x3F 1               # bật giữ trục J1..J6
  python pc_tool.py COM5 move --j 0 10 -5 0 0 0 0    # góc khớp (độ), J1..J7
  python pc_tool.py COM5 stop
  python pc_tool.py COM5 servo 1 1500 500            # gripper: 1500 us trong 500 ms
  python pc_tool.py COM5 zdtraw 1 36                 # gửi lệnh thô "01 36 6B" và xem phản hồi
  python pc_tool.py COM5 servoraw "#000PVER!"
"""
import argparse
import struct
import sys
import threading
import time

import serial

# v0.24: baud USART1 phải khớp PC_UART_BAUD trong firmware/App/Inc/app_config.h
DEFAULT_BAUD = 460800
LEGACY_BAUD = 921600         # firmware v0.23 trở về trước

CMD = dict(PING=0x01, GET_STATE=0x02, SET_TELEMETRY=0x03, ENABLE=0x10, MOVE_JOINTS=0x11,
           STOP=0x12, HOME=0x13, SET_ZERO=0x14, CLEAR_PROTECT=0x15, STREAM_SETUP=0x16,
           STREAM_POINT=0x17, SERVO_MOVE=0x18, SERVO_TORQUE=0x19, ZDT_RAW=0x20,
           SERVO_RAW=0x21, SET_FORWARD=0x22, HOME_SEQ=0x23, MOVE_SYNC=0x24, BOOTLOADER=0x30,
           GET_DIAG=0x31, GET_TASKS=0x32,
           TRAJ_BEGIN=0x34, TRAJ_POINTS=0x35, TRAJ_END=0x36, TRAJ_STATUS=0x37,
           SAFETY_CFG=0x28, TRAJ_TRIM=0x29, TRAJ_SCALE=0x2A, LINK_DIAG=0x2B)
# trả lời = CMD | 0x80 phải nằm trong 0x80..0xBF, nếu không sẽ bị hiểu nhầm là sự kiện (0xC0..)
assert all(v < 0x40 for v in CMD.values()), "mã lệnh PC phải < 0x40"
TRAJ_STATE = ["IDLE", "FILL", "RUN", "STARVED", "DONE", "ABORTED"]
RESET_CAUSE = ["?", "nguồn/BOR", "chân NRST", "phần mềm", "IWDG (task treo)", "WWDG", "low-power"]
HB_NAMES = ["servo", "poll", "tlm", "home", "traj"]       # bit trong "task treo" của GET_DIAG
TRAJ_PT_FMT = "<7iH"                                       # 1 điểm: 7 x i32 (0.01°) + u16 gripper (0 = giữ)
TRAJ_PTS_PER_FRAME = 3
EVT_TELEMETRY, EVT_ZDT_RESP, EVT_SERVO_RESP, EVT_ZDT_STATUS, EVT_HOME_SEQ = 0xC0, 0xC1, 0xC2, 0xC3, 0xC4
HOME_STATE = ["IDLE", "DELAY", "HOMING", "OFFSET", "ZERO", "JOINT_DONE", "DONE", "FAILED", "ABORTED",
              "PARK_START", "PARK_MOVE", "PARK_DONE"]
HOME_ERR = ["", "OFFLINE", "TIMEOUT", "HOME_FAIL(9E)", "REJECTED(E2/EE)", "ZERO_FAIL", "NOT_HOMED", "BUSY"]
STATUS = {0: "OK", 1: "ERR_LEN", 2: "ERR_PARAM", 3: "ERR_LIMIT", 4: "ERR_BUSY",
          5: "ERR_UNKNOWN", 6: "ERR_OFFLINE", 7: "ERR_HOMING", 8: "ERR_NOT_HOMED"}


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    body = bytes([len(payload), cmd, seq & 0xFF]) + payload
    return b"\xAA\x55" + body + struct.pack("<H", crc16_ccitt(body))


class ProtocolMismatchError(RuntimeError):
    """The connected firmware is not a supported legacy UART endpoint."""


def parse_legacy_ping(p: bytes) -> dict:
    # CANopen commissioning firmware shares the UART frame envelope, not the
    # legacy ABI. Never infer identity from a partial reply or telemetry alone.
    if p == b"CO01":
        raise ProtocolMismatchError(
            "CANopen CO01 firmware: legacy RobotLink cannot control this endpoint")
    if len(p) != 14:
        raise ProtocolMismatchError(f"Invalid legacy PING payload length: {len(p)}")
    drv = struct.unpack_from("<6H", p, 2)
    return dict(fw=f"{p[0]}.{p[1]}", drivers=[v if v else None for v in drv])


def parse_telemetry(p: bytes) -> dict:
    # Legacy firmware uses a 64-byte base, 80-byte v0.14 extension, or
    # 84-byte v0.18 extension. CO01 GET_STATE/C0 uses a different layout.
    if len(p) not in (64, 80, 84):
        raise ProtocolMismatchError(f"Unsupported legacy telemetry length: {len(p)}")
    tick, online, sysf, reached, homed = struct.unpack_from("<IBBBB", p, 0)
    off, joints = 8, []
    for _ in range(6):
        cdeg, mf, of, code, st = struct.unpack_from("<iBBBB", p, off)
        joints.append(dict(deg=cdeg / 100.0, mflags=mf, oflags=of, last=f"{code:02X}/{st:02X}"))
        off += 8
    j7, pwm0, pwm1 = struct.unpack_from("<iHH", p, off)
    d = dict(tick=tick, online=online, sys=sysf, reached=reached, homed=homed,
             joints=joints, j7=j7 / 100.0, pwm=(pwm0, pwm1))
    if len(p) >= 80:                         # phần mở rộng từ firmware v0.14
        ts, fill, und, played, nxt, j7cmd, rc, fl = struct.unpack_from("<BBHIIHBB", p, 64)
        d.update(traj=dict(state=ts, fill=fill, underruns=und, played=played, next_index=nxt),
                 j7_cmd_us=j7cmd, reset_cause=rc, flags2=fl)
    return d


LINK_DIAG_LAYOUT = 1
_LD0_UART = ("ore", "fe", "ne", "pe", "dma", "rx_restarts", "rx_restart_fail", "rx_overflow", "rx_bad_event", "rx_bytes")
_LD0_FRAME = ("frames_ok", "crc_err", "len_err", "skipped_bytes", "stale", "dup_dropped", "txq_drop")
_LD0_SERVO = ("ore", "fe", "ne", "rx_restarts")
_LD0_CAN = ("rx_q_drop", "rx_fifo_lost")
_LD1_CYCLE = ("n", "min_us", "max_us", "mean_us", "late", "work_max_us")


def parse_link_diag(p: bytes) -> dict:
    """v0.24 LINK_DIAG (0x2B). Trang 0: đường truyền (90 byte). Trang 1: nhịp quỹ đạo + tuổi vị trí (70 byte).
    Bố cục khớp build_link_diag() trong firmware/App/Src/pc_link.c."""
    if len(p) < 6:
        raise ProtocolMismatchError(f"LINK_DIAG quá ngắn: {len(p)}")
    page, layout, up = struct.unpack_from("<BBI", p, 0)
    if layout != LINK_DIAG_LAYOUT:
        raise ProtocolMismatchError(f"LINK_DIAG: bố cục {layout} chưa hỗ trợ")
    d = dict(page=page, uptime_s=up / 1000.0)
    if page == 0:
        if len(p) != 90:
            raise ProtocolMismatchError(f"LINK_DIAG trang 0: {len(p)} byte, cần 90")
        d["baud"], = struct.unpack_from("<I", p, 6)
        u = struct.unpack_from("<10I", p, 10)
        f = struct.unpack_from("<7I", p, 50)
        sv = struct.unpack_from("<4H", p, 78)
        c = struct.unpack_from("<2H", p, 86)
        d.update(pc_uart=dict(zip(_LD0_UART, u)), pc_frame=dict(zip(_LD0_FRAME, f)),
                 servo_uart=dict(zip(_LD0_SERVO, sv)), can=dict(zip(_LD0_CAN, c)))
    elif page == 1:
        if len(p) != 70:
            raise ProtocolMismatchError(f"LINK_DIAG trang 1: {len(p)} byte, cần 70")
        st, dt = struct.unpack_from("<BH", p, 6)
        cyc = struct.unpack_from("<6I", p, 9)
        age = struct.unpack_from("<6H", p, 33)
        gap = struct.unpack_from("<6H", p, 45)
        lat, late, sent, peak = struct.unpack_from("<IIIB", p, 57)
        d.update(traj_state=st, dt_ms=dt, cycle=dict(zip(_LD1_CYCLE, cyc)),
                 pos_age_ms=[None if a == 0xFFFF else a for a in age], pos_gap_max_ms=list(gap),
                 can_ctl=dict(lat_max_us=lat, late=late, sent=sent, txq_peak=peak))
    else:
        raise ProtocolMismatchError(f"LINK_DIAG: trang {page} không tồn tại")
    return d


class TelemetryCounter:
    """v0.24: firmware đánh số SEQ của gói telemetry (0..255, tăng dần, tăng cả khi gói bị bỏ trên MCU).
    Đếm số gói nhận được và số gói mất. Firmware cũ luôn gửi SEQ = 0: không đếm được mất (lost = 0)."""

    def __init__(self):
        self.received = 0
        self.lost = 0
        self._last = None

    def update(self, seq: int):
        self.received += 1
        if self._last is not None:
            gap = (seq - self._last) & 0xFF
            if gap > 1:                      # gap == 0: firmware cũ (SEQ luôn 0) hoặc gói lặp
                self.lost += gap - 1
        self._last = seq

    def reset(self):
        self.received = self.lost = 0
        self._last = None


def parse_traj_short(p: bytes) -> dict:
    """Khối trạng thái trả kèm TRAJ_POINTS / TRAJ_END."""
    st, fill, nxt, played = struct.unpack_from("<BBII", p, 0)
    return dict(state=st, fill=fill, next_index=nxt, played=played)


class RobotLink:
    """Kết nối tới STM32. An toàn khi gọi từ nhiều luồng (GUI + luồng stream quỹ đạo)."""

    def __init__(self, port: str, baud: int = DEFAULT_BAUD):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.seq = 0
        self.tlm = TelemetryCounter()            # v0.24: số gói telemetry nhận / mất
        self.replies = {}
        self.cv = threading.Condition()
        self._wlock = threading.Lock()          # khoá ghi cổng + cấp số SEQ
        self._waiting = set()                   # SEQ của các request đang chờ trả lời
        self.post_errors = []                   # (tên lệnh, trạng thái) của lệnh post() bị MCU từ chối
        self._post_names = {}
        self.on_event = None
        self._run = True
        threading.Thread(target=self._reader, daemon=True).start()
        # PING is the only request sent before identifying the endpoint.
        # No telemetry configuration, home, movement or STOP command on a
        # foreign/unknown protocol. A failure must release the UART port.
        try:
            st, _ = self.ping()
            if st != "OK":
                raise ProtocolMismatchError(f"Legacy PING rejected: {st}")
        except Exception:
            self.close()
            raise

    def close(self):
        self._run = False
        try:
            self.ser.close()
        except Exception:
            pass

    # ------------------------------------------------------------ nhận
    def _reader(self):
        buf = bytearray()
        while self._run:
            buf += self.ser.read(256)
            while True:
                i = buf.find(b"\xAA\x55")
                if i < 0:
                    del buf[:-1]
                    break
                if len(buf) < i + 7:
                    break
                n = buf[i + 2]
                end = i + 7 + n
                if len(buf) < end:
                    break
                body = bytes(buf[i + 2:i + 5 + n])
                crc = struct.unpack_from("<H", buf, i + 5 + n)[0]
                if crc != crc16_ccitt(body):
                    del buf[:i + 2]          # khung hỏng: bỏ header, tìm tiếp
                    continue
                del buf[:end]
                cmd, seq, payload = body[1], body[2], body[3:]
                if 0x80 <= cmd < 0xC0:       # trả lời lệnh
                    with self.cv:
                        if seq in self._waiting:
                            self.replies[seq] = (cmd, payload)
                            self.cv.notify_all()
                        elif payload and payload[0] != 0:      # lệnh post() bị từ chối
                            name = self._post_names.get(seq, hex(cmd & 0x7F))
                            self.post_errors.append((name, STATUS.get(payload[0], payload[0])))
                else:
                    if cmd == EVT_TELEMETRY:
                        self.tlm.update(seq)
                    if self.on_event:
                        self.on_event(cmd, payload)

    # ------------------------------------------------------------ gửi
    def _send(self, name: str, payload: bytes, wait: bool) -> int:
        with self._wlock:
            self.seq = (self.seq + 1) & 0xFF
            seq = self.seq
            with self.cv:
                self.replies.pop(seq, None)
                if wait:
                    self._waiting.add(seq)
                else:
                    self._waiting.discard(seq)
                    self._post_names[seq] = name
            self.ser.write(build_frame(CMD[name], seq, payload))
        return seq

    def request(self, name: str, payload: bytes = b"", timeout: float = 0.5):
        """Gửi lệnh và CHỜ trả lời. Trả về (trạng thái, dữ liệu)."""
        seq = self._send(name, payload, wait=True)
        t_end = time.time() + timeout
        with self.cv:
            try:
                while seq not in self.replies:
                    left = t_end - time.time()
                    if left <= 0:
                        raise TimeoutError(f"{name}: không có phản hồi")
                    self.cv.wait(left)
                cmd, p = self.replies.pop(seq)
            finally:
                self._waiting.discard(seq)
        if cmd != (CMD[name] | 0x80) or not p:
            raise ProtocolMismatchError(f"{name}: invalid response command or empty status")
        status = STATUS.get(p[0], hex(p[0]))
        return status, p[1:]

    def post(self, name: str, payload: bytes = b""):
        """Gửi lệnh KHÔNG chờ trả lời (dùng khi stream 50 Hz). Lỗi (nếu có) vào post_errors."""
        self._send(name, payload, wait=False)

    # ------------------------------------------------------------ lệnh
    def ping(self):
        st, p = self.request("PING")
        if st != "OK":
            return st, None
        return st, parse_legacy_ping(p)
    def state(self):
        st, p = self.request("GET_STATE")
        return st, parse_telemetry(p) if st == "OK" else None
    def telemetry(self, ms):            return self.request("SET_TELEMETRY", struct.pack("<H", ms))
    def enable(self, mask, en):         return self.request("ENABLE", bytes([mask, 1 if en else 0]))
    def stop(self, mask=0xFF):          return self.request("STOP", bytes([mask]))
    def home(self, mask, mode):         return self.request("HOME", bytes([mask, mode]))
    def set_zero(self, mask):           return self.request("SET_ZERO", bytes([mask]))
    def clear_protect(self, mask=0x3F): return self.request("CLEAR_PROTECT", bytes([mask]))
    def forward(self, flags):           return self.request("SET_FORWARD", bytes([flags]))
    def home_seq(self, action="start"):
        """action: 'start' = homing, 'park' = về 0 lần lượt, 'abort' = huỷ + dừng"""
        return self.request("HOME_SEQ", bytes([{"start": 1, "park": 2, "abort": 0}[action]]))

    def move_joints(self, deg, vel_dps=None, acc_dps2=None, mask=0x7F):
        """deg: 7 góc khớp (độ); vel_dps: 7 vận tốc (°/s, 0 = mặc định); acc: 6 gia tốc (°/s²)."""
        vel_dps = vel_dps or [0] * 7
        acc_dps2 = acc_dps2 or [0] * 6
        p = bytes([mask])
        p += struct.pack("<7i", *[round(d * 100) for d in deg])
        p += struct.pack("<7H", *[round(v * 10) for v in vel_dps])
        p += struct.pack("<6H", *[round(a) for a in acc_dps2])
        return self.request("MOVE_JOINTS", p)

    def move_sync(self, deg, speed_pct=100, min_time_ms=0, mask=0x7F):
        """Di chuyển đồng bộ: mọi khớp về đích cùng lúc. Trả (trạng thái, T_ms)."""
        p = bytes([mask]) + struct.pack("<7i", *[round(d * 100) for d in deg])
        p += struct.pack("<BH", speed_pct, min_time_ms)
        st, r = self.request("MOVE_SYNC", p)
        return st, (struct.unpack_from("<I", r, 0)[0] if len(r) >= 4 else None)

    def stream_setup(self, vel_dps, acc_dps2):
        p = struct.pack("<6H", *[round(v * 10) for v in vel_dps]) + struct.pack("<6H", *[round(a) for a in acc_dps2])
        return self.request("STREAM_SETUP", p)

    def post_stream_point(self, deg, j7_time_ms=0):
        """Như stream_point nhưng không chờ trả lời."""
        self.post("STREAM_POINT", struct.pack("<7iH", *[round(d * 100) for d in deg], j7_time_ms))

    def post_servo_move(self, sid, pwm, t_ms):
        self.post("SERVO_MOVE", struct.pack("<BHH", sid, pwm, t_ms))

    def stream_point(self, deg, j7_time_ms=0):
        return self.request("STREAM_POINT", struct.pack("<7iH", *[round(d * 100) for d in deg], j7_time_ms))

    def servo_move(self, sid, pwm, t_ms): return self.request("SERVO_MOVE", struct.pack("<BHH", sid, pwm, t_ms))
    def servo_torque(self, sid, on):      return self.request("SERVO_TORQUE", bytes([sid, 1 if on else 0]))
    def zdt_raw(self, addr, data: bytes): return self.request("ZDT_RAW", bytes([addr]) + data)
    def servo_raw(self, s: str):          return self.request("SERVO_RAW", s.encode("ascii"))

    # ---- quỹ đạo có bộ đệm trên MCU (firmware >= v0.14) ----
    def traj_begin(self, dt_ms=20, prefill=5, gain_x100=0, mode=None, look=0, fb_pct=None):
        """mode None: gói 5 byte như v0.14 (firmware tự chọn mặc định). mode 0/1/2 (cần firmware >= v0.15):
        0 = FB v0.14, 1 = FB nhìn trước (mặc định), 2 = FD nhìn trước; look 0 = tự tính; fb_pct 0..100."""
        pay = struct.pack("<HBH", dt_ms, prefill, gain_x100)
        if mode is not None:
            pay += bytes([int(mode), int(look), 60 if fb_pct is None else int(fb_pct)])
        st, p = self.request("TRAJ_BEGIN", pay)
        return st, (dict(capacity=p[0], per_frame=p[1]) if len(p) >= 2 else None)

    def traj_points(self, first_index, points, timeout=0.5):
        """points: list các (7 góc °, gripper_us hoặc 0). Tối đa 3 điểm. Trả về (trạng thái, khối trạng thái)."""
        pay = struct.pack("<I", first_index) + b"".join(
            struct.pack(TRAJ_PT_FMT, *[round(d * 100) for d in q], int(g or 0)) for q, g in points)
        st, p = self.request("TRAJ_POINTS", pay, timeout=timeout)
        return st, (parse_traj_short(p) if len(p) >= 10 else None)

    def safety_cfg(self, wd_ms=None, vlim_pct=100, flags=0, timeout=0.5):
        """v0.21: an toàn cho phiên trực tuyến (watchdog liên lạc wd_ms, giới hạn tốc độ vlim_pct, cờ ONLINE = 1).
        wd_ms None: chỉ đọc. Trả về (trạng thái, dict) — firmware cũ trả ERR_UNKNOWN."""
        pay = b"" if wd_ms is None else struct.pack("<HBB", int(wd_ms), int(vlim_pct), int(flags))
        st, p = self.request("SAFETY_CFG", pay, timeout=timeout)
        if len(p) >= 13:
            wd, vl, fl, halts, reason, sls = struct.unpack_from("<HBBIBI", p, 0)
            return st, dict(wd_ms=wd, vlim_pct=vl, flags=fl, halts=halts, reason=reason, sls_ticks=sls)
        return st, None

    def traj_trim(self, keep, end=False, timeout=0.5):
        """v0.22: cắt bộ đệm quỹ đạo, chỉ giữ keep điểm kế tiếp; phiên vẫn mở (gửi tiếp từ next_index), end=True: dừng
        êm sau các điểm giữ lại. Trả về (trạng thái, dict: state, next_index, played, kept, q_last°, q_prev°)."""
        st, p = self.request("TRAJ_TRIM", struct.pack("<HB", int(keep), 1 if end else 0), timeout=timeout)
        if len(p) >= 67:
            s_, nxt, played, kept = struct.unpack_from("<BIIH", p, 0)
            ql = struct.unpack_from("<7i", p, 11)
            qp = struct.unpack_from("<7i", p, 39)
            return st, dict(state=s_, next_index=nxt, played=played, kept=kept,
                            q_last=[v / 100.0 for v in ql], q_prev=[v / 100.0 for v in qp])
        return st, None

    def traj_scale(self, permille=None, ramp_ms=0, timeout=0.5):
        """v0.23: hệ số thời gian phát lại quỹ đạo đang đệm (1000 = bình thường, 0 = dừng TRÊN đường; đường đi giữ
        nguyên), r tiến về đích theo dốc ramp_ms cho cả quãng 0 <-> 1000. permille=None: chỉ đọc. Trả về (trạng thái,
        dict: state, rate ‰, target ‰, played, fill). Firmware cũ: ERR_UNKNOWN."""
        pl = b"" if permille is None else struct.pack("<HH", int(permille), int(ramp_ms))
        st, p = self.request("TRAJ_SCALE", pl, timeout=timeout)
        if len(p) >= 10:
            s_, rate, tgt, played, fill = struct.unpack_from("<BHHIB", p, 0)
            return st, dict(state=s_, rate=rate, target=tgt, played=played, fill=fill)
        return st, None

    def traj_end(self, timeout=0.5):
        st, p = self.request("TRAJ_END", timeout=timeout)
        return st, (parse_traj_short(p) if len(p) >= 10 else None)

    def traj_status(self, timeout=0.5):
        st, p = self.request("TRAJ_STATUS", timeout=timeout)
        if len(p) < 21:
            return st, None
        s_, fill, cap, dt, nxt, played, und, late = struct.unpack_from("<BBBHIIII", p, 0)
        d = dict(state=s_, fill=fill, capacity=cap, dt_ms=dt, next_index=nxt, played=played,
                 underruns=und, late_ticks=late)
        if len(p) >= 47:                                    # v0.15: chế độ + thống kê bám quỹ đạo
            mode, look, fb, emax, ej, fbn, vcap = struct.unpack_from("<BBBHBHH", p, 21)
            last = struct.unpack_from("<6h", p, 31)
            txf, = struct.unpack_from("<I", p, 43)
            d.update(mode=mode, look=look, fb_pct=fb, max_err_deg=emax / 100.0, max_err_joint=ej + 1,
                     fb_count=fbn, vcap_count=vcap, last_err_deg=[e / 100.0 for e in last], tx_fail=txf)
        return st, d

    # ---- chẩn đoán ----
    def link_diag(self, page: int, clear: bool = False, timeout: float = 0.5):
        """v0.24: LINK_DIAG trang 0 (đường truyền) hoặc 1 (nhịp quỹ đạo, tuổi vị trí). clear=True: MCU xoá bộ
        đếm của trang đó sau khi trả lời. Firmware cũ trả ERR_UNKNOWN -> (trạng thái, None)."""
        st, p = self.request("LINK_DIAG", bytes([page, 1 if clear else 0]), timeout=timeout)
        return st, (parse_link_diag(p) if st == "OK" else None)

    def diag(self):
        st, p = self.request("GET_DIAG")
        if st != "OK" or len(p) < 48:
            return st, None
        up, rc, wdg, hbf, nt = struct.unpack_from("<IBBBB", p, 0)
        vals = struct.unpack_from("<10I", p, 8)
        keys = ["heap_min", "can_busoff", "can_txdrop", "pc_crc_err", "pc_frames", "servo_timeouts",
                "servo_trims", "traj_underruns", "traj_late", "traj_txfail"]
        stacks = list(struct.unpack_from(f"<{nt}H", p, 48)) if len(p) >= 48 + 2 * nt else []
        _, names = self.request("GET_TASKS")
        names = names.decode(errors="replace").split(",") if names else []
        return st, dict(uptime_s=up / 1000.0, reset_cause=rc, watchdog=bool(wdg), hung_before_reset=hbf,
                        stacks=dict(zip(names, stacks)) if names else stacks, **dict(zip(keys, vals)))


def print_event(cmd, p):
    if cmd == EVT_TELEMETRY:
        t = parse_telemetry(p)
        js = " ".join(f"{j['deg']:8.2f}" for j in t["joints"])
        tr = t.get("traj")
        tj = f" | traj {TRAJ_STATE[tr['state']]} {tr['played']}/{tr['next_index']}" if tr else ""
        print(f"\r[{t['tick']:>8} ms] online={t['online']:08b} reached={t['reached']:06b} "
              f"J1-6: {js} | J7 {t['j7']:7.2f} | pwm {t['pwm']} | sys={t['sys']:02X}{tj}", end="")
    elif cmd == EVT_ZDT_STATUS:
        print(f"\n[ZDT] addr={p[0]} code={p[1]:02X} status={p[2]:02X}")
    elif cmd == EVT_ZDT_RESP:
        print(f"\n[ZDT RESP] addr={p[0]}: " + " ".join(f"{b:02X}" for b in p[1:]))
    elif cmd == EVT_HOME_SEQ:
        st, j, e = p[0], p[1], p[2]
        name = HOME_STATE[st] if st < len(HOME_STATE) else st
        err = HOME_ERR[e] if e < len(HOME_ERR) else e
        print(f"\n[HOME] {name}" + (f" J{j}" if j else "") + (f" lỗi={err}" if e else ""))
    elif cmd == EVT_SERVO_RESP:
        print(f"\n[SERVO] #{p.decode(errors='replace')}!")


def print_link_diag(link, clear=False):
    st0, d0 = link.link_diag(0, clear)
    st1, d1 = link.link_diag(1, clear)
    if d0 is None or d1 is None:
        print(f"LINK_DIAG: {st0}/{st1} (cần firmware >= v0.24)")
        return
    print(f"Thời gian chạy {d0['uptime_s']:.1f} s, baud {d0['baud']}")
    print("UART PC   :", " ".join(f"{k}={v}" for k, v in d0["pc_uart"].items()))
    print("Khung PC  :", " ".join(f"{k}={v}" for k, v in d0["pc_frame"].items()))
    print("UART servo:", " ".join(f"{k}={v}" for k, v in d0["servo_uart"].items()))
    print("CAN nhận  :", " ".join(f"{k}={v}" for k, v in d0["can"].items()))
    c = d1["cycle"]
    if c["n"]:
        print(f"Nhịp quỹ đạo (dt {d1['dt_ms']} ms, {c['n']} chu kỳ): min {c['min_us'] / 1000:.3f} ms, "
              f"trung bình {c['mean_us'] / 1000:.3f} ms, max {c['max_us'] / 1000:.3f} ms, lệch > 1 ms: {c['late']}, "
              f"thời gian làm việc max {c['work_max_us']} µs")
    else:
        print("Nhịp quỹ đạo: chưa có phiên nào")
    print("Tuổi vị trí (ms)        :", d1["pos_age_ms"])
    print("Khoảng đọc lớn nhất (ms):", d1["pos_gap_max_ms"])
    cc = d1["can_ctl"]
    print(f"CAN lệnh điều khiển: {cc['sent']} lệnh, trễ max {cc['lat_max_us']} µs, > 2 ms: {cc['late']}, "
          f"hàng đợi đỉnh {cc['txq_peak']}")
    print(f"Telemetry trên PC: nhận {link.tlm.received}, mất {link.tlm.lost}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                    help=f"mặc định {DEFAULT_BAUD} (firmware >= v0.24); firmware cũ: {LEGACY_BAUD}")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ping")
    sub.add_parser("diag")
    s = sub.add_parser("linkdiag"); s.add_argument("--clear", action="store_true", help="xoá bộ đếm sau khi đọc")
    sub.add_parser("state")
    sub.add_parser("monitor")
    s = sub.add_parser("enable"); s.add_argument("mask", type=lambda x: int(x, 0)); s.add_argument("en", type=int)
    s = sub.add_parser("stop");   s.add_argument("mask", type=lambda x: int(x, 0), nargs="?", default=0xFF)
    s = sub.add_parser("home");   s.add_argument("mask", type=lambda x: int(x, 0)); s.add_argument("mode", type=int)
    s = sub.add_parser("zero");   s.add_argument("mask", type=lambda x: int(x, 0))
    s = sub.add_parser("homeseq"); s.add_argument("action", choices=["start", "park", "abort"])
    s = sub.add_parser("clear");  s.add_argument("mask", type=lambda x: int(x, 0), nargs="?", default=0x3F)
    s = sub.add_parser("move")
    s.add_argument("--j", type=float, nargs=7, required=True, help="7 góc khớp (độ)")
    s.add_argument("--v", type=float, nargs=7, default=None, help="7 vận tốc (°/s)")
    s.add_argument("--a", type=float, nargs=6, default=None, help="6 gia tốc (°/s²)")
    s.add_argument("--mask", type=lambda x: int(x, 0), default=0x7F)
    s = sub.add_parser("movesync")
    s.add_argument("--j", type=float, nargs=7, required=True, help="7 góc khớp (độ)")
    s.add_argument("--pct", type=int, default=50, help="% tốc độ tối đa (1..100)")
    s.add_argument("--tmin", type=int, default=0, help="thời gian tối thiểu (ms)")
    s.add_argument("--mask", type=lambda x: int(x, 0), default=0x7F)
    s = sub.add_parser("servo");  s.add_argument("id", type=int); s.add_argument("pwm", type=int); s.add_argument("ms", type=int)
    s = sub.add_parser("zdtraw"); s.add_argument("addr", type=int); s.add_argument("hex", nargs="+")
    s = sub.add_parser("servoraw"); s.add_argument("text")
    a = ap.parse_args()

    link = RobotLink(a.port, a.baud)
    link.on_event = print_event
    time.sleep(0.1)

    if a.cmd == "ping":       print(link.ping())
    elif a.cmd == "linkdiag": print_link_diag(link, a.clear)
    elif a.cmd == "diag":
        st, d = link.diag()
        if d is None:
            print(st)
        else:
            rc = d["reset_cause"]
            print(f"Thời gian chạy : {d['uptime_s']:.1f} s")
            print(f"Reset lần trước: {RESET_CAUSE[rc] if rc < len(RESET_CAUSE) else rc}"
                  + (f" - task treo: {', '.join(n for i, n in enumerate(HB_NAMES) if d['hung_before_reset'] >> i & 1)}"
                     if d["hung_before_reset"] else ""))
            print(f"Watchdog       : {'đang chạy' if d['watchdog'] else 'tắt'}")
            print(f"Heap trống ít nhất: {d['heap_min']} byte")
            for k in ("can_busoff", "can_txdrop", "pc_crc_err", "pc_frames", "servo_timeouts", "servo_trims",
                      "traj_underruns", "traj_late", "traj_txfail"):
                print(f"  {k:<15} {d[k]}")
            print("Stack trống (word):", d["stacks"])
    elif a.cmd == "state":    print(link.state())
    elif a.cmd == "enable":   print(link.enable(a.mask, a.en))
    elif a.cmd == "stop":     print(link.stop(a.mask))
    elif a.cmd == "home":     print(link.home(a.mask, a.mode))
    elif a.cmd == "zero":     print(link.set_zero(a.mask))
    elif a.cmd == "homeseq":  print(link.home_seq(a.action))
    elif a.cmd == "clear":    print(link.clear_protect(a.mask))
    elif a.cmd == "move":     print(link.move_joints(a.j, a.v, a.a, a.mask))
    elif a.cmd == "movesync":
        st, t = link.move_sync(a.j, a.pct, a.tmin, a.mask)
        print(st, f"T = {t} ms" if t is not None else "")
    elif a.cmd == "servo":    print(link.servo_move(a.id, a.pwm, a.ms))
    elif a.cmd == "zdtraw":
        link.forward(0x01)
        print(link.zdt_raw(a.addr, bytes(int(h, 16) for h in a.hex)))
        time.sleep(0.3)
        link.forward(0x00)
    elif a.cmd == "servoraw":
        link.forward(0x02)
        print(link.servo_raw(a.text))
        time.sleep(0.3)
        link.forward(0x00)

    if a.cmd == "monitor" or a.cmd in ("move", "movesync", "home", "homeseq"):
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
