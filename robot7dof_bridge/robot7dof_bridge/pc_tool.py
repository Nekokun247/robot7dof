#!/usr/bin/env python3
"""
pc_tool.py - công cụ thử giao thức PC <-> STM32G474 của cánh tay robot 7 DOF.

Cài đặt:  pip install pyserial
Baud mặc định: DEFAULT_BAUD (460800 từ firmware v0.24; firmware cũ hơn dùng 921600: thêm --baud 921600).
Ví dụ:
  python pc_tool.py COM5 ping
  python pc_tool.py COM5 linkdiag                    # v0.24: lỗi UART/khung/CAN, nhịp quỹ đạo, tuổi vị trí
  python pc_tool.py COM5 cpu [--clear]               # v0.33: tải CPU của MCU từng task (đọc sau khi tắt launch cũng được)
  python pc_tool.py COM5 monitor                     # in telemetry + sự kiện
  python pc_tool.py COM5 enable 0x3F 1               # bật giữ trục J1..J6
  python pc_tool.py COM5 move --j 0 10 -5 0 0 0 0    # góc khớp (độ), J1..J7
  python pc_tool.py COM5 stop
  python pc_tool.py COM5 servo 1 1500 500            # gripper: 1500 us trong 500 ms
  python pc_tool.py COM5 zdtraw 1 36                 # gửi lệnh thô "01 36 6B" và xem phản hồi
  python pc_tool.py COM5 servoraw "#000PVER!"
"""
import argparse
import os
import struct
import sys
import threading
import time

import serial

if __package__:                                      # luôn lấy file CÙNG THƯ MỤC, không lẫn với bản đã cài cũ hơn
    from . import robot_const as rc
else:
    import robot_const as rc

DEFAULT_BAUD = rc.PC_UART_BAUD
LEGACY_BAUD = 921600         # firmware v0.23 trở về trước

CMD = rc.CMD                 # trả lời = CMD | 0x80 (gen_config.py bảo đảm mã < 0x40, không lẫn với sự kiện 0xC0..)
TRAJ_STATE = ["IDLE", "FILL", "RUN", "STARVED", "DONE", "ABORTED"]
RESET_CAUSE = ["?", "nguồn/BOR", "chân NRST", "phần mềm", "IWDG (task treo)", "WWDG", "low-power"]
HB_NAMES = ["servo", "poll", "tlm", "home", "traj"]       # bit trong "task treo" của GET_DIAG
# Gripper (firmware v0.18): 3 trạng thái lệnh + trạng thái nhận biết từ vị trí đọc về
GRIP_OPEN_US, GRIP_CLOSE_US, GRIP_NORMAL_US = rc.GRIP_OPEN_US, rc.GRIP_CLOSE_US, rc.GRIP_NORMAL_US
GRIP_CMDS = {"open": 0, "close": 1, "normal": 2}
GRIP_STATE = ["chưa rõ", "đang chạy", "mở", "đóng (không có vật)", "bình thường", "ĐANG KẸP VẬT",
              "đứng ở vị trí khác", "bị chặn"]
FAULT_TYPE = ["", "HardFault", "tràn stack", "hết heap", "configASSERT", "Error_Handler (HAL)"]
TRAJ_PT_FMT = "<7iH"                                       # 1 điểm: 7 x i32 (0.01°) + u16 gripper (0 = giữ)
TRAJ_PTS_PER_FRAME = 3
TRAJ_WIRE_MODE = 3                                         # traj.h
EVT_TELEMETRY, EVT_ZDT_RESP, EVT_SERVO_RESP, EVT_ZDT_STATUS, EVT_HOME_SEQ = (
    rc.EVT[k] for k in ("TELEMETRY", "ZDT_RESP", "SERVO_RESP", "ZDT_STATUS", "HOME_SEQ"))
HOME_STATE = ["IDLE", "DELAY", "HOMING", "OFFSET", "ZERO", "JOINT_DONE", "DONE", "FAILED", "ABORTED",
              "PARK_START", "PARK_MOVE", "PARK_DONE"]
HOME_ERR = ["", "OFFLINE", "TIMEOUT", "HOME_FAIL(9E)", "REJECTED(E2/EE)", "ZERO_FAIL", "NOT_HOMED", "BUSY",
            "NO_MOTION"]   # v0.25: motor không chạy sau lệnh (driver bỏ qua lệnh / kẹt)
STATUS = {0: "OK", 1: "ERR_LEN", 2: "ERR_PARAM", 3: "ERR_LIMIT", 4: "ERR_BUSY",
          5: "ERR_UNKNOWN", 6: "ERR_OFFLINE", 7: "ERR_HOMING", 8: "ERR_NOT_HOMED", 9: "ERR_ESTOP"}
# v0.29: trạng thái chuyển động. Thứ tự = MgState / MgReason / MgAct trong firmware/App/Inc/motion_gate.h
# (firmware/tests/check_config_sync.py đối chiếu số lượng).
MOTION_STATE = ["?", "chưa đủ 6 driver", "CHƯA HOMING", "đang homing", "đang về 0", "sẵn sàng", "đang chạy quỹ đạo"]
MOTION_REASON = ["", "đang chạy chuỗi homing / về 0", "đang chạy quỹ đạo", "driver không trả lời", "chưa đọc được chiều driver",
                 "CHƯA HOMING", "servo J7 không trả lời", "driver đã mất nguồn, gốc toạ độ không còn đúng", "đang hãm sau STOP",
                 "nút E-STOP đang nhả"]
MOTION_ACT = ["", "quỹ đạo", "di chuyển khớp", "homing", "về 0", "home từng driver", "đặt 0", "bật/tắt giữ trục",
              "lệnh thô driver", "servo J7"]
MR_NONE, MR_SEQ, MR_TRAJ, MR_OFFLINE, MR_DIR, MR_NOT_HOMED, MR_J7, MR_POWER_LOST, MR_STOPPING, MR_ESTOP = range(10)
MOTION_HINT = {MR_NOT_HOMED: "bật công tắc START hoặc gọi /robot/home", MR_OFFLINE: "kiểm tra nguồn và dây CAN",
               MR_DIR: "kiểm tra nguồn và dây CAN", MR_J7: "kiểm tra dây servo, chạy pc_tool linkdiag",
               MR_SEQ: "chờ chuỗi xong hoặc gửi STOP", MR_POWER_LOST: "kiểm tra nguồn driver rồi homing lại",
               MR_STOPPING: "tự hết sau chưa tới 1 s",
               MR_ESTOP: "nhấn nút trên robot để mở khoá"}


# v0.30: hộp đen. Thứ tự = RecReason trong firmware/App/Inc/monitor.h (check_config_sync.py đối chiếu)
REC_REASON = ["", "STOP khi đang chạy", "homing / về 0 huỷ quỹ đạo", "người dùng yêu cầu", "driver mất nguồn", "mất liên lạc PC",
              "driver báo kẹt", "driver im lặng > 0.5 s"]
REC_FAULT_MIN = 4                                          # từ đây trở đi là sự cố
REC_STATE = ["đang ghi", "vừa có sự kiện, đang ghi nốt 1 s", "ĐÃ ĐÓNG BĂNG"]
REC_ITEM_FMT = "<IHBB7h7h7BBBB"                            # RecItem (monitor.h)
REC_INFO_FMT = "<4BIIH4B"                                  # Mon_RecInfo (monitor.c)
REC_NO_CMD = -32768
TRAJ_REPORT_HEAD, TRAJ_REPORT_JOINT = "<BHBBIBB", "<4Hh2BH"     # Mon_BuildReport (monitor.c)


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


# v0.32: mất trả lời thì RobotLink gửi lại NGUYÊN khung đó (cùng SEQ). MCU >= v0.32 không thực thi lần hai mà gửi lại câu trả lời
# cũ; v0.24..v0.31 bỏ khung lặp trong im lặng, nên gửi lại vẫn an toàn nhưng chỉ cứu được khi chính LỆNH bị mất.
# MCU chỉ nhớ 32 khung và 1 s gần nhất (pc_frame.h PCF_DUP_N, PC_DUP_WINDOW_MS): gửi lại muộn hơn thì lệnh có thể chạy hai lần.
RETRY_FIRST_S = 0.1          # lần gửi lại đầu tiên (bình thường trả lời < 10 ms), các lần sau cách gấp đôi
RETRY_MIN_S = 0.03           # với lệnh có thời gian chờ ngắn (điểm quỹ đạo, STOP)
RETRY_WINDOW_S = 0.7
RETRY_FRAMES = 24


class ProtocolMismatchError(RuntimeError):
    """Gói trả lời không đúng bố cục mong đợi (vd. LINK_DIAG của firmware khác phiên bản)."""


def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    body = bytes([len(payload), cmd, seq & 0xFF]) + payload
    return b"\xAA\x55" + body + struct.pack("<H", crc16_ccitt(body))


def parse_telemetry(p: bytes) -> dict:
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
    if len(p) >= 84:                         # v0.18: gripper
        gs, gcmd = struct.unpack_from("<BH", p, 80)
        d.update(grip_state=gs, grip_cmd_us=gcmd)
        d.update(motion_state=p[83] & 0x0F, motion_block=p[83] >> 4)       # v0.29; firmware cũ gửi 0
    if len(p) >= 92:                         # v0.30: tuổi số đọc J1..J7 (ms, 255 = quá cũ / chưa có), ms từ điểm quỹ đạo gần nhất
        d.update(age_ms=list(p[84:91]), cmd_age_ms=p[91], rec_fault=bool(d["flags2"] & 4))
    return d


def fw_text(mn: int, pt: int) -> str:
    """Byte phiên bản trong MOTION_STATUS / LINK_DIAG: 2 bit cao = major, 6 bit thấp = minor (FW_VERSION_WIRE trong app_config.h)."""
    return f"{mn >> 6}.{mn & 63}.{pt}"


def joints_text(mask: int) -> str:
    """bit 0..6 = J1..J7"""
    return ", ".join(f"J{j + 1}" for j in range(7) if mask >> j & 1)


def reason_text(reason: int, joints: int = 0, hint: bool = True) -> str:
    """Câu tiếng Việt cho người dùng: vì sao, khớp nào, làm gì."""
    t = MOTION_REASON[reason] if reason < len(MOTION_REASON) else f"lý do {reason}"
    if joints and joints & 0x7F != 0x3F and reason != MR_J7:
        t += f" ({joints_text(joints)})"
    if hint and reason in MOTION_HINT:
        t += f": {MOTION_HINT[reason]}"
    return t


MOTION_STATUS_FMT = "<BBBI5B2BH3BIH2BI"                      # Motion_BuildStatus (firmware/App/Src/motion.c)


def parse_motion_status(p: bytes) -> dict:
    if len(p) != struct.calcsize(MOTION_STATUS_FMT) or p[0] != 1:
        raise ProtocolMismatchError(f"MOTION_STATUS: {len(p)} byte, bố cục {p[0] if p else '-'}")
    (_, mn, pt, up, st, homed, online, armed, unsup, br, bj, rn, ra, rr, rj, rt, sn, sr, sj, stt) = \
        struct.unpack(MOTION_STATUS_FMT, p)
    return dict(fw=fw_text(mn, pt), uptime_ms=up, state=st, homed=homed, online=online, mark_armed=armed, mark_unsup=unsup,
                block=br, block_joints=bj,
                reject=dict(n=rn, act=ra, reason=rr, joints=rj, age_ms=(up - rt) & 0xFFFFFFFF),
                stop=dict(n=sn, reason=sr, joints=sj, age_ms=(up - stt) & 0xFFFFFFFF))


def why_rejected(link, fresh_ms: int = 2000) -> str:
    """Sau khi MCU vừa từ chối một lệnh: ' (vì sao)' hoặc '' (firmware cũ, robot ảo, mất trả lời)."""
    try:
        st, m = link.motion_status(timeout=0.3)
    except Exception:                                        # noqa: BLE001 - chỉ để giải thích, không được làm hỏng luồng chính
        return ""
    if st != "OK" or not m or not m["reject"]["n"] or m["reject"]["age_ms"] > fresh_ms:
        return ""
    return f" ({reason_text(m['reject']['reason'], m['reject']['joints'])})"


def why_stopped(link, fresh_ms: int = 5000) -> str:
    """Sau khi phiên quỹ đạo bị huỷ trên MCU: ' (vì sao)' nếu chính firmware tự dừng, '' nếu không rõ."""
    try:
        st, m = link.motion_status(timeout=0.3)
    except Exception:                                        # noqa: BLE001
        return ""
    if st != "OK" or not m or not m["stop"]["n"] or m["stop"]["age_ms"] > fresh_ms:
        return ""
    return f" ({reason_text(m['stop']['reason'], m['stop']['joints'])})"


def link_stats(link) -> dict:
    """v0.32: số khung gửi lại tới lúc này (robot ảo: không có)."""
    return dict(getattr(link, "stats", None) or {})


def link_stats_text(link, before: dict) -> str:
    """', đường truyền: gửi lại 3 khung' nếu từ lúc before có mất gói, '' nếu không."""
    d = {k: v - before.get(k, 0) for k, v in link_stats(link).items()}
    if not d.get("resent"):
        return ""
    return f", đường truyền: gửi lại {d['resent']} khung" + (f", {d['lost']} lần quá hạn" if d.get("lost") else "")


def parse_traj_report(p: bytes) -> dict:
    """v0.30 TRAJ_REPORT: sai số bám của quỹ đạo gần nhất đã kết thúc (độ, ms). lag_ms None = chuyển động quá nhỏ để đo."""
    h, j = struct.calcsize(TRAJ_REPORT_HEAD), struct.calcsize(TRAJ_REPORT_JOINT)
    if len(p) != h + 6 * j or p[0] != 1:
        raise ProtocolMismatchError(f"TRAJ_REPORT: {len(p)} byte, bố cục {p[0] if p else '-'}")
    _, n, end, dt, dur, lag, fl = struct.unpack_from(TRAJ_REPORT_HEAD, p, 0)
    joints = []
    for k in range(6):
        cnt, raw, dev, rms, fin, own, gap, idx = struct.unpack_from(TRAJ_REPORT_JOINT, p, h + k * j)
        joints.append(dict(n=cnt, max_raw=raw / 100.0, max_dev=dev / 100.0, rms_dev=rms / 100.0, final_err=fin / 100.0,
                           lag_ms=own, gap_ms=gap, idx=idx))
    return dict(n=n, done=end == 4, dt_ms=dt, dur_ms=dur, lag_ms=lag if fl & 1 else None, lag_edge=bool(fl & 2),
                stall=bool(fl & 4), silent=bool(fl & 8), joints=joints)


def parse_rec_info(p: bytes) -> dict:
    if len(p) != struct.calcsize(REC_INFO_FMT) or p[0] != 1:
        raise ProtocolMismatchError(f"REC: {len(p)} byte, bố cục {p[0] if p else '-'}")
    _, st, why, joints, t, now, n, size, per, gen, missed = struct.unpack(REC_INFO_FMT, p)
    if size != struct.calcsize(REC_ITEM_FMT):
        raise ProtocolMismatchError(f"REC: bản ghi {size} byte, pc_tool chờ {struct.calcsize(REC_ITEM_FMT)}")
    return dict(state=st, reason=why, joints=joints, t_ms=t, now_ms=now, count=n, period_ms=per, gen=gen, missed=missed)


def parse_rec_item(p: bytes) -> dict:
    v = struct.unpack(REC_ITEM_FMT, p)
    return dict(t_ms=v[0], point=v[1], state=v[2] & 15, traj=v[2] >> 4, cmd_age=v[3],
                q_cmd=[None if x == REC_NO_CMD else x / 100.0 for x in v[4:11]], q_meas=[x / 100.0 for x in v[11:18]],
                age=list(v[18:25]), stall=v[25], online=v[26], grip_us=v[27] * 10)


def rec_reason_text(info: dict) -> str:
    r = info["reason"]
    t = REC_REASON[r] if r < len(REC_REASON) else f"lý do {r}"
    return t + (f" ({joints_text(info['joints'])})" if info["joints"] else "")


def write_rec_csv(path, info: dict, items) -> None:
    """t = 0 là lúc xảy ra sự cố. Góc: độ. age = tuổi của số đọc (ms): vị trí thật ứng với thời điểm t - age."""
    import csv
    with open(path, "w", newline="", encoding="utf-8") as f:
        f.write(f"# {rec_reason_text(info)}; t = 0 lúc MCU chạy {info['t_ms'] / 1000:.3f} s; {info['missed']} sự cố sau đó không ghi được\n")
        w = csv.writer(f)
        w.writerow(["t_ms", "point", "motion", "traj", "cmd_age_ms"] + [f"cmd{j}" for j in range(1, 8)] + [f"q{j}" for j in range(1, 8)]
                   + [f"age{j}" for j in range(1, 8)] + ["stall", "online", "grip_us"])
        for r in items:
            dt = (r["t_ms"] - info["t_ms"] + (1 << 31)) % (1 << 32) - (1 << 31)
            w.writerow([dt, r["point"], r["state"], TRAJ_STATE[r["traj"]] if r["traj"] < len(TRAJ_STATE) else r["traj"], r["cmd_age"]]
                       + ["" if x is None else x for x in r["q_cmd"]] + r["q_meas"] + r["age"]
                       + [f"{r['stall']:02X}", f"{r['online']:02X}", r["grip_us"]])


LINK_DIAG_LAYOUT = 1
CPU_ISR = ("ngắt CAN", "ngắt UART máy tính", "ngắt UART servo", "nhịp HAL 1 ms")     # thứ tự CPU_ISR_* trong cpu_load.h
_LD0_UART = ("ore", "fe", "ne", "pe", "dma", "rx_restarts", "rx_restart_fail", "rx_overflow", "rx_bad_event", "rx_bytes")
_LD0_FRAME = ("frames_ok", "crc_err", "len_err", "skipped_bytes", "stale", "dup_dropped", "txq_drop")
_LD0_SERVO = ("ore", "fe", "ne", "rx_restarts")
_LD0_CAN = ("rx_q_drop", "rx_fifo_lost")
_LD1_CYCLE = ("n", "min_us", "max_us", "mean_us", "late", "work_max_us")
_LD2_BATCH = ("n", "max_us", "mean_us", "late")
_LD3_REC = ("t_ms", "tx_id", "lec", "act", "tec", "rec", "code", "pend")
CAN_LEC = ["không lỗi", "stuff", "form", "ACK", "bit1", "bit0", "CRC", "không đổi"]
CAN_ACT = ["đồng bộ", "rảnh", "đang nhận", "đang phát"]


def describe_can_err(r):
    """v0.25.1: một bản ghi lỗi CAN (trang 3) -> chuỗi dễ đọc."""
    if r["tx_id"] == 0xFFFFFFFF:
        frame = "không có khung chờ phát"
    else:
        a, k = r["tx_id"] >> 8, r["tx_id"] & 0xFF
        dst = "broadcast" if a == 0 else f"driver {a}"
        frame = f"khung MCU ID 0x{r['tx_id']:03X} ({dst}, gói {k}, mã 0x{r['code']:02X})"
    return (f"t={r['t_ms']} ms, lỗi {CAN_LEC[r['lec'] & 7]}, MCU {CAN_ACT[r['act'] & 3]}, "
            f"TEC {r['tec']} REC {r['rec']}, {frame}, FIFO chờ {r['pend']:03b}")


ZDT_RESPONSE = ["None", "Receive", "Reached", "Both", "Other"]
RESP_RECEIVE = 1


def _done_text(st: int, sh: int) -> str:
    """Một lệnh (home: sh = 0, FD: sh = 4): MCU tự nhận biết hoàn thành có khớp với 9F của driver không."""
    if sh == 0:
        det, note, early, seen = st & 2, st & 4, st & 8, st & 1
    else:
        det, note, early, seen = st & 0x10, st & 0x20, st & 0x40, True
    if early:
        return "MCU kết luận TRƯỚC 9F (!)"
    if det:
        return "khớp với 9F" if note else "MCU tự nhận biết"
    if note:
        return "đã ở sẵn công tắc" if not seen else "có 9F nhưng MCU KHÔNG nhận biết được (!)"
    return "chưa có / chưa xong"


def response_verdict(drives):
    """v0.27: (mức, câu kết luận) về chế độ Response của 6 driver. Mức: ok / ready / wait / bad."""
    names = [f"J{i + 1}" for i in range(len(drives))]
    if any(d["resp"] is None for d in drives):
        miss = " ".join(n for n, d in zip(names, drives) if d["resp"] is None)
        return "wait", f"chưa đọc được Response của {miss} (đợi ~10 s lúc robot rảnh rồi chạy lại)"
    other = [n for n, d in zip(names, drives) if d["resp"] != RESP_RECEIVE]
    if any(d["done"] & 0x48 for d in drives):
        return "bad", "MCU kết luận xong TRƯỚC khi driver báo 9F: CHƯA được đổi Response, gửi lại kết quả này"
    if not other:
        return "ok", "cả 6 driver ở Receive: không còn khung 9F tự phát"
    # đối chiếu với driver CÒN gửi 9F: home (thấy cờ đang home + kết luận + 9F) và FD (kết luận + 9F)
    chk = [d["done"] & 0x37 == 0x37 for d in drives if d["resp"] in (2, 3)]
    if chk and all(chk) and all(d["resp"] in (1, 2, 3) for d in drives):
        return "ready", f"{' '.join(other)} còn gửi 9F (gây va chạm CAN). Đã đối chiếu đạt: CÓ THỂ đổi sang Receive"
    return "wait", f"{' '.join(other)} chưa ở Receive (có thể gây va chạm CAN). Hãy homing đủ 6 khớp rồi xem lại trước khi đổi"


_LD6_BUS = ("frames", "echo_bad", "reinit", "late")
_LD6_SERVO = ("reads_ok", "reads_miss", "lost_ms_max", "reply_max_us", "reply_mean_us", "miss_run", "lost_n",
              "resend", "moving_miss")
SERVO_NAMES = ("J7", "gripper")
SERVO_LOST_MISSES = 5                       # khớp app_config.h


def servo_verdict(d6):
    """v0.28: (mức ok/warn/bad, câu kết luận) về bus servo, từ LINK_DIAG trang 6."""
    dead = [n for n, s in zip(SERVO_NAMES, d6["servos"]) if s["miss_run"] >= SERVO_LOST_MISSES]
    if dead:
        who = " và ".join(dead)
        if not d6["echo_on"]:                      # mạch 1 dây của robot: khi MCU không phát, chân RX = dây DAT
            if not d6["rx_level"]:
                return "bad", f"{who} KHÔNG TRẢ LỜI và dây DAT đang bị giữ ở mức THẤP: chập dây, hoặc một servo / mạch 1 dây giữ dây"
            return "bad", (f"{who} KHÔNG TRẢ LỜI, dây DAT vẫn ở mức cao lúc rảnh. Đo điện áp ngay tại chân servo; rút từng servo để "
                           "xem servo còn lại có sống lại không; tắt / bật nguồn servo")
        if d6["reinit"] or d6["echo_bad"] > d6["frames"] // 2:
            lvl = "đang ở mức THẤP (chập, hoặc servo / mạch 1 dây giữ dây)" if not d6["rx_level"] else \
                  "ở mức cao (đứt dây TX/RX, hoặc servo giữ dây ở mức cao)"
            return "bad", f"{who} KHÔNG TRẢ LỜI và MCU không thấy khung của chính mình: lỗi ở DÂY BUS / mạch 1 dây, chân RX {lvl}"
        return "bad", (f"{who} KHÔNG TRẢ LỜI trong khi MCU vẫn phát và nghe lại đúng khung của mình: lỗi nằm SAU MCU "
                       "(servo tự treo, nguồn servo, hoặc dây từ mạch 1 dây tới servo). Đo nguồn servo; tắt / bật nguồn servo để thử")
    lost = [f"{n} {s['lost_n']} lần (dài nhất {s['lost_ms_max'] / 1000:.1f} s)" for n, s in zip(SERVO_NAMES, d6["servos"]) if s["lost_n"]]
    if lost:
        return "warn", "đang trả lời, nhưng đã từng mất liên lạc: " + ", ".join(lost)
    return "ok", "cả hai servo trả lời bình thường"


def parse_link_diag(p: bytes) -> dict:
    """v0.24 LINK_DIAG (0x2B). Trang 0: đường truyền (90 byte). Trang 1: nhịp quỹ đạo + tuổi vị trí (70 byte).
    v0.25 trang 2: bus CAN, lô lệnh quỹ đạo, driver tự gửi vị trí (42 byte).
    v0.25.1 trang 3: nhật ký lỗi giao thức CAN ghi trong ngắt (56 byte).
    v0.26 trang 4: lập lịch bus CAN, MCU là bên khởi xướng duy nhất (52 byte).
    v0.27 trang 5: Response của 6 driver + đối chiếu bộ nhận biết hoàn thành (30 byte).
    v0.28 trang 6: sức khoẻ bus servo J7 + gripper (80 byte; v0.28.0: 72).
    v0.32 trang 7: độ bền. v0.33 trang 8 / 9 / 10: tải CPU (%) toàn bộ / lúc chạy quỹ đạo nạp trước / lúc trực tuyến.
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
    elif page == 7:
        if len(p) != 32:
            raise ProtocolMismatchError(f"LINK_DIAG trang 7: {len(p)} byte, cần 32")
        mn, pt, rep, n, last, mx, drop, retry = struct.unpack_from("<BB6I", p, 6)
        d.update(fw=fw_text(mn, pt), replayed=rep, stop=dict(n=n, last_us=last, max_us=mx, dropped=drop, retry=retry))
    elif page == 6:
        if len(p) not in (72, 80):
            raise ProtocolMismatchError(f"LINK_DIAG trang 6: {len(p)} byte, cần 80")
        fmt, step = ("<5I4H", 28) if len(p) == 80 else ("<5I2H", 24)
        d.update(zip(_LD6_BUS, struct.unpack_from("<4I", p, 6)))
        d["rx_level"], d["echo_on"] = p[22], p[23]
        d["servos"] = [dict(zip(_LD6_SERVO, struct.unpack_from(fmt, p, 24 + step * k) + (0, 0))) for k in range(2)]
    elif page == 5:
        if len(p) != 30:
            raise ProtocolMismatchError(f"LINK_DIAG trang 5: {len(p)} byte, cần 30")
        d["drives"] = []
        for k in range(6):
            r, st, win = struct.unpack_from("<BBH", p, 6 + 4 * k)
            ok = r != 0xFF
            d["drives"].append(dict(resp=r if ok else None, done=st, inpos_deg=win / 10.0 if ok else None))
    elif page == 4:
        if len(p) != 52:
            raise ProtocolMismatchError(f"LINK_DIAG trang 4: {len(p)} byte, cần 52")
        v = struct.unpack_from("<8I", p, 6)
        ua, uc = struct.unpack_from("<BB", p, 38)
        pb = struct.unpack_from("<3I", p, 40)
        d.update(defer_n=v[0], defer_max_us=v[1], timeout_read=v[2], timeout_ctl=v[3],
                 reply_n=v[4], reply_max_us=v[5], reply_mean_us=v[6],
                 unsol_n=v[7], unsol_addr=ua, unsol_code=uc,
                 pb_cycles=pb[0], pb_reads=pb[1], pb_drop=pb[2])
    elif page == 3:
        if len(p) != 56:
            raise ProtocolMismatchError(f"LINK_DIAG trang 3: {len(p)} byte, cần 56")
        patch, have_first, irq = struct.unpack_from("<BBI", p, 6)
        lec = struct.unpack_from("<8H", p, 12)
        recs = [dict(zip(_LD3_REC, struct.unpack_from("<IIBBBBBB", p, 28 + 14 * k))) for k in range(2)]
        d.update(fw_patch=patch, irq_total=irq, lec_count=dict(zip(CAN_LEC, lec)),
                 first=recs[0] if have_first else None, last=recs[1] if have_first else None)
    elif page == 2:
        if len(p) != 42:
            raise ProtocolMismatchError(f"LINK_DIAG trang 2: {len(p)} byte, cần 42")
        b = struct.unpack_from("<4I", p, 6)
        mask, sends = struct.unpack_from("<BI", p, 23)          # byte 22, 28: chu kỳ đặt, số lần tự tắt (chỉ firmware < v0.33)
        err, tec, rec, tecm, recm, psr, boff = struct.unpack_from("<IBBBBBI", p, 29)
        d.update(batch=dict(zip(_LD2_BATCH, b)),
                 auto=dict(alive_mask=mask, sends=sends),
                 can_bus=dict(err_total=err, tec=tec, rec=rec, tec_max=tecm, rec_max=recm,
                              warning=bool(psr & 1), passive=bool(psr & 2), busoff_seen=bool(psr & 4),
                              busoff_total=boff))
    elif page in (8, 9, 10):
        try:
            win, busy, peak, dbg, ni = struct.unpack_from("<IHHBB", p, 6)
            isr = struct.unpack_from(f"<{ni}H", p, 16)
            nt = p[16 + 2 * ni]
            v = struct.unpack_from(f"<{nt + 1}H", p, 17 + 2 * ni)
        except (struct.error, IndexError):
            raise ProtocolMismatchError(f"LINK_DIAG trang {page}: {len(p)} byte") from None
        if ni != len(CPU_ISR) or len(p) != 19 + 2 * (ni + nt):
            raise ProtocolMismatchError(f"LINK_DIAG trang {page}: {len(p)} byte, {ni} nhóm ngắt, {nt} task")
        d.update(window_s=win / 1000.0, busy=busy / 100.0, peak=peak / 100.0, debug=bool(dbg),
                 isr=dict(zip(CPU_ISR, (x / 100.0 for x in isr))), tasks=[x / 100.0 for x in v[:nt]], other=v[nt] / 100.0)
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
        self.seq = os.urandom(1)[0]              # v0.32: chương trình chạy lại ngay không trùng SEQ với lần trước (MCU nhớ 1 s)
        self.stats = dict(resent=0, recovered=0, lost=0)   # v0.32: khung gửi lại; lệnh được cứu; lệnh vẫn không có trả lời
        self._n_tx = 0                           # số khung đã ghi ra cổng
        self.tlm = TelemetryCounter()            # v0.24: số gói telemetry nhận / mất
        self.replies = {}
        self.cv = threading.Condition()
        self._wlock = threading.Lock()          # khoá ghi cổng + cấp số SEQ
        self._waiting = {}                      # SEQ của các request đang chờ trả lời -> mã trả lời mong đợi
        self.on_event = None
        self._run = True
        self._rx = threading.Thread(target=self._reader, daemon=True)
        self._rx.start()

    def close(self):
        self._run = False
        if self._rx is not threading.current_thread():
            self._rx.join(0.5)               # luồng đọc thoát trong một lần chờ (0.05 s); đóng cổng khi nó còn đọc -> Bad file descriptor
        try:
            self.ser.close()
        except Exception:
            pass

    # ------------------------------------------------------------ nhận
    def _reader(self):
        buf = bytearray()
        while self._run:
            # Chờ byte ĐẦU TIÊN rồi lấy hết phần đã tới. read(256) đợi đủ 256 byte hoặc hết 50 ms mới trả về, nên mọi trả lời bị
            # giữ lại tới ~48 ms: trực tuyến 10 ms chỉ gửi được 62 điểm/s, robot chạy 30 ms rồi khựng 18 ms (23/12/2026)
            buf += self.ser.read(max(1, self.ser.in_waiting))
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
                        if self._waiting.get(seq) == cmd and payload:
                            self.replies[seq] = (cmd, payload)
                            self.cv.notify_all()
                        # không ai chờ: câu trả lời thứ hai của một lệnh đã gửi lại, bỏ qua
                else:
                    if cmd == EVT_TELEMETRY:
                        self.tlm.update(seq)
                    if self.on_event:
                        self.on_event(cmd, payload)

    # ------------------------------------------------------------ gửi
    def _send(self, name: str, payload: bytes) -> tuple:
        with self._wlock:
            self.seq = (self.seq + 1) & 0xFF
            seq = self.seq
            with self.cv:
                self.replies.pop(seq, None)
                self._waiting[seq] = CMD[name] | 0x80
            frame = build_frame(CMD[name], seq, payload)
            self.ser.write(frame)
            self._n_tx += 1
            return seq, frame, self._n_tx

    def _resend(self, frame: bytes, n0: int) -> bool:
        """Gửi lại nguyên khung nếu MCU chắc chắn còn nhớ nó. n0: số thứ tự khung lúc gửi lần đầu."""
        with self._wlock:
            if self._n_tx - n0 >= RETRY_FRAMES:
                return False
            self.ser.write(frame)
            self._n_tx += 1
            self.stats["resent"] += 1
        return True

    def request(self, name: str, payload: bytes = b"", timeout: float = 0.5):
        """Gửi lệnh và CHỜ trả lời, tự gửi lại khi mất gói (v0.32). Trả về (trạng thái, dữ liệu)."""
        t0 = time.perf_counter()
        seq, frame, n0 = self._send(name, payload)
        gap = min(RETRY_FIRST_S, max(RETRY_MIN_S, timeout / 5.0))
        t_next, again = t0 + gap, 0
        try:
            while True:
                with self.cv:
                    while seq not in self.replies:
                        now = time.perf_counter()
                        if now >= t0 + timeout:
                            self.stats["lost"] += 1
                            raise TimeoutError(f"{name}: không có phản hồi")
                        if now >= t_next:
                            break
                        self.cv.wait(min(t_next, t0 + timeout) - now)
                    if seq in self.replies:
                        cmd, p = self.replies.pop(seq)
                        self.stats["recovered"] += again > 0
                        break
                # ngoài khoá cv: ghi cổng có thể chậm, luồng đọc vẫn phải chạy
                gap *= 2
                t_next += gap
                if t_next > t0 + RETRY_WINDOW_S or not self._resend(frame, n0):
                    t_next = float("inf")                    # MCU có thể đã quên khung này: chỉ còn chờ
                else:
                    again += 1
        finally:
            with self.cv:
                self._waiting.pop(seq, None)
        status = STATUS.get(p[0], hex(p[0]))
        return status, p[1:]

    # ------------------------------------------------------------ lệnh
    def ping(self):
        st, p = self.request("PING")
        if st != "OK":
            return st, None
        drv = struct.unpack_from("<6H", p, 2)
        return st, dict(fw=f"{p[0]}.{p[1]}", drivers=[v if v else None for v in drv])   # giá trị FW_Ver thô của lệnh 0x1F
    def state(self):
        st, p = self.request("GET_STATE")
        return st, parse_telemetry(p) if st == "OK" else None
    def telemetry(self, ms):            return self.request("SET_TELEMETRY", struct.pack("<H", ms))
    def enable(self, mask, en):         return self.request("ENABLE", bytes([mask, 1 if en else 0]))
    def stop(self, mask=0xFF, tries=3):
        """STOP lặp lại vô hại, nên thử tới khi MCU xác nhận (v0.32). Hết lượt: báo TimeoutError như trước."""
        for k in range(tries):
            try:
                r = self.request("STOP", bytes([mask]), timeout=0.15 if k < tries - 1 else 0.5)
            except TimeoutError:
                if k == tries - 1:
                    raise
                continue
            if r[0] != "ERR_BUSY":                       # hàng đợi servo đầy: J1-J6 đã nhận, J7 / gripper thì chưa
                break
            time.sleep(0.02)
        return r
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

    def servo_move(self, sid, pwm, t_ms): return self.request("SERVO_MOVE", struct.pack("<BHH", sid, pwm, t_ms))
    def servo_torque(self, sid, on):      return self.request("SERVO_TORQUE", bytes([sid, 1 if on else 0]))

    def gripper(self, state, t_ms=0):
        """state: 'open' / 'close' / 'normal' hoặc 0 / 1 / 2 (firmware >= v0.18). t_ms = 0: mặc định 400 ms."""
        k = GRIP_CMDS[state] if isinstance(state, str) else int(state)
        return self.request("GRIPPER", bytes([k]) + (struct.pack("<H", t_ms) if t_ms else b""))
    # ---- v0.19: cấu hình servo khi đang chạy (không lưu flash, mất khi reset) + thống kê bus ----
    SERVO_CFG_KEYS = ("period_ms", "lead_ms", "t_ms", "trim_mask", "trim_tol_us", "trim_max_us", "flags")

    def servo_cfg(self, **changes):
        """Không tham số: chỉ đọc. Có tham số (tên trong SERVO_CFG_KEYS, thêm echo=0/1, learn=0/1):
        đọc cấu hình hiện tại, sửa các mục được nêu rồi ghi lại. Trả (trạng thái, dict)."""
        st, p = self.request("SERVO_CFG")
        if st != "OK" or len(p) < 43:
            return st, None
        cur = dict(zip(self.SERVO_CFG_KEYS, struct.unpack_from("<HHHBBBB", p, 0)))
        if changes:
            if "echo" in changes:
                cur["flags"] = (cur["flags"] & ~1) | (1 if changes.pop("echo") else 0)
            if "learn" in changes:
                cur["flags"] = (cur["flags"] & ~2) | (2 if changes.pop("learn") else 0)
            for k, v in changes.items():
                if v is not None:
                    cur[k] = int(v)
            st, p = self.request("SERVO_CFG", struct.pack("<HHHBBBB", *[cur[k] for k in self.SERVO_CFG_KEYS]))
            if st != "OK" or len(p) < 43:
                return st, None
        d = dict(zip(self.SERVO_CFG_KEYS, struct.unpack_from("<HHHBBBB", p, 0)))
        d.update(zip(("echo_ok", "echo_bad", "resend", "trims", "trim_blocked", "read_timeouts", "uart_err"),
                     struct.unpack_from("<7I", p, 10)))
        d["echo_on"] = p[38]
        b = struct.unpack_from("<4b", p, 39)
        d["bias_us"] = dict(j7_down=b[0], j7_up=b[1], grip_down=b[2], grip_up=b[3])
        return st, d

    # ---- v0.20: nhật ký sự kiện servo (mất liên lạc, trả lời lại, tự gửi lại lệnh, không bám lệnh...) ----
    SERVO_EVT = {1: "MẤT LIÊN LẠC", 2: "TRẢ LỜI LẠI", 3: "TỰ GỬI LẠI LỆNH CUỐI", 4: "KHÔNG BÁM LỆNH",
                 5: "BỊ CHẶN SAU KHI CHẠY", 6: "LỆNH HỎNG (đã gửi lại vẫn hỏng)", 7: "MẠCH KHÔNG CÓ ECHO",
                 8: "KHỞI TẠO LẠI USART2", 9: "SERVO CHẾT", 10: "SỐNG LẠI, KHÔNG TỰ CHẠY VỀ LỆNH CŨ",
                 11: "KHÔNG NHÚC NHÍCH, GỬI LẠI"}

    def servo_log(self, clear=False):
        """Trả (now_ms, tổng số sự kiện đã ghi, [(t_ms, id, loại, a, b), ...] từ cũ tới mới) hoặc None."""
        out, frm, now, total = [], 0, 0, 0
        while True:
            st, p = self.request("SERVO_LOG", bytes([frm]))
            if st != "OK" or len(p) < 6:
                return None
            now, total, n = struct.unpack_from("<IBB", p, 0)
            for i in range(n):
                out.append(struct.unpack_from("<IBBhh", p, 6 + 10 * i))
            if n < 8:
                break
            frm += n
        if clear:
            self.request("SERVO_LOG", bytes([0, 1]))
        return now, total, out

    def zdt_raw(self, addr, data: bytes): return self.request("ZDT_RAW", bytes([addr]) + data)
    def servo_raw(self, s: str):          return self.request("SERVO_RAW", s.encode("ascii"))

    # ---- quỹ đạo có bộ đệm trên MCU (firmware >= v0.14) ----
    def traj_begin(self, dt_ms=20, prefill=5, smooth=0, lead_pct=0):
        """Mở phiên, ngay sau stream_setup. smooth, lead_pct (firmware >= v0.31): làm mượt 0..4 và gửi đích trước 0..120 %, xem
        traj_shape.h. Bố cục gói giữ như từ v0.15 để chạy được với firmware cũ: byte 3 = chế độ phát F1/FC, cách duy nhất từ v0.33."""
        pay = struct.pack("<HBHBBB", dt_ms, prefill, 0, TRAJ_WIRE_MODE, 0, 0)
        if smooth or lead_pct:
            pay += bytes([int(smooth), int(lead_pct)])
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
        if len(p) >= 47:                                    # byte 21..42: số của các cách phát đã bỏ ở v0.33 (sai số bám: traj_report)
            d["tx_fail"], = struct.unpack_from("<I", p, 43)
        return st, d

    # ---- chẩn đoán ----
    def link_diag(self, page: int, clear: bool = False, timeout: float = 0.5):
        """v0.24: LINK_DIAG trang 0 (đường truyền) hoặc 1 (nhịp quỹ đạo, tuổi vị trí). clear=True: MCU xoá bộ
        đếm của trang đó sau khi trả lời. Firmware cũ trả ERR_UNKNOWN -> (trạng thái, None)."""
        st, p = self.request("LINK_DIAG", bytes([page, 1 if clear else 0]), timeout=timeout)
        return st, (parse_link_diag(p) if st == "OK" else None)

    def motion_status(self, timeout: float = 0.5):
        """v0.29 MOTION_STATUS (0x2D). Firmware cũ: ("ERR_UNKNOWN", None)."""
        st, p = self.request("MOTION_STATUS", timeout=timeout)
        return st, (parse_motion_status(p) if st == "OK" else None)

    def traj_report(self, timeout: float = 0.5):
        """v0.30 TRAJ_REPORT (0x2E). ("ERR_PARAM", None): chưa có quỹ đạo nào; ("ERR_UNKNOWN", None): firmware cũ."""
        st, p = self.request("TRAJ_REPORT", timeout=timeout)
        return st, (parse_traj_report(p) if st == "OK" else None)

    def rec_info(self, op: int = 0, timeout: float = 0.5):
        """v0.30 hộp đen: op 0 = đọc thông tin, 2 = xoá và ghi tiếp, 3 = đóng băng ngay."""
        st, p = self.request("REC", bytes([op]), timeout=timeout)
        return st, (parse_rec_info(p) if st == "OK" else None)

    def rec_download(self, retries: int = 5):
        """Tải hộp đen đang đóng băng (~130 lần hỏi, < 1 s). Trả về (thông tin, [bản ghi cũ -> mới])."""
        st, info = self.rec_info()
        if info is None:
            raise RuntimeError(f"REC: {st}" + (" (cần firmware >= v0.30)" if st == "ERR_UNKNOWN" else ""))
        if info["state"] != 2:
            raise RuntimeError(f"hộp đen chưa đóng băng ({REC_STATE[info['state']]})")
        items, size, fails = [], struct.calcsize(REC_ITEM_FMT), 0
        while len(items) < info["count"]:
            try:
                st, p = self.request("REC", struct.pack("<BH", 1, len(items)), timeout=0.2)
            except TimeoutError:
                fails += 1
                if fails > retries:
                    raise
                continue
            if st != "OK" or len(p) < 3 or p[2] != info["gen"] or len(p) == 3:
                raise RuntimeError("hộp đen đã bị ghi lại trong lúc tải")
            if struct.unpack_from("<H", p, 0)[0] != len(items) or (len(p) - 3) % size:
                raise ProtocolMismatchError("REC: trả lời không khớp chỗ đang đọc")
            items += [parse_rec_item(p[k:k + size]) for k in range(3, len(p), size)]
        return info, items

    def diag(self):
        st, p = self.request("GET_DIAG")
        if st != "OK" or len(p) < 48:
            return st, None
        up, rc, wdg, hbf, nt = struct.unpack_from("<IBBBB", p, 0)
        vals = struct.unpack_from("<10I", p, 8)
        keys = ["heap_min", "can_busoff", "can_txdrop", "pc_crc_err", "pc_frames", "servo_timeouts",
                "servo_trims", "traj_underruns", "traj_late", "traj_txfail"]
        stacks = list(struct.unpack_from(f"<{nt}H", p, 48)) if len(p) >= 48 + 2 * nt else []
        fault = None
        o = 48 + 2 * nt
        if len(p) >= o + 17:                                  # v0.18: lỗi nghiêm trọng trước lần reset
            ft, pc, cfsr, lr = struct.unpack_from("<BIII", p, o)
            nm = p[o + 13:o + 17].split(b"\0")[0].decode(errors="replace")
            if ft:
                fault = dict(type=ft, name=FAULT_TYPE[ft] if ft < len(FAULT_TYPE) else str(ft),
                             pc=pc, cfsr=cfsr, lr=lr, where=nm)
        _, names = self.request("GET_TASKS")
        names = names.decode(errors="replace").split(",") if names else []
        return st, dict(uptime_s=up / 1000.0, reset_cause=rc, watchdog=bool(wdg), hung_before_reset=hbf,
                        stacks=dict(zip(names, stacks)) if names else stacks, fault=fault, **dict(zip(keys, vals)))


def print_reply_event(cmd, p):
    """Như print_event nhưng bỏ telemetry: lệnh in kết quả một lần không bị telemetry của node ROS / GUI đè lên."""
    if cmd != EVT_TELEMETRY:
        print_event(cmd, p)


def print_event(cmd, p):
    if cmd == EVT_TELEMETRY:
        t = parse_telemetry(p)
        js = " ".join(f"{j['deg']:8.2f}" for j in t["joints"])
        tr = t.get("traj")
        tj = f" | traj {TRAJ_STATE[tr['state']]} {tr['played']}/{tr['next_index']}" if tr else ""
        print(f"\r[{t['tick']:>8} ms] online={t['online']:08b} reached={t['reached']:06b} "
              f"J1-6: {js} | J7 {t['j7']:7.2f} | pwm {t['pwm']} | sys={t['sys']:02X}{tj}"
              + (f" | gripper: {GRIP_STATE[t['grip_state']] if t['grip_state'] < len(GRIP_STATE) else t['grip_state']}" if 'grip_state' in t else ""), end="")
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
    st2, d2 = link.link_diag(2, clear)
    if d2 is None:
        print(f"LINK_DIAG trang 2: {st2} (cần firmware >= v0.25)")
    else:
        b = d2["batch"]
        if b["n"]:
            print(f"Lô lệnh quỹ đạo ({b['n']} lô): trễ max {b['max_us']} µs, trung bình {b['mean_us']} µs, "
                  f"trễ > ngưỡng (2.5 ms): {b['late']}")
        else:
            print("Lô lệnh quỹ đạo: chưa có")
        au = d2["auto"]
        alive = [f"J{j + 1}" for j in range(6) if au["alive_mask"] >> j & 1]
        if alive:
            print(f"CẢNH BÁO: driver {' '.join(alive)} đang tự gửi vị trí (va chạm CAN); MCU đã gửi {au['sends']} lệnh tắt")
        cb = d2["can_bus"]
        print(f"Bus CAN: lỗi giao thức {cb['err_total']}, TEC {cb['tec']} (max {cb['tec_max']}), "
              f"REC {cb['rec']} (max {cb['rec_max']}), warning {int(cb['warning'])}, passive {int(cb['passive'])}, "
              f"bus-off {cb['busoff_total']}")
    st4, d4 = link.link_diag(4, clear)
    if d4 is not None:
        print(f"Lập lịch CAN: chờ khoá {d4['defer_n']} lần (max {d4['defer_max_us']} µs), "
              f"hết giờ chờ trả lời: đọc {d4['timeout_read']} / điều khiển {d4['timeout_ctl']}")
        print(f"  trả lời {d4['reply_n']}: trễ max {d4['reply_max_us']} µs, trung bình {d4['reply_mean_us']} µs; "
              f"khung driver tự phát {d4['unsol_n']}"
              + (f" (gần nhất: driver {d4['unsol_addr']}, mã 0x{d4['unsol_code']:02X})" if d4['unsol_n'] else ""))
        print(f"  đọc sau lô: {d4['pb_cycles']} nhịp, {d4['pb_reads']} lệnh đọc, bỏ dở {d4['pb_drop']}")
    st7, d7 = link.link_diag(7, clear)            # v0.32
    if d7 is not None:
        s = d7["stop"]
        print(f"Độ bền    : firmware {d7['fw']}; MCU phát lại {d7['replayed']} câu trả lời (khung bị mất, PC đã gửi lại)")
        print(f"  STOP    : {s['n']} lần, tới bus CAN lâu nhất {s['max_us'] / 1000:.1f} ms (lần cuối {s['last_us'] / 1000:.1f} ms), "
              f"bỏ {s['dropped']} lệnh cũ, thử lại {s['retry']} lần")
    st6, d6 = link.link_diag(6, clear)            # v0.28
    if d6 is not None:
        print(f"Bus servo : {d6['frames']} khung, mất/sai echo {d6['echo_bad']}, khởi tạo lại USART2 {d6['reinit']} lần, "
              f"trả lời muộn {d6['late']}, chân RX mức {'cao' if d6['rx_level'] else 'THẤP'}")
        for n, s in zip(SERVO_NAMES, d6["servos"]):
            print(f"  {n:<8}: đọc được {s['reads_ok']}, không trả lời {s['reads_miss']} (liên tiếp {s['miss_run']}), "
                  f"mất liên lạc {s['lost_n']} lần (dài nhất {s['lost_ms_max'] / 1000:.1f} s), "
                  f"trả lời max {s['reply_max_us']} µs, trung bình {s['reply_mean_us']} µs; "
                  f"im lặng khi đang chạy {s['moving_miss']}, gửi lại vì không nhúc nhích {s['resend']}")
        print("  ->", servo_verdict(d6)[1])
    st5, d5 = link.link_diag(5, clear)            # v0.27; firmware cũ trả ERR_PARAM
    if d5 is not None:
        print("Driver (Response, cửa sổ tới đích, nhận biết hoàn thành):")
        for i, r in enumerate(d5["drives"]):
            nm = "?" if r["resp"] is None else ZDT_RESPONSE[r["resp"]]
            win = "" if r["inpos_deg"] is None else f"{r['inpos_deg']:.1f}°"
            print(f"  J{i + 1}: {nm:<8} {win:<5} home: {_done_text(r['done'], 0)}; FD: {_done_text(r['done'], 4)}")
        print("  ->", response_verdict(d5["drives"])[1])
    st3, d3 = link.link_diag(3, clear)
    if d3 is not None:
        if d3["irq_total"] == 0:
            print("Nhật ký lỗi CAN: không có lỗi")
        else:
            cnt = ", ".join(f"{k} {v}" for k, v in d3["lec_count"].items() if v)
            print(f"Nhật ký lỗi CAN: {d3['irq_total']} lỗi ({cnt})")
            print("  đầu tiên :", describe_can_err(d3["first"]))
            print("  gần nhất :", describe_can_err(d3["last"]))
    print(f"Telemetry trên PC: nhận {link.tlm.received}, mất {link.tlm.lost}")


CPU_SCOPE = {8: "toàn bộ", 9: "nạp trước", 10: "trực tuyến"}


def cpu_text(pages: dict, names) -> list:
    """Bảng tải CPU, mỗi cột một loại phiên; pages = {trang: kết quả parse_link_diag}. Cột nào chưa có dữ liệu thì bỏ."""
    cols = [(CPU_SCOPE[k], d) for k, d in sorted(pages.items()) if d["window_s"] > 0]
    if not cols:
        return ["Tải CPU: chưa có dữ liệu"]
    val = {}
    for c, (_, d) in enumerate(cols):
        for i, v in enumerate(d["tasks"]):
            val.setdefault(names[i] if i < len(names) else f"task {i}", [0.0] * len(cols))[c] = v
        for n, v in [*d["isr"].items(), ("khác", d["other"])]:
            val.setdefault(n, [0.0] * len(cols))[c] = v

    def row(name, xs, f="{:.2f}"):
        return f"  {name:<22}" + "".join(f"{f.format(x):>13}" for x in xs)
    out = ["Tải CPU của MCU (%)" + ("  [build Debug: chậm hơn Release]" if cols[0][1]["debug"] else ""),
           f"  {'':<22}" + "".join(f"{n:>13}" for n, _ in cols),
           row("đo trong (s)", [d["window_s"] for _, d in cols], "{:.0f}"),
           row("TRUNG BÌNH", [d["busy"] for _, d in cols]), row("đoạn 100 ms nặng nhất", [d["peak"] for _, d in cols])]
    return out + [row(n, xs) for n, xs in sorted(val.items(), key=lambda r: -max(r[1]))]


def print_cpu(link, clear=False):
    pages = {}
    for k in CPU_SCOPE:
        st, d = link.link_diag(k, clear)
        if d is None:
            print(f"LINK_DIAG trang {k}: {st} (cần firmware >= v0.33)")
            return
        pages[k] = d
    _, nm = link.request("GET_TASKS")
    print("\n".join(cpu_text(pages, nm.decode(errors="replace").split(","))))


def print_motion(link):
    st, m = link.motion_status()
    if m is None:
        print(st, "(cần firmware >= v0.29)" if st == "ERR_UNKNOWN" else "")
        return
    print(f"Firmware {m['fw']}, chạy {m['uptime_ms'] / 1000:.1f} s")
    print(f"Trạng thái : {MOTION_STATE[m['state']] if m['state'] < len(MOTION_STATE) else m['state']}")
    print("Quỹ đạo    : " + ("chạy được" if not m["block"] else "CHƯA chạy được, " + reason_text(m["block"], m["block_joints"])))
    print(f"Đã homing  : {joints_text(m['homed']) or '-'}")
    print(f"Cờ báo mất nguồn driver: đã đặt {joints_text(m['mark_armed']) or '-'}"
          + (f"; driver KHÔNG hỗ trợ: {joints_text(m['mark_unsup'])}" if m["mark_unsup"] else ""))
    r, s = m["reject"], m["stop"]
    if r["n"]:
        act = MOTION_ACT[r["act"]] if r["act"] < len(MOTION_ACT) else r["act"]
        print(f"Từ chối    : {r['n']} lần; gần nhất {r['age_ms'] / 1000:.1f} s trước, lệnh {act}: "
              f"{reason_text(r['reason'], r['joints'], hint=False)}")
    if s["n"]:
        print(f"Tự dừng    : {s['n']} lần; gần nhất {s['age_ms'] / 1000:.1f} s trước: "
              f"{reason_text(s['reason'], s['joints'], hint=False)}")


def print_track(link):
    st, r = link.traj_report()
    if r is None:
        print({"ERR_UNKNOWN": "cần firmware >= v0.30", "ERR_PARAM": "chưa có quỹ đạo nào kết thúc từ lúc MCU khởi động"}.get(st, st))
        return
    print(f"Quỹ đạo thứ {r['n']}: {'chạy hết' if r['done'] else 'BỊ DỪNG GIỮA CHỪNG'}, {r['dur_ms'] / 1000:.2f} s, nhịp {r['dt_ms']} ms")
    print("Độ trễ chung: " + (f"{r['lag_ms']} ms" + (" (chạm mép, có thể lớn hơn)" if r["lag_edge"] else "") if r["lag_ms"] is not None
                              else "không đo được (chuyển động < 2°)"))
    if r["stall"] or r["silent"]:
        print("CẢNH BÁO: " + ", ".join(t for f, t in ((r["stall"], "driver báo kẹt"), (r["silent"], "có khớp im lặng > 0.5 s")) if f)
              + " (xem: pc_tool rec)")
    print(" khớp | lệch đường max | rms   | sai số thô max | sai số cuối | trễ riêng | khoảng đọc max | số mẫu")
    for j, x in enumerate(r["joints"]):
        print(f"  J{j + 1}  | {x['max_dev']:6.2f}° (đ.{x['idx']:<4}) | {x['rms_dev']:.2f}° | {x['max_raw']:13.2f}° | {x['final_err']:+10.2f}° | "
              f"{x['lag_ms']:6} ms | {x['gap_ms']:11} ms | {x['n']}")


STALL_MODE = ["tắt", "NHẢ TRỤC khi kẹt", "về 0 tại chỗ và giữ trục khi kẹt"]
RESPONSE = ["None", "Receive", "Reached", "Both", "Other"]


def parse_drvcfg(d: bytes) -> dict:
    """Trả lời lệnh 0x42, X firmware (manual ZDT V1.1.0 mục 5.8.3 / 5.8.4). d[0] = 0x42, không có byte địa chỉ."""
    if len(d) != 36 or d[:3] != b"\x42\x25\x18" or d[35] != 0x6B:
        raise ProtocolMismatchError(f"0x42: {len(d)} byte, không phải bố cục X firmware: {d[:4].hex(' ')}")
    u16 = lambda i: d[i] << 8 | d[i + 1]                                      # noqa: E731
    return dict(closed_loop=d[4], dir_ccw=d[8], ma_limit=u16(15), rpm_limit=u16(17), can=d[22], response=d[24], fine=d[25],
                stall=d[26], stall_rpm=u16(27), stall_ma=u16(29), stall_ms=u16(31), window=u16(33) / 10.0)


def read_driver(link, addr: int, data: bytes, timeout: float = 0.4):
    """Gửi một lệnh ĐỌC tới driver, trả về phần dữ liệu trả lời, hoặc None. Trả lời của lần đọc định kỳ (mã khác) bị bỏ qua."""
    got, ev, old = [], threading.Event(), link.on_event

    def on(cmd, p):
        if cmd == EVT_ZDT_RESP and p[0] == addr and p[1] == data[0]:
            got.append(bytes(p[1:]))
            ev.set()
    link.on_event = on
    try:
        for _ in range(3):
            if link.zdt_raw(addr, data)[0] == "OK" and ev.wait(timeout):
                return got[0]
        return None
    finally:
        link.on_event = old


def print_drvcfg(link) -> bool:
    """Bảng cấu hình 6 driver. Trả về True nếu cả 6 trả lời và giống điều firmware cần."""
    ok, drop = True, []
    link.forward(1)
    try:
        for j in range(6):
            r = read_driver(link, j + 1, b"\x42\x6c")
            if r is None:
                print(f"J{j + 1}: KHÔNG trả lời")
                ok = False
                continue
            try:
                c = parse_drvcfg(r)
            except ProtocolMismatchError as e:
                print(f"J{j + 1}: {e}")
                ok = False
                continue
            t = read_driver(link, j + 1, b"\x39", 0.2)
            bad = [s for s, b in (("không phải vòng kín", c["closed_loop"] != 1), ("Response phải là Receive", c["response"] != 1),
                                  ("S_PosTDP phải bật", c["fine"] != 1), ("CAN không phải 500k", c["can"] != 7)) if b]
            ok = ok and not bad
            if c["stall"] == 1:
                drop.append(f"J{j + 1}")
            print(f"J{j + 1}: dòng tối đa {c['ma_limit']} mA, tốc độ tối đa {c['rpm_limit']} rpm, Response {RESPONSE[c['response']] if c['response'] < 5 else c['response']}, "
                  f"cửa sổ đích {c['window']:.1f}°, nhiệt độ {f'{t[2]} °C' if t and len(t) >= 4 else '?'}\n"
                  f"    bảo vệ kẹt: {STALL_MODE[c['stall']] if c['stall'] < 3 else c['stall']} (dưới {c['stall_rpm']} rpm và trên {c['stall_ma']} mA trong {c['stall_ms']} ms)"
                  + ("\n    SAI: " + "; ".join(bad) if bad else ""))
    finally:
        link.forward(0)
    if drop:
        print(f"Lưu ý: {', '.join(drop)} sẽ nhả trục khi bị kẹt lâu, tay có thể rơi.")
    print("ĐẠT: cả 6 driver đúng cấu hình firmware cần" if ok else "KHÔNG ĐẠT: xem các dòng trên")
    return ok


def rec_command(link, out=None, freeze=False, clear=False):
    st, i = link.rec_info(3 if freeze else 0)
    if i is None:
        print(st, "(cần firmware >= v0.30)" if st == "ERR_UNKNOWN" else "")
        return
    print(f"Hộp đen: {REC_STATE[i['state']]}, {i['count']} bản ghi x {i['period_ms']} ms"
          + (f"; {rec_reason_text(i)}, {(i['now_ms'] - i['t_ms']) / 1000:.1f} s trước" if i["state"] else ""))
    if i["state"] == 1:
        time.sleep(1.2)
        i = link.rec_info()[1]
    if i["state"] == 2:
        info, items = link.rec_download()
        out = out or time.strftime("rec_%Y%m%d_%H%M%S.csv")
        write_rec_csv(out, info, items)
        print(f"Đã lưu {len(items)} bản ghi vào {out}")
        if clear or freeze:
            link.rec_info(2)
            print("Đã xoá, MCU ghi tiếp")
        else:
            print("MCU vẫn giữ bản này; thêm --clear để ghi tiếp")
    elif clear:
        link.rec_info(2)


RTT_OK_MS = 15.0             # 3 điểm x 10 ms mỗi khung, một khung một lúc: quá ~20 ms là bộ đệm trực tuyến bắt đầu cạn


def measure_rtt(link, n: int = 300) -> list:
    """Thời gian một lượt PING (ms), telemetry 20 ms như lúc bridge chạy. Không ra lệnh chuyển động nào."""
    link.telemetry(20)
    time.sleep(0.3)
    out = []
    try:
        for k in range(n):
            t = time.perf_counter()
            link.request("PING", timeout=1.0)
            out.append(1000.0 * (time.perf_counter() - t))
            time.sleep(0.003 + 0.0007 * (k % 10))        # không để pha trùng với telemetry
    finally:
        link.telemetry(0)
    return out


def print_rtt(link, n: int):
    v = sorted(measure_rtt(link, n))
    p95 = v[int(0.95 * (len(v) - 1))]
    print(f"Hỏi - đáp {len(v)} lượt: trung vị {v[len(v) // 2]:.1f} ms, 95 % dưới {p95:.1f} ms, lớn nhất {v[-1]:.1f} ms -> "
          + ("ĐẠT" if p95 <= RTT_OK_MS else f"CHẬM (cần 95 % dưới {RTT_OK_MS:.0f} ms): đừng chạy --online"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                    help=f"mặc định {DEFAULT_BAUD} (firmware >= v0.24); firmware cũ: {LEGACY_BAUD}")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ping")
    sub.add_parser("diag")
    sub.add_parser("motion", help="v0.29: robot đang ở trạng thái nào, vì sao quỹ đạo chưa chạy được")
    sub.add_parser("track", help="v0.30: sai số bám của quỹ đạo gần nhất")
    s = sub.add_parser("rec", help="v0.30: hộp đen. Có sự cố thì tải về CSV")
    s.add_argument("--out", help="tên file CSV")
    s.add_argument("--freeze", action="store_true", help="đóng băng ngay để xem ~5 s vừa qua, tải xong thì ghi tiếp")
    s.add_argument("--clear", action="store_true", help="tải xong thì xoá, cho MCU ghi tiếp")
    s = sub.add_parser("rtt", help="đo thời gian hỏi - đáp với MCU khi telemetry đang chạy (robot đứng yên)")
    s.add_argument("--n", type=int, default=300)
    s = sub.add_parser("linkdiag"); s.add_argument("--clear", action="store_true", help="xoá bộ đếm sau khi đọc")
    sub.add_parser("drvcfg", help="v1.0: đọc cấu hình và nhiệt độ 6 driver ZDT (chỉ đọc, không đổi gì)")
    s = sub.add_parser("cpu", help="v0.33: tải CPU của MCU: toàn bộ, lúc chạy quỹ đạo nạp trước, lúc chạy trực tuyến")
    s.add_argument("--clear", action="store_true", help="đọc xong thì đo lại từ đầu")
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
    s.add_argument("--pct", type=int, default=50, help="%% tốc độ tối đa (1..100)")
    s.add_argument("--tmin", type=int, default=0, help="thời gian tối thiểu (ms)")
    s.add_argument("--mask", type=lambda x: int(x, 0), default=0x7F)
    s = sub.add_parser("servo");  s.add_argument("id", type=int); s.add_argument("pwm", type=int); s.add_argument("ms", type=int)
    s = sub.add_parser("zdtraw"); s.add_argument("addr", type=int); s.add_argument("hex", nargs="+")
    s = sub.add_parser("servoraw"); s.add_argument("text")
    s.add_argument("--force", action="store_true", help="cho phép gửi PSCK (ghi lại gốc 0 trong servo)")
    s = sub.add_parser("servo-log", help="v0.20: nhật ký sự kiện servo (32 mục gần nhất)")
    s.add_argument("--clear", action="store_true", help="xóa nhật ký sau khi đọc")
    s = sub.add_parser("servo-cfg", help="v0.19: đọc / chỉnh cấu hình servo khi đang chạy + thống kê bus")
    s.add_argument("--period", type=int, help="J7 trong quỹ đạo: chu kỳ lệnh (ms, 20..500)")
    s.add_argument("--lead", type=int, help="J7 trong quỹ đạo: đích ở trước bao xa (ms, >= period, <= 1000)")
    s.add_argument("--t", type=int, help="J7 trong quỹ đạo: thời gian T của lệnh (ms), 0 = bằng lead")
    s.add_argument("--trim-mask", type=int, help="bù vòng ngoài: 1 = J7, 2 = gripper, 3 = cả hai, 0 = tắt")
    s.add_argument("--tol", type=int, help="sai lệch chấp nhận (us, 1..20)")
    s.add_argument("--max", type=int, help="bù tối đa (us, 0..60)")
    s.add_argument("--echo", type=int, choices=[0, 1], help="kiểm tra echo + gửi lại lệnh hỏng")
    s.add_argument("--learn", type=int, choices=[0, 1], help="học phần bù theo chiều chạy")
    s = sub.add_parser("gripper"); s.add_argument("state", choices=list(GRIP_CMDS)); s.add_argument("--ms", type=int, default=0)
    a = ap.parse_args()

    link = RobotLink(a.port, a.baud)
    # linkdiag/diag/ping chỉ in kết quả; telemetry (nếu MCU vẫn đang gửi) không in đè lên
    watch = a.cmd in ("monitor", "move", "movesync", "home", "homeseq")
    link.on_event = None if a.cmd in ("linkdiag", "rtt", "diag", "ping", "cpu", "motion", "track", "rec", "drvcfg") else print_event if watch else print_reply_event
    time.sleep(0.1)

    if a.cmd == "ping":       print(link.ping())
    elif a.cmd == "linkdiag": print_link_diag(link, a.clear)
    elif a.cmd == "rtt": print_rtt(link, a.n)
    elif a.cmd == "motion":   print_motion(link)
    elif a.cmd == "track":    print_track(link)
    elif a.cmd == "rec":      rec_command(link, a.out, a.freeze, a.clear)
    elif a.cmd == "cpu":      print_cpu(link, a.clear)
    elif a.cmd == "drvcfg":   print_drvcfg(link)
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
            f = d.get("fault")
            if f:
                if f["type"] == 4:
                    print(f"LỖI TRƯỚC LẦN RESET: {f['name']} tại {f['where']}..., dòng {f['pc']}")
                else:
                    print(f"LỖI TRƯỚC LẦN RESET: {f['name']} - task '{f['where']}', PC=0x{f['pc']:08X}, "
                          f"LR=0x{f['lr']:08X}, CFSR=0x{f['cfsr']:08X}")
                    if f["pc"]:
                        print(f"  tra dòng lệnh: arm-none-eabi-addr2line -f -e build/Debug/Control_My_Robot.elf "
                              f"0x{f['pc']:08X} 0x{f['lr']:08X}")
    elif a.cmd == "state":    print(link.state())
    elif a.cmd == "gripper":  print(link.gripper(a.state, a.ms))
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
    elif a.cmd == "servo-log":
        r = link.servo_log(a.clear)
        if r is None:
            print("không đọc được (firmware < v0.20?)")
        else:
            now, total, evs = r
            print(f"MCU chạy {now / 1000:.1f} s, {total}{'+' if total == 255 else ''} sự kiện từ lúc khởi động"
                  f"{' (chỉ giữ 32 mục cuối)' if total > len(evs) else ''}")
            name = {0: "J7", 1: "gripper", 255: "bus"}
            for t, sid, typ, va, vb in evs:
                what = link.SERVO_EVT.get(typ, f"loại {typ}")
                if typ == 1:   det = f"xung lệnh {va}, lần đọc cuối {vb}"
                elif typ == 2: det = f"sau {va} ms, vị trí đọc {vb}" + ("  <- servo đã tự khởi động lại?" if abs(vb - 1485) < 15 else "")
                elif typ == 3: det = f"gửi lại xung {va}, servo đang ở {vb}"
                elif typ == 4: det = f"lệnh {va}, servo ở {vb} (lệch {vb - va:+d})"
                elif typ == 5: det = f"đích {va}, servo dừng ở {vb} (lệch {vb - va:+d})"
                elif typ == 6: det = f"xung {va}, đã gửi {vb} lần"
                elif typ == 8: det = f"MCU không thấy khung của chính mình, chân RX mức {'cao' if va else 'THẤP'}, lần thứ {vb}"
                elif typ == 9: det = ("MCU vẫn thấy khung của mình" if va else "MCU KHÔNG thấy khung của mình") + (", CẢ HAI servo cùng chết" if vb else "")
                elif typ == 10: det = f"lệnh cũ {va}, servo đang ở {vb}"
                elif typ == 11: det = f"đích {va}, servo vẫn ở {vb}"
                else:          det = ""
                print(f"  {t / 1000:9.3f} s ({(now - t) / 1000:7.1f} s trước)  {name.get(sid, sid):8s} {what}: {det}")
    elif a.cmd == "servo-cfg":
        ch = dict(period_ms=a.period, lead_ms=a.lead, t_ms=a.t, trim_mask=a.trim_mask,
                  trim_tol_us=a.tol, trim_max_us=a.max)
        ch = {k: v for k, v in ch.items() if v is not None}
        if a.echo is not None: ch["echo"] = a.echo
        if a.learn is not None: ch["learn"] = a.learn
        st, d = link.servo_cfg(**ch)
        if d is None:
            print(st, "(firmware < v0.19, hoặc đang chạy quỹ đạo khi đổi cấu hình -> BUSY)")
        else:
            print(st)
            print(f"  J7 quỹ đạo: chu kỳ {d['period_ms']} ms, đích trước {d['lead_ms']} ms, "
                  f"T {d['t_ms'] or d['lead_ms']} ms{' (= lead)' if not d['t_ms'] else ''}")
            print(f"  bù vòng ngoài: {'J7 ' if d['trim_mask'] & 1 else ''}{'gripper' if d['trim_mask'] & 2 else ''}"
                  f"{'TẮT' if not d['trim_mask'] else ''}, lệch cho phép ±{d['trim_tol_us']} us, bù tối đa "
                  f"{d['trim_max_us']} us, học bù {'BẬT' if d['flags'] & 2 else 'TẮT'}")
            print(f"  kiểm tra echo: {'BẬT' if d['flags'] & 1 else 'TẮT'}"
                  f"{'' if d['echo_on'] or not d['flags'] & 1 else ' (mạch không có echo -> tự tắt)'}"
                  f" | echo đúng {d['echo_ok']}, SAI {d['echo_bad']}, đã gửi lại {d['resend']}")
            print(f"  số lần bù {d['trims']}, bỏ qua vì bị chặn/kẹp vật {d['trim_blocked']}, "
                  f"đọc vị trí không trả lời {d['read_timeouts']}, lỗi UART {d['uart_err']}")
            b = d["bias_us"]
            print(f"  phần bù đã học (us): J7 xuống {b['j7_down']:+d} lên {b['j7_up']:+d} | "
                  f"gripper xuống {b['grip_down']:+d} lên {b['grip_up']:+d}")
    elif a.cmd == "zdtraw":
        link.forward(0x01)
        print(link.zdt_raw(a.addr, bytes(int(h, 16) for h in a.hex)))
        time.sleep(0.3)
        link.forward(0x00)
    elif a.cmd == "servoraw":
        if "PSCK" in a.text.upper() and not a.force:
            print("DỪNG: PSCK không phải lệnh 'bám vị trí'. Nó GHI LẠI GỐC 0 vào bộ nhớ servo: vị trí hiện tại\n"
                  "trở thành 1500 us, servo lập tức chạy tới đích cũ theo gốc mới (lệch thật bằng đúng sai số lúc đó),\n"
                  "và mọi góc J7 / xung gripper đã lưu bị dời theo. Firmware v0.19 tự bù sai lệch (servo-cfg).\n"
                  "Chỉ dùng PSCK khi hiệu chỉnh gốc 0 (tool homing). Muốn gửi thật: thêm --force.")
            return 2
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
    link.on_event = None                 # luồng đọc còn in lúc Python tắt -> "Fatal Python error: _enter_buffered_busy"
    link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
