#!/usr/bin/env python3
"""
homing_tool.py - công cụ homing và căn chỉnh góc bù lệch cho J1..J6 (động cơ bước ZDT).

    pip install pyserial
    python homing_tool.py

Chức năng
  1. Chạy / dừng homing từng động cơ (9A, dừng = 9C + FE).
  2. Quay từng trục motor theo góc tương đối (FD, chế độ 02 = so với vị trí hiện tại), đơn vị độ TRỤC MOTOR
     (trước hộp số, đúng đơn vị của home_offset_motor_cdeg trong robot.c).
  3. Tốc độ khi homing và khi bù lệch = tỉ số truyền (RPM trục motor), tức 1 RPM = 6 °/s ở khớp.
     - Bù lệch: tool gửi thẳng vmax = tỉ số truyền trong lệnh FD.
     - Homing: tốc độ homing là thông số trong driver (O_Vel) -> nút "Ghi" đọc thông số homing (22) rồi
       ghi lại (4C) với tốc độ = tỉ số truyền. Chọn "Lưu vào driver" thì chuỗi homing của firmware
       (công tắc START) cũng chạy ở tốc độ này.

Cách đo bù lệch: Home 1 khớp -> bấm CW/CCW từng bước tới khi khớp đúng vị trí 0 thật -> cột
"Bù lệch đo được" chính là giá trị cần điền vào g_joint_cfg (robot.c). Ô kết quả ở dưới tạo sẵn.

Tab "Servo J7 / Gripper (gốc 0)": đọc vị trí, chỉnh tay và hiệu chỉnh gốc 0 (PSCK, lưu trong servo) cho J7
hoặc servo gripper.

Tab "Di chuyển vị trí": đưa robot vào TƯ THẾ HOMING trước khi Home (theo GÓC KHỚP):
  - quay tương đối từng khớp (bước tính bằng độ khớp), hoặc đi tới góc tuyệt đối;
  - lưu / mở tư thế (homing_pose.json), "Đi tới tư thế" chạy lần lượt theo thứ tự chọn hoặc cùng lúc.
  Lệnh gửi thẳng tới driver (FD), KHÔNG kiểm tra giới hạn khớp (cả của firmware lẫn của tool):
  người vận hành tự quan sát robot.

Không dùng được khi firmware đang chạy chuỗi homing / về 0 của công tắc START.
"""
from __future__ import annotations

# Module dùng chung (pc_tool, sim_link, traj_runner, trajectory) chỉ có MỘT bản: robot7dof_bridge/robot7dof_bridge.
import os as _os
import sys as _sys
_sys.path.insert(0, _os.path.normpath(_os.path.join(_os.path.dirname(_os.path.abspath(__file__)),
                                                    "..", "..", "robot7dof_bridge", "robot7dof_bridge")))

import json
import os

import queue
import struct
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import re
import statistics

from pc_tool import DEFAULT_BAUD, EVT_HOME_SEQ, EVT_SERVO_RESP, EVT_TELEMETRY, EVT_ZDT_RESP, EVT_ZDT_STATUS, parse_telemetry

# ----------------------------------------------------------------- thông số khớp (khớp với robot.c)
NJ = 6
GEAR = [50, 50, 50, 30, 15, 15]
DIR = [+1, +1, +1, +1, +1, +1]
ACC_DPS2 = [60, 60, 90, 120, 180, 180]            # gia tốc mặc định khớp (°/s²), như firmware
HOME_MODE = [3, 3, 3, 3, 3, 3]                     # chế độ 9A trong robot.c
OFFSET_TABLE = [-15000, 33000, 28000, -23850, 8925, -8775]   # = home_offset_motor_cdeg trong robot.c (tests/check_config_sync.py đối chiếu)
HOME_MODES = ["0 Đơn vòng gần nhất", "1 Đơn vòng theo chiều", "2 Va chạm", "3 Công tắc", "4 Về gốc toạ độ"]
STEP_CHOICES = ["0.5", "1", "5", "10", "25", "45", "90", "180", "360"]
JSTEP_CHOICES = ["0.5", "1", "2", "5", "10", "15", "30", "45", "90"]     # bước theo độ khớp
VMAX_DPS = [40, 40, 50, 60, 90, 90]                      # vận tốc tối đa khớp (°/s)
POSE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "homing_pose.json")
DEFAULT_ORDER = "4 6 2 1 3 5"
J7_ID = 0
J7_CENTER_US = 1485          # = J7_CENTER_US trong app_config.h (v0.20: 1485 = vị trí khởi động = góc 0 thật)
J7_US_PER_DEG = 1 / 0.135    # servo 270°: 1 us = 0.135°
J7_STEPS = ["1", "2", "5", "10", "20", "50", "100"]
GRIP_ID = 1
GRIP_CENTER_US = 1500        # gốc 0 gripper = GRIPPER_OPEN_US: MỞ HOÀN TOÀN (firmware v0.18)
GRIP_NORMAL_US = 1800        # = GRIPPER_NORMAL_US: bình thường, firmware đưa gripper tới đây khi khởi động
GRIP_MIN_US, GRIP_MAX_US = 1500, 2300   # mở hoàn toàn .. đóng hoàn toàn - lệnh ngoài khoảng bị firmware từ chối
# servo trên bus: tên, xung gốc 0, giới hạn lệnh, có quy ra độ không
SERVOS = {
    J7_ID: dict(name="J7", center=J7_CENTER_US, lo=J7_CENTER_US - round(125 * J7_US_PER_DEG),
                hi=J7_CENTER_US + round(125 * J7_US_PER_DEG), deg=True),
    GRIP_ID: dict(name="Gripper", center=GRIP_CENTER_US, lo=GRIP_MIN_US, hi=GRIP_MAX_US, deg=False),
}
SERVO_CHOICES = [f"J7 (ID {J7_ID})", f"Gripper (ID {GRIP_ID})"]

OK_GREEN, BAD_RED, GRAY, BLUE = "#2e7d32", "#c62828", "gray", "#1565c0"


def fmt_dir(cdeg: int) -> str:
    """32500 -> 'CW 325.00°', -21500 -> 'CCW 215.00°'."""
    if cdeg == 0:
        return "0.00°"
    return f"{'CW' if cdeg > 0 else 'CCW'} {abs(cdeg) / 100:.2f}°"


def fmt_motor(deg: float) -> str:
    """Góc trục motor (độ, + = CW như lệnh FD) -> 'CW 359.50°' / 'CCW 180.00°' / '0.00°'."""
    c = int(round(deg * 100))
    if c == 0:
        return "0.00°"
    return f"{'CW' if c > 0 else 'CCW'} {abs(c) / 100:.2f}°"


def fd_cmd(cdeg: int, rpm: float, acc_rpm_s: int, mode: int = 0x02) -> bytes:
    """Lệnh FD (firmware X). cdeg = 0.01° trục motor (có dấu: + = CW).
    mode 0x02: tương đối so với vị trí hiện tại; 0x01: tuyệt đối (toạ độ driver)."""
    return struct.pack(">BBHHHIBB", 0xFD, 1 if cdeg < 0 else 0, acc_rpm_s, acc_rpm_s,
                       max(1, int(round(rpm * 10))), abs(int(cdeg)), mode, 0x00)


def fd_relative(cdeg: int, rpm: float, acc_rpm_s: int) -> bytes:
    return fd_cmd(cdeg, rpm, acc_rpm_s, 0x02)


class JointRow:
    """Trạng thái phía tool của 1 khớp."""

    def __init__(self, j):
        self.j = j
        self.addr = j + 1
        self.offset = 0            # bù lệch đã chạy kể từ mốc home, 0.01° trục motor (cộng dồn lệnh đã gửi)
        self.exact = True          # False nếu có lệnh bị dừng giữa chừng -> lấy theo vị trí đo
        self.ref_motor = None      # góc trục motor (°) tại mốc home, theo telemetry
        self.motor_now = None
        self.busy_until = 0.0      # đang chạy FD, chờ 9F
        self.homing = False
        self.home_t0 = 0.0
        self.home_ok = False
        self.drv_params = None     # thông số homing đọc từ driver (lệnh 22)


class HomingTool(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Homing & căn chỉnh bù lệch J1..J6")
        self.geometry("1320x820")
        self.minsize(1180, 720)
        self.link = None
        self.events = queue.Queue()
        self.tlm = None
        self.rows = [JointRow(j) for j in range(NJ)]
        self._resp = {}                            # (addr, mã lệnh) -> phản hồi (22 / 1A)
        self._resp_evt = threading.Event()
        self.motdir_ccw = [None] * NJ              # chiều dương driver (menu Dir), đọc bằng lệnh 1A
        self._io = threading.Lock()                # chỉ 1 thao tác đọc/ghi thông số tại một lúc

        st = ttk.Style(self)
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        st.configure("Stop.TButton", foreground="white", background=BAD_RED, font=("Segoe UI", 10, "bold"))
        st.map("Stop.TButton", background=[("active", "#e53935")])
        st.configure("Hdr.TLabel", font=("Segoe UI", 9, "bold"))
        st.configure("Big.TLabel", font=("Consolas", 11))
        st.configure("Off.TLabel", font=("Consolas", 11, "bold"), foreground=BLUE)
        st.configure("TButton", padding=(4, 1))
        st.configure("Stop.TButton", padding=(8, 3))

        self._build_top()
        self._build_log()
        self._build_result()
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill="both", expand=True, padx=6, pady=4)
        tabs = [ttk.Frame(self.nb, padding=4) for _ in range(4)]
        for t, name in zip(tabs, ["  Homing & bù lệch  ", "  Di chuyển vị trí (tư thế homing)  ",
                                  "  Thông số homing driver  ", "  Servo J7 / Gripper (gốc 0)  "]):
            self.nb.add(t, text=name)
        self._build_joints(tabs[0])
        self._build_move(tabs[1])
        self._build_params(tabs[2])
        self._srv_samples = None                   # đang gom phản hồi PRAD của servo đang chọn
        self._srv_collect_id = J7_ID
        self._srv_lock = threading.Lock()
        self.sv_cmd_us = {J7_ID: None, GRIP_ID: None}   # xung đã ra lệnh gần nhất cho từng servo
        self._build_servo(tabs[3])
        self._seq_stop = threading.Event()
        self._seq_thread = None
        self._load_pose(quiet=True)
        self.bind("<Escape>", lambda e: self.stop_all())
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(50, self._poll)
        self.log("Kết nối robot (hoặc tick Mô phỏng). Esc = DỪNG TẤT CẢ. "
                 "Tốc độ homing và bù lệch = tỉ số truyền (1 RPM ở khớp = 6 °/s).")

    # ============================================================ giao diện
    def _build_top(self):
        f = ttk.Frame(self, padding=(6, 6, 6, 2))
        f.pack(fill="x")
        ttk.Label(f, text="Cổng").pack(side="left")
        self.port = tk.StringVar()
        self.port_cb = ttk.Combobox(f, textvariable=self.port, width=12)
        self.port_cb.pack(side="left", padx=4)
        ttk.Button(f, text="↻", width=3, command=self._refresh_ports).pack(side="left")
        ttk.Label(f, text="Baud").pack(side="left", padx=(8, 0))
        self.baud = tk.StringVar(value=str(DEFAULT_BAUD))
        ttk.Entry(f, textvariable=self.baud, width=8).pack(side="left", padx=4)
        self.sim = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text="Mô phỏng", variable=self.sim).pack(side="left", padx=6)
        self.btn_conn = ttk.Button(f, text="Kết nối", command=self.toggle_connect)
        self.btn_conn.pack(side="left")
        self.conn_lbl = ttk.Label(f, text="● Chưa kết nối", foreground=GRAY)
        self.conn_lbl.pack(side="left", padx=8)
        ttk.Button(f, text="DỪNG TẤT CẢ (Esc)", style="Stop.TButton", command=self.stop_all).pack(side="right")
        ttk.Button(f, text="Xoá bảo vệ", command=lambda: self._call("clear_protect", 0x3F)).pack(side="right",
                                                                                                padx=4)
        ttk.Button(f, text="Bật giữ trục", command=lambda: self._call("enable", 0x3F, 1)).pack(side="right")
        self.sys_lbl = ttk.Label(f, text="", foreground=BLUE)
        self.sys_lbl.pack(side="right", padx=10)
        self._refresh_ports()

    def _build_joints(self, parent):
        f = ttk.LabelFrame(parent, text="Homing và bù lệch (góc theo TRỤC MOTOR, trước hộp số). "
                                      "Tốc độ homing và bù lệch = tỉ số truyền RPM = 6 °/s ở khớp", padding=6)
        f.pack(fill="x")
        hdr = ["Khớp", "", "Tỉ số", "", "Chế độ homing", "Homing", "Trạng thái", "Góc khớp",
               "Trục motor", "Bước °", "Quay trục motor", "Bù lệch đo được", "Mốc", "robot.c hiện tại"]
        for c, h in enumerate(hdr):
            ttk.Label(f, text=h, style="Hdr.TLabel").grid(row=0, column=c, padx=3, pady=(0, 4), sticky="w")
        self.w = []
        for j, r in enumerate(self.rows):
            g = GEAR[j]
            row = 1 + j
            w = {}
            ttk.Label(f, text=f"J{j + 1}", style="Hdr.TLabel").grid(row=row, column=0, padx=3)
            w["dot"] = tk.Label(f, text="●", fg=GRAY)
            w["dot"].grid(row=row, column=1)
            ttk.Label(f, text=f"1:{g}").grid(row=row, column=2, padx=3)
            w["mode"] = ttk.Combobox(f, values=HOME_MODES, width=13, state="readonly")
            w["mode"].current(HOME_MODE[j])
            w["mode"].grid(row=row, column=4, padx=3)
            hb = ttk.Frame(f)
            hb.grid(row=row, column=5, padx=3)
            w["home"] = ttk.Button(hb, text="▶ Home", width=7, command=lambda j=j: self.home(j))
            w["home"].pack(side="left")
            ttk.Button(hb, text="■ Dừng", width=6, command=lambda j=j: self.stop_joint(j)).pack(side="left",
                                                                                               padx=(2, 0))
            w["state"] = ttk.Label(f, text="---", width=13)
            w["state"].grid(row=row, column=6, padx=3, sticky="w")
            w["q"] = ttk.Label(f, text="---", width=9, anchor="e", style="Big.TLabel")
            w["q"].grid(row=row, column=7, padx=3)
            w["m"] = ttk.Label(f, text="---", width=14, anchor="e", style="Big.TLabel")
            w["m"].grid(row=row, column=8, padx=3)
            w["step"] = ttk.Combobox(f, values=STEP_CHOICES, width=5)
            w["step"].set("10")
            w["step"].grid(row=row, column=9, padx=3)
            mb = ttk.Frame(f)
            mb.grid(row=row, column=10, padx=3)
            w["ccw"] = ttk.Button(mb, text="↺ CCW −", width=7, command=lambda j=j: self.jog(j, -1))
            w["ccw"].pack(side="left")
            w["cw"] = ttk.Button(mb, text="CW + ↻", width=7, command=lambda j=j: self.jog(j, +1))
            w["cw"].pack(side="left", padx=(2, 0))
            w["off"] = ttk.Label(f, text=fmt_dir(0), width=13, style="Off.TLabel")
            w["off"].grid(row=row, column=11, padx=3, sticky="w")
            ob = ttk.Frame(f)
            ob.grid(row=row, column=12, padx=3)
            ttk.Button(ob, text="Đặt", width=4, command=lambda j=j: self.set_ref(j)).pack(side="left")
            ttk.Button(ob, text="Về", width=3, command=lambda j=j: self.back_to_ref(j)).pack(side="left",
                                                                                                padx=(2, 0))
            tb = ttk.Frame(f)
            tb.grid(row=row, column=13, padx=3, sticky="w")
            ttk.Label(tb, text=fmt_dir(OFFSET_TABLE[j]), width=10, foreground=GRAY).pack(side="left")
            w["run_tbl"] = ttk.Button(tb, text="Chạy", width=5, command=lambda j=j: self.run_table(j))
            w["run_tbl"].pack(side="left")
            self.w.append(w)
        n = ttk.Label(f, foreground=GRAY, justify="left", wraplength=1250, text=(
            "Bù lệch đo được = tổng góc trục motor đã quay bằng CW/CCW kể từ mốc (mốc tự đặt khi homing xong; "
            "'Đặt' = lấy vị trí hiện tại làm mốc, 'Về' = quay ngược về mốc). CW = dấu +, CCW = dấu −, như robot.c. "
            "'Chạy' quay đúng giá trị đang có trong robot.c để kiểm tra."))
        n.grid(row=NJ + 1, column=0, columnspan=14, sticky="w", pady=(6, 0))

    def _build_move(self, parent):
        top = ttk.Frame(parent)
        top.pack(fill="x", pady=(0, 4))
        ttk.Label(top, text="Tốc độ khớp").pack(side="left")
        self.mv_speed = tk.StringVar(value="6")
        ttk.Spinbox(top, textvariable=self.mv_speed, from_=0.5, to=90, increment=1, width=5).pack(side="left",
                                                                                               padx=4)
        ttk.Label(top, text="°/s  (6 °/s = tỉ số truyền RPM ở trục motor; mỗi khớp tự giới hạn ở vmax của nó)",
                  foreground=GRAY).pack(side="left")
        ttk.Label(top, text="Không kiểm tra giới hạn khớp - hãy quan sát robot", foreground="#e65100").pack(
            side="right")

        f = ttk.LabelFrame(parent, text="Di chuyển từng khớp (GÓC KHỚP, sau hộp số)", padding=6)
        f.pack(fill="x")
        hdr = ["Khớp", "", "Trục motor", "Bước °", "Quay tương đối", "Góc đích °", ""]
        for c, h in enumerate(hdr):
            ttk.Label(f, text=h, style="Hdr.TLabel").grid(row=0, column=c, padx=4, pady=(0, 4), sticky="w")
        self.mw = []
        for j in range(NJ):
            row = 1 + j
            w = {}
            ttk.Label(f, text=f"J{j + 1}", style="Hdr.TLabel").grid(row=row, column=0, padx=4)
            w["dot"] = tk.Label(f, text="●", fg=GRAY)
            w["dot"].grid(row=row, column=1)
            w["q"] = ttk.Label(f, text="---", width=14, anchor="e", style="Big.TLabel")
            w["q"].grid(row=row, column=2, padx=4)
            w["step"] = ttk.Combobox(f, values=JSTEP_CHOICES, width=5)
            w["step"].set("5")
            w["step"].grid(row=row, column=3, padx=4)
            b = ttk.Frame(f)
            b.grid(row=row, column=4, padx=4)
            w["minus"] = ttk.Button(b, text="◀ −", width=6, command=lambda j=j: self.jog_joint(j, -1))
            w["minus"].pack(side="left")
            w["plus"] = ttk.Button(b, text="+ ▶", width=6, command=lambda j=j: self.jog_joint(j, +1))
            w["plus"].pack(side="left", padx=(2, 0))
            w["tgt"] = tk.StringVar(value="0")
            ttk.Entry(f, textvariable=w["tgt"], width=9).grid(row=row, column=5, padx=4)
            b2 = ttk.Frame(f)
            b2.grid(row=row, column=6, padx=4)
            w["go"] = ttk.Button(b2, text="Đi tới", width=6, command=lambda j=j: self.goto_joint(j))
            w["go"].pack(side="left")
            ttk.Button(b2, text="Lấy hiện tại", width=10, command=lambda j=j: self._tgt_from_current(j)).pack(
                side="left", padx=2)
            ttk.Button(b2, text="■", width=3, command=lambda j=j: self.stop_joint(j)).pack(side="left")
            self.mw.append(w)

        p = ttk.LabelFrame(parent, text="Tư thế homing (các ô 'Góc đích')", padding=6)
        p.pack(fill="x", pady=(6, 0))
        r1 = ttk.Frame(p)
        r1.pack(fill="x")
        ttk.Label(r1, text="Thứ tự chạy lần lượt (số khớp)").pack(side="left")
        self.mv_order = tk.StringVar(value=DEFAULT_ORDER)
        ttk.Entry(r1, textvariable=self.mv_order, width=14).pack(side="left", padx=4)
        ttk.Button(r1, text="▶ Đi tới tư thế: lần lượt",
                   command=lambda: self.goto_pose(sequential=True)).pack(side="left", padx=(10, 2))
        ttk.Button(r1, text="▶ Đi tới tư thế: cùng lúc",
                   command=lambda: self.goto_pose(sequential=False)).pack(side="left", padx=2)
        ttk.Button(r1, text="■ Dừng", command=self.stop_all).pack(side="left", padx=2)
        self.seq_lbl = ttk.Label(r1, text="", foreground=BLUE)
        self.seq_lbl.pack(side="left", padx=10)
        r2 = ttk.Frame(p)
        r2.pack(fill="x", pady=(6, 0))
        ttk.Button(r2, text="Lấy vị trí hiện tại cho cả 6", command=self._tgt_all_current).pack(side="left")
        ttk.Button(r2, text="Lưu tư thế", command=self._save_pose).pack(side="left", padx=4)
        ttk.Button(r2, text="Mở lại tư thế đã lưu", command=self._load_pose).pack(side="left")
        ttk.Label(r2, text=f"  ({os.path.basename(POSE_FILE)}, tự mở khi chạy tool)", foreground=GRAY).pack(
            side="left")
        ttk.Label(p, foreground=GRAY, justify="left", wraplength=1250, text=(
            "Tab này không kiểm tra giới hạn khớp. Trước khi homing, góc khớp chỉ là toạ độ driver lúc bật nguồn "
            "(chưa phải góc thật): hãy dùng quay tương đối với bước nhỏ và quan sát robot. 'Góc đích' và tư thế đã "
            "lưu chỉ đúng khi toạ độ đã được homing (ví dụ: homing xong, đưa robot về tư thế chuẩn bị cho lần "
            "homing sau, rồi 'Lấy vị trí hiện tại' + 'Lưu tư thế').")).pack(fill="x", pady=(6, 0))

    def _build_servo(self, parent):
        sel = ttk.Frame(parent)
        sel.pack(fill="x", pady=(0, 6))
        ttk.Label(sel, text="Servo", style="Hdr.TLabel").pack(side="left")
        self.sv_sel = ttk.Combobox(sel, values=SERVO_CHOICES, width=16, state="readonly")
        self.sv_sel.current(0)
        self.sv_sel.pack(side="left", padx=6)
        self.sv_sel.bind("<<ComboboxSelected>>", lambda e: self._servo_refresh_ui())
        self.sv_range = ttk.Label(sel, text="", foreground=GRAY)
        self.sv_range.pack(side="left", padx=10)

        self.sv_frame = f = ttk.LabelFrame(parent, text="", padding=8)
        f.pack(fill="x")
        g = ttk.Frame(f)
        g.pack(fill="x")
        ttk.Label(g, text="Vị trí đọc về (trung vị, telemetry):", style="Hdr.TLabel").grid(row=0, column=0, sticky="w")
        self.sv_now = ttk.Label(g, text="---", style="Big.TLabel")
        self.sv_now.grid(row=0, column=1, sticky="w", padx=8)
        ttk.Label(g, text="Xung đã ra lệnh:", style="Hdr.TLabel").grid(row=1, column=0, sticky="w")
        self.sv_cmd = ttk.Label(g, text="---", style="Big.TLabel")
        self.sv_cmd.grid(row=1, column=1, sticky="w", padx=8)
        self.sv_formula = ttk.Label(g, text="", foreground=GRAY)
        self.sv_formula.grid(row=0, column=2, rowspan=2, padx=12, sticky="w")

        r1 = ttk.Frame(f)
        r1.pack(fill="x", pady=(8, 0))
        ttk.Button(r1, text="Đọc vị trí 2 s (thống kê nhiễu)",
                   command=lambda: self._bg(self._servo_read_stats)).pack(side="left")
        self.sv_stats = ttk.Label(r1, text="", foreground=BLUE)
        self.sv_stats.pack(side="left", padx=10)

        r2 = ttk.Frame(f)
        r2.pack(fill="x", pady=(8, 0))
        ttk.Label(r2, text="Bước").pack(side="left")
        self.sv_step = ttk.Combobox(r2, values=J7_STEPS, width=5)
        self.sv_step.set("5")
        self.sv_step.pack(side="left", padx=4)
        ttk.Label(r2, text="µs").pack(side="left")
        ttk.Button(r2, text="◀ −", width=6, command=lambda: self._servo_jog(-1)).pack(side="left", padx=(10, 2))
        ttk.Button(r2, text="+ ▶", width=6, command=lambda: self._servo_jog(+1)).pack(side="left")
        ttk.Label(r2, text="  Đi tới xung").pack(side="left", padx=(16, 0))
        self.sv_goto = tk.StringVar(value="1500")
        ttk.Entry(r2, textvariable=self.sv_goto, width=6).pack(side="left", padx=4)
        ttk.Button(r2, text="Đi tới", command=self._servo_goto).pack(side="left")
        self.sv_home_btn = ttk.Button(r2, text="", command=lambda: self._servo_move(self._sv()["center"], 600))
        self.sv_home_btn.pack(side="left", padx=8)

        r3 = ttk.Frame(f)
        r3.pack(fill="x", pady=(8, 0))
        ttk.Button(r3, text="Nhả lực (PULK) - xoay bằng tay", command=lambda: self._servo_torque(False)).pack(
            side="left")
        ttk.Button(r3, text="Giữ lực (PULR)", command=lambda: self._servo_torque(True)).pack(side="left", padx=4)
        ttk.Button(r3, text="Đặt vị trí hiện tại làm gốc 0 (PSCK)", style="Stop.TButton",
                   command=self._servo_psck).pack(side="left", padx=(20, 0))

        self.sv_help = ttk.Label(parent, foreground=GRAY, justify="left", wraplength=1250, text="")
        self.sv_help.pack(fill="x", pady=(8, 0))
        self._servo_refresh_ui()

    # ------------------------------------------------------------ servo J7 / gripper
    def _sv_id(self) -> int:
        return GRIP_ID if self.sv_sel.current() == 1 else J7_ID

    def _sv(self) -> dict:
        return SERVOS[self._sv_id()]

    def _sv_fmt(self, sid, us) -> str:
        c = SERVOS[sid]
        if c["deg"]:
            return f"{us} µs  =  {(us - c['center']) / J7_US_PER_DEG:+.2f}°"
        return f"{us} µs  (so với gốc {c['center']}: {us - c['center']:+d} µs)"

    def _servo_refresh_ui(self):
        sid, c = self._sv_id(), self._sv()
        self.sv_frame.config(text=f"Servo {c['name']} (ID {sid}): đọc vị trí, chỉnh tay, hiệu chỉnh gốc 0 (PSCK)")
        self.sv_range.config(text=f"Firmware cho phép lệnh {c['lo']}..{c['hi']} µs")
        self.sv_formula.config(text=(f"(góc = (xung − {c['center']}) × 0.135°; J7_CENTER_US = {c['center']})"
                                     if c["deg"] else
                                     f"(gốc {c['center']} µs = MỞ HOÀN TOÀN; {GRIP_NORMAL_US} = bình thường, vị trí "
                                     f"khi khởi động; {GRIP_MAX_US} = đóng hoàn toàn)"))
        self.sv_home_btn.config(text=(f"Về 0° ({c['center']} µs)" if c["deg"] else f"Về gốc ({c['center']} µs)"))
        self.sv_goto.set(str(self.sv_cmd_us[sid] or c["center"]))
        self.sv_stats.config(text="")
        if c["deg"]:
            help_txt = (
                "Hiệu chỉnh gốc 0 J7 (làm 1 lần, lưu trong servo):  1) Đưa J7 đúng vị trí 0 thật: dùng ◀/▶ với bước "
                "nhỏ, hoặc Nhả lực rồi xoay tay.  2) Bấm 'Đặt vị trí hiện tại làm gốc 0 (PSCK)': servo lấy vị trí này "
                "làm 1500 µs (giống nút 矫正偏差 trong phần mềm của hãng).  3) Giữ lực, bấm 'Về 0°' kiểm tra: vị trí "
                "đọc về ≈ 1500 µs; khi đó đặt J7_CENTER_US = 1500 (app_config.h và đầu file này).  "
                "Không muốn dùng PSCK: đưa J7 về 0 thật, bấm 'Đọc vị trí 2 s' rồi điền trung vị vào J7_CENTER_US "
                "(app_config.h) và hằng số J7_CENTER_US ở đầu file tool này.  ")
        else:
            help_txt = (
                f"Hiệu chỉnh gốc 0 gripper (làm 1 lần, lưu trong servo ID {GRIP_ID}):  Firmware dùng 3 trạng thái: "
                f"{GRIP_MIN_US} µs = MỞ HOÀN TOÀN, {GRIP_NORMAL_US} µs = bình thường (vị trí khi khởi động), "
                f"{GRIP_MAX_US} µs = ĐÓNG HOÀN TOÀN; lệnh ngoài {GRIP_MIN_US}..{GRIP_MAX_US} µs bị từ chối.  "
                f"1) Đưa gripper tới đúng vị trí MỞ HOÀN TOÀN: ◀/▶ với bước nhỏ, hoặc Nhả lực rồi xoay tay.  "
                f"2) Bấm 'Đặt vị trí hiện tại làm gốc 0 (PSCK)': vị trí này thành {GRIP_MIN_US} µs.  "
                f"3) Giữ lực, bấm 'Về gốc' kiểm tra: đọc về ≈ {GRIP_MIN_US} µs.  4) Đi tới {GRIP_MAX_US} µs kiểm tra "
                f"gripper đóng vừa khít (chưa có vật); nếu còn hở hoặc bị kẹt, đổi GRIPPER_CLOSE_US trong app_config.h.  "
                f"Sau PSCK, các giá trị gripper (µs) đã lưu trong file quỹ đạo ứng với vị trí mới - nên kiểm tra lại.  ")
        self.sv_help.config(text=help_txt + (
            "Lưu ý: vị trí đọc về của servo nhiễu ±4..7 µs kể cả khi đứng yên; 0.135° là độ phân giải lệnh, "
            "không phải độ chính xác của giá trị đọc."))
        self._servo_show_tlm()

    def _servo_show_tlm(self):
        sid = self._sv_id()
        pw = self.tlm["pwm"][sid] if self.tlm else 0
        if pw:
            self.sv_now.config(text=self._sv_fmt(sid, pw))
            if self.sv_cmd_us[sid] is None:
                self.sv_cmd_us[sid] = pw
        else:
            self.sv_now.config(text="---")
        cu = self.sv_cmd_us[sid]
        self.sv_cmd.config(text="---" if cu is None else self._sv_fmt(sid, cu))

    def _servo_move(self, us, t_ms=300):
        if not self._ready():
            return
        sid, c = self._sv_id(), self._sv()
        us = int(us)
        if not c["lo"] <= us <= c["hi"]:
            messagebox.showwarning("Ngoài giới hạn", f"{c['name']} chỉ cho phép {c['lo']}..{c['hi']} µs "
                                                     f"(giới hạn của firmware).")
            return
        if self._call("servo_move", sid, us, t_ms, quiet=True) == "OK":
            self.sv_cmd_us[sid] = us
            self.sv_cmd.config(text=self._sv_fmt(sid, us))
            self.log(f"{c['name']}: đi tới {self._sv_fmt(sid, us)}")

    def _servo_jog(self, sign):
        try:
            step = int(self.sv_step.get())
        except ValueError:
            messagebox.showerror("Sai dữ liệu", "Bước phải là số nguyên (µs).")
            return
        sid, c = self._sv_id(), self._sv()
        base = self.sv_cmd_us[sid] or (self.tlm["pwm"][sid] if self.tlm and self.tlm["pwm"][sid] else c["center"])
        self._servo_move(base + sign * step, 150 if step <= 20 else 400)

    def _servo_goto(self):
        try:
            self._servo_move(int(self.sv_goto.get()), 600)
        except ValueError:
            messagebox.showerror("Sai dữ liệu", "Xung phải là số nguyên.")

    def _servo_torque(self, on):
        sid = self._sv_id()
        if self._ready() and self._call("servo_torque", sid, on) == "OK" and on:
            self.sv_cmd_us[sid] = None                # giữ lực tại chỗ: lấy lại xung từ vị trí đọc về

    def _servo_collect(self, sid, seconds):
        """Gom phản hồi PRAD của servo sid (firmware tự đọc định kỳ) trong 'seconds' giây. Chạy ở luồng phụ."""
        with self._srv_lock:
            self._srv_collect_id = sid
            self._srv_samples = []
        self.link.forward(0x02)                       # bật chuyển tiếp phản hồi servo
        try:
            time.sleep(seconds)
        finally:
            self.link.forward(0x00)
            with self._srv_lock:
                v, self._srv_samples = self._srv_samples, None
        return v

    def _servo_read_stats(self):
        sid, c = self._sv_id(), self._sv()
        with self._io:
            v = self._servo_collect(sid, 2.0)
        if not v:
            self._ui(self.sv_stats.config, {"text": f"không nhận được phản hồi từ servo {c['name']}",
                                            "foreground": BAD_RED})
            return
        med = int(statistics.median(v))
        txt = (f"{len(v)} lần đọc: trung vị {self._sv_fmt(sid, med)}, "
               f"thấp nhất {min(v)}, cao nhất {max(v)} → dao động ±{(max(v) - min(v)) / 2:.1f} µs "
               f"(±{(max(v) - min(v)) / 2 * 0.135:.2f}°)")
        self._ui(self.sv_stats.config, {"text": txt, "foreground": BLUE})
        self._ui(self.log, f"{c['name']}: " + txt)

    def _servo_psck(self):
        if not self._ready():
            return
        sid, c = self._sv_id(), self._sv()
        if c["deg"]:
            msg = ("Servo J7 sẽ lấy VỊ TRÍ HIỆN TẠI làm 1500 µs (góc 0 của J7) và lưu vĩnh viễn trong servo.\n\n"
                   "Chỉ làm khi J7 đang ở đúng vị trí 0 thật.\nTiếp tục?")
        else:
            msg = (f"Servo gripper (ID {sid}) sẽ lấy VỊ TRÍ HIỆN TẠI làm {GRIP_MIN_US} µs = MỞ HOÀN TOÀN và lưu "
                   f"vĩnh viễn trong servo.\n\nChỉ làm khi gripper đang mở hết cỡ. Sau đó {GRIP_MAX_US} µs (đóng "
                   f"hoàn toàn) và {GRIP_NORMAL_US} µs (bình thường) tính từ gốc mới này.\n\nTiếp tục?")
        if not messagebox.askyesno(f"Hiệu chỉnh gốc 0 {c['name']}", msg):
            return
        if self._call("servo_raw", f"#{sid:03d}PSCK!") == "OK":
            self.sv_cmd_us[sid] = c["center"]
            self._servo_show_tlm()
            self.log(f"{c['name']}: đã gửi #{sid:03d}PSCK! - vị trí hiện tại = 1500 µs. "
                     "Bấm 'Đọc vị trí 2 s' để kiểm tra (≈1500).")

    def _build_params(self, parent):
        f = ttk.LabelFrame(parent, text="Thông số homing trong driver (lệnh 22 / 4C)", padding=6)
        f.pack(fill="x")
        top = ttk.Frame(f)
        top.pack(fill="x")
        ttk.Label(top, text="Thời gian chờ homing tối đa").pack(side="left")
        self.tmo = tk.StringVar(value="60000")
        ttk.Entry(top, textvariable=self.tmo, width=7).pack(side="left", padx=4)
        ttk.Label(top, text="ms").pack(side="left")
        self.store = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="Lưu vào driver (giữ khi mất điện, chuỗi homing START cũng dùng)",
                        variable=self.store).pack(side="left", padx=12)
        ttk.Button(top, text="Đọc tất cả", command=lambda: self._bg(self._read_all)).pack(side="right")
        ttk.Button(top, text="Ghi tốc độ = tỉ số cho tất cả",
                   command=lambda: self._bg(self._write_all)).pack(side="right", padx=4)
        g = ttk.Frame(f)
        g.pack(fill="x", pady=(4, 0))
        for c, h in enumerate(["Khớp", "Chế độ", "Chiều homing", "Tốc độ homing", "Hết giờ", "Tự home khi bật",
                               "Chiều dương motor (Dir)", ""]):
            ttk.Label(g, text=h, style="Hdr.TLabel").grid(row=0, column=c, padx=6, sticky="w")
        self.pw = []
        for j in range(NJ):
            ttk.Label(g, text=f"J{j + 1}").grid(row=1 + j, column=0, padx=6, sticky="w")
            labels = []
            for c in range(1, 7):
                lb = ttk.Label(g, text="?", width=18 if c in (1, 6) else 12)
                lb.grid(row=1 + j, column=c, padx=6, sticky="w")
                labels.append(lb)
            b = ttk.Frame(g)
            b.grid(row=1 + j, column=7, sticky="w")
            ttk.Button(b, text="Đọc", width=5, command=lambda j=j: self._bg(self._read_params, j)).pack(side="left")
            ttk.Button(b, text=f"Ghi {GEAR[j]} RPM", width=10,
                       command=lambda j=j: self._bg(self._write_speed, j)).pack(side="left", padx=2)
            self.pw.append(labels)

    def _build_result(self):
        f = ttk.LabelFrame(self, text="Kết quả để điền vào g_joint_cfg (cột home_off) trong robot.c", padding=6)
        f.pack(side="bottom", fill="x", padx=6, pady=4)
        self.result = tk.Text(f, height=7, font=("Consolas", 10), bg="#fafafa")
        self.result.pack(side="left", fill="x", expand=True)
        b = ttk.Frame(f)
        b.pack(side="left", fill="y", padx=(6, 0))
        ttk.Button(b, text="Cập nhật", command=self._update_result).pack(fill="x")
        ttk.Button(b, text="Sao chép", command=self._copy_result).pack(fill="x", pady=4)
        self._update_result()

    def _build_log(self):
        f = ttk.Frame(self, padding=(6, 0, 6, 6))
        f.pack(side="bottom", fill="x")
        self.logbox = tk.Text(f, height=5, font=("Consolas", 9), state="disabled", bg="#fafafa")
        self.logbox.pack(fill="both", expand=True)

    # ============================================================ tiện ích
    def log(self, msg):
        self.logbox.configure(state="normal")
        self.logbox.insert("end", time.strftime("%H:%M:%S ") + msg + "\n")
        self.logbox.see("end")
        self.logbox.configure(state="disabled")

    def _refresh_ports(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in list_ports.comports()]
        except Exception:                                    # noqa: BLE001
            ports = []
        self.port_cb["values"] = ports
        if ports and not self.port.get():
            self.port.set(ports[0])

    def _ready(self) -> bool:
        if self.link is None:
            messagebox.showwarning("Chưa kết nối", "Hãy kết nối robot hoặc bật mô phỏng.")
            return False
        if self.tlm and self.tlm["sys"] & 0x20:
            messagebox.showwarning("Đang bận", "Firmware đang chạy chuỗi homing / về 0 của công tắc START.\n"
                                               "Tắt công tắc hoặc bấm DỪNG TẤT CẢ trước.")
            return False
        return True

    def _call(self, method, *args, quiet=False):
        if self.link is None:
            messagebox.showwarning("Chưa kết nối", "Hãy kết nối robot hoặc bật mô phỏng.")
            return None
        try:
            st, _ = getattr(self.link, method)(*args)
        except Exception as e:                               # noqa: BLE001
            self.log(f"{method}: lỗi {e}")
            return None
        if not quiet or st != "OK":
            self.log(f"{method}{args}: {st}")
        return st

    def _raw(self, j, data: bytes):
        """Gửi lệnh thô tới driver của khớp j (firmware tự thêm 6B)."""
        return self._call("zdt_raw", self.rows[j].addr, data, quiet=True)

    def _bg(self, fn, *args):
        """Chạy thao tác đọc/ghi thông số ở luồng phụ để giao diện không bị treo."""
        if not self._ready():
            return
        threading.Thread(target=fn, args=args, daemon=True).start()

    def _ui(self, fn, *args):
        """Gọi từ luồng phụ: đẩy việc cập nhật giao diện về luồng chính."""
        self.events.put(("ui", fn, args))

    # ============================================================ kết nối
    def toggle_connect(self):
        if self.link is not None:
            self.link.close()
            self.link, self.tlm = None, None
            self.btn_conn.config(text="Kết nối")
            self.conn_lbl.config(text="● Chưa kết nối", foreground=GRAY)
            return
        try:
            if self.sim.get():
                from sim_link import SimLink
                self.link, name = SimLink(), "robot ảo"
            else:
                from pc_tool import RobotLink
                self.link, name = RobotLink(self.port.get(), int(self.baud.get())), self.port.get()
            self.link.on_event = self._on_event_thread
            st, info = self.link.ping()
            self.link.forward(0)
        except Exception as e:                               # noqa: BLE001
            if self.link is not None:
                self.link.close()
            self.link = None
            messagebox.showerror("Không kết nối được", str(e))
            return
        self.btn_conn.config(text="Ngắt")
        self.conn_lbl.config(text=f"● {name}", foreground=OK_GREEN)
        self.log(f"Kết nối {name}: {st} {info}")
        self._bg(self._read_all)

    def _on_event_thread(self, cmd, p):
        """Chạy ở luồng đọc cổng: chỉ lưu dữ liệu, không chạm vào giao diện."""
        p = bytes(p)
        if cmd == EVT_ZDT_RESP and len(p) >= 2 and p[1] in (0x22, 0x1A):
            self._resp[(p[0], p[1])] = p[1:]
            self._resp_evt.set()
            return
        if cmd == EVT_SERVO_RESP:
            for m in re.finditer(rb"#(\d{3})P(\d{4})!", p):
                if int(m.group(1)) == self._srv_collect_id:
                    with self._srv_lock:
                        if self._srv_samples is not None:
                            self._srv_samples.append(int(m.group(2)))
            return
        if cmd in (EVT_TELEMETRY, EVT_ZDT_STATUS, EVT_HOME_SEQ):
            self.events.put(("evt", cmd, p))

    # ============================================================ vòng cập nhật
    def _poll(self):
        try:
            while True:
                item = self.events.get_nowait()
                if item[0] == "evt":
                    self._on_event(item[1], item[2])
                elif item[0] == "ui":
                    item[1](*item[2])
        except queue.Empty:
            pass
        now = time.time()
        for j, r in enumerate(self.rows):
            busy = now < r.busy_until or r.homing
            st = ["disabled"] if busy or self._seq_running() else ["!disabled"]
            for k in ("cw", "ccw", "run_tbl"):
                self.w[j][k].state(["disabled"] if busy else ["!disabled"])
            for k in ("minus", "plus", "go"):
                self.mw[j][k].state(st)
        self.after(50, self._poll)

    def _on_event(self, cmd, p):
        if cmd == EVT_TELEMETRY:
            try:
                t = parse_telemetry(p)
            except Exception:                                # noqa: BLE001
                return
            self.tlm = t
            self._servo_show_tlm()
            s = t["sys"]
            self.sys_lbl.config(text=("START: đang chạy homing/về 0" if s & 0x20 else "")
                                + ("  CAN bus-off!" if s & 0x02 else ""))
            for j, r in enumerate(self.rows):
                js = t["joints"][j]
                w = self.w[j]
                on = bool(t["online"] >> j & 1)
                w["dot"].config(fg=OK_GREEN if on else BAD_RED)
                ed = self.edir(j)
                r.motor_now = js["deg"] * GEAR[j] * ed if ed else None
                w["q"].config(text=f"{js['deg']:8.2f}°")
                mtxt = "chưa rõ Dir" if r.motor_now is None else fmt_motor(r.motor_now)
                w["m"].config(text=mtxt)
                mw = self.mw[j]
                mw["dot"].config(fg=OK_GREEN if on else BAD_RED)
                mw["q"].config(text=mtxt)
                of = js["oflags"]
                code, stat = js["last"].split("/")
                # chờ 9A xong, kể cả trường hợp 12/22 (đã ở sẵn điểm home) không có sự kiện riêng.
                # Bỏ qua 0.3 s đầu: cờ đọc định kỳ (3C) có thể còn là của lần homing trước.
                if r.homing and time.time() - r.home_t0 > 0.3:
                    if t["homed"] >> j & 1:
                        self._home_done(j, stat if code == "9A" else "9F")
                    elif (code == "9A" and stat == "9E") or (of & 0x0C) == 0x08:
                        self._home_failed(j)
                if r.ref_motor is None and r.home_ok:
                    r.ref_motor = r.motor_now
                if not r.exact and r.ref_motor is not None and r.motor_now is not None:  # lệnh bị dừng giữa chừng: lấy theo vị trí đo
                    r.offset = int(round((r.motor_now - r.ref_motor) * 100))
                    self._show_offset(j)
                if not r.homing:
                    txt, col = ("Home lỗi", BAD_RED) if of & 0x08 else \
                               ("Đã home" if r.home_ok else "Chưa home", OK_GREEN if r.home_ok else GRAY)
                    w["state"].config(text=txt, foreground=col)
        elif cmd == EVT_ZDT_STATUS:
            addr, code, stat = p[0], p[1], p[2]
            if not 1 <= addr <= NJ:
                return
            j, r = addr - 1, self.rows[addr - 1]
            if code == 0xFD:
                r.busy_until = 0.0
                if stat == 0x9F:
                    self.log(f"J{addr}: tới đích" + (f", bù lệch = {fmt_dir(r.offset)}" if r.home_ok else ""))
                else:
                    self.log(f"J{addr}: FD bị từ chối ({stat:02X})")
            elif code == 0x9A:
                if stat == 0x9F:
                    self._home_done(j, "9F")
                elif stat == 0x9E:
                    self._home_failed(j)
                else:
                    self.log(f"J{addr}: 9A trả {stat:02X}")
        elif cmd == EVT_HOME_SEQ:
            self.log(f"[START] trạng thái {p[0]} J{p[1]} lỗi {p[2]}")

    def _home_done(self, j, how):
        r = self.rows[j]
        if not r.homing:
            return
        r.homing, r.home_ok = False, True
        r.offset, r.exact, r.ref_motor = 0, True, None      # mốc mới: lấy ở telemetry kế tiếp
        self._show_offset(j)
        self.w[j]["state"].config(text="Đã home", foreground=OK_GREEN)
        self.log(f"J{j + 1}: homing xong{' (đã ở sẵn điểm home)' if how in ('12', '22') else ''}. "
                 "Mốc bù lệch đặt lại = 0. Quay CW/CCW để căn về vị trí 0 thật.")

    def _home_failed(self, j):
        r = self.rows[j]
        if not r.homing:
            return
        r.homing, r.home_ok = False, False
        self.w[j]["state"].config(text="Home lỗi", foreground=BAD_RED)
        self.log(f"J{j + 1}: homing THẤT BẠI (9E / hết giờ). Kiểm tra công tắc, chiều homing, thời gian chờ.")

    # ============================================================ 1. homing từng khớp
    def home(self, j):
        if not self._ready():
            return
        mode = self.w[j]["mode"].current()
        mask = 1 << j
        if self._call("enable", mask, 1, quiet=True) != "OK":
            return
        if self._call("home", mask, mode) == "OK":
            r = self.rows[j]
            r.homing, r.home_ok, r.home_t0 = True, False, time.time()
            self.w[j]["state"].config(text="Đang homing…", foreground="#e65100")
            p = r.drv_params
            spd = f"{p['speed']} RPM" if p else "theo driver"
            self.log(f"J{j + 1}: homing chế độ {mode}, tốc độ {spd} (đặt bằng {GEAR[j]} RPM ở khung dưới)")

    def stop_joint(self, j):
        if self.link is None:
            return
        r = self.rows[j]
        if r.homing:
            self._raw(j, bytes([0x9C, 0x48]))                # thoát homing
        self._call("stop", 1 << j)                           # FE: dừng motor
        r.homing = False
        if time.time() < r.busy_until:
            r.exact = False                                  # quay dở: tính lại bù lệch theo vị trí đo
        r.busy_until = 0.0
        self.w[j]["state"].config(text="Đã dừng", foreground=BAD_RED)

    def stop_all(self):
        self._seq_stop.set()
        if self.link is None:
            return
        for j, r in enumerate(self.rows):
            if r.homing:
                self._raw(j, bytes([0x9C, 0x48]))
            if time.time() < r.busy_until:
                r.exact = False
            r.homing, r.busy_until = False, 0.0
        self._call("stop", 0xFF)
        self.log("■ DỪNG TẤT CẢ")

    # ============================================================ 2. quay trục motor
    def _move_motor(self, j, cdeg, why) -> bool:
        """Quay trục motor khớp j một góc tương đối cdeg (0.01°), tốc độ = tỉ số truyền."""
        if not self._ready() or cdeg == 0:
            return False
        r = self.rows[j]
        if r.homing or time.time() < r.busy_until:
            return False
        rpm = GEAR[j]                                        # = 1 RPM ở khớp
        acc = max(1, round(ACC_DPS2[j] * GEAR[j] / 6))       # RPM/s, như firmware
        if self._raw(j, fd_relative(cdeg, rpm, acc)) != "OK":
            return False
        t = abs(cdeg) / 100 / (rpm * 6) + rpm / acc          # thời gian ước tính (s)
        r.busy_until = time.time() + t + 3.0                 # chờ 9F, quá hạn thì mở khoá lại
        r.offset += cdeg
        self._show_offset(j)
        self.log(f"J{j + 1}: {why} {fmt_dir(cdeg)} trục motor ({cdeg / 100 / GEAR[j]:+.3f}° khớp), "
                 f"{rpm} RPM, ~{t:.1f} s")
        return True

    def jog(self, j, sign):
        try:
            step = float(self.w[j]["step"].get().replace(",", "."))
            if not 0 < step <= 3600:
                raise ValueError
        except ValueError:
            messagebox.showerror("Sai dữ liệu", "Bước phải là số dương (độ trục motor), tối đa 3600.")
            return
        if not self.rows[j].home_ok and not messagebox.askyesno(
                "Chưa homing", f"J{j + 1} chưa homing trong phiên này: số bù lệch đo được sẽ không có ý nghĩa.\n"
                               "Vẫn quay?"):
            return
        self._move_motor(j, sign * int(round(step * 100)), "quay")

    # ============================================================ 4. di chuyển theo góc khớp
    def _speed(self, j):
        try:
            v = float(self.mv_speed.get().replace(",", "."))
            if v <= 0:
                raise ValueError
        except ValueError:
            v = 6.0
        return min(v, VMAX_DPS[j])

    def _joint_homed(self, j):
        return self.rows[j].home_ok or bool(self.tlm and self.tlm["homed"] >> j & 1)

    def _seq_running(self):
        return self._seq_thread is not None and self._seq_thread.is_alive()

    def _send_joint(self, j, deg, absolute) -> str | None:
        """Gửi FD theo GÓC KHỚP (không dùng giao diện -> gọi được từ luồng phụ).
        Trả về None nếu đã gửi, ngược lại là lý do từ chối."""
        r = self.rows[j]
        if r.homing or time.time() < r.busy_until:
            return "đang chạy"
        cur = self.tlm["joints"][j]["deg"] if self.tlm else None
        if absolute and cur is None:
            return "chưa có vị trí hiện tại"
        v = self._speed(j)
        rpm = v * GEAR[j] / 6.0
        acc = max(1, round(ACC_DPS2[j] * GEAR[j] / 6))
        ed = self.edir(j)
        if ed is None:
            return "chưa biết chiều"
        motor_cdeg = int(round(deg * GEAR[j] * ed * 100))
        if not absolute and motor_cdeg == 0:
            return "bước = 0"
        try:
            st, _ = self.link.zdt_raw(r.addr, fd_cmd(motor_cdeg, rpm, acc, 0x01 if absolute else 0x02))
        except Exception as e:                               # noqa: BLE001
            return f"lỗi {e}"
        if st != "OK":
            return st
        dist = abs(deg - cur) if absolute else abs(deg)
        r.busy_until = time.time() + dist / v + v / ACC_DPS2[j] + 3.0
        if r.home_ok:                                        # chỉ tính vào bù lệch khi đã có mốc home
            if absolute:
                r.exact = False                              # tính lại theo vị trí đo
            else:
                r.offset += motor_cdeg
            self._ui(self._show_offset, j)
        self._ui(self.log, f"J{j + 1}: " + (f"đi tới {deg:.2f}°" if absolute else f"quay {deg:+.2f}°")
                 + f" khớp, {v:g} °/s ({rpm:.1f} RPM motor)")
        return None

    def jog_joint(self, j, sign):
        if not self._ready():
            return
        try:
            step = float(self.mw[j]["step"].get().replace(",", "."))
            if not 0 < step <= 180:
                raise ValueError
        except ValueError:
            messagebox.showerror("Sai dữ liệu", "Bước phải là số dương (độ khớp), tối đa 180.")
            return
        why = self._send_joint(j, sign * step, absolute=False)
        if why:
            self.log(f"J{j + 1}: không quay - {why}")

    def _target(self, j):
        return float(self.mw[j]["tgt"].get().replace(",", "."))

    def goto_joint(self, j):
        if not self._ready():
            return
        try:
            tgt = self._target(j)
        except ValueError:
            messagebox.showerror("Sai dữ liệu", f"Góc đích J{j + 1} phải là số.")
            return
        if not self._joint_homed(j) and not messagebox.askyesno(
                "Chưa homing", f"J{j + 1} chưa homing: góc hiện tại chỉ là toạ độ driver lúc bật nguồn, "
                               f"'đi tới {tgt:g}°' có thể không đúng tư thế thật.\n"
                               "Vẫn chạy?"):
            return
        why = self._send_joint(j, tgt, absolute=True)
        if why:
            self.log(f"J{j + 1}: không chạy - {why}")

    def _tgt_from_current(self, j):
        if self.tlm:
            self.mw[j]["tgt"].set(f"{self.tlm['joints'][j]['deg']:.2f}")

    def _tgt_all_current(self):
        for j in range(NJ):
            self._tgt_from_current(j)

    def _save_pose(self):
        try:
            q = [self._target(j) for j in range(NJ)]
        except ValueError:
            messagebox.showerror("Sai dữ liệu", "Góc đích phải là số.")
            return
        with open(POSE_FILE, "w", encoding="utf-8") as fp:
            json.dump({"name": "homing_pose", "q_deg": q, "order": self.mv_order.get(),
                       "speed_dps": self.mv_speed.get()}, fp, ensure_ascii=False, indent=1)
        self.log(f"Đã lưu tư thế: {q}")

    def _load_pose(self, quiet=False):
        try:
            with open(POSE_FILE, encoding="utf-8") as fp:
                d = json.load(fp)
            for j, x in enumerate(d["q_deg"][:NJ]):
                self.mw[j]["tgt"].set(f"{float(x):.2f}")
            self.mv_order.set(d.get("order", DEFAULT_ORDER))
            self.mv_speed.set(str(d.get("speed_dps", "6")))
            self.log(f"Đã mở tư thế: {d['q_deg']}")
        except FileNotFoundError:
            if not quiet:
                messagebox.showinfo("Chưa có", "Chưa lưu tư thế nào.")
        except Exception as e:                               # noqa: BLE001
            if not quiet:
                messagebox.showerror("Không mở được", str(e))

    def goto_pose(self, sequential):
        if not self._ready() or self._seq_running():
            return
        try:
            tgt = [self._target(j) for j in range(NJ)]
            order = [int(x) - 1 for x in self.mv_order.get().replace(",", " ").split()] if sequential \
                else list(range(NJ))
            if sorted(set(order)) != sorted(order) or not all(0 <= j < NJ for j in order):
                raise ValueError("Thứ tự phải là các số khớp 1..6, không lặp, ví dụ: 4 6 2 1 3 5")
        except ValueError as e:
            messagebox.showerror("Sai dữ liệu", str(e) if "Thứ tự" in str(e) else "Góc đích phải là số.")
            return
        not_homed = [j + 1 for j in order if not self._joint_homed(j)]
        msg = "Đi tới tư thế:\n" + "\n".join(f"  J{j + 1}: {tgt[j]:.2f}°" for j in order)
        msg += f"\n\n{'Lần lượt' if sequential else 'Cùng lúc'}, {self.mv_speed.get()} °/s."
        if not_homed:
            msg += (f"\n\nCHƯA HOMING: J{', J'.join(map(str, not_homed))} - toạ độ chưa phải góc thật, "
                    "chỉ chạy khi bạn chắc toạ độ hiện tại đúng.")
        if not messagebox.askyesno("Xác nhận", msg):
            return
        self._seq_stop.clear()
        self._seq_thread = threading.Thread(target=self._pose_worker, args=(tgt, order, sequential), daemon=True)
        self._seq_thread.start()

    def _pose_worker(self, tgt, order, sequential):
        def wait_idle(js):
            while any(time.time() < self.rows[j].busy_until for j in js):
                if self._seq_stop.wait(0.05):
                    return False
            return True

        def set_lbl(t):
            self._ui(lambda: self.seq_lbl.config(text=t))

        if sequential:
            for k, j in enumerate(order):
                set_lbl(f"Đang chạy J{j + 1} ({k + 1}/{len(order)})")
                cur = self.tlm["joints"][j]["deg"] if self.tlm else None
                if cur is not None and abs(cur - tgt[j]) < 0.05:
                    continue
                why = self._send_joint(j, tgt[j], absolute=True)
                if why:
                    self._ui(self.log, f"Tư thế: dừng tại J{j + 1} - {why}")
                    set_lbl("Dừng (lỗi)")
                    return
                if not wait_idle([j]):
                    set_lbl("Đã dừng")
                    return
        else:
            set_lbl("Đang chạy cả 6 khớp")
            for j in order:
                why = self._send_joint(j, tgt[j], absolute=True)
                if why and why != "bước = 0":
                    self._ui(self.log, f"Tư thế: J{j + 1} không chạy - {why}")
            if not wait_idle(order):
                set_lbl("Đã dừng")
                return
        set_lbl("Đã tới tư thế ✔")
        self._ui(self.log, "Đã tới tư thế")

    def back_to_ref(self, j):
        r = self.rows[j]
        if r.offset:
            off = r.offset
            if self._move_motor(j, -off, "về mốc"):
                r.offset = 0
                self._show_offset(j)

    def set_ref(self, j):
        r = self.rows[j]
        r.offset, r.exact, r.ref_motor = 0, True, r.motor_now
        self._show_offset(j)
        self.log(f"J{j + 1}: đặt mốc tại vị trí hiện tại, bù lệch = 0")

    def run_table(self, j):
        if OFFSET_TABLE[j] == 0:
            self.log(f"J{j + 1}: robot.c không có bù lệch cho khớp này")
            return
        self._move_motor(j, OFFSET_TABLE[j], "chạy thử bù lệch theo robot.c:")

    def _show_offset(self, j):
        r = self.rows[j]
        self.w[j]["off"].config(text=("" if r.exact else "≈") + fmt_dir(r.offset))
        self._update_result()

    # ============================================================ 3. thông số homing của driver
    def edir(self, j):
        """Chiều khớp so với chiều trong lệnh FD (byte hướng tuyệt đối, 00 = CW): chỉ phụ thuộc DIR.
        Menu Dir của driver chỉ ảnh hưởng giá trị đọc về - firmware v0.12 đã tự xử lý khi báo góc khớp."""
        return DIR[j]

    def _read_code(self, j, code, timeout=0.6):
        """Gửi lệnh đọc 'code' tới driver khớp j, chờ phản hồi chuyển tiếp. Chạy ở luồng phụ."""
        key = (self.rows[j].addr, code)
        self._resp.pop(key, None)
        self._resp_evt.clear()
        self.link.forward(0x01)                              # bật chuyển tiếp phản hồi ZDT
        try:
            self.link.zdt_raw(key[0], bytes([code]))
            t_end = time.time() + timeout
            while key not in self._resp and time.time() < t_end:
                self._resp_evt.wait(0.05)
                self._resp_evt.clear()
        finally:
            self.link.forward(0x00)
        return self._resp.get(key)

    def _read1A(self, j):
        b = self._read_code(j, 0x1A)
        if b is None or len(b) < 3:
            return None
        return bool(b[-2] & 0x10)                            # bit4 MotDir (byte ngay trước 6B): 1 = CCW

    def _read22(self, j):
        """Đọc thông số homing (22). Chạy ở luồng phụ."""
        b = self._read_code(j, 0x22)
        if b is None or len(b) < 17:
            return None
        mode, d, spd, tmo, sl_rpm, sl_ma, sl_ms, pot = struct.unpack(">BBHIHHHB", b[1:16])
        return dict(mode=mode, dir=d, speed=spd, timeout=tmo, sl_rpm=sl_rpm, sl_ma=sl_ma, sl_ms=sl_ms, pot=pot)

    def _show_params(self, j, p):
        lb = self.pw[j]
        ccw = self.motdir_ccw[j]
        lb[5].config(text="?" if ccw is None else ("CCW (firmware đảo dấu khi đọc)" if ccw else "CW"),
                     foreground=BAD_RED if ccw is None else ("#e65100" if ccw else "black"))
        if p is None:
            for x in lb[:5]:
                x.config(text="không đọc được", foreground=BAD_RED)
            return
        self.rows[j].drv_params = p
        ok_spd = p["speed"] == GEAR[j]
        vals = [(HOME_MODES[p["mode"]] if p["mode"] < len(HOME_MODES) else str(p["mode"]), None),
                ("CW" if p["dir"] == 0 else "CCW", None),
                (f"{p['speed']} RPM" + ("" if ok_spd else f"  (≠ {GEAR[j]})"), OK_GREEN if ok_spd else "#e65100"),
                (f"{p['timeout'] / 1000:g} s", None),
                ("Bật" if p["pot"] else "Tắt", "#e65100" if p["pot"] else None)]
        for x, (t, c) in zip(lb, vals):
            x.config(text=t, foreground=c or "black")

    def _read_params(self, j):
        with self._io:
            ccw = self._read1A(j)
            if ccw is not None:
                self.motdir_ccw[j] = ccw
            p = self._read22(j)
        self._ui(self._show_params, j, p)

    def _read_all(self):
        for j in range(NJ):
            self._read_params(j)

    def _write_speed(self, j):
        try:
            tmo = int(self.tmo.get())
            if not 1000 <= tmo <= 600000:
                raise ValueError
        except ValueError:
            self._ui(messagebox.showerror, "Sai dữ liệu", "Thời gian chờ phải trong 1000…600000 ms.")
            return
        with self._io:
            p = self._read22(j)
            if p is None:
                self._ui(self.log, f"J{j + 1}: không đọc được thông số homing, không ghi")
                self._ui(self._show_params, j, None)
                return
            # giữ nguyên các thông số khác, chỉ đổi tốc độ (= tỉ số truyền) và thời gian chờ
            data = struct.pack(">BBBBBHIHHHB", 0x4C, 0xAE, 1 if self.store.get() else 0, p["mode"], p["dir"],
                               GEAR[j], tmo, p["sl_rpm"], p["sl_ma"], p["sl_ms"], p["pot"])
            st, _ = self.link.zdt_raw(self.rows[j].addr, data)
            time.sleep(0.15)
            p2 = self._read22(j)
        ok = st == "OK" and p2 is not None and p2["speed"] == GEAR[j] and p2["timeout"] == tmo
        self._ui(self._show_params, j, p2)
        self._ui(self.log, f"J{j + 1}: ghi tốc độ homing {GEAR[j]} RPM, chờ tối đa {tmo / 1000:g} s"
                           + (" (lưu)" if self.store.get() else " (tạm, mất khi tắt nguồn)")
                           + (": OK" if ok else ": KHÔNG THÀNH CÔNG"))

    def _write_all(self):
        for j in range(NJ):
            self._write_speed(j)

    # ============================================================ kết quả
    def _update_result(self):
        lines = ["/* home_offset_motor_cdeg (độ trục motor x100; CW = +, CCW = −) */"]
        for j, r in enumerate(self.rows):
            mark = "" if r.exact else "  (≈ theo vị trí đo, nên đo lại)"
            if r.home_ok or r.offset:
                lines.append(f"J{j + 1}: {r.offset:7d}   /* {fmt_dir(r.offset):>12}  = khớp {r.offset / 100 / GEAR[j]:+.2f}° */"
                             f"   robot.c hiện tại: {OFFSET_TABLE[j]}{mark}")
            else:
                lines.append(f"J{j + 1}: (chưa đo)   robot.c hiện tại: {OFFSET_TABLE[j]}")
        self.result.delete("1.0", "end")
        self.result.insert("1.0", "\n".join(lines))

    def _copy_result(self):
        self.clipboard_clear()
        self.clipboard_append(self.result.get("1.0", "end").strip())
        self.log("Đã sao chép kết quả")

    def _on_close(self):
        if self.link is not None:
            self.link.close()
        self.destroy()


if __name__ == "__main__":
    HomingTool().mainloop()
