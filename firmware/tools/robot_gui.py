#!/usr/bin/env python3
"""
robot_gui.py - giao diện điều khiển thử cánh tay robot 7 DOF.

    pip install pyserial numpy matplotlib
    python robot_gui.py

- Kết nối cổng COM (460800 từ firmware v0.24; firmware cũ: gõ 921600 vào ô baud) hoặc tick "Mô phỏng" để chạy với robot ảo.
- Theo dõi góc khớp, homing / về 0 / dừng khẩn (phím Esc).
- Jog: nhập 7 góc rồi "Đi tới" (MOVE_JOINTS_SYNC).
- Danh sách điểm -> "Lập quỹ đạo" (đa thức bậc 5) -> xem đồ thị -> "Chạy" (stream 50 Hz).
"""
from __future__ import annotations

# Module dùng chung (pc_tool, sim_link, traj_runner, trajectory) chỉ có MỘT bản: robot7dof_bridge/robot7dof_bridge.
import os as _os
import sys as _sys
_sys.path.insert(0, _os.path.normpath(_os.path.join(_os.path.dirname(_os.path.abspath(__file__)),
                                                    "..", "..", "robot7dof_bridge", "robot7dof_bridge")))

import queue
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

import trajectory as trj
from pc_tool import DEFAULT_BAUD, EVT_HOME_SEQ, EVT_TELEMETRY, HOME_ERR, HOME_STATE, MR_NOT_HOMED, parse_telemetry, reason_text, GRIP_STATE
from traj_runner import LegacyStreamRunner, StreamRunner

PLAY_MODES = [
    "MCU canh nhịp + F1/FC như v0.13 (mặc định)",
    "MCU: FB nhìn trước + bù (v0.15)",
    "MCU: FD hình thang nhìn trước (thử)",
    "MCU: FB như v0.14 (để so sánh)",
    "PC canh giờ + FC (firmware cũ)",
]

NJ = trj.NUM_JOINTS
GRIP_MIN, GRIP_MAX = 1500, 2300                  # firmware v0.18: 1500 mở hoàn toàn .. 2300 đóng hoàn toàn
GRIP_WORDS = {"mở": 1500, "mo": 1500, "open": 1500, "đóng": 2300, "dong": 2300, "close": 2300,
              "bình thường": 1800, "binh thuong": 1800, "bt": 1800, "normal": 1800}


def parse_grip(text: str):
    """'' -> None; số µs; hoặc chữ: mở / đóng / bt (bình thường)."""
    t = text.strip().lower()
    if not t:
        return None
    if t in GRIP_WORDS:
        return GRIP_WORDS[t]
    return int(t)


class WaypointDialog(tk.Toplevel):
    """Cửa sổ thêm / sửa một điểm."""

    def __init__(self, master, wp: trj.Waypoint, title="Điểm"):
        super().__init__(master)
        self.title(title)
        self.resizable(False, False)
        self.result = None
        f = ttk.Frame(self, padding=10)
        f.pack(fill="both")
        ttk.Label(f, text="Tên").grid(row=0, column=0, sticky="w")
        self.name = tk.StringVar(value=wp.name)
        ttk.Entry(f, textvariable=self.name, width=22).grid(row=0, column=1, columnspan=3, sticky="we")
        self.qv = []
        lim = trj.JointLimits.default()
        for j in range(NJ):
            r = 1 + j
            ttk.Label(f, text=f"J{j + 1} (°)").grid(row=r, column=0, sticky="w")
            v = tk.StringVar(value=f"{wp.q[j]:.2f}")
            ttk.Entry(f, textvariable=v, width=10).grid(row=r, column=1, sticky="w")
            ttk.Label(f, text=f"[{lim.qmin[j]:.0f} … {lim.qmax[j]:.0f}]", foreground="gray").grid(
                row=r, column=2, sticky="w")
            self.qv.append(v)
        ttk.Label(f, text="Dừng tại điểm (s)").grid(row=9, column=0, sticky="w")
        self.dwell = tk.StringVar(value=f"{wp.dwell:g}")
        ttk.Entry(f, textvariable=self.dwell, width=10).grid(row=9, column=1, sticky="w")
        ttk.Label(f, text=f"Gripper (µs, trống = giữ)").grid(row=10, column=0, sticky="w")
        self.grip = tk.StringVar(value="" if wp.gripper_us is None else str(wp.gripper_us))
        ttk.Entry(f, textvariable=self.grip, width=10).grid(row=10, column=1, sticky="w")
        ttk.Label(f, text=f"[{GRIP_MIN} … {GRIP_MAX}] hoặc: mở / bt / đóng", foreground="gray").grid(
            row=10, column=2, sticky="w")
        b = ttk.Frame(f)
        b.grid(row=11, column=0, columnspan=3, pady=(10, 0))
        ttk.Button(b, text="OK", command=self._ok).pack(side="left", padx=4)
        ttk.Button(b, text="Huỷ", command=self.destroy).pack(side="left", padx=4)
        self.bind("<Return>", lambda e: self._ok())
        self.transient(master)
        self.grab_set()

    def _ok(self):
        try:
            q = [float(v.get()) for v in self.qv]
            dwell = float(self.dwell.get() or 0)
            grip = parse_grip(self.grip.get())
            if grip is not None and not GRIP_MIN <= grip <= GRIP_MAX:
                raise ValueError(f"Gripper phải trong {GRIP_MIN}…{GRIP_MAX} µs")
            if dwell < 0:
                raise ValueError("Thời gian dừng phải ≥ 0")
        except ValueError as e:
            messagebox.showerror("Sai dữ liệu", str(e), parent=self)
            return
        self.result = trj.Waypoint(q, dwell, grip, self.name.get().strip())
        self.destroy()


class RobotGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Robot 7 DOF - điều khiển thử")
        self.geometry("1400x860")
        self.minsize(1200, 760)
        self.link = None
        self.events = queue.Queue()
        self.tlm = None
        self.tlm_time = 0.0
        self.waypoints: list[trj.Waypoint] = []
        self.traj: trj.Trajectory | None = None
        self.runner: StreamRunner | None = None
        self.run_t0 = None
        self.run_dt = None
        self._t0_lo, self._t0_hi = -1e18, 1e18
        self.actual_log: list[tuple] = []

        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("Stop.TButton", foreground="white", background="#c62828", font=("Segoe UI", 11, "bold"))
        style.map("Stop.TButton", background=[("active", "#e53935")])
        style.configure("Run.TButton", font=("Segoe UI", 10, "bold"))
        style.configure("Small.TButton", padding=(4, 2))
        style.configure("Run.Horizontal.TProgressbar", background="#2e7d32", troughcolor="#e0e0e0")

        self._build_top()
        self._build_log()                       # đặt trước để luôn nằm ở đáy cửa sổ
        body = ttk.Frame(self)
        body.pack(fill="both", expand=True, padx=6, pady=4)
        left = ttk.Frame(body, width=330)
        left.pack(side="left", fill="y")
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True, padx=(6, 0))
        self._build_status(left)
        self._build_actions(left)
        self._build_jog(left)
        self._build_waypoints(right)
        self._build_plan(right)
        self._build_plot(right)

        self.bind("<Escape>", lambda e: self.emergency_stop())
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(50, self._poll)
        self._load_demo()
        self.log("Sẵn sàng. Chọn cổng COM và bấm Kết nối, hoặc tick 'Mô phỏng'. Phím Esc = DỪNG KHẨN.")

    # =============================================================== giao diện
    def _build_top(self):
        f = ttk.Frame(self, padding=(6, 6, 6, 0))
        f.pack(fill="x")
        ttk.Label(f, text="Cổng").pack(side="left")
        self.port = tk.StringVar()
        self.port_cb = ttk.Combobox(f, textvariable=self.port, width=14)
        self.port_cb.pack(side="left", padx=4)
        ttk.Button(f, text="↻", width=3, command=self._refresh_ports).pack(side="left")
        ttk.Label(f, text="Baud").pack(side="left", padx=(10, 0))
        self.baud = tk.StringVar(value=str(DEFAULT_BAUD))
        ttk.Entry(f, textvariable=self.baud, width=8).pack(side="left", padx=4)
        self.sim = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text="Mô phỏng (không cần robot)", variable=self.sim).pack(side="left", padx=10)
        self.btn_conn = ttk.Button(f, text="Kết nối", command=self.toggle_connect)
        self.btn_conn.pack(side="left")
        self.conn_lbl = ttk.Label(f, text="● Chưa kết nối", foreground="gray")
        self.conn_lbl.pack(side="left", padx=10)
        ttk.Button(f, text="DỪNG KHẨN (Esc)", style="Stop.TButton",
                   command=self.emergency_stop).pack(side="right")
        self._refresh_ports()

    def _build_status(self, parent):
        f = ttk.LabelFrame(parent, text="Trạng thái", padding=6)
        f.pack(fill="x")
        self.q_lbl, self.on_lbl = [], []
        for j in range(NJ):
            ttk.Label(f, text=f"J{j + 1}", width=4).grid(row=j, column=0, sticky="w")
            dot = tk.Label(f, text="●", fg="gray")
            dot.grid(row=j, column=1)
            lb = ttk.Label(f, text="---", width=9, anchor="e", font=("Consolas", 11))
            lb.grid(row=j, column=2, sticky="e")
            ttk.Label(f, text="°").grid(row=j, column=3, sticky="w")
            self.q_lbl.append(lb)
            self.on_lbl.append(dot)
        ttk.Label(f, text="Grip", width=4).grid(row=NJ, column=0, sticky="w")
        self.grip_dot = tk.Label(f, text="●", fg="gray")
        self.grip_dot.grid(row=NJ, column=1)
        self.grip_lbl = ttk.Label(f, text="---", width=9, anchor="e", font=("Consolas", 11))
        self.grip_lbl.grid(row=NJ, column=2, sticky="e")
        ttk.Label(f, text="µs").grid(row=NJ, column=3, sticky="w")
        self.grip_st = ttk.Label(f, text="", foreground="gray")
        self.grip_st.grid(row=NJ + 1, column=0, columnspan=4, sticky="w")
        self.flags_lbl = ttk.Label(f, text="", foreground="#1565c0", wraplength=290, justify="left")
        self.flags_lbl.grid(row=NJ + 2, column=0, columnspan=4, sticky="w", pady=(6, 0))

    def _build_actions(self, parent):
        f = ttk.LabelFrame(parent, text="Lệnh nhanh", padding=6)
        f.pack(fill="x", pady=4)
        btns = [("Homing", lambda: self._cmd("home_seq", "start")),
                ("Về 0", lambda: self._cmd("home_seq", "park")),
                ("Bật giữ trục", lambda: self._cmd("enable", 0x7F, 1)),
                ("Xoá bảo vệ", lambda: self._cmd("clear_protect", 0x3F))]
        for i, (t, c) in enumerate(btns):
            ttk.Button(f, text=t, command=c).grid(row=i // 2, column=i % 2, sticky="we", padx=2, pady=2)
        f.columnconfigure((0, 1), weight=1)
        g = ttk.Frame(f)
        g.grid(row=2, column=0, columnspan=2, sticky="we", pady=(6, 0))
        gb = ttk.Frame(f)
        gb.grid(row=3, column=0, columnspan=2, sticky="we", pady=(4, 0))
        ttk.Label(gb, text="Gripper").pack(side="left")
        for txt, k in (("Mở (1500)", "open"), ("Bình thường (1800)", "normal"), ("Đóng (2300)", "close")):
            ttk.Button(gb, text=txt, command=lambda k=k: self._cmd("gripper", k)).pack(side="left", padx=2)
        ttk.Label(g, text="Gripper µs").pack(side="left")
        self.grip_var = tk.IntVar(value=1800)
        ttk.Scale(g, from_=GRIP_MIN, to=GRIP_MAX, variable=self.grip_var, orient="horizontal",
                  command=lambda v: self.grip_val.config(text=f"{int(float(v))}")).pack(
            side="left", fill="x", expand=True, padx=4)
        self.grip_val = ttk.Label(g, text="1800", width=5)
        self.grip_val.pack(side="left")
        ttk.Button(g, text="Gửi", width=5,
                   command=lambda: self._cmd("servo_move", 1, int(self.grip_var.get()), 500)).pack(side="left")

    def _build_jog(self, parent):
        f = ttk.LabelFrame(parent, text="Đi tới (đồng bộ)", padding=6)
        f.pack(fill="x")
        lim = trj.JointLimits.default()
        self.jog_vars = []
        for j in range(NJ):
            ttk.Label(f, text=f"J{j + 1}").grid(row=j, column=0, sticky="w")
            v = tk.DoubleVar(value=0.0)
            ttk.Spinbox(f, textvariable=v, from_=lim.qmin[j], to=lim.qmax[j], increment=1.0,
                        width=8, format="%.2f").grid(row=j, column=1, padx=4, pady=0)
            ttk.Label(f, text=f"[{lim.qmin[j]:.0f}, {lim.qmax[j]:.0f}]", foreground="gray").grid(
                row=j, column=2, sticky="w")
            self.jog_vars.append(v)
        r = NJ
        ttk.Label(f, text="Tốc độ %").grid(row=r, column=0, sticky="w")
        self.jog_pct = tk.IntVar(value=30)
        ttk.Spinbox(f, textvariable=self.jog_pct, from_=1, to=100, width=8).grid(row=r, column=1, padx=4)
        b = ttk.Frame(f)
        b.grid(row=r + 1, column=0, columnspan=3, sticky="we", pady=(6, 0))
        ttk.Button(b, text="Lấy vị trí hiện tại", command=self._jog_from_current).pack(side="left", fill="x",
                                                                                       expand=True)
        ttk.Button(b, text="Đi tới", style="Run.TButton", command=self._jog_go).pack(side="left", fill="x",
                                                                                     expand=True, padx=(4, 0))
        ttk.Button(f, text="➕ Thêm vào danh sách điểm", command=self._wp_add_from_jog).grid(
            row=r + 2, column=0, columnspan=3, sticky="we", pady=(4, 0))

    def _build_waypoints(self, parent):
        f = ttk.LabelFrame(parent, text="Danh sách điểm (góc khớp, °)", padding=6)
        f.pack(fill="x")
        cols = ["#", "Tên"] + [f"J{j + 1}" for j in range(NJ)] + ["Dừng (s)", "Gripper"]
        self.tree = ttk.Treeview(f, columns=cols, show="headings", height=7, selectmode="browse")
        for c in cols:
            self.tree.heading(c, text=c)
            w = 34 if c == "#" else 110 if c == "Tên" else 68
            self.tree.column(c, width=w, anchor="center", stretch=c == "Tên")
        self.tree.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(f, orient="vertical", command=self.tree.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.bind("<Double-1>", lambda e: self._wp_edit())
        f.columnconfigure(0, weight=1)
        b = ttk.Frame(f)
        b.grid(row=1, column=0, columnspan=2, sticky="we", pady=(4, 0))
        for t, c in [("➕ Vị trí hiện tại", self._wp_add_current), ("➕ Nhập tay", self._wp_add_manual),
                     ("Sửa", self._wp_edit), ("Xoá", self._wp_delete), ("▲", lambda: self._wp_move(-1)),
                     ("▼", lambda: self._wp_move(1)), ("Xoá hết", self._wp_clear),
                     ("Mở…", self._wp_open), ("Lưu…", self._wp_save), ("Ví dụ", self._load_demo)]:
            ttk.Button(b, text=t, command=c, style="Small.TButton", width=len(t) + 2).pack(side="left", padx=1)

    def _build_plan(self, parent):
        f = ttk.LabelFrame(parent, text="Quỹ đạo (đa thức bậc 5)", padding=6)
        f.pack(fill="x", pady=(6, 2))
        ttk.Label(f, text="Tốc độ %").pack(side="left")
        self.plan_pct = tk.IntVar(value=50)
        ttk.Spinbox(f, textvariable=self.plan_pct, from_=1, to=100, width=5).pack(side="left", padx=4)
        ttk.Label(f, text="Chu kỳ gửi").pack(side="left", padx=(8, 0))
        self.dt_ms = tk.StringVar(value="20")
        ttk.Combobox(f, textvariable=self.dt_ms, values=["10", "20", "50", "100"], width=5,
                     state="readonly").pack(side="left", padx=4)
        ttk.Label(f, text="ms").pack(side="left")
        self.from_current = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="Bắt đầu từ vị trí hiện tại", variable=self.from_current).pack(side="left",
                                                                                                padx=10)
        ttk.Button(f, text="Lập quỹ đạo", command=self.plan_traj).pack(side="left", padx=2)
        self.btn_run = ttk.Button(f, text="▶ Chạy", style="Run.TButton", command=self.run_traj)
        self.btn_run.pack(side="left", padx=2)
        ttk.Button(f, text="■ Dừng", command=self.stop_traj).pack(side="left", padx=2)
        # hàng chọn cách phát quỹ đạo (để so sánh trên robot thật)
        mf = ttk.Frame(f.master)
        mf.pack(fill="x", after=f, pady=(0, 2))
        ttk.Label(mf, text="Cách phát").pack(side="left")
        self.play_mode = tk.StringVar(value=PLAY_MODES[0])
        ttk.Combobox(mf, textvariable=self.play_mode, values=PLAY_MODES, width=34,
                     state="readonly").pack(side="left", padx=4)
        ttk.Label(mf, text="Bù vòng kín %").pack(side="left", padx=(8, 0))
        self.fb_pct = tk.IntVar(value=60)
        ttk.Spinbox(mf, textvariable=self.fb_pct, from_=0, to=100, increment=10, width=5).pack(side="left", padx=4)
        # thanh tiến độ ở hàng riêng bên dưới để luôn đủ rộng
        pf = ttk.Frame(f.master)
        pf.pack(fill="x", after=mf, pady=(0, 4))
        self.prog_lbl = ttk.Label(pf, text="", width=14, anchor="e")
        self.prog_lbl.pack(side="right")
        self.prog = ttk.Progressbar(pf, maximum=1000, style="Run.Horizontal.TProgressbar")
        self.prog.pack(side="left", fill="x", expand=True, padx=(0, 4))

    def _build_plot(self, parent):
        f = ttk.Frame(parent)
        f.pack(fill="both", expand=True)
        top = ttk.Frame(f)
        top.pack(fill="x")
        ttk.Label(top, text="Hiện khớp:").pack(side="left")
        self.show_j = []
        for j in range(NJ):
            v = tk.BooleanVar(value=True)
            ttk.Checkbutton(top, text=f"J{j + 1}", variable=v, command=self._redraw).pack(side="left")
            self.show_j.append(v)
        self.plan_info = ttk.Label(top, text="", foreground="#2e7d32")
        self.plan_info.pack(side="right")
        self.fig = Figure(figsize=(8, 5), dpi=90)
        self.canvas = FigureCanvasTkAgg(self.fig, master=f)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.vlines = []

    def _build_log(self):
        f = ttk.Frame(self, padding=(6, 0, 6, 6))
        f.pack(side="bottom", fill="x")
        self.logbox = tk.Text(f, height=6, font=("Consolas", 9), state="disabled", bg="#fafafa")
        self.logbox.pack(fill="x")

    # =============================================================== tiện ích
    def log(self, msg: str):
        self.logbox.configure(state="normal")
        self.logbox.insert("end", time.strftime("%H:%M:%S ") + msg + "\n")
        self.logbox.see("end")
        self.logbox.configure(state="disabled")

    def _refresh_ports(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in list_ports.comports()]
        except Exception:                            # noqa: BLE001
            ports = []
        self.port_cb["values"] = ports
        if ports and not self.port.get():
            self.port.set(ports[0])

    def _need_link(self) -> bool:
        if self.link is None:
            messagebox.showwarning("Chưa kết nối", "Hãy kết nối robot hoặc bật chế độ mô phỏng.")
            return False
        return True

    def _cmd(self, method, *args):
        """Gọi một lệnh của link, ghi kết quả ra log."""
        if not self._need_link():
            return None
        try:
            res = getattr(self.link, method)(*args)
        except Exception as e:                       # noqa: BLE001
            self.log(f"{method}: lỗi {e}")
            return None
        st = res[0] if isinstance(res, tuple) else res
        self.log(f"{method}{args}: {st}")
        return res

    def current_q(self):
        if self.tlm is None or time.time() - self.tlm_time > 1.0:
            return None
        return [j["deg"] for j in self.tlm["joints"]] + [self.tlm["j7"]]

    # =============================================================== kết nối
    def toggle_connect(self):
        if self.link is not None:
            self.stop_traj()
            self.link.close()
            self.link = None
            self.tlm = None
            self.btn_conn.config(text="Kết nối")
            self.conn_lbl.config(text="● Chưa kết nối", foreground="gray")
            self.log("Đã ngắt kết nối.")
            return
        try:
            if self.sim.get():
                from sim_link import SimLink
                self.link = SimLink()
                name = "robot ảo"
            else:
                from pc_tool import RobotLink
                self.link = RobotLink(self.port.get(), int(self.baud.get()))
                name = self.port.get()
            self.link.on_event = lambda cmd, p: self.events.put(("evt", cmd, bytes(p)))
            st, info = self.link.ping()
        except Exception as e:                       # noqa: BLE001
            if self.link is not None:
                self.link.close()
            self.link = None
            messagebox.showerror("Không kết nối được", str(e))
            return
        self.btn_conn.config(text="Ngắt")
        self.conn_lbl.config(text=f"● {name}", foreground="#2e7d32")
        self.log(f"Kết nối {name}: {st} {info}")

    # =============================================================== vòng cập nhật
    def _poll(self):
        try:
            while True:
                item = self.events.get_nowait()
                kind = item[0]
                if kind == "evt":
                    self._on_event(item[1], item[2])
                elif kind == "progress":
                    _, t, total = item
                    self.prog["value"] = 1000 * t / total if total else 0
                    self.prog_lbl.config(text=f"{t:5.1f} / {total:.1f} s")
                    for ln in self.vlines:
                        ln.set_xdata([t, t])
                elif kind == "done":
                    _, ok, msg = item
                    self.log(("✔ " if ok else "✖ ") + msg)
                    self.btn_run.state(["!disabled"])
                    self.runner = None
                    self._draw_actual()
                    if ok:
                        self._report_tracking()
        except queue.Empty:
            pass
        # Khi đang chạy: vẽ lại đồ thị tối đa 1 lần/s. Vẽ 3 khung đồ thị giữ khoá GIL của Python hàng trăm ms,
        # làm luồng đọc cổng COM bị chậm -> mất trả lời. Thanh tiến độ vẫn cập nhật liên tục.
        now = time.time()
        if self.runner is not None and now - getattr(self, "_last_draw", 0.0) > 1.0:
            self._last_draw = now
            self.canvas.draw_idle()
        self.after(50, self._poll)

    def _on_event(self, cmd, p):
        if cmd == EVT_TELEMETRY:
            try:
                t = parse_telemetry(p)
            except Exception:                        # noqa: BLE001
                return
            self.tlm, self.tlm_time = t, time.time()
            q = [j["deg"] for j in t["joints"]] + [t["j7"]]
            for j in range(NJ):
                self.q_lbl[j].config(text=f"{q[j]:8.2f}")
                self.on_lbl[j].config(fg="#2e7d32" if t["online"] >> j & 1 else "#c62828")
            self.grip_lbl.config(text=f"{t['pwm'][1]:8d}")
            if "grip_state" in t:
                gs = t["grip_state"]
                name = GRIP_STATE[gs] if gs < len(GRIP_STATE) else str(gs)
                self.grip_st.config(text=f"Gripper: {name} (lệnh {t['grip_cmd_us']} µs)",
                                    foreground="#e65100" if gs == 5 else ("#c62828" if gs in (0, 7) else "#2e7d32"))
            self.grip_dot.config(fg="#2e7d32" if t["online"] >> 7 & 1 else "#c62828")
            s = t["sys"]
            flags = []
            flags.append("Đã homing" if s & 0x40 else "CHƯA HOMING")
            if s & 0x20:
                flags.append("đang về 0" if s & 0x80 else "đang homing")
            block = t.get("motion_block", 0)                     # v0.29: vì sao MCU chưa nhận quỹ đạo
            if block and block != MR_NOT_HOMED and not s & 0x20:
                flags.append(reason_text(block, hint=False))
            if s & 0x10:
                flags.append("đang stream")
            if s & 0x02:
                flags.append("CAN từng bus-off")
            if s & 0x08:
                flags.append("watchdog PC")
            self.flags_lbl.config(text=" · ".join(flags), foreground="#1565c0" if s & 0x40 else "#e65100")
            if self.runner is not None:
                now = time.perf_counter()
                self.actual_log.append((now, q))
                tr = t.get("traj")
                if tr and tr["state"] in (2, 3, 4) and tr["played"] > 0 and self.run_dt:
                    # MCU gửi điểm 0 lúc t_send0; played = k => t_send0 + (k-1)dt <= now < t_send0 + k.dt
                    k = tr["played"]
                    self._t0_lo = max(self._t0_lo, now - k * self.run_dt)
                    self._t0_hi = min(self._t0_hi, now - (k - 1) * self.run_dt)
        elif cmd == EVT_HOME_SEQ:
            st, j, e = p[0], p[1], p[2]
            name = HOME_STATE[st] if st < len(HOME_STATE) else str(st)
            err = HOME_ERR[e] if e < len(HOME_ERR) else str(e)
            self.log(f"[HOME] {name}" + (f" J{j}" if j else "") + (f" lỗi={err}" if e else ""))

    # =============================================================== jog
    def _jog_from_current(self):
        q = self.current_q()
        if q is None:
            messagebox.showwarning("Chưa có dữ liệu", "Chưa nhận được telemetry từ robot.")
            return
        for v, x in zip(self.jog_vars, q):
            v.set(round(x, 2))

    def _jog_values(self):
        try:
            return [float(v.get()) for v in self.jog_vars]
        except (tk.TclError, ValueError):
            messagebox.showerror("Sai dữ liệu", "Góc khớp phải là số.")
            return None

    def _jog_go(self):
        q = self._jog_values()
        if q is None or not self._need_link():
            return
        res = self._cmd("move_sync", q, int(self.jog_pct.get()), 0, 0x7F)
        if res and res[0] == "OK":
            self.log(f"  thời gian chuyển động T = {res[1]} ms")

    # =============================================================== danh sách điểm
    def _wp_refresh(self, select=None):
        self.tree.delete(*self.tree.get_children())
        for i, w in enumerate(self.waypoints):
            vals = [i + 1, w.name] + [f"{x:.2f}" for x in w.q] + [f"{w.dwell:g}", w.gripper_us or ""]
            self.tree.insert("", "end", iid=str(i), values=vals)
        if select is not None and 0 <= select < len(self.waypoints):
            self.tree.selection_set(str(select))
            self.tree.see(str(select))
        self.traj = None

    def _selected(self):
        s = self.tree.selection()
        return int(s[0]) if s else None

    def _insert_wp(self, w):
        i = self._selected()
        pos = len(self.waypoints) if i is None else i + 1
        self.waypoints.insert(pos, w)
        self._wp_refresh(pos)

    def _wp_add_current(self):
        q = self.current_q()
        if q is None:
            messagebox.showwarning("Chưa có dữ liệu", "Chưa nhận được telemetry từ robot.")
            return
        self._insert_wp(trj.Waypoint([round(x, 2) for x in q], name=f"P{len(self.waypoints) + 1}"))

    def _wp_add_from_jog(self):
        q = self._jog_values()
        if q is not None:
            self._insert_wp(trj.Waypoint(q, name=f"P{len(self.waypoints) + 1}"))

    def _wp_add_manual(self):
        base = self.waypoints[self._selected()] if self._selected() is not None else trj.Waypoint([0.0] * NJ)
        d = WaypointDialog(self, trj.Waypoint(list(base.q), name=f"P{len(self.waypoints) + 1}"), "Thêm điểm")
        self.wait_window(d)
        if d.result:
            self._insert_wp(d.result)

    def _wp_edit(self):
        i = self._selected()
        if i is None:
            return
        d = WaypointDialog(self, self.waypoints[i], f"Sửa điểm {i + 1}")
        self.wait_window(d)
        if d.result:
            self.waypoints[i] = d.result
            self._wp_refresh(i)

    def _wp_delete(self):
        i = self._selected()
        if i is not None:
            del self.waypoints[i]
            self._wp_refresh(min(i, len(self.waypoints) - 1))

    def _wp_move(self, d):
        i = self._selected()
        if i is None or not 0 <= i + d < len(self.waypoints):
            return
        self.waypoints[i], self.waypoints[i + d] = self.waypoints[i + d], self.waypoints[i]
        self._wp_refresh(i + d)

    def _wp_clear(self):
        if self.waypoints and messagebox.askyesno("Xoá hết", "Xoá toàn bộ danh sách điểm?"):
            self.waypoints = []
            self._wp_refresh()

    def _wp_open(self):
        p = filedialog.askopenfilename(filetypes=[("Danh sách điểm", "*.json"), ("Tất cả", "*.*")])
        if not p:
            return
        try:
            self.waypoints, pct = trj.load_waypoints(p)
            self.plan_pct.set(int(pct))
        except Exception as e:                       # noqa: BLE001
            messagebox.showerror("Không mở được", str(e))
            return
        self._wp_refresh(0)
        self.log(f"Đã mở {p} ({len(self.waypoints)} điểm)")

    def _wp_save(self):
        p = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("Danh sách điểm", "*.json")])
        if p:
            trj.save_waypoints(p, self.waypoints, self.plan_pct.get())
            self.log(f"Đã lưu {p}")

    def _load_demo(self):
        self.waypoints = [trj.Waypoint(list(w.q), w.dwell, w.gripper_us, w.name) for w in trj.DEMO_WAYPOINTS]
        self._wp_refresh(0)

    # =============================================================== quỹ đạo
    def _build_plan_waypoints(self):
        wps = [trj.Waypoint(list(w.q), w.dwell, w.gripper_us, w.name) for w in self.waypoints]
        if self.from_current.get() and self.link is not None:
            q = self.current_q()
            if q is None:
                raise trj.PlanError("Chưa có vị trí hiện tại (chưa nhận telemetry)")
            if not wps or not np.allclose(wps[0].q, q, atol=0.05):
                wps.insert(0, trj.Waypoint([round(x, 3) for x in q], name="Hiện tại"))
        return wps

    def plan_traj(self) -> bool:
        try:
            wps = self._build_plan_waypoints()
            self.traj = trj.plan(wps, speed_pct=float(self.plan_pct.get()))
        except (trj.PlanError, tk.TclError, ValueError) as e:
            self.traj = None
            messagebox.showerror("Không lập được quỹ đạo", str(e))
            return False
        dt = int(self.dt_ms.get()) / 1000.0
        n = len(self.traj.sample(dt)[0])
        self.plan_info.config(text=f"T = {self.traj.duration:.2f} s · {n} điểm gửi ({1 / dt:.0f} Hz)")
        self.log(self.traj.summary())
        self.actual_log = []
        self._redraw()
        return True

    def _redraw(self):
        if self.traj is None:
            return
        joints = [j for j in range(NJ) if self.show_j[j].get()]
        trj.plot(self.traj, int(self.dt_ms.get()) / 1000.0, joints=joints, fig=self.fig, show_samples=False)
        self.vlines = [ax.axvline(0, color="#d32f2f", lw=1.2) for ax in self.fig.axes]
        self._draw_actual(redraw=False)
        self.canvas.draw_idle()

    def _draw_actual(self, redraw=True):
        """Vẽ vị trí thực đo được (nét đứt) chồng lên quỹ đạo đặt, để so sánh độ bám."""
        if not self.actual_log or not self.fig.axes:
            return
        t = np.array([a[0] for a in self.actual_log]) - self._plan_t0()
        q = np.array([a[1] for a in self.actual_log])
        ax = self.fig.axes[0]
        colors = {ln.get_label(): ln.get_color() for ln in ax.get_lines() if ln.get_label().startswith("J")}
        for j in range(NJ):
            if self.show_j[j].get():
                ax.plot(t, q[:, j], "--", lw=1.0, color=colors.get(f"J{j + 1}", "k"))
        if redraw:
            self.canvas.draw_idle()

    def _plan_t0(self) -> float:
        """Thời điểm (perf_counter) ứng với t = 0 của quỹ đạo đặt.
        MCU: điểm i được gửi lúc t_send0 + i.dt và motor tới nó sau thêm dt -> t0 = t_send0 + dt."""
        if self.run_dt and self._t0_hi < 1e17 and self._t0_lo > -1e17:
            return 0.5 * (self._t0_lo + self._t0_hi) + self.run_dt
        return self.run_t0 or 0.0

    def _report_tracking(self):
        """Sai lệch giữa vị trí đo (telemetry) và quỹ đạo đặt ở cùng thời điểm trên trục thời gian của MCU."""
        if len(self.actual_log) < 5 or self.traj is None:
            return
        t = np.array([a[0] for a in self.actual_log]) - self._plan_t0()
        q = np.array([a[1] for a in self.actual_log])
        m = (t >= 0) & (t <= self.traj.duration)
        if m.sum() < 3:
            return
        qp, _, _ = self.traj.evaluate(t[m])
        e = np.abs(q[m, :6] - qp[:, :6])
        emax, erms = e.max(axis=0), np.sqrt((e ** 2).mean(axis=0))
        jw = int(emax.argmax())
        qend = q[-1, :6] - self.traj.evaluate(self.traj.duration)[0][:6]
        self.log("   Bám quỹ đạo (đo qua telemetry, đã khớp thời gian với MCU): lớn nhất "
                 + " ".join(f"J{j + 1} {emax[j]:.2f}°" for j in range(6))
                 + f" | rms lớn nhất J{int(erms.argmax()) + 1} {erms.max():.2f}° | lệch đích lớn nhất "
                 f"{np.abs(qend).max():.2f}°" + ("" if emax[jw] < 2.0 else f"  <- J{jw + 1} trễ nhiều"))

    def run_traj(self):
        if not self._need_link() or self.runner is not None:
            return
        if not self.plan_traj():
            return
        if self.tlm and not self.tlm["sys"] & 0x40:
            if not messagebox.askyesno("Chưa homing",
                                       "Robot chưa homing: góc 0 chưa đúng vị trí thật.\nVẫn chạy?"):
                return
        if self.tlm and self.tlm["sys"] & 0x20:
            messagebox.showwarning("Đang bận", "Robot đang homing / về 0.")
            return
        dt = int(self.dt_ms.get()) / 1000.0
        self.actual_log = []
        self.run_t0 = time.perf_counter() + 0.05
        self.run_dt = dt
        self._t0_lo, self._t0_hi = -1e18, 1e18
        mode = PLAY_MODES.index(self.play_mode.get()) if self.play_mode.get() in PLAY_MODES else 0
        cb = dict(on_progress=lambda t, T: self.events.put(("progress", t, T)),
                  on_done=lambda ok, msg: self.events.put(("done", ok, msg)))
        if mode == 4:                                       # PC canh giờ + FC (cách của firmware cũ)
            self.run_dt = None
            self.runner = LegacyStreamRunner(self.link, self.traj, dt, **cb)
        else:
            fw_mode = {0: 3, 1: 1, 2: 2, 3: 0}[mode]
            self.runner = StreamRunner(self.link, self.traj, dt, mode=fw_mode,
                                       fb_pct=max(0, min(100, int(self.fb_pct.get()))), **cb)
        self.btn_run.state(["disabled"])
        self.log(f"▶ Chạy quỹ đạo {self.traj.duration:.2f} s, gửi mỗi {dt * 1000:.0f} ms, "
                 f"cách phát: {self.play_mode.get()}")
        self.runner.start()

    def stop_traj(self):
        if self.runner is not None:
            self.runner.stop()

    def emergency_stop(self):
        self.stop_traj()
        if self.link is not None:
            try:
                self.link.stop(0xFF)
            except Exception as e:                   # noqa: BLE001
                self.log(f"STOP lỗi: {e}")
        self.log("■ DỪNG KHẨN")

    def _on_close(self):
        self.stop_traj()
        if self.link is not None:
            self.link.close()
        self.destroy()


if __name__ == "__main__":
    RobotGUI().mainloop()
