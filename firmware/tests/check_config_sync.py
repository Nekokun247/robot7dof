#!/usr/bin/env python3
"""v0.29: các bảng số được chép tay ở nhiều nơi phải trùng với firmware. Chỉ đọc mã nguồn, không cần thư viện ngoài.

Lý do có file này: homing_tool.py ghi "bù lệch hiện tại trong robot.c" nhưng đã lệch ở 4 khớp mà không ai biết. Tới v0.32 các bảng
sẽ được sinh từ một nguồn; từ giờ tới lúc đó, lệch là test rớt.  Chạy: python3 firmware/tests/check_config_sync.py"""
import ast
import math
import re
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FW, BR = ROOT / "firmware", ROOT / "robot7dof_bridge" / "robot7dof_bridge"
errs, n = [], 0


def rd(p):
    return p.read_text(encoding="utf-8")


def same(what, got, want):
    global n
    n += 1
    if list(got) != list(want):
        errs.append(f"{what}: {list(got)}, firmware: {list(want)}")


def pyconst(path, name):
    for node in ast.parse(rd(path)).body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == name for t in node.targets):
            return ast.literal_eval(node.value)
    raise SystemExit(f"{path.name}: không thấy {name}")


def cdef(text, name):
    return int(re.search(rf"^#define\s+{name}\s+(\d+)", text, re.M).group(1))


def enum(text, first):
    body = re.search(rf"\{{\s*({first}\b.*?)\}}", text, re.S).group(1)
    return re.findall(r"^\s*(MG_\w+)", re.sub(r"/\*.*?\*/", "", body, flags=re.S), re.M)


robot_c, cfg, gate = rd(FW / "App/Src/robot.c"), rd(FW / "App/Inc/app_config.h"), rd(FW / "App/Inc/motion_gate.h")
rows = [[int(x) for x in re.findall(r"[-+]?\d+", r)] for r in
        re.findall(r"^\s*\{([^}]*)\},\s*/\* J\d", robot_c, re.M)]
assert len(rows) == 6 and all(len(r) == 12 for r in rows), "không đọc được g_joint_cfg trong robot.c"
_, gear, jdir, lo, hi, vmax, acc, _, _, _, off, _ = zip(*rows)
j7 = [int(x) for x in re.search(r"g_j7_cfg = \{ SERVO_ID_J7, ([+-]\d+), J7_CENTER_US, (-?\d+), (\d+), (\d+)", robot_c).groups()]

ht = FW / "tools/homing_tool.py"
same("homing_tool GEAR", pyconst(ht, "GEAR"), gear)
same("homing_tool DIR", pyconst(ht, "DIR"), jdir)
same("homing_tool ACC_DPS2", pyconst(ht, "ACC_DPS2"), acc)
same("homing_tool VMAX_DPS", pyconst(ht, "VMAX_DPS"), [v / 10 for v in vmax])
same("homing_tool OFFSET_TABLE", pyconst(ht, "OFFSET_TABLE"), off)

tr = BR / "trajectory.py"
same("trajectory DEFAULT_VMAX", pyconst(tr, "DEFAULT_VMAX"), [v / 10 for v in vmax] + [j7[3] / 10])
same("trajectory DEFAULT_AMAX (J1..J6)", pyconst(tr, "DEFAULT_AMAX")[:6], acc)
same("trajectory DEFAULT_QMIN", pyconst(tr, "DEFAULT_QMIN"), [v / 100 for v in lo] + [j7[1] / 100])
same("trajectory DEFAULT_QMAX", pyconst(tr, "DEFAULT_QMAX"), [v / 100 for v in hi] + [j7[2] / 100])
kin = rd(BR / "kin.py")
for nm, want in (("Q_MIN", [v / 100 for v in lo] + [j7[1] / 100]), ("Q_MAX", [v / 100 for v in hi] + [j7[2] / 100])):
    same(f"kin {nm}", ast.literal_eval(re.search(rf"^{nm} = np\.radians\((\[.*?\])\)", kin, re.M).group(1)), want)
yl = ROOT / "robot7dof_moveit_config/config/joint_limits.yaml"
v = {int(a): float(b) for a, b in re.findall(r"joint(\d):.*?max_velocity:\s*([\d.]+)", rd(yl), re.S)}
same("joint_limits.yaml max_velocity", [round(math.degrees(v[j]), 3) for j in range(1, 8)], [x / 10 for x in vmax] + [j7[3] / 10])

pt = BR / "pc_tool.py"
for py, c in (("GRIP_OPEN_US", "GRIPPER_OPEN_US"), ("GRIP_CLOSE_US", "GRIPPER_CLOSE_US"), ("GRIP_NORMAL_US", "GRIPPER_NORMAL_US")):
    val = dict(zip(("GRIP_OPEN_US", "GRIP_CLOSE_US", "GRIP_NORMAL_US"),
                   ast.literal_eval(re.search(r"^GRIP_OPEN_US, GRIP_CLOSE_US, GRIP_NORMAL_US = (.*)$", rd(pt), re.M).group(1))))
    same(f"pc_tool {py}", [val[py]], [cdef(cfg, c)])
same("pc_tool DEFAULT_BAUD", [pyconst(pt, "DEFAULT_BAUD")], [cdef(cfg.replace("u\n", "\n"), "PC_UART_BAUD")])
for name, first in (("MOTION_STATE", "MG_S_UNKNOWN"), ("MOTION_REASON", "MG_R_NONE"), ("MOTION_ACT", "MG_A_NONE")):
    same(f"pc_tool {name} (số phần tử)", [len(pyconst(pt, name))], [len(enum(gate, first))])

# v0.30: hộp đen và báo cáo bám
mon_h, mon_c = rd(FW / "App/Inc/monitor.h"), rd(FW / "App/Src/monitor.c")
rec = re.findall(r"^\s*(REC_\w+)", re.sub(r"/\*.*?\*/", "", re.search(r"\{\s*(REC_NONE.*?)\}", mon_h, re.S).group(1), flags=re.S), re.M)
same("pc_tool REC_REASON (số phần tử)", [len(pyconst(pt, "REC_REASON"))], [len(rec)])
same("pc_tool REC_FAULT_MIN", [pyconst(pt, "REC_FAULT_MIN")], [rec.index(re.search(r"REC_IS_FAULT\(r\)\s+\(\(r\) >= (\w+)\)", mon_h).group(1))])
same("pc_tool REC_ITEM_FMT", [struct.calcsize(pyconst(pt, "REC_ITEM_FMT"))], [cdef(mon_h.replace("46u", "46"), "REC_ITEM_LEN")])
same("pc_tool REC_INFO_FMT", [struct.calcsize(pyconst(pt, "REC_INFO_FMT"))], [cdef(mon_h.replace("18u", "18"), "MON_INFO_LEN")])
hd = re.search(r'^TRAJ_REPORT_HEAD, TRAJ_REPORT_JOINT = "(.*?)", "(.*?)"', rd(pt), re.M).groups()
same("pc_tool TRAJ_REPORT", [struct.calcsize(hd[0]) + 6 * struct.calcsize(hd[1])], [cdef(mon_h.replace("95u", "95"), "MON_REPORT_LEN")])
n += 1                                           # v0.30 chỉ đo và ghi: monitor.c không được gọi bất cứ hàm nào ra lệnh cho robot
bad = re.findall(r"\b(Robot_Stop|Robot_Move\w*|Traj_(?!GetStatus|Active)\w+|Zdt_(?!State|PosSnapshot|PosAgeMs)\w+|Servo_(?!GetPwm)\w+|HomeSeq_\w+)\s*\(",
                 re.sub(r"/\*.*?\*/", "", mon_c, flags=re.S))
if bad:
    errs.append(f"monitor.c gọi hàm điều khiển: {bad}")

# Không lệnh chuyển động nào trong PollTask / App_Init: MCU khởi động lại thì robot phải đứng yên
app = re.sub(r"/\*.*?\*/|//[^\n]*", "", rd(FW / "App/Src/app_main.c"), flags=re.S)
n += 1
bad = re.findall(r"\b(Servo_Move|Robot_ServoMove|Robot_SeqMoveJ7|Robot_Gripper|Robot_Move\w+|Zdt_Move\w+|Zdt_Home|HomeSeq_Request\w*)\s*\(", app)
if bad:
    errs.append(f"app_main.c gửi lệnh chuyển động: {bad}")

for e in errs:
    print("LỆCH", e, file=sys.stderr)
print(f"check_config_sync: {n} kiểm tra, {len(errs)} lỗi")
sys.exit(1 if errs else 0)
