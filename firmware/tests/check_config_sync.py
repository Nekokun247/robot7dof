#!/usr/bin/env python3
"""Các số dùng chung phải trùng với firmware. Chỉ đọc mã nguồn, không cần thư viện ngoài. Chạy: python3 firmware/tests/check_config_sync.py

Lý do có file này: homing_tool.py từng ghi "bù lệch hiện tại trong robot.c" nhưng đã lệch ở 4 khớp mà không ai biết.
v0.33: phần Python lấy số từ robot_const.py (sinh từ mã firmware bởi tools/gen_config.py). Ở đây kiểm: file đó còn mới, không ai chép tay lại,
và các file không sinh được (xacro, MoveIt, URDF của Unity, bridge.yaml) vẫn khớp."""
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


sys.path.insert(0, str(FW / "tools"))
import gen_config                                # noqa: E402

# 1. File sinh tự động phải mới; phần Python không được chép tay lại các số đó
C = {k: v for k, v, _ in gen_config.load()}
n += 1
if gen_config.rd(gen_config.OUT) != gen_config.render():
    errs.append("robot_const.py đã cũ. Chạy: python3 firmware/tools/gen_config.py")
RAW = {"GEAR", "DIR", "ACC_DPS2", "VMAX_DPS", "OFFSET_TABLE", "HOME_ORDER", "DEFAULT_VMAX", "DEFAULT_QMIN", "DEFAULT_QMAX", "Q_MIN", "Q_MAX",
       "CMD", "DEFAULT_BAUD", "J7_CENTER_US", "GRIP_OPEN_US", "GRIP_CLOSE_US", "GRIP_NORMAL_US", "GRIP_MIN_US", "GRIP_MAX_US", "US_MIN", "US_MAX"}
for f in sorted([*BR.glob("*.py"), *(FW / "tools").glob("*.py")]):
    if f.name in ("robot_const.py", "gen_config.py"):
        continue
    for node in ast.parse(rd(f)).body:
        if isinstance(node, ast.Assign):
            names = {e.id for t in node.targets for e in ast.walk(t) if isinstance(e, ast.Name)} & RAW
            if names:
                n += 1
                if "rc." not in ast.unparse(node.value):
                    errs.append(f"{f.name}: {sorted(names)} chép tay, phải lấy từ robot_const.py")

# 2. File không sinh được: đối chiếu với firmware
want = dict(MIN=C["QMIN_DEG"], MAX=C["QMAX_DEG"], VEL=C["VMAX_DPS"])
xa = rd(ROOT / "robot7dof_description/urdf/properties.xacro")
for k, w in want.items():
    got = dict(re.findall(rf'name="J(\d)_{k}"\s+value="([-\d.]+)"', xa))
    same(f"properties.xacro J*_{k}", [float(got[str(j)]) for j in range(1, 8)], w)
yl = rd(ROOT / "robot7dof_moveit_config/config/joint_limits.yaml")
v = {int(a): float(b) for a, b in re.findall(r"joint(\d):.*?max_velocity:\s*([\d.]+)", yl, re.S)}
same("joint_limits.yaml max_velocity", [round(math.degrees(v[j]), 3) for j in range(1, 8)], C["VMAX_DPS"])
uu = ROOT / "Unity_DigitalTwin/Assets/RobotWorkcell/robot7dof_workcell.urdf"
if uu.exists():
    lim = {}
    for name, body in re.findall(r'<joint name="joint([1-7])"[^>]*>(.*?)</joint>', rd(uu), re.S):
        m = re.search(r"<limit ([^>]*)/>", body)
        lim[int(name)] = {k: float(x) for k, x in re.findall(r'(\w+)="([-\d.e]+)"', m.group(1))}
    for key, k in (("lower", "MIN"), ("upper", "MAX"), ("velocity", "VEL")):
        same(f"URDF của Unity, {key}", [round(math.degrees(lim[j][key]), 3) for j in range(1, 8)], want[k])

# 3. bridge.yaml: khoá nào cũng phải là tham số có thật của node (gõ sai tên thì ROS bỏ qua trong im lặng)
node = rd(BR / "bridge_node.py")
params = set(re.findall(r'\bdp\("(\w+)"', node))
keys = re.findall(r"^    (\w+):", rd(ROOT / "robot7dof_bridge/config/bridge.yaml"), re.M)
n += 1
if set(keys) - params or len(keys) != len(set(keys)):
    errs.append(f"bridge.yaml: khoá lạ hoặc trùng: {sorted(set(keys) - params) or [k for k in keys if keys.count(k) > 1]}")

# 4. Bảng chữ và bố cục gói
gate, pt = rd(FW / "App/Inc/motion_gate.h"), BR / "pc_tool.py"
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
