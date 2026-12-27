#!/usr/bin/env python3
"""v0.33: MỘT NGUỒN cho các số dùng chung giữa firmware và phần mềm PC.

NGUỒN = mã firmware: bảng khớp trong App/Src/robot.c, hằng số trong App/Inc/app_config.h, mã lệnh trong App/Inc/pc_link.h.
Sửa ở đó, rồi chạy:
    python3 firmware/tools/gen_config.py            # viết lại robot7dof_bridge/robot7dof_bridge/robot_const.py
    python3 firmware/tools/gen_config.py --check    # chỉ kiểm, mã thoát 1 nếu file đang có đã cũ (tests/run.sh và pytest gọi lệnh này)
Phần Python (trajectory, kin, pc_tool, sim_link, homing_tool, robot_gui, bridge_node) lấy số từ robot_const.py, không chép tay nữa.
Các file không sinh được (properties.xacro, joint_limits.yaml, URDF của Unity) được tests/check_config_sync.py đối chiếu với firmware.
Chỉ dùng thư viện chuẩn."""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FW = ROOT / "firmware"
OUT = ROOT / "robot7dof_bridge" / "robot7dof_bridge" / "robot_const.py"


def rd(p):
    return Path(p).read_text(encoding="utf-8")


def cdef(text, name):
    """Giá trị số của #define (theo tên khác nếu nó trỏ tới một #define khác)."""
    m = re.search(rf"^#define\s+{name}\s+(\S+)", text, re.M)
    if not m:
        raise SystemExit(f"gen_config: không thấy #define {name}")
    v = m.group(1)
    if re.fullmatch(r"-?(0[xX][0-9a-fA-F]+|\d+)[uUlL]*", v):
        return int(v.rstrip("uUlL"), 0)
    return cdef(text, v)


def num(x, div):
    v = x / div
    return int(v) if v == int(v) else v


def load():
    """Đọc mã firmware -> dict các hằng số, đúng thứ tự sẽ in ra."""
    robot_c, cfg, link = rd(FW / "App/Src/robot.c"), rd(FW / "App/Inc/app_config.h"), rd(FW / "App/Inc/pc_link.h")
    rows = [[int(x) for x in re.findall(r"[-+]?\d+", r)] for r in re.findall(r"^\s*\{([^}]*)\},\s*/\* J\d", robot_c, re.M)]
    if len(rows) != 6 or any(len(r) != 12 for r in rows):
        raise SystemExit("gen_config: không đọc được g_joint_cfg trong robot.c")
    addr, gear, jdir, lo, hi, vmax, acc, _imax, _zero, hmode, off, _tmo = zip(*rows)
    m = re.search(r"g_j7_cfg = \{ SERVO_ID_J7, ([+-]\d+), J7_CENTER_US, (-?\d+), (\d+), (\d+)", robot_c)
    if not m or addr != (1, 2, 3, 4, 5, 6):
        raise SystemExit("gen_config: không đọc được g_j7_cfg, hoặc ID driver không phải 1..6")
    _, lo7, hi7, v7 = (int(x) for x in m.groups())
    order = [int(x) for x in re.search(r"^#define\s+HOME_ORDER\s+\{([^}]*)\}", cfg, re.M).group(1).split(",")]
    cmds = {n: int(v, 16) for n, v in re.findall(r"^#define\s+PC_CMD_(\w+)\s+(0x[0-9A-Fa-f]+)", link, re.M)}
    evts = {n: int(v, 16) for n, v in re.findall(r"^#define\s+PC_EVT_(\w+)\s+(0x[0-9A-Fa-f]+)", link, re.M)}
    if not cmds or max(cmds.values()) >= 0x40 or len(set(cmds.values())) != len(cmds):
        raise SystemExit("gen_config: mã lệnh PC trùng nhau hoặc >= 0x40")
    return [
        ("FW_VERSION", ".".join(str(cdef(cfg, f"FW_VERSION_{k}")) for k in ("MAJOR", "MINOR", "PATCH")), "phiên bản firmware của mã nguồn này"),
        ("GEAR", list(gear), "J1..J6: tỉ số truyền"),
        ("DIR", list(jdir), "J1..J6: chiều khớp so với chiều dương của motor"),
        ("QMIN_DEG", [num(v, 100) for v in lo + (lo7,)], "J1..J7: giới hạn khớp (°)"),
        ("QMAX_DEG", [num(v, 100) for v in hi + (hi7,)], ""),
        ("VMAX_DPS", [num(v, 10) for v in vmax + (v7,)], "J1..J7: tốc độ khớp tối đa (°/s)"),
        ("ACC_DPS2", list(acc), "J1..J6: gia tốc khớp mặc định (°/s²)"),
        ("HOME_MODE", list(hmode), "J1..J6: chế độ lệnh 9A"),
        ("HOME_OFFSET_MOTOR_CDEG", list(off), "J1..J6: bù lệch sau home, 0.01° trục motor"),
        ("HOME_ORDER", order, "thứ tự homing, chỉ số 0..5"),
        ("J7_CENTER_US", cdef(cfg, "J7_CENTER_US"), "xung ứng với góc 0 của J7"),
        ("GRIP_OPEN_US", cdef(cfg, "GRIPPER_OPEN_US"), "mở hoàn toàn"),
        ("GRIP_CLOSE_US", cdef(cfg, "GRIPPER_CLOSE_US"), "đóng hoàn toàn"),
        ("GRIP_NORMAL_US", cdef(cfg, "GRIPPER_NORMAL_US"), "bình thường"),
        ("GRIP_MIN_US", cdef(cfg, "GRIPPER_MIN_US"), "lệnh gripper ngoài MIN..MAX bị firmware từ chối"),
        ("GRIP_MAX_US", cdef(cfg, "GRIPPER_MAX_US"), ""),
        ("GRIP_MOVE_MS", cdef(cfg, "GRIPPER_MOVE_MS"), "thời gian mặc định của lệnh GRIPPER"),
        ("PC_UART_BAUD", cdef(cfg, "PC_UART_BAUD"), "USART1"),
        ("TRAJ_BUF_LEN", cdef(cfg, "TRAJ_BUF_LEN"), "số điểm bộ đệm quỹ đạo của MCU"),
        ("TRAJ_DT_MIN_MS", cdef(cfg, "TRAJ_DT_MIN_MS"), ""),
        ("TRAJ_DT_MAX_MS", cdef(cfg, "TRAJ_DT_MAX_MS"), ""),
        ("CMD", cmds, "mã lệnh PC -> MCU; trả lời = mã | 0x80"),
        ("EVT", evts, "gói MCU tự gửi"),
    ]


def render():
    out = ['"""SINH TỰ ĐỘNG bởi firmware/tools/gen_config.py từ robot.c, app_config.h, pc_link.h. KHÔNG sửa tay:',
           'sửa trong firmware rồi chạy lại  python3 firmware/tools/gen_config.py"""']
    for name, v, note in load():
        if isinstance(v, dict):
            out += [f"{name} = {{" + (f"  # {note}" if note else "")] + [f'    "{k}": 0x{x:02X},' for k, x in v.items()] + ["}"]
        else:
            out.append(f"{name} = {v!r}".replace("'", '"') + (f"  # {note}" if note else ""))
    return "\n".join(out) + "\n"


def main():
    text = render()
    if "--check" in sys.argv[1:]:
        ok = OUT.exists() and rd(OUT) == text
        print(f"gen_config: {OUT.name} " + ("khớp firmware" if ok else "ĐÃ CŨ, chạy: python3 firmware/tools/gen_config.py"))
        return 0 if ok else 1
    changed = not OUT.exists() or rd(OUT) != text
    if changed:
        OUT.write_text(text, encoding="utf-8", newline="\n")
    print(f"gen_config: {OUT.relative_to(ROOT)} " + ("đã viết lại" if changed else "không đổi"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
