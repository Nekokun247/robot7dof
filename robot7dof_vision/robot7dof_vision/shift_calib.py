"""Dời hiệu chuẩn camera theo số đo robot − camera của `verify_calib mode:=approach` (chỉ tịnh tiến x, y; góc và z giữ nguyên).

    ros2 run robot7dof_vision shift_calib -2.0 -1.9      # dx dy (mm) đúng như dòng "lệch chung" của verify_calib
    ros2 run robot7dof_vision shift_calib --show
    ros2 run robot7dof_vision shift_calib --undo         # trả lại file trước lần dời gần nhất

Chỉ dùng khi mọi marker lệch GẦN BẰNG NHAU ("trừ lệch chung còn RMS" nhỏ). Bản cũ được giữ ở camera_world.yaml.bak_<thời điểm>.
Hiệu chuẩn lại bằng camera_calib sẽ ghi đè cả phần dời này. Sau khi dời phải mở lại camera.launch.py (TF phát một lần lúc mở)."""
import argparse
import datetime
import glob
import math
import os
import shutil
import sys

import yaml

from .ros_utils import DATA_DIR

MAX_MM = 10.0


def shifted(cfg, dx, dy, when):
    """cfg đã dời (bản sao). dx, dy = robot − camera (mm): tọa độ camera báo ra phải cộng thêm chừng đó."""
    out = yaml.safe_load(yaml.safe_dump(cfg, allow_unicode=True))
    c = out["camera_world"]
    x, y, z = (float(v) for v in c["xyz_m"])
    c["xyz_m"] = [round(x + dx / 1000.0, 6), round(y + dy / 1000.0, 6), z]
    out.setdefault("robot_align", []).append({"date": when, "dx_mm": float(dx), "dy_mm": float(dy)})
    return out


def write(path, cfg):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, allow_unicode=True, sort_keys=False)
    os.replace(tmp, path)


def main(args=None):
    ap = argparse.ArgumentParser(description="dời hiệu chuẩn camera theo robot (mm)")
    ap.add_argument("dxy", type=float, nargs="*", metavar="dx dy")
    ap.add_argument("--file", default=os.path.join(DATA_DIR, "camera_world.yaml"))
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--undo", action="store_true")
    a = ap.parse_args(args)
    path = os.path.expanduser(a.file)
    if not os.path.isfile(path):
        print(f"không có {path}: chạy camera_calib trước")
        return 1
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    hist = cfg.get("robot_align") or []
    if a.show:
        print(f"xyz_m = {cfg['camera_world']['xyz_m']}")
        print("\n".join(f"  đã dời {h['date']}: dx {h['dx_mm']:+.2f}  dy {h['dy_mm']:+.2f} mm" for h in hist) or "  chưa dời lần nào")
        return 0
    if a.undo:
        baks = sorted(glob.glob(path + ".bak_*"))
        if not hist or not baks:
            print("không có lần dời nào để trả lại")
            return 1
        shutil.move(baks[-1], path)
        print(f"đã trả lại {path} như trước lần dời {hist[-1]['date']}. Mở lại camera.launch.py.")
        return 0
    if len(a.dxy) != 2 or not all(math.isfinite(v) for v in a.dxy):
        print("cần hai số: dx dy (mm), lấy ở dòng 'lệch chung' của verify_calib mode:=approach")
        return 1
    dx, dy = a.dxy
    if max(abs(dx), abs(dy)) > MAX_MM:
        print(f"dời ({dx:g}, {dy:g}) mm là quá lớn (tối đa {MAX_MM:g} mm): hiệu chuẩn lại bằng camera_calib thay vì dời")
        return 1
    now = datetime.datetime.now()
    bak = f"{path}.bak_{now:%Y%m%d_%H%M%S_%f}"
    shutil.copy2(path, bak)
    new = shifted(cfg, dx, dy, now.isoformat(timespec="seconds"))
    write(path, new)
    print(f"xyz_m: {cfg['camera_world']['xyz_m']} -> {new['camera_world']['xyz_m']}")
    if hist:
        print(f"LƯU Ý: đã dời {len(hist)} lần trước đó (lần cuối {hist[-1]['date']}); lần này cộng thêm vào. Chạy nhầm hai lần thì --undo.")
    print(f"bản cũ: {bak}\nMở lại camera.launch.py để có tác dụng.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
