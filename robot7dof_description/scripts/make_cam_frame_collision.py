#!/usr/bin/env python3
"""Sinh mesh VA CHẠM của khung camera từ chính mesh CAD (không dùng hộp / trụ tự đặt):

    python3 make_cam_frame_collision.py      # cần: pip install trimesh

- cam_frame_alu.stl: mỗi chi tiết rời (cột 2020, tay đòn 2020, 2 ke góc, 3 ke đế) -> bao lồi của chính nó.
  Thanh nhôm định hình -> lăng trụ 20×20 (bao lồi bỏ rãnh chữ T); ke chữ L -> bao lồi của ke.
- cam_head_black.stl (75 k tam giác, 70 chi tiết: vỏ, gá, ốc...): MỘT bao lồi cho cả cụm camera + gá.
Bao lồi luôn chứa mesh gốc (an toàn, lệch vài mm ở chỗ lõm), mỗi file vài chục tam giác: MoveIt / FCL / coal
kiểm bằng GJK, nhanh như hình cơ bản. Toạ độ giữ nguyên hệ world (m) như file CAD.
Kết quả: ../meshes/workcell/cam_frame_col_*.stl (xacro: urdf/camera_frame.xacro).
"""
import os

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.join(HERE, "..", "meshes", "workcell")


def main():
    for f in os.listdir(D):
        if f.startswith("cam_frame_col_"):
            os.remove(os.path.join(D, f))
    alu = trimesh.load(os.path.join(D, "cam_frame_alu.stl"))
    parts = sorted(alu.split(only_watertight=False), key=lambda m: tuple(np.round(m.bounds[0], 4)))
    head = trimesh.load(os.path.join(D, "cam_head_black.stl"))
    out = [(f"alu{i}", p.convex_hull) for i, p in enumerate(parts)] + [("head", head.convex_hull)]
    for name, h in out:
        assert h.is_convex and h.is_watertight
        h.export(os.path.join(D, f"cam_frame_col_{name}.stl"))
        lo, hi = h.bounds * 1000
        print(f"cam_frame_col_{name}.stl: {len(h.faces)} tam giác, "
              f"[{lo[0]:.1f} {lo[1]:.1f} {lo[2]:.1f}] .. [{hi[0]:.1f} {hi[1]:.1f} {hi[2]:.1f}] mm")


if __name__ == "__main__":
    main()
