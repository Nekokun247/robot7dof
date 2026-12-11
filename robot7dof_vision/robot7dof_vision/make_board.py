"""Tạo file in bảng hiệu chuẩn và tờ marker kiểm chứng (không cần ROS).

    ros2 run robot7dof_vision make_board [--config calib.yaml] [--out ~/robot7dof_calib_print]
"""
import argparse
import os
import sys

from .board import load_config, render_board, render_verify


def default_config():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("robot7dof_vision"), "config", "calib.yaml")
    except Exception:
        return os.path.join(os.path.dirname(__file__), "..", "config", "calib.yaml")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default=default_config())
    ap.add_argument("--out", default=os.path.expanduser("~/robot7dof_calib_print"))
    ap.add_argument("--dpi", type=int, default=300)
    a = ap.parse_args(argv)
    _, board, verify = load_config(a.config)
    os.makedirs(a.out, exist_ok=True)
    for name, img in (("board", render_board(board, a.dpi)), ("verify", render_verify(verify, a.dpi))):
        png = os.path.join(a.out, f"{name}.png")
        pdf = os.path.join(a.out, f"{name}.pdf")
        img.save(png, dpi=(a.dpi, a.dpi))
        img.save(pdf, "PDF", resolution=float(a.dpi))
        print(f"{name}: {img.size[0]}x{img.size[1]} px @ {a.dpi} dpi -> {pdf}")
    print(f"bảng: {board.cols}x{board.rows} marker {board.marker_mm} mm, khổ {board.page}; "
          f"kiểm chứng: id {verify.ids} {verify.marker_mm} mm, khổ A4")
    print("In ở 100 % / Actual size (không 'Fit to page'), rồi đo lại cạnh marker bằng thước kẹp.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
