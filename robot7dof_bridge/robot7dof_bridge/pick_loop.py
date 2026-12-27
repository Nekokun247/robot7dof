#!/usr/bin/env python3
"""
pick_loop - chạy lặp lại pick_place N lần, dừng ở lần lỗi đầu tiên, ghi log và thống kê.

  ros2 run robot7dof_bridge pick_loop -n 50 --scene D01_ban_tinh --vision-gate off
  ros2 run robot7dof_bridge pick_loop -n 20 --confirm --scene D01_ban_tinh      # chờ Enter để đặt lại vật thật

Mọi tham số không phải của pick_loop được chuyển nguyên cho pick_place. Mỗi lượt là một tiến trình pick_place mới, y hệt gõ tay.

  -n N          số lượt
  --pause S     nghỉ giữa hai lượt (giây, mặc định 1)
  --confirm     chờ Enter trước mỗi lượt từ lượt 2
  --note        sau mỗi lượt hỏi robot có chạm vật cản không và khe hở nhỏ nhất (mm), ghi vào summary.csv (dùng với vật cản THẬT)
  --max-fail K  dừng sau K lượt lỗi (mặc định 1). > 1 chỉ dùng khi đứng cạnh nút dừng: robot chạy tiếp từ chỗ nó vừa dừng
  --log-dir D   thư mục log (mặc định ~/pick_loop_logs/<thời điểm>): run_001.txt ..., summary.csv

Ctrl+C: dừng lượt đang chạy và in thống kê. Mã thoát: 0 = đủ N lượt đạt, 1 = có lỗi, 130 = bị ngắt hoặc robot được STOP, 2 = sai tham số.
"""
from __future__ import annotations

import argparse
import csv
import os
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

from robot7dof_bridge.pick_safety import STOP_EXIT


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="pick_loop", description=__doc__, allow_abbrev=False,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-n", "--runs", type=int, required=True)
    ap.add_argument("--pause", type=float, default=1.0)
    ap.add_argument("--confirm", action="store_true")
    ap.add_argument("--note", action="store_true")
    ap.add_argument("--max-fail", type=int, default=1)
    ap.add_argument("--log-dir", default=None)
    return ap


def reason_of(text: str) -> str:
    """Dòng 'DỪNG: ...' / 'lỗi: ...' cuối cùng của pick_place, hoặc dòng cuối."""
    lines = [s.strip() for s in text.splitlines() if s.strip()]
    for s in reversed(lines):
        if s.startswith(("DỪNG:", "lỗi:")):
            return s
    return lines[-1] if lines else "không có thông báo"


def run_once(cmd: list, log: Path, env: dict | None = None) -> tuple[int, str, bool]:
    """Chạy một lượt, vừa in ra màn hình vừa ghi log. Trả về (mã thoát, toàn bộ chữ in ra, bị Ctrl+C)."""
    buf = bytearray()
    hit = []
    # Ctrl+C tới cả hai tiến trình: pick_place tự dừng robot; ở đây chỉ ghi nhớ và đợi nó xong. Dùng cờ thay cho ngoại lệ
    # KeyboardInterrupt vì ngoại lệ có thể rơi vào giữa os.read và làm mất đoạn chữ vừa đọc.
    old = signal.signal(signal.SIGINT, lambda *_: hit.append(1))
    try:
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
        with open(log, "wb") as f:
            while b := os.read(p.stdout.fileno(), 4096):
                buf += b
                f.write(b)
                f.flush()
                sys.stdout.buffer.write(b)
                sys.stdout.flush()
        rc = p.wait()
    finally:
        signal.signal(signal.SIGINT, old)
    return rc, buf.decode("utf-8", "replace"), bool(hit) or rc in (130, -signal.SIGINT)


def ask_note(ask=input) -> dict:
    """Điều chỉ người đứng cạnh mới biết. Gõ sai thì hỏi lại; Enter ở khe hở = không đo."""
    while (c := ask("  Robot hoặc vật đang cầm có CHẠM vật cản không? [c = có / k = không] ").strip().lower()) not in ("c", "k"):
        pass
    while True:
        g = ask("  Khe hở nhỏ nhất nhìn thấy, mm (Enter: không đo): ").strip().replace(",", ".")
        try:
            return dict(touch=int(c == "c"), gap_mm="" if not g else float(g))
        except ValueError:
            continue


def summary(rows: list, want: int, log_dir: Path) -> None:
    ok = [r for r in rows if r["ok"]]
    t = [r["seconds"] for r in ok]
    print(f"\n===== TỔNG KẾT: đạt {len(ok)}/{len(rows)} lượt đã chạy (yêu cầu {want}) =====")
    if t:
        print(f"thời gian mỗi lượt đạt: trung bình {sum(t) / len(t):.1f} s, ngắn nhất {min(t):.1f} s, dài nhất {max(t):.1f} s")
    for r in rows:
        if not r["ok"]:
            print(f"  lượt {r['run']} ({r['start']}): {r['reason']}")
    if ok and len(ok) == len(rows):
        print(f"không lỗi trong {len(ok)} lượt: tỷ lệ lỗi thật vẫn có thể tới {100 * (1 - 0.05 ** (1 / len(ok))):.0f} % (độ tin cậy 95 %)")
    print("'đạt' = chương trình chạy hết kịch bản, KHÔNG xác nhận vật thật có được gắp hay không")
    print(f"log: {log_dir}")


def main(argv=None, base_cmd=None) -> int:
    a, rest = build_parser().parse_known_args(sys.argv[1:] if argv is None else argv)
    rest = [x for x in rest if x != "--"]
    if a.runs < 1 or a.max_fail < 1 or a.pause < 0:
        print("-n và --max-fail phải >= 1, --pause >= 0")
        return 2
    if "--online-always" in rest and "--online" not in rest:
        print("lưu ý: --online-always không có tác dụng khi thiếu --online (pick_place chạy quỹ đạo nạp trước)")
    log_dir = Path(a.log_dir).expanduser() if a.log_dir else Path.home() / "pick_loop_logs" / datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir.mkdir(parents=True, exist_ok=True)
    cmd = (base_cmd or [sys.executable, "-u", "-m", "robot7dof_bridge.pick_place"]) + rest
    rows, nfail, stopped = [], 0, False
    with open(log_dir / "summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, ["run", "start", "seconds", "ok", "reason"] + (["touch", "gap_mm"] if a.note else []))
        w.writeheader()
        for k in range(1, a.runs + 1):
            try:
                if k > 1:
                    if a.confirm:
                        input(f"\nĐặt lại vật rồi nhấn Enter để chạy lượt {k}/{a.runs} (Ctrl+C: thôi) ")
                    else:
                        time.sleep(a.pause)
            except (KeyboardInterrupt, EOFError):
                stopped = True
                break
            print(f"\n########## LƯỢT {k}/{a.runs}  (đạt {k - 1 - nfail}, lỗi {nfail}) ##########", flush=True)
            start, t0 = datetime.now().strftime("%H:%M:%S"), time.monotonic()
            rc, text, stopped = run_once(cmd, log_dir / f"run_{k:03d}.txt",
                                         {**os.environ, "ROBOT7DOF_LOOP": f"{k}/{a.runs}"})
            if stopped:
                print(f"\nđã ngắt ở lượt {k} (không tính vào thống kê)")
                break
            if rc == STOP_EXIT:                # người dùng STOP robot: dừng cả vòng lặp, kể cả khi --max-fail > 1
                stopped = True
                print(f"\nrobot được STOP ở lượt {k}: dừng vòng lặp (không tính vào thống kê)")
                break
            r = dict(run=k, start=start, seconds=round(time.monotonic() - t0, 1), ok=int(rc == 0),
                     reason="" if rc == 0 else reason_of(text))
            if a.note:
                try:
                    r.update(ask_note())
                except (KeyboardInterrupt, EOFError):
                    r.update(touch="", gap_mm="")
                    stopped = True
            rows.append(r)
            w.writerow(r)
            f.flush()                          # mất điện / treo máy vẫn còn kết quả các lượt trước
            if rc != 0:
                nfail += 1
                if nfail >= a.max_fail:
                    break
            if stopped:
                break
    summary(rows, a.runs, log_dir)
    if nfail:
        print("Có lỗi: ĐỪNG tắt nguồn servo. Tắt node bridge (đang giữ cổng COM), rồi chạy pc_tool.py <cổng> linkdiag và servo-log")
        return 1
    return 130 if stopped else 0


if __name__ == "__main__":
    sys.exit(main())
