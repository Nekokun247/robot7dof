#!/usr/bin/env python3
"""
soak_link.py - chạy thử dài đường truyền PC <-> STM32 (firmware >= v0.24) và tự chấm ĐẠT / KHÔNG ĐẠT.

Hai chế độ (một cổng COM chỉ một chương trình mở được: tắt GUI / bridge_node trước):

  1) Chỉ đường truyền (mặc định, robot KHÔNG chạy):
       python3 soak_link.py COM5 --minutes 10
     Telemetry 10 ms + yêu cầu TRAJ_STATUS 50 lần/s. Kiểm tra lỗi UART, khung, gói telemetry mất,
     yêu cầu không có trả lời.

  2) Giữ tư thế ở 100 Hz (--hold):
       python3 soak_link.py COM5 --minutes 10 --hold
     Thêm một phiên quỹ đạo dt = 10 ms (chế độ 3: FC + FF mỗi 10 ms cho 6 driver) mà MỌI điểm là tư thế
     hiện tại: robot đứng yên nhưng toàn bộ đường ống 100 Hz (UART -> traj -> CAN -> driver) chạy như khi
     điều khiển trực tuyến. Bật cờ ONLINE (đọc vị trí 30 ms) + watchdog liên lạc 300 ms: script chết thì
     MCU tự dừng có điều khiển. Cần: 6 driver online, đã bật giữ trục (enable), robot đã homing.
     Kiểm tra thêm: nhịp thật của MCU (LINK_DIAG trang 1), hụt điểm, độ trễ CAN, tuổi số đọc vị trí.

Kết quả: bảng tiêu chí + file CSV mỗi giây một dòng (--csv, mặc định soak_<thời gian>.csv).
Mã thoát 0 = ĐẠT, 1 = KHÔNG ĐẠT, 2 = không chạy được.
"""
from __future__ import annotations

import argparse
import csv
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot7dof_bridge"))
import pc_tool as pc  # noqa: E402

HOLD_DT_MS = 10
HOLD_AHEAD = 15              # giữ ~150 ms điểm chờ trong bộ đệm MCU
HOLD_WD_MS = 300
HOLD_VEL_DPS = 10.0          # F1 cho chế độ 3: đích không đổi nên tốc độ / gia tốc không quan trọng, đặt thấp
HOLD_ACC_DPS2 = 30.0


def fw_tuple(s: str):
    a, b = s.split(".")
    return int(a), int(b)


def snapshot(link, page2=False):
    _, d0 = link.link_diag(0)
    _, d1 = link.link_diag(1)
    d2 = link.link_diag(2)[1] if page2 else None      # v0.25: bus CAN, lô lệnh, driver tự gửi vị trí
    _, dg = link.diag()
    return d0, d1, d2, dg


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=pc.DEFAULT_BAUD)
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--tlm-ms", type=int, default=10, help="chu kỳ telemetry (ms)")
    ap.add_argument("--req-hz", type=float, default=50.0, help="số yêu cầu TRAJ_STATUS mỗi giây (tải UART)")
    ap.add_argument("--hold", action="store_true", help="giữ tư thế bằng phiên quỹ đạo 100 Hz (xem đầu file)")
    ap.add_argument("--max-tlm-loss", type=float, default=0.1, help="tỉ lệ telemetry mất cho phép (%%)")
    ap.add_argument("--max-gap-ms", type=int, default=100, help="khoảng đọc vị trí lớn nhất cho phép (--hold)")
    ap.add_argument("--csv", default=None)
    a = ap.parse_args()

    try:
        link = pc.RobotLink(a.port, a.baud)
    except Exception as e:                                           # noqa: BLE001
        print(f"Không kết nối được {a.port} @ {a.baud}: {e}")
        return 2
    st, info = link.ping()
    print(f"Firmware {info['fw']}, driver {info['drivers']}")
    if fw_tuple(info["fw"]) < (0, 24):
        print("Cần firmware >= v0.24 (LINK_DIAG).")
        link.close()
        return 2

    gap_run = 0
    page2 = fw_tuple(info["fw"]) >= (0, 25)
    csv_path = Path(a.csv or time.strftime("soak_%Y%m%d_%H%M%S.csv"))
    link.telemetry(a.tlm_ms)
    link.link_diag(0, clear=True)
    link.link_diag(1, clear=True)
    if page2:
        link.link_diag(2, clear=True)
        link.link_diag(3, clear=True)        # v0.25.1; firmware v0.25 trả ERR_PARAM -> bỏ qua
        link.link_diag(4, clear=True)        # v0.26
        if fw_tuple(info["fw"]) >= (0, 28):
            link.link_diag(6, clear=True)    # bus servo
    trips0 = (link.link_diag(2)[1] or {}).get("auto", {}).get("trips", 0) if page2 else 0
    time.sleep(0.2)
    link.tlm.reset()
    _, dg0 = link.diag()

    hold_q = None
    idx = played = 0
    underruns = 0
    if a.hold:
        st, s = link.state()
        if s is None:
            print(f"GET_STATE lỗi: {st}")
            return 2
        if (s["online"] & 0x7F) != 0x7F:
            print(f"Chưa đủ khớp online (mask {s['online']:08b}); cần J1..J7 online.")
            return 2
        hold_q = [j["deg"] for j in s["joints"]] + [s["j7"]]
        print("Giữ tư thế (độ):", " ".join(f"{v:.2f}" for v in hold_q))
        st = link.stream_setup([HOLD_VEL_DPS] * 6, [HOLD_ACC_DPS2] * 6)[0]
        if st != "OK":
            print(f"STREAM_SETUP bị từ chối: {st}{pc.why_rejected(link)}")
            return 2
        st, _ = link.traj_begin(HOLD_DT_MS, 4, 0, 3, 0, 0)
        if st != "OK":
            print(f"TRAJ_BEGIN bị từ chối: {st} {pc.why_rejected(link)}")
            return 2
        st, _ = link.safety_cfg(HOLD_WD_MS, 100, 1)
        if st != "OK":
            print(f"SAFETY_CFG bị từ chối: {st}")

    t_end = time.perf_counter() + a.minutes * 60.0
    next_req = next_row = time.perf_counter()
    timeouts = requests = 0
    rows = []
    ok_run = True
    print(f"Chạy {a.minutes:.1f} phút ... (Ctrl+C để dừng sớm)")
    try:
        with csv_path.open("w", newline="") as fcsv:
            w = csv.writer(fcsv)
            w.writerow(["t_s", "tlm_rx", "tlm_lost", "crc_err", "fe", "ore", "ne", "dup", "stale", "timeouts",
                        "cyc_n", "cyc_min_us", "cyc_mean_us", "cyc_max_us", "cyc_late", "work_max_us",
                        "can_lat_max_us", "can_late", "gap_max_ms", "traj_fill", "underruns",
                        "batch_max_us", "batch_late", "auto_mask", "can_err", "tec_max"])
            t0 = time.perf_counter()
            while time.perf_counter() < t_end:
                now = time.perf_counter()
                if hold_q is not None and idx - played < HOLD_AHEAD:
                    try:
                        st, sh = link.traj_points(idx, [(hold_q, 0)] * 3, timeout=0.2)
                        requests += 1
                        if sh:
                            played = sh["played"]
                            if st in ("OK", "ERR_BUSY") or (st == "ERR_PARAM" and sh["state"] in (1, 2, 3)):
                                idx = sh["next_index"]
                            else:
                                print(f"\nMCU từ chối điểm: {st}, trạng thái {sh}")
                                ok_run = False
                                break
                    except TimeoutError:
                        timeouts += 1
                    continue
                if now >= next_req:
                    next_req += 1.0 / a.req_hz
                    try:
                        st, ts = link.traj_status(timeout=0.2)
                        requests += 1
                        if ts:
                            played = ts["played"]
                            underruns = ts["underruns"]
                            if hold_q is not None and ts["state"] in (0, 4, 5):
                                print(f"\nPhiên quỹ đạo kết thúc ngoài ý muốn (trạng thái {pc.TRAJ_STATE[ts['state']]})")
                                ok_run = False
                                break
                    except TimeoutError:
                        timeouts += 1
                if now >= next_row:
                    next_row += 1.0
                    d0, d1, d2, _ = snapshot(link, page2)
                    gap_run = max(d1["pos_gap_max_ms"])       # tới lúc này quỹ đạo vẫn đang chạy
                    fr, ua, cy, cc = d0["pc_frame"], d0["pc_uart"], d1["cycle"], d1["can_ctl"]
                    row = [round(now - t0, 1), link.tlm.received, link.tlm.lost, fr["crc_err"], ua["fe"], ua["ore"],
                           ua["ne"], fr["dup_dropped"], fr["stale"], timeouts, cy["n"], cy["min_us"], cy["mean_us"],
                           cy["max_us"], cy["late"], cy["work_max_us"], cc["lat_max_us"], cc["late"],
                           max(d1["pos_gap_max_ms"]), idx - played, underruns]
                    if d2 is not None:
                        row += [d2["batch"]["max_us"], d2["batch"]["late"], d2["auto"]["alive_mask"],
                                d2["can_bus"]["err_total"], d2["can_bus"]["tec_max"]]
                    else:
                        row += [""] * 5
                    w.writerow(row)
                    fcsv.flush()
                    rows.append(row)
                    print(f"\r{row[0]:7.1f} s | tlm {row[1]} mất {row[2]} | crc {row[3]} fe {row[4]} ore {row[5]} | "
                          f"hết giờ {timeouts} | nhịp {cy['mean_us'] / 1000:.3f} ms lệch {cy['late']}   ", end="")
                time.sleep(0.002)
    except KeyboardInterrupt:
        print("\nDừng sớm theo yêu cầu.")
    finally:
        if hold_q is not None:
            try:
                link.traj_end()
            except Exception:                                        # noqa: BLE001
                pass
    print()
    time.sleep(0.3)
    d0, d1, d2, dg1 = snapshot(link, page2)
    try:
        link.telemetry(50)
    except Exception:                                                # noqa: BLE001
        pass

    ua, fr, sv, can = d0["pc_uart"], d0["pc_frame"], d0["servo_uart"], d0["can"]
    cy, cc = d1["cycle"], d1["can_ctl"]
    rx = link.tlm.received
    loss_pct = 100.0 * link.tlm.lost / max(1, rx + link.tlm.lost)
    crit = [
        ("Lỗi UART PC (ore+fe+ne+pe+dma)", ua["ore"] + ua["fe"] + ua["ne"] + ua["pe"] + ua["dma"], "== 0"),
        ("Tràn bộ đệm nhận PC", ua["rx_overflow"], "== 0"),
        ("Khởi động lại DMA RX PC", ua["rx_restarts"] + ua["rx_restart_fail"], "== 0"),
        ("Khung PC sai CRC / LEN", fr["crc_err"] + fr["len_err"], "== 0"),
        ("Khung PC dở dang bị bỏ (stale)", fr["stale"], "== 0"),
        ("Khung lặp bị lọc", fr["dup_dropped"], "== 0"),
        ("Gói MCU->PC bỏ vì hàng đợi đầy", fr["txq_drop"], "== 0"),
        ("Yêu cầu không có trả lời", timeouts, "== 0"),
        (f"Telemetry mất (%) / {rx} gói", round(loss_pct, 3), f"<= {a.max_tlm_loss}"),
        ("CAN nhận bị bỏ (hàng đợi + FIFO)", can["rx_q_drop"] + can["rx_fifo_lost"], "== 0"),
        ("CAN bus-off (tăng thêm)", dg1["can_busoff"] - dg0["can_busoff"], "== 0"),
        ("CAN khung phát bị bỏ (tăng thêm)", dg1["can_txdrop"] - dg0["can_txdrop"], "== 0"),
        ("Lỗi UART servo (ore+fe+ne)", sv["ore"] + sv["fe"] + sv["ne"], "info"),
    ]
    if d2 is not None:
        au, cb = d2["auto"], d2["can_bus"]
        crit += [
            ("Driver tự gửi vị trí (cấu hình ms / mask)", f"{au['cfg_ms']} / {au['alive_mask']:06b}", "info"),
            ("Tự gửi bị tắt vì lỗi CAN (tăng thêm)", au["trips"] - trips0, "== 0"),
            ("Lỗi giao thức CAN (trong lần chạy)", cb["err_total"],
             "== 0" if fw_tuple(info["fw"]) >= (0, 26) else "info"),
            ("CAN TEC / REC max", f"{cb['tec_max']} / {cb['rec_max']}", "info"),
            ("CAN vào Error Passive", int(cb["passive"]), "== 0"),
        ]
    if hold_q is not None:
        crit += [
            ("Số chu kỳ 10 ms đã đo", cy["n"], "info"),
            ("Chu kỳ lệch > 1 ms", cy["late"], "== 0"),
            ("Chu kỳ trung bình (µs)", cy["mean_us"], "9990..10010"),
            ("Chu kỳ min / max (µs)", f"{cy['min_us']} / {cy['max_us']}", "info"),
            ("Thời gian làm việc max (µs)", cy["work_max_us"], "info"),
            ("Hụt điểm (underrun)", underruns, "== 0"),
            ("Lỗi gửi CAN của quỹ đạo (tăng thêm)", dg1["traj_txfail"] - dg0["traj_txfail"], "== 0"),
            ("CAN lệnh điều khiển trễ max (µs)", cc["lat_max_us"], "info"),
            ("CAN lệnh điều khiển trễ > 2 ms", cc["late"], "info"),
            ("Khoảng đọc vị trí max khi đang chạy (ms)", gap_run, f"<= {a.max_gap_ms}"),
            ("... tính cả lúc vừa dừng (ms)", max(d1["pos_gap_max_ms"]), f"<= {a.max_gap_ms}"),
        ]
        if d2 is not None:
            b = d2["batch"]
            crit += [
                ("Lô lệnh: trễ max / trung bình (µs)", f"{b['max_us']} / {b['mean_us']}", "info"),
                ("Lô lệnh trễ > ngưỡng (2.5 ms)", b["late"], "info"),
            ]

    def passed(v, rule):
        if rule == "info":
            return True
        if rule == "== 0":
            return v == 0
        if rule.startswith("<= "):
            return v <= float(rule[3:])
        lo, hi = (float(x) for x in rule.split(".."))
        return lo <= v <= hi

    all_ok = ok_run
    print(f"{'Tiêu chí':<42} {'Giá trị':>14}  {'Yêu cầu':<12} Kết quả")
    for name, v, rule in crit:
        ok = passed(v, rule)
        all_ok &= ok
        print(f"{name:<42} {str(v):>14}  {rule:<12} {'—' if rule == 'info' else ('ĐẠT' if ok else 'KHÔNG ĐẠT')}")
    d4 = link.link_diag(4)[1] if page2 else None  # v0.26: lập lịch bus
    if d4 is not None:
        print(f"Lập lịch CAN: chờ khoá {d4['defer_n']} (max {d4['defer_max_us']} µs), hết giờ đọc "
              f"{d4['timeout_read']} / điều khiển {d4['timeout_ctl']}, trả lời max {d4['reply_max_us']} µs, "
              f"khung tự phát {d4['unsol_n']}, đọc sau lô {d4['pb_reads']} lệnh / {d4['pb_cycles']} lịch (bỏ dở {d4['pb_drop']})")
    if page2:                                     # v0.25.1: lỗi CAN đầu tiên / gần nhất kèm khung gây lỗi
        d3 = link.link_diag(3)[1]
        if d3 is not None and d3["first"] is not None:
            cnt = ", ".join(f"{k} {v}" for k, v in d3["lec_count"].items() if v)
            print(f"Nhật ký lỗi CAN: {d3['irq_total']} lỗi ({cnt})")
            print("  đầu tiên :", pc.describe_can_err(d3["first"]))
            print("  gần nhất :", pc.describe_can_err(d3["last"]))
    d6 = link.link_diag(6)[1] if fw_tuple(info["fw"]) >= (0, 28) else None
    if d6 is not None:                            # v0.28: servo chết trong lần chạy = KHÔNG ĐẠT
        lvl, txt = pc.servo_verdict(d6)
        all_ok &= (lvl == "ok")
        print(f"Bus servo ({'ĐẠT' if lvl == 'ok' else 'KHÔNG ĐẠT'}):", txt)
        for n, s in zip(pc.SERVO_NAMES, d6["servos"]):
            print(f"  {n}: đọc được {s['reads_ok']}, không trả lời {s['reads_miss']}, trả lời max {s['reply_max_us']} µs")
    d5 = link.link_diag(5)[1] if fw_tuple(info["fw"]) >= (0, 27) else None
    if d5 is not None:                            # v0.27: chế độ Response của driver (thông tin, không chấm điểm)
        print("Response driver:", " ".join(f"J{i + 1}={'?' if r['resp'] is None else pc.ZDT_RESPONSE[r['resp']]}"
                                           for i, r in enumerate(d5["drives"])))
        print("  ->", pc.response_verdict(d5["drives"])[1])
        if hold_q is not None:
            print("  Lưu ý: --hold không làm motor di chuyển nên không lộ va chạm do 9F. Kiểm bằng quỹ đạo thật + linkdiag.")
    print(f"CSV: {csv_path}")
    print("KẾT LUẬN:", "ĐẠT" if all_ok else "KHÔNG ĐẠT")
    link.close()
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
