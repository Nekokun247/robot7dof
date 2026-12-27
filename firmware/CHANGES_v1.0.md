# v1.0.0: bản ổn định

**Robot chạy y hệt v0.35.1** (bản đã đạt trên robot 24/12/2026). Mô phỏng: chuỗi lệnh CAN và servo trùng từng byte, kể cả 24 lần STOP.

## Thay đổi

| | |
|---|---|
| Firmware | Chỉ số phiên bản. Byte phiên bản trong `MOTION_STATUS` / `LINK_DIAG` nay mang cả số chính (2 bit cao) |
| `pc_tool.py drvcfg` (mới) | Đọc cấu hình bảo vệ kẹt, dòng, Response, nhiệt độ của 6 driver. Chỉ đọc |
| Tài liệu | `HUONG_DAN.md` gộp vận hành, xử lý lỗi, thông số, hạn chế. Nhật ký và bài thử cũ chuyển vào `history/` |
| `tests/run.sh` | So chuỗi CAN với v0.35.1, gồm cả STOP |

`pc_tool.py` cũ hơn v1.0 nói chuyện được với firmware này nhưng hiện sai phiên bản (`0.64.0`).

## Tốc độ mặc định, chỉ phía máy tính (24/12, sau lần chạy v1.0.0 đầu tiên)

| | Cũ | Mới | Lý do |
|---|---|---|---|
| Trực tuyến `v_path` | 0.5 | 0.4 | Ở 0.5, đoạn hạ xuống vật có một nấc lệnh J2 115 °/s²: ràng buộc ngón kẹp - đế của CBF tác động đột ngột |
| Nạp trước đi xa / đi thẳng | 0.5 / 0.2 | 0.5 / 0.4 | Đoạn đi thẳng còn dư giới hạn: mô phỏng gia tốc cao nhất 54 % bảng khớp (42 °/s²). Đi xa từng đặt 0.7 ngày 24/12, người dùng trả về 0.5 ngày 25/12 |

Firmware không đổi. A01, A02 (khe hẹp) giữ tốc độ cũ. Thêm `pick_place --speed`, `--speed-slow`. Bài thử: `TEST_v1.0_speed.md`.

## v1.0.1 (27/12/2026): bù lệch homing J4

`home_off` của J4: -23850 -> **-21000** (0.01° trục motor), tức 7.95° -> **7.00°** ở khớp. Gốc 0 của J4 dời 0.95°. Phải nạp lại firmware và homing lại.

## v1.0.2 (27/12/2026): bù lệch homing J6

`home_off` của J6: -8775 -> **-9525** (0.01° trục motor), tức 5.85° -> **6.35°** ở khớp (bù thêm 0.5°, cùng chiều CCW). Phải nạp lại firmware và homing lại.

## Sau v1.0

Chỉ nhận bản vá lỗi (v1.0.x). Bản nào đổi cách robot chạy thì tăng số phiên bản và chạy lại `TEST_v1.0.md`.
Để lại: J7 khựng, vật cản động, đo độ chính xác tuyệt đối.
