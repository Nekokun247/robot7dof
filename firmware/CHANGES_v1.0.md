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

## Sau v1.0

Chỉ nhận bản vá lỗi (v1.0.x). Bản nào đổi cách robot chạy thì tăng số phiên bản và chạy lại `TEST_v1.0.md`.
Để lại: J7 khựng, vật cản động, đo độ chính xác tuyệt đối.
