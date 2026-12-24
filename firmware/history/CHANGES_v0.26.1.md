# Firmware v0.26.1 — sửa hai lỗi lập lịch đọc CAN của v0.26

> Các lệnh chạy từ thư mục gốc của repo (`robot7dof/`), trên Windows dùng `py`.

## 0. Số đo v0.26 trên robot (22/12/2026, giữ tư thế sau homing, 2 phút)

Đạt: lỗi giao thức CAN 0, TEC/REC 0, khung driver tự phát 0, hết giờ chờ trả lời 0, telemetry mất 0, hụt điểm 0.
Mục tiêu chính của v0.26 (hết va chạm cùng ID) **đạt trong lần thử này**.

Không đạt: khoảng đọc vị trí max 192 ms. Hai dấu hiệu:
- CSV: 32 ms suốt 119 s, chỉ lên 192 ms sau hàng cuối → xảy ra lúc quỹ đạo **vừa dừng**.
- `đọc sau lô: 84048 nhịp` cho 12012 lô → 7 lịch mỗi lô thay vì 1; "bỏ dở 504247".

## 1. Nguyên nhân và cách sửa

**a. Trường chưa khởi tạo trong lệnh CAN (lỗi của v0.26).** v0.26 thêm `pb_pos`, `pb_flags` vào `ZdtCmd` nhưng
`Zdt_SendRaw` không gán. Mỗi lệnh unicast (FC, FD, 9A, enable...) mang giá trị rác và lên một lịch đọc thừa. Khi
chạy quỹ đạo, lịch của FF tới cuối cùng nên ghi đè, số lệnh đọc thực vẫn đúng (3.5 mỗi nhịp). Ngoài quỹ đạo, lịch rác
có thể thật sự chạy và làm PollTask nghỉ 150 ms sau mỗi lệnh.
Sửa: mọi `ZdtCmd` được tạo qua `cmd_init()` (xoá cả cấu trúc).

**b. Không ai đọc vị trí ngay sau khi quỹ đạo dừng.** PollTask nghỉ 150 ms cố định sau lô cuối.
Sửa:
- cửa sổ nghỉ theo chu kỳ: 2 nhịp + 5 ms (`pb_window_ms`: 25 ms ở dt 10 ms);
- khi phiên quỹ đạo kết thúc hoặc bị huỷ, MCU đọc ngay vị trí cả 6 khớp rồi trả việc đọc cho PollTask
  (`Zdt_PostCycleEnd`);
- trong phiên mà không có lô (đang nạp, hụt điểm), PollTask đọc mỗi 30 ms thay vì 200 ms.

Ý nghĩa cho PC: vị trí cuối quỹ đạo mới hơn, là số đọc mà bridge dùng để kiểm tra robot đã tới đích.

## 2. Test mới: `tests/test_can_bus_sim.c`

Chạy **nguyên** `zdt_can.c` với FreeRTOS/HAL giả và bus CAN mô phỏng: phân xử theo ID, FIFO 3 khung, 6 driver trả lời
bằng đúng ID của lệnh, đếm va chạm cùng ID. Biên dịch với `-ftrivial-auto-var-init=pattern` để biến chưa gán mang rác
cố định.

| | v0.26 | v0.26.1 | Robot (v0.26) |
|---|---|---|---|
| Lịch đọc mỗi lô | 7 | 1 | 7 |
| Khoảng đọc sau khi dừng | ~190 ms | ~50 ms | 192 ms |
| Khoảng đọc khi hụt điểm 300 ms | 320 ms | 59 ms | chưa đo |
| Khoảng đọc khi đang chạy (dt 10 ms) | ≤ 24 ms | ≤ 24 ms | ≤ 32 ms (gồm lúc bắt đầu) |
| Va chạm cùng ID | 0 | 0 | 0 |

Quét dt 10/20/50 ms, FC có / không có trả lời, 8 pha lệch giữa PollTask và quỹ đạo.
Giả định của mô hình: driver trả lời sau 150–900 µs; không mô phỏng khung lỗi và phát lại.

## 3. Giới hạn đã biết

Một driver mất nguồn giữa quỹ đạo: khoá của lệnh đọc tới nó có thể kéo sang đầu lô kế, làm lô đó trễ tới ~3.8 ms (mô
phỏng). 5 khớp còn lại vẫn nhận đủ lệnh, vẫn được đọc vị trí ≤ 22 ms.

## 4. Kiểm tra trên robot (~4 phút)

1. `soak_link.py COM5 --minutes 2 --hold`. Đạt khi KẾT LUẬN ĐẠT; số lịch ≈ số lô (12012), bỏ dở ≈ 0; khoảng đọc khi
   đang chạy ≤ 35 ms, tính cả lúc vừa dừng ≤ ~60 ms.
2. Homing, một phiên MoveIt ngắn, rồi `pc_tool.py COM5 linkdiag`: lỗi CAN 0.

`soak_link.py` nay in riêng khoảng đọc khi đang chạy và lúc vừa dừng. LINK_DIAG trang 3 báo `fw_patch = 1`.
