# Firmware v0.25.1 — tìm nguồn lỗi CAN lúc bắt đầu quỹ đạo, sửa bảo vệ tự tắt, ngưỡng lô lệnh đúng vật lý

> Các lệnh dưới đây chạy từ thư mục gốc của repo (`robot7dof/`), trên Windows dùng `py`.

Bản sửa của v0.25, dựa trên số đo trên robot ngày 22/12/2026. Ba lần `soak_link.py --hold`, mỗi lần 2 phút, với
`cancfg --auto 10 / 0 / 20`. Không đổi cách điều khiển motor; giao thức PC chỉ **thêm** LINK_DIAG trang 3.

## 0. Số đo dẫn tới bản này

| | auto 10 | auto 0 | auto 20 |
|---|---|---|---|
| Khớp đang tự gửi | **0** (đã bị tắt) | 0 | 6 |
| Khoảng đọc vị trí max | 31 ms | 31 ms | 21 ms |
| Lỗi CAN / TEC max | 16 / 127 | 16 / 127 | 20 / 149 |
| Lô lệnh max | 1642 µs | 1646 µs | 1759 µs |

- Toàn bộ lỗi CAN đã có ở mốc 0.1 s, rồi không tăng thêm trong 2 phút, ở **cả ba** cấu hình, kể cả khi tắt tự
  gửi. Vậy đây là một loạt lỗi một lần lúc bắt đầu giữ tư thế, không do báo cáo tự gửi gây ra.
- 16 lỗi ứng với TEC 127: mỗi lỗi phát làm TEC tăng 8, nên 16 × 8 = 128 là đúng ngưỡng Error Passive. Một khung
  của MCU đã phát lỗi liên tiếp tới khi MCU vào Passive. Có hai khả năng cho ra đúng hình này: không node nào ACK,
  hoặc hai node phát cùng ID. v0.25 không phân biệt được (mục 1).
- Bảo vệ của v0.25 (TEC ≥ 96 tại mốc kiểm tra 1 s) đã **tắt nhầm** chế độ tự gửi ở lần `auto 10` (mục 2).
- Lô lệnh ≈ 1.64 ms ở mọi cấu hình, đúng bằng thời gian truyền trên bus (mục 3).

## 1. Nhật ký lỗi giao thức CAN (LINK_DIAG trang 3)

Bật ngắt `FDCAN_IT_ARB_PROTOCOL_ERROR` (PEA). Với CAN 2.0, cả khung dùng nominal bit time, nên mọi lỗi giao thức
đều báo qua PEA. Trong `HAL_FDCAN_ErrorCallback`, ngay khi lỗi xảy ra, firmware ghi:
- `PSR.LEC`: loại lỗi (stuff / form / **ACK** / bit1 / bit0 / CRC). Phải đọc trong ngắt vì LEC bị ghi đè thành 0
  khi khung kế tiếp thành công, và thành 7 khi PSR được đọc.
- `PSR.ACT`: MCU đang phát hay đang nhận lúc lỗi.
- TEC/REC ngay sau lỗi.
- Khung MCU đang phát: phần tử ở chỉ số lấy ra (`TXFQS.TFGI`) của Tx FIFO, nếu còn chờ trong `TXBRP`. Ghi ID
  (địa chỉ driver + số gói) và byte dữ liệu đầu (mã lệnh ZDT). Tx FIFO đang ở chế độ FIFO (`fdcan.c`), khung lỗi
  được phát lại nên vẫn còn chờ.

Lưu: số lỗi theo từng LEC, bản ghi **đầu tiên** và **gần nhất**. `linkdiag` và cuối báo cáo `soak_link.py` in ra,
ví dụ:

```
Nhật ký lỗi CAN: 16 lỗi (ACK 16)
  đầu tiên : t=5123 ms, lỗi ACK, MCU đang phát, TEC 8 REC 0, khung MCU ID 0x300 (driver 3, gói 0, mã 0xF1), FIFO chờ 011
```

Cách đọc:
- **ACK** + MCU đang phát: không node nào nhận khung đó. Driver đích đang bận / reset / chưa sẵn sàng, hoặc lỗi
  dây / điện trở đầu cuối.
- **bit0 / bit1** + MCU đang phát, ngay sau phần ID: một node khác phát cùng lúc với dữ liệu khác, tức va chạm
  cùng ID (driver trả lời bằng đúng ID của lệnh).
- **stuff / form / CRC** + MCU đang nhận: khung của driver bị hỏng trên dây (nhiễu, tốc độ lệch).

Chi tiết cài đặt:
- `CEL` (bộ đếm lỗi trong `ECR`, tự xoá khi đọc) giờ được cộng dồn ở cả ngắt lẫn task TX. Task che ngắt khi
  đọc nên không mất số đếm.
- HAL cộng dồn `hfdcan->ErrorCode` và gọi `ErrorCallback` ở **mọi** ngắt khi `ErrorCode != 0`. Callback chỉ xử lý
  khi có cờ PEA rồi xoá cờ đó.
- Khi bus hở (không node nào ACK), MCU phát lại liên tục và ngắt PEA chạy mỗi lần, khoảng vài nghìn lần/s, mỗi lần
  vài µs. Cái giá là vài % CPU, chỉ trong tình huống bus đã hỏng.
- Trang 3 (56 byte) có `fw_patch` = 1, để phân biệt v0.25.1 với v0.25 (PING chỉ báo `0.25`). `linkdiag --clear`
  xoá cả trang 3; `soak_link.py` xoá trang 3 lúc bắt đầu.

## 2. Bảo vệ tự tắt: chỉ khi lỗi kéo dài

v0.25: tắt khi trong 1 s có > 20 lỗi **hoặc** TEC ≥ 96 tại mốc kiểm tra. Loạt lỗi một lần lúc bắt đầu (mục 0)
đủ làm điều kiện TEC đúng, nên tắt nhầm.

v0.25.1 (`autotrip_step` trong `App/Inc/autorep.h`):
- Chỉ tắt khi có ≥ 1 lỗi trong **3 cửa sổ 1 s liên tiếp** trong lúc đang bật tự gửi.
- Bỏ điều kiện TEC tức thời.

Lý do: một loạt lỗi ngắn chạm tối đa 2 cửa sổ. Lỗi do tự gửi gây ra thì lặp theo chu kỳ báo cáo, nên có mặt ở
mọi cửa sổ.

Giới hạn đã biết: nếu loạt lỗi lúc bắt đầu lặp lại ở mỗi quỹ đạo, và các quỹ đạo bắt đầu cách nhau ≤ 1 s trong
3 giây liền, bảo vệ vẫn có thể tắt. Mục 1 là để tìm và loại bỏ chính loạt lỗi đó.

`ZDT_AUTO_TRIP_ERRS` / `ZDT_AUTO_TRIP_TEC` được thay bằng `ZDT_AUTO_TRIP_WINDOW_MS` (1000) / `ZDT_AUTO_TRIP_WINDOWS` (3).

## 3. Ngưỡng lô lệnh trễ: 1500 → 2500 µs

Một lô = 6 khung FC (6 byte dữ liệu) + 1 khung FF (3 byte), ID mở rộng: ≈ 780 bit, tức ≈ 1.56 ms ở 500 kbit/s,
chưa kể bit stuffing. Cộng ≈ 80 µs tính toán thì ra ≈ 1.64 ms, đúng bằng số đo. Mục tiêu "< 1.5 ms" của v0.25
không thể đạt ở 500 kbit/s với 7 khung. Đây là độ trễ cố định; FF vẫn làm cả 6 khớp bắt đầu cùng lúc.

Ngưỡng 2500 µs chỉ đếm lô bị kẹt thật (hàng đợi, phân xử, phát lại do lỗi). `batch_late` từ nay là một con số
có ý nghĩa.

## 4. Kiểm tra trên robot (khoảng 6 phút)

| Bước | Lệnh | Cần xem |
|---|---|---|
| 1 | `pc_tool.py COM5 cancfg --auto 10` rồi `soak_link.py COM5 --minutes 2 --hold` | `auto_mask` = 63 suốt lần chạy; khoảng đọc vị trí max ≈ 10–15 ms; dòng "Nhật ký lỗi CAN" cuối báo cáo |
| 2 | như trên với `--auto 20` | so với bước 1 |
| 3 | `pc_tool.py COM5 linkdiag` sau bước 2 | "Tự gửi bị tắt vì lỗi CAN" phải là 0 |

Gửi lại 2 file CSV và **phần báo cáo in ra màn hình** (có dòng "Nhật ký lỗi CAN"). Dòng đó cho biết loại lỗi
và khung gây ra 16 lỗi lúc bắt đầu.

## 5. Đã kiểm tra ở đây

- `bash firmware/tests/run.sh`: thêm test `autotrip_step`. Các trường hợp: loạt 20 lỗi một lần → không tắt; loạt
  200 + 200 lỗi qua 2 cửa sổ → không tắt; 1 lỗi/s đều → tắt ở cửa sổ 3; lỗi xen kẽ → không tắt; tự gửi đang tắt
  → không tắt; quay vòng cả bộ đếm ms lẫn bộ đếm lỗi; tắt lặp lại đúng mỗi 3 cửa sổ. ASan/UBSan đạt.
- Build Debug/Release 0 cảnh báo; `-Wextra -Wshadow -Wundef` 0 cảnh báo trong `App/`; `clang --analyze` 0 phát hiện.
  `HAL_FDCAN_ErrorCallback` được link là hàm thật (`T`), thay bản weak của HAL.
- `robot7dof_bridge`: test trang 3 (bố cục, giải mã ID / LEC / ACT, không có lỗi, độ dài sai) và soak với MCU
  giả. Mọi test đạt, trừ `test_phase2` cần `rclpy` (như trước).
- Chưa kiểm chứng được ở đây: hành vi ngắt PEA trên phần cứng (mục 4 sẽ xác nhận).
