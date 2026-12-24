# Firmware v0.27 — homing / về 0 không cần khung 9F, để đặt driver ở `Response = Receive`

> Các lệnh chạy từ thư mục gốc của repo (`robot7dof/`), trên Windows dùng `py`.

## 0. Vì sao

v0.26.1 trên robot (22/12/2026): giữ tư thế 2 phút có 0 lỗi CAN, nhưng homing + một kịch bản MoveIt có **348 lỗi bit1**
(khung MCU 0xFC, TEC tới 135, đã vào Error Passive). Driver tự gửi **1305 khung** `FD 9F` ("tới đích") khi chạm từng điểm
quỹ đạo, bằng đúng ID mà MCU dùng để ra lệnh. MCU không biết trước nên khoá của v0.26 không chặn được.

`Response = Receive` (mặc định của hãng) chỉ xác nhận lệnh, không gửi 9F. Nhưng homing, về 0 và `homing_tool.py` đang
chờ 9F. v0.27 bỏ sự phụ thuộc đó. **Bản thân v0.27 không làm hết va chạm: phải đổi `Response` trên 6 driver (mục 3).**

## 1. Thay đổi

**a. Bộ nhận biết hoàn thành** (`App/Inc/done_detect.h`, gắn trong `zdt_can.c`, một nơi duy nhất cho mọi bên dùng).

| Lệnh | Kết luận "xong" khi có đủ |
|---|---|
| Home (`9A`) | đã thấy cờ Org_SF (đang home) = 1; rồi ≥ 2 lần đọc cờ hết home, không lỗi, motor còn lực, không bảo vệ kẹt; motor đứng yên ≥ 100 ms sau đó |
| Chạy tới đích (`FD`) | motor đứng yên ≥ 100 ms và cách đích ≤ 1° trục motor (≤ 5° nếu driver cũng báo Prf_TF; luôn ≤ nửa quãng đường, trừ quãng < 0.4°) |

- Vì sao bắt buộc thấy Org_SF: manual 5.4.4 nói cờ = 0 xuất hiện cả khi rảnh lẫn khi home xong. Kết luận sai sẽ đặt
  sai gốc 0 của khớp, nên thiếu bằng chứng thì **không** kết luận (chuỗi homing báo lỗi).
- Mất dữ liệu > 400 ms (driver khởi động lại, đứt dây): bỏ theo dõi, không kết luận.
- Driver còn gửi 9F thì 9F vẫn được dùng như trước; bộ này chạy song song và ghi lại có khớp với 9F không.
- Khi MCU tự kết luận, PC nhận đúng sự kiện `ZDT_STATUS (addr, 9A/FD, 9F)` như cũ → `homing_tool.py` không phải sửa logic.

**b. Chuỗi homing** (`home_seq.c`):
- `9A` mà motor không chạy, không báo đang home, không trả lời xong trong 3 s → `NO_MOTION` (trước: chờ hết 30–60 s);
- bảo vệ kẹt bật trong lúc home → `HOME_FAIL` ngay;
- vừa gửi `9A`: đọc cờ mỗi ~8 ms tới khi thấy "đang home".

**c. Đọc cấu hình driver** (`0x42`), chỉ khi robot rảnh, mỗi driver ~12 s một lần. Firmware **không ghi** cấu hình.
Trả lời dài 5 gói: khoá chờ trả lời được tính lại sau mỗi gói.

**d. LINK_DIAG trang 5** (30 byte): Response, cửa sổ "tới đích", kết quả đối chiếu của từng driver. `linkdiag` in kèm
câu kết luận; `soak_link.py` in Response và nhắc rằng `--hold` không lộ được va chạm do 9F.

**e. Chiều đọc của driver** (`ZDT_READ_SIGN`, `1A`) gom về `Zdt_ReadSign()`; `robot.c` dùng lại, kết quả không đổi.

Không đổi: lô lệnh quỹ đạo, lịch đọc, giao thức PC (chỉ thêm trang 5).

## 2. Đã kiểm tra trên máy tính

- `test_done_detect`: logic thuần, kể cả lệnh bị bỏ qua, kẹt giữa đường, driver khởi động lại, đồng hồ quay vòng.
- `test_can_bus_sim`: thêm khung `FD 9F` ngẫu nhiên. 60 s quỹ đạo: Both 253 va chạm, Reached 124, **Receive 0**
  (số va chạm phụ thuộc tần suất 9F giả định; ý nghĩa là có / không).
- `test_home_seq_sim` (mới): chạy **nguyên** `home_seq.c` + `zdt_can.c` với 6 driver có motor, ở Receive / Reached / Both /
  lẫn lộn: gốc 0 đúng, về 0 đúng. 7 kiểu hỏng: luôn báo lỗi, không bao giờ đặt 0 cho khớp hỏng.
- Hai mô phỏng đạt với 60 hạt ngẫu nhiên mỗi bài.

**Chưa kiểm chứng, chỉ dựa vào manual** (mục 3 dùng để kiểm chứng): driver X42S có bật cờ Org_SF khi home bằng công tắc
không; ở `Receive` có còn trả `0A 02` và `9A 12/22` không.

## 3. Quy trình trên robot

1. **Nạp v0.27, chưa đổi driver.** Homing đủ 6 khớp, đợi 15 s, chạy `linkdiag`. Cần thấy dòng
   `Đã đối chiếu đạt: CÓ THỂ đổi sang Receive`. Nếu không: dừng ở đây, gửi lại kết quả.
2. **Đổi `Response` = `Receive` trên menu cả 6 driver.** Tắt rồi bật nguồn để chắc cấu hình đã được lưu.
3. **Homing, tay đặt sẵn ở nút dừng.** Sau mỗi khớp, kiểm tra khớp đứng đúng vị trí 0 như mọi lần. Rồi thử về 0 (park).
4. `linkdiag --clear`, chạy một kịch bản gắp thả MoveIt, rồi `linkdiag`.

| Đạt khi (bước 4) | |
|---|---|
| Bus CAN: lỗi giao thức | 0 |
| Khung driver tự phát | 0 |
| Response | cả 6 `Receive` |

Có vấn đề ở bước 3: đặt lại `Response = Both`, firmware chạy như v0.26.1.
