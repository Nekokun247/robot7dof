# v0.4.3 — Đo đặc tính feedback khi driver disabled (T20C)

## Bằng chứng và phạm vi

T20 v0.4.1 dừng tại J3 (epoch 929). Capture v0.4.2
`capture_t20_v042_20261220_225726.json` dừng tại epoch 539, J2,
COB-ID 0x282, target -6, position -5, velocity +1 raw,
Statusword 0x0240, drift 1 count. Tiêu chí vận tốc bằng 0 bị vi phạm.
Chưa xác định được đó là nhiễu lượng tử hóa, chuyển động thật, hoặc
hành vi nội bộ driver; không suy ra vận tốc khớp theo rad/s.

Giữ T20 nghiêm ngặt và bổ sung chế độ T20C riêng trong cùng build
`CO_HOME_WIRE`. T20C khảo sát tối đa 1000 epoch, không thay thế T20
và không phải tiêu chí xác nhận đứng yên, Homing, CSP thật hoặc an toàn.
Mặc định firmware vẫn LOCKED. Chỉ J1–J6 tham gia; không tác động J7,
gripper, ROS 2, UART DMA, định dạng trajectory, PDO mapping, lịch
100 Hz, SDO whitelist hoặc quyền chuyển động.

## Chính sách T20C

- T09 và mọi interlock, kiểm tra disabled, mode, heartbeat, timing, lease,
  48 SDO upload và phục hồi PRE-OP giữ nguyên.
- RPDO2 chỉ dùng target T09 và Controlword 0; không ghi SDO.
- Chỉ cho phép giá trị vận tốc raw +1 hoặc -1 đơn lẻ trong pha PDO;
  tối đa 10 mẫu khác 0 mỗi node cho cả phiên. Hai mẫu khác 0 liên tiếp
  (kể cả đảo dấu), mẫu thứ 11, biên độ vượt 1 hoặc drift vượt 4 đều FAIL.
  Đây là giới hạn thực nghiệm bảo thủ cho cửa sổ quan sát, không phải
  ngưỡng vận tốc an toàn hoặc hiệu chuẩn dựa trên thông số driver.
- T20 gốc vẫn FAIL với bất kỳ mẫu vận tốc khác 0. Cả hai chế độ lưu
  thống kê của các TPDO2 hợp lệ về cấu trúc/timing, kể cả mẫu đầu tiên
  bị từ chối do FOLLOW. Không có retry hoặc tự chạy lại.
- Không dùng báo cáo này để enable motor. Nếu không bảo đảm tải được đỡ
  độc lập với mô-men giữ, sáu driver PRE-OP và Switch On Disabled,
  robot đứng yên, không có CAN master khác, START nhả và có phương tiện
  ngắt độc lập thì không chạy.

## Chạy một lần

Trong thư mục `firmware/CANopen` trên gpt/main, dùng thư mục build mới:

```powershell
cmake --preset Release -B build/T20C_v043 -DCO_PDO_PROBE=ON -DCO_HOME_WIRE=ON -DCO_HOME_AUDIT=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
cmake --build build/T20C_v043
```

Nạp ELF `build/T20C_v043/Robot_CANopen.elf` sau build thành công,
khởi động mới, thay COM5 bằng cổng thực. Giữ START nhả toàn phiên.

```powershell
py tools/group_test.py COM5 --t20-characterize
```

T09 tự chạy trước, không cần chạy riêng T09, T19 hoặc T20.
Gửi `capture_t20c_v043_*.json` kể cả khi FAIL. Không tự chạy lại.
Nếu mất UART hoặc CAN, không suy ra đã phục hồi PRE-OP.

## Giao thức và dữ liệu

RPC 0x38 token T20C chọn chế độ quan sát; T20 giữ chính sách cũ.
RPC 0x39 trang 0..7 không đổi; thêm trang 8..14 chỉ đọc tại DONE/FAIL.
Trang 8 (6 byte, <6B): ABI=1, page=8, mode (0 strict/1 characterize),
budget=10, magnitude=1, run_limit=1. Hai giới hạn sau chỉ áp dụng T20C.
Trang 9..14 (42 byte, <2B6H5i2I): ABI, page, samples, positive,
negative, max_run, first_nonzero, last_nonzero, pos_min, pos_max,
pos_last, vel_min, vel_max, max_step, max_drift. Mỗi trục một trang,
epoch bắt đầu từ 1, zero là không có sự kiện. Các trường vị trí/vận tốc
là raw signed 32-bit; bước và drift là độ lớn unsigned 32-bit.
max_step đo giữa hai mẫu liên tiếp đã quan sát, không phải từ anchor.
max_drift đo so với target T09. Trang 0 vẫn chỉ tính drift mẫu đạt.
Không thêm lưu lượng CAN; bổ sung RPC UART sau pha thử.
Host đọc runtime terminal và đối chiếu với anchor T09 trước thử.
Host v0.4.3 vẫn đọc T20 của v0.4.1/v0.4.2; T20C yêu cầu v0.4.3.

PASS T20C chỉ có nghĩa hoàn thành cửa sổ quan sát và đạt các cổng
transport/UART. JSON có characterization_only=true,
transport_completed=true nếu đạt, standstill_qualified=false và
motion_authorized=false. feedback_characterization.complete chỉ mô tả
độ đầy đủ mẫu; all_velocity_samples_zero chỉ mô tả mẫu đã quan sát,
không khẳng định đứng yên vật lý. Khi FAIL, đọc first_rx_fault,
feedback_characterization, runtime_after và mcu_uart_after nếu còn UART.
Không thay đổi trạng thái hiệu chuẩn, đơn vị vận tốc hay quyền homing.

## Xác minh và điều kiện đóng P0

Đã chạy `bash tests/run.sh` (native GCC, ASan/UBSan, Python), mã thoát 0.
Log: [verification/v043_native.log](verification/v043_native.log), 90 dòng PASS
(gồm các ca gộp/lặp, không phải số test độc lập). Kiểm tra
T20 cũ, T20C với hai mẫu ±1, dừng vì magnitude/run/budget/drift,
signed extremes, báo cáo terminal, chính sách không khớp và driver
state. Kiểm tra cú pháp các build liên quan. Chưa build/link ARM hoặc
đo thời gian thực trên STM32 trong môi trường phát triển này.
Bổ sung thao tác thống kê có chi phí CPU nhỏ nhưng chưa đo được WCET;
không khẳng định các ngưỡng timing trên target đã đạt.

Sau T20C, đánh giá dữ liệu từng trục cùng điều kiện cơ khí và xác minh
đơn vị 0x606C, không tự chuyển ngưỡng quan sát thành tiêu chí motion.
