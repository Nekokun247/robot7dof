# v0.4.1 · T20 kiểm tra giao tiếp Homing khi driver bị khóa

T19 đã đo tác vụ mô phỏng trên STM32. T20 đo khung thật trên CAN cho J1–J6. Chỉ phần đóng gói và giải mã SDO upload được dùng chung với HomeTransport. T20 dùng lịch PDO của T10 và không gọi chuỗi điều khiển HM/PP có enable. Chưa xác minh đường dừng vật lý, đơn vị profile, chiều, giới hạn hoặc cảm biến. J7 và tay gắp ngoài phạm vi.

**T20 có phát lệnh trên CAN.** NMT chuyển từng node sang Operational, RPDO2 ghi lại vị trí đã lấy từ T09 và Controlword 0, SYNC kích hoạt phản hồi. Không có SDO download, không thay đổi timeout hoặc interpolation period. Driver phải ở Switch On Disabled. Trạng thái NMT và trạng thái công suất được kiểm tra riêng. Giá trị target có thể thay đổi ngay cả khi chưa enable. Không tái sử dụng target này để enable sau bài thử.

## Chuẩn bị và chạy

Chỉ chạy khi tải được đỡ độc lập, robot đứng yên, có phương tiện ngắt độc lập, START nhả, sáu node PRE-OP và Switch On Disabled, không có master khác. Nếu không bảo đảm được các điều kiện trên, dừng thử nghiệm. Dùng đúng nhánh gpt/main và thư mục firmware/CANopen. Dùng thư mục build mới, CMake, Ninja, GNU Arm Embedded và Python có pyserial.

```powershell
cmake --preset Release -B build/T20 -DCO_PDO_PROBE=ON -DCO_HOME_WIRE=ON -DCO_HOME_AUDIT=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
cmake --build build/T20
```

Nạp build/T20/Robot_CANopen.elf sau khi build thành công. Khởi động mới, thay COM5 bằng cổng thực, giữ START nhả toàn phiên.

```powershell
py tools/group_test.py COM5 --t20-home-wire
```

T09 chạy tự động. Không chạy riêng T09 hoặc T19 trước đó. Giữ capture_t20_v041_*.json kể cả khi FAIL. Nếu mất kết nối, không suy ra đã về PRE-OP. Kiểm tra độc lập trạng thái và tải trước khi can thiệp. Không tự chạy lại.

## Lịch và tiêu chí

- T09 kiểm tra mapping, heartbeat, CSP, vận tốc, trạng thái và độ trôi. Sau đó 1.000 chu kỳ 10 ms, mỗi chu kỳ 6 RPDO2, 1 SYNC, 12 TPDO. So với T10, thêm 48 cặp SDO trong 10 s. Chu kỳ có SDO gồm 21 khung logic chưa kể heartbeat, phân xử và truyền lại.
- Một upload ở các chu kỳ 1, 21, …, 941. Tại tick +6 ms từ đầu burst, yêu cầu đã đủ 12 TPDO và bộ phát rảnh. SYNC dự kiến ở +2.200 µs. Dấu thời gian FDCAN 16 bit được trừ theo modulo, 2 µs mỗi tick. Tính từ SYNC, TX phải sau TPDO cuối, không trước lúc xếp hàng và dưới 6.000 µs. RX phải sau TX và dưới 7.800 µs. Các đại lượng max_tx_us, max_rx_us là tuổi khung từ SYNC. max_roundtrip_us đo từ đầu khung yêu cầu đến đầu khung trả lời. Không suy ra độ trễ cơ khí từ các số này.
- Mỗi cặp node và index được đọc một lần trong pha PDO. Kiểm tra ID, DLC, index, subindex, chiều rộng, TX event, epoch và marker. CANopen không mang mã phiên SDO. Không thể phân biệt tuyệt đối một khung giả trùng khớp trong cửa sổ hợp lệ. Không có retry ở tầng ứng dụng.
- Kiểm tra 0x6040 và 0x603F bằng 0, 0x6060 và 0x6061 bằng 8, 0x6098 raw 252, 0x6081/83/84 khác 0. TPDO phải báo disabled, mode 8, tốc độ 0 và độ lệch không quá 4 count so với target T09. Các ngưỡng thời gian và độ trôi là tiêu chí thử nghiệm.
- Nếu lỗi, giữ lỗi đầu tiên, ngừng chuỗi PDO và yêu cầu phục hồi PRE-OP. Watchdog RPC 500 ms không thay thế ngắt độc lập. Kiểm tra probe.error, fault_id, restored, after_probe, home_wire và wire_values_raw. Khi lỗi, các ô chưa đọc có thể bằng 0. Chỉ chấp nhận PASS khi đủ 48 TX event và 48 phản hồi, 6.000 RPDO, 1.000 bộ TPDO, 999 khoảng SYNC trong 9.900–10.100 µs, đủ heartbeat PRE-OP, không lỗi UART/CAN và không cấp quyền chuyển động.
- UART 460800 giữ nguyên. RPC 0x38 dùng token T20, 0x39 không payload giữ báo cáo T10, 0x39 có một byte trang chỉ đọc sau DONE/FAIL. Trang 0 dài 22 byte, trang 1–6 dài 34 byte. Không thay đổi ROS 2.

## Kiểm chứng

Chạy bash tests/run.sh. Xem verification/t20_native.log. Kiểm thử native mô phỏng timestamp và phản hồi. Chưa có kết quả build ARM hoặc T20 trên board tại thời điểm phát triển.
