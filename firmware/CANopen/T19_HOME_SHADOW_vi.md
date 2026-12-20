# v0.4.0 · T19 chạy mô phỏng Homing trên STM32

T19 dùng một lượt đọc thật qua CANopen với ABI 4 của T18, sau đó chạy HomeTransport → HomeController → CspSession trong task CANopen. Sáu driver thật ở PRE-OP, Switch On Disabled lúc kiểm kê. Sau kiểm kê, firmware giám sát heartbeat, trạng thái bus, START và các khung ngoài dự kiến. Không đọc liên tục Statusword hoặc vị trí trong 41,57 giây mô phỏng. J7 và tay gắp ngoài phạm vi.

## Chạy một lần

Trong firmware/CANopen trên gpt/main, dùng CMake, Ninja, GNU Arm Embedded và Python có pyserial. Đỡ tải cơ khí độc lập trước khi reset hoặc cấp nguồn. Giữ START nhả, robot đứng yên, không có master thứ hai. Nếu chưa bảo đảm các điều kiện này thì dừng thử nghiệm.

```powershell
cmake --preset Release -B build/T19 -DCO_HOME_AUDIT=ON -DCO_PDO_PROBE=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
cmake --build build/T19
```

Nạp build/T19/Robot_CANopen.elf sau khi build thành công. Khởi động mới, thay COM5 bằng cổng thực tế. T19 tự thu thập 216 phản hồi nên không chạy T18 riêng trước đó.

```powershell
py tools/group_test.py COM5 --t19-home-shadow
```

Giữ capture_t19_v040_*.json cả khi FAIL. Không có retry tự động. Không dùng kết quả T19 để cấp quyền chạy Homing.

## Phạm vi và tiêu chí

- UART 460800, RPC 0x3F. Sau khi xác minh các trang ABI 4, T19! xếp yêu cầu một lần. Payload 0x02 đọc báo cáo 32 byte little-endian và gia hạn mô phỏng mỗi khoảng 100 ms. Firmware chốt lỗi nếu hết 500 ms. Đây là watchdog phần mềm của mô hình, không phải cơ chế dừng động cơ.
- Dữ liệu thật gồm mode, method, controlword, ba giá trị profile raw, timeout và chu kỳ nội suy. Mô hình dùng giới hạn timeout theo từng khớp và chu kỳ 10 ms. Hai mask ghi các khớp cần xử lý. Với log T18 đã nhận, period_mask = 63 và timeout_mask = 56. Không ghi cấu hình xuống bus.
- Giả lập riêng các điều kiện HOLD, dấu và scale, tọa độ ban đầu, giới hạn, cảm biến, vận tốc, phản hồi PDO/SDO và thời điểm khung trên dây. Không có hàm gửi CAN trong home_shadow.c. Không chuyển trạng thái homed ảo sang master thật. Không đổi dữ liệu ROS 2.
- home_shadow.state bằng 3 khi hoàn tất, 4 khi lỗi. error 1–6 lần lượt là mất liên động, cấu hình, hết lease, thời gian, giao thức và kết quả cuối sai. Kiểm tra thêm transport_error và controller_error. Nếu mất liên động thật, RPC có thể trả INTERLOCK trước khi lấy được báo cáo.
- PASS yêu cầu 4157 chu kỳ, 18 đổi mode, 90 đọc SDO ảo, 6 cạnh HM, 6 cạnh PP, virtual_homed = 63, trạng thái cuối khóa. TIM2 đo min_interval_us và max_interval_us giữa các lần bắt đầu xử lý kể từ khởi tạo, giới hạn 9900–10100 µs. peak_us là thời gian xử lý lớn nhất của bước khởi tạo hoặc một chu kỳ, yêu cầu dưới 1000 µs theo tick TIM7. Các số này không đo jitter SYNC trên CAN.
- Bản này chưa triển khai phát lệnh HM/PP thật, đối chiếu timestamp TX/RX thực cho chuỗi này, xác nhận đơn vị PP, dấu, cực tính, hành lang chuyển động hoặc đường dừng vật lý.

## Hồi quy

Chạy bash tests/run.sh trên Linux. tests/t18_raw.json chứa 6 × 36 giá trị raw của capture_t18_v039_20261220_175406.json. Kiểm thử native dùng đồng hồ giả, phát lại qua scanner C và kiểm tra báo cáo bằng host Python. Các ca lỗi gồm sai mode, profile bằng 0, quá ngân sách tính toán, mất tick, mất liên động, hết lease và lệch chu kỳ 101 µs. Xem verification/t19_native.log. Chưa có kết quả build ARM hay đo trên board cho v0.4.0.
