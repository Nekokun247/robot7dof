# v0.3.9 · T18 kiểm tra giao tiếp CANopen trước Homing

**Firmware T18 chỉ đọc.** Không có lệnh chạy Homing, không ghi tham số, không phát NMT, RPDO hoặc SYNC trong bài này. Mã mô phỏng chuyển chế độ chỉ được biên dịch bởi bài test host. J7 và tay gắp nằm ngoài phạm vi. Không cần chạy lại T14–T16.

## Kiểm tra trên STM32

Dùng thư mục firmware/CANopen trên nhánh gpt/main. Cần CMake, Ninja, GNU Arm Embedded và Python có pyserial. Dùng thư mục build mới, không dùng lại cấu hình bench. Không định nghĩa T18_SIL khi build cho STM32.

```powershell
cmake --preset Release -B build/T18 -DCO_HOME_AUDIT=ON -DCO_PDO_PROBE=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
cmake --build build/T18
```

Sau khi build thành công, dùng build/T18/Robot_CANopen.elf. Cần đỡ tải cơ khí độc lập trước khi thao tác với nguồn hoặc reset. Giữ START nhả, robot đứng yên, sáu driver PRE-OP và Switch On Disabled, không có CAN master khác. Nếu chưa xác định được trạng thái hoặc có nguy cơ rơi tải, dừng thử nghiệm. Khởi động mới, chạy một lần và thay COM5 bằng cổng STM32 thực tế.

```powershell
py tools/group_test.py COM5 --t18-transport
```

Giữ tệp capture_t18_v039_*.json kể cả khi FAIL. Không thử lại tự động. Nếu FAIL, kiểm tra reason, home_audit, home_rows, home_verified và chẩn đoán UART nếu có. Trường node bắt đầu từ 1, object từ 0. Nếu có SDO abort, giữ mã raw để đối chiếu EDS.

## Cách đọc log

T18 dùng RPC 0x3F, token T18!, ABI 4 sau khi bắt đầu, ABI 1 lúc khởi động. Kế thừa 36 slot của T14 với năm thay đổi dưới đây. T16 vẫn dùng ABI 3 và các trường tọa độ riêng. Nguồn đối chiếu là tests/ZDT-X.eds và cấu hình TPDO/RPDO trong co_hold.c.

| Slot | Đối tượng | Trường trong home_summary |
|---|---|---|
| 3 | 0x6040 | controlword_raw |
| 4 | 0x6081 | profile_velocity_raw |
| 5 | 0x6083 | profile_acceleration_raw |
| 6 | 0x6084 | profile_deceleration_raw |
| 12 | 0x6060 | requested_mode, so với 0x6061 |

Chỉ chấp nhận thu thập khi result là PASS và acquisition_complete là true. Đọc mode_mismatch_nodes, timeout_conflicts, period_setup_nodes và t14_changed_nodes riêng. Một giá trị khác giữa 0x6060 và 0x6061 cần xem xét, kể cả khi đủ 216 phản hồi. Các lần đọc SDO không đồng thời. Giá trị profile không xác nhận đơn vị vật lý. motion_authorized, homing_ready, mapping_confirmed và profile_units_confirmed vẫn false.

Ngân sách T18 giống T16, 216 yêu cầu upload cách nhau ít nhất 20 ms, tối thiểu 4,30 s từ lần gửi đầu đến lần gửi cuối. Timeout 100 ms mỗi yêu cầu và 15 s toàn lượt. UART 460800, 30 trang tối đa 76 byte dữ liệu. Không đổi thông điệp ROS 2 hoặc lịch SYNC hiện có.

## Kiểm thử giao tiếp trên máy tính

Chạy bash tests/run.sh từ firmware/CANopen trên Linux. Xem [log kiểm thử](verification/t18_native.log). Dữ liệu T18 dùng giá trị tổng hợp cho năm slot mới, cố ý mô phỏng sai mode J4 để kiểm tra báo cáo. Đây không phải kết quả đọc J4 thực tế.

HomeTransport mô phỏng trên máy tính từ một phiên CSP HOLD đã xác minh với sáu khớp enable. T18 trên STM32 không tạo phiên này. Bộ kiểm thử đi qua HomeController và CspSession thật trong mã nguồn. Mỗi chu kỳ lập sáu RPDO2 chứa target 32 bit và controlword 16 bit little endian. ht_sync yêu cầu bằng chứng gửi đủ bộ, khoảng SYNC 9900–10100 µs và khoảng cách RPDO cuối đến SYNC 500–2200 µs. ht_rx ghép TPDO1/2 theo node và epoch. Sau 12 phản hồi mới chấp nhận tối đa một trả lời SDO. Cửa sổ kết thúc trước 7800 µs sau SYNC. Chu kỳ có SDO tương ứng 21 khung logic kể cả SYNC và cặp SDO, chưa tính heartbeat, phân xử, bit stuffing hoặc truyền lại.

Trong SIL, chỉ mô hình hóa ghi mode 0x6060 và kiểm tra 0x6061. Kiểm tra method, profile, target và controlword qua đọc lại. Không tự quy đổi RPM thành giá trị OD. Các điều kiện ngoài bus như guard, bằng chứng công tắc, xác nhận target giữ, cấu hình và lease do test cung cấp. Mã session và epoch là metadata cục bộ. CANopen không mang các mã này trên khung SDO. Tích hợp thật cần chứng minh thời điểm nhận bằng timestamp, lập lịch SDO sau TPDO, loại phản hồi tồn và xử lý watchdog độc lập. stop_required là yêu cầu dừng, chưa chứng minh cơ cấu đã dừng.

Tổng hợp SIL đạt 4157 chu kỳ, 18 lần đổi mode, 90 lượt đọc SDO, 6 cạnh bắt đầu HM và 6 cạnh PP. Các ca lỗi gồm nhầm node, sai index, sai độ rộng, abort, thiếu hoặc trùng phản hồi, sai phiên, mất lease, trễ SYNC và sai target. Chưa đo timing trên STM32. Chưa xác minh đơn vị profile, dấu/scale vị trí, method −4, công tắc, giới hạn vật lý hoặc đường dừng. Không dùng kết quả SIL làm quyền chạy robot.
