# v0.4.2 — Runtime khóa chuyển động và chẩn đoán T20

Phạm vi J1–J6. Build mặc định và T20 dùng robot_runtime.c trong task CAN hiện có.
Không có task, lịch CAN, quyền chuyển động hay lệnh ghi OD mới. Các build bench
cũ vẫn có quyền riêng, không dùng chúng trên tay máy đã lắp. Không bật ROS 2
legacy, homing thật, J7 hoặc gripper bằng bản này.

## Dữ liệu và trạng thái

BOOT → INITIALIZING → UNHOMED sau T09 hợp lệ (1200 phản hồi, 100 vị trí mỗi
node, sáu Statusword disabled). Đây là ảnh chụp các lần đọc SDO tuần tự cuối T09,
không phải sáu mẫu cùng thời điểm. Mất heartbeat sau khi bắt đầu kiểm kê, lỗi
nhóm hoặc lỗi probe chốt FAULT. T20 chỉ được bắt đầu từ UNHOMED trong cửa sổ
500 ms hiện có và phải qua các interlock cũ. DIAGNOSTIC cho phép quan sát NMT
Operational trong bài thử. Sau phục hồi thành công về UNHOMED, không tự chạy lại.
FAULT giữ đến reset. Việc phục hồi NMT không chứng minh robot dừng cơ khí.

RPC CO01 0x41, phản hồi 0xC1, payload yêu cầu một byte trang. Số nhiều byte
little-endian. Trang 0 gồm ABI=1, trang, trạng thái 0..4 theo thứ tự BOOT,
INITIALIZING, UNHOMED, DIAGNOSTIC, FAULT, lỗi, mặt nạ đã quan sát, quyền chuyển
động luôn 0, tuổi hoàn tất kiểm kê uint32 ms (UINT32_MAX khi chưa có), 6 cặp
int32 vị trí raw và uint16 Statusword. Tuổi tính theo modulo tick, chỉ dùng
cửa sổ trước probe. Trang 1..6 xem read_profiles trong tools/home_wire.py.
Dùng lại limits và home_legacy. Cơ khí, scale vị trí và method là ứng viên.
Đơn vị vận tốc, chiều và hành vi dừng chưa biết. Chưa có hiệu chuẩn VERIFIED.
10 ms là lịch MCU, không phải xác nhận cấu hình nội suy của driver.

## T20

Giữ nguyên [điều kiện cơ khí, chuẩn bị và lệnh của T20](T20_HOME_WIRE_vi.md).
Dùng thư mục build sạch riêng cho v0.4.2 và công cụ cùng commit. T20 có phát
NMT, RPDO với Controlword 0, SYNC và SDO upload. Không tự chạy lại sau FAIL.
Không dùng khi thiếu đỡ tải độc lập hoặc chưa xác minh điều kiện thử.

Các trang 0..6 của 0x39 giữ nguyên. Trang 7 chỉ đọc sau DONE/FAIL, 26 byte,
định dạng Python <4B3H2BHi8s. Lưu khung RX gây lỗi đầu tiên, timestamp FDCAN
16 bit (2 µs/tick), epoch, COB-ID, DLC, cờ Statusword cùng epoch, Statusword,
target và 8 byte data. Cờ FOLLOW bit 0 là drift >4, bit 1 là vận tốc khác 0.
Không suy ra nguyên nhân vật lý từ giá trị raw. Lỗi không bắt nguồn từ RX
không có khung. max_drift trang cũ vẫn chỉ tính mẫu đạt.

JSON capture_t20_v042_* chứa profiles, runtime trước T20, first_rx_fault và
các ô SDO chưa đọc là null. Sau khi biết trạng thái terminal, host cố đọc
mcu_uart_after kể cả khi FAIL. Mất UART có thể khiến báo cáo không đầy đủ.
Không tự tạo dữ liệu thiếu từ capture v0.4.1.

## Xác minh

Chạy bash tests/run.sh trên máy có GCC và Python 3. Kiểm thử native bao gồm
lỗi J3 tổng hợp, lỗi đồng thời, thiếu TPDO1, kiểm kê thiếu mẫu, tràn bộ đếm
thời gian, mất heartbeat và khóa lỗi. Cần build ARM và xác minh trên STM32
trước khi kết luận thời gian thực. Chưa nghiệm thu T20 vật lý v0.4.2.
