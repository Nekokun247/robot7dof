# Chẩn đoán v0.1.1-test-460800

## Mục tiêu

Định vị các khoảng gián đoạn telemetry quan sát trong hai capture v0.1.0.
Giữ CO_ARM=0, CO_PROFILE=0, CO_AUX=0 trong lần thử này.
Các chế độ chuyển động CSP/PP/PV/HM giữ logic từ v0.1.0;
không chủ động phát SYNC ở IDLE.

- Scheduler dùng thời gian đã trôi qua thay cho điều kiện now % 10 == 0.
  Nếu bỏ qua nhiều mốc, chỉ gửi một mẫu mới, tăng sequence theo số mốc
  đã trôi qua và ghi nhận số mốc không có mẫu. Không gửi bù mẫu cũ.
- TIM2 32 bit chạy tự do 1 MHz, không ngắt. TIM7 vẫn tạo tick 1 ms.
  TIM2 độc lập với việc task có được lập lịch hay không.
- UART TX task có cùng ưu tiên với PC RX, thấp hơn CAN task.
  UART TX vẫn dùng DMA và hai buffer.
- FDCAN TX event FIFO chỉ ghi nhận frame SYNC do STM32 gửi.
  Timestamp SOF phần cứng có bước 2 us ở 500 kbit/s. Chu kỳ SYNC
  dài từ 120 ms trở lên theo TIM2 bị loại khỏi thống kê để tránh
  mơ hồ khi bộ đếm FDCAN 16 bit quay vòng. Nếu mất TX event,
  hủy chuỗi đo liên tiếp. Thống kê cộng dồn theo lần boot.
  Cần xác minh timestamp bằng CAN logger phần cứng trong bài thử CSP.

## Build

Trong thư mục chứa CMakeLists.txt, dùng toolchain arm-none-eabi-gcc,
CMake, Ninja như v0.1.0:

    cmake --preset Release
    cmake --build --preset Release
    arm-none-eabi-objcopy -O binary build/Release/Robot_CANopen.elf Robot_CANopen_LOCKED_v0.1.1-test-460800.bin

Nạp ELF hoặc BIN Release sau khi xác nhận commission.h vẫn khóa.
Không nạp file v0.1.0 để thử v0.1.1.
Kiểm thử máy tính Linux/WSL: sh tests/run.sh.

## Thử nghiệm A/B

Giữ nguyên CH340, dây, cổng USB, 6 driver, trạng thái LOCKED, 100 Hz và frame 198 byte. So sánh với capture_locked_v011.csv (921600 baud: 2868/60000 mẫu thiếu, 2666 CRC). Mục tiêu: 0 CRC, 0 sequence gap, không tăng các counter MCU; nếu còn lỗi, so sánh tỷ lệ trên số sequence kỳ vọng. Không mở khóa hoặc gửi setpoint.

Tại thư mục tools, với kết nối USART1 460800 8N1 và 6 driver:

    python monitor.py COM5 --csv capture_locked_v011_460800.csv --duration 600 --quiet

Hoặc dùng lệnh tương tác quen thuộc và dừng Ctrl+C sau 10 phút:

    python monitor.py COM5 --csv capture_locked_v011_460800_manual.csv

Tên file phải chưa tồn tại. Gửi trực tiếp CSV gốc từ ổ đĩa, không lưu
lại từ Excel. host_ns, mcu_us và mcu_tick_ms là số nguyên. Monitor
không gửi lệnh xuống STM32. Vẫn đọc được C0 dạng cũ 95 byte nhưng
các cột chẩn đoán MCU sẽ trống. Monitor v0.1.0 không đọc được C0 mới.

## Giao thức

Khung AA55 LEN CMD SEQ DATA CRC16 như trước. Lệnh 0x04 trả version
ASCII "0.1.1" sau status OK. Lệnh GET_STATE (02) vẫn giữ layout cũ.
C0 mới: 191 byte payload gồm 95 byte state cũ, và 24 u32 little-endian
theo thứ tự sau (198 byte cả khung, 42.97% UART TX ở 100 Hz).

| Tên | Ý nghĩa |
|---|---|
| telemetry_seq | Số mốc 10 ms cộng dồn từ boot, tăng cả khi không gửi được |
| mcu_tick_ms | Tick TIM7 tại đầu lần xử lý CAN task |
| mcu_us | TIM2 tại lúc chuẩn bị mẫu, modulo 2^32 (~71.58 phút) |
| telemetry_skipped | Mốc 10 ms bỏ qua trong scheduler |
| missed_ticks | Tổng notification TIM7 dồn thêm vào lần thức task |
| telemetry_late_max_us | Max lệch thời điểm tạo mẫu TIM2 so với mốc TIM7 danh định, bao gồm lệch khởi tạo và tick bị mất |
| can_rx_lost | Sự kiện mất FIFO0 và số frame không vào được RX queue (cộng gộp) |
| can_tx_errors | Lỗi nạp CAN TX và lần từ chối batch |
| bus_error | Cờ lỗi bus chốt từ boot |
| sync_events | TX event SYNC hợp lệ đã quan sát |
| sync_periods | Số khoảng SYNC đủ điều kiện thống kê |
| sync_min_us | Min khoảng SYNC |
| sync_avg_us | Trung bình khoảng SYNC, làm tròn xuống us |
| sync_max_us | Max khoảng SYNC |
| sync_excluded | Số khoảng dài bị loại |
| sync_event_lost | Số lần phát hiện mất hoặc lỗi đọc TX event FIFO |
| control_deadline_misses | Số lần chuyển sang FAULT với nguyên nhân LATE |
| reset_cause | Mã nguyên nhân reset (app_main.h) |
| heap_min_free | Heap trống thấp nhất từ boot, byte |
| tx_queue_drop | Số C0 không vào được TX queue |
| dma_tx_timeouts | Số lần chờ DMA TX trước quá hạn, có abort |
| dma_tx_start_errors | Số lần HAL_UART_Transmit_DMA thất bại |
| uart_hal_errors | Số callback lỗi HAL USART1 |
| tx_failed_frames | Số frame thuộc batch không khởi động được DMA TX |

Các counter là cộng dồn, so sánh chênh lệch trong phiên đo.
Các lỗi HAL UART có thể liên quan RX hoặc TX; tx_failed_frames tính
mọi frame trong batch thất bại (kể cả reply), không đếm chính xác
số frame bị cắt bởi abort. TX start thành công không bảo đảm PC nhận.
SYNC min/avg/max bằng 0 khi chưa có khoảng đo; 0 ở LOCKED là bình thường.
Các cột host_crc_errors và host_discarded_bytes là thống kê parser PC,
host_seq_gap đếm các mốc giữa hai mẫu, bao gồm scheduler skipped,
queue drop, DMA hoặc mất phía PC. host_seq_reset đánh dấu gián đoạn
sequence/tick, không khẳng định chắc chắn reset. Không tính trùng
host_seq_gap với các counter MCU khi lập tổng mất mẫu.

## Tiêu chí đề xuất cho lần thử LOCKED

- phase=0, error=0, flags=63 và arm_build=0 sau khi heartbeat ổn định;
  cycle=0, sync_events=0. Không có chuyển động.
- Không tăng telemetry_skipped, missed_ticks, tx_queue_drop,
  dma_tx_timeouts, dma_tx_start_errors, uart_hal_errors,
  tx_failed_frames, can_rx_lost, can_tx_errors, control_deadline_misses.
- Không tăng host_crc_errors, host_discarded_bytes, host_seq_gap,
  host_seq_reset trong phần capture ổn định. Kiểm tra heap dự phòng.
- Đối chiếu chênh mcu_us với host_ns; mục tiêu chu kỳ tạo mẫu
  khoảng 10 ms. Phân bố thời gian tại PC không thể thay thế phép đo CAN.
- Nếu mcu_us và sequence đều liên tục nhưng host_ns có khoảng trễ,
  kiểm tra buffering/OS PC. Nếu sequence bị hụt và counter MCU tăng,
  dùng counter tương ứng để khoanh vùng. Nếu hụt nhưng mọi counter
  MCU vẫn sạch, kiểm tra đường UART/USB và parser PC. Quan sát
  reset_cause, tick và sequence để phát hiện lần khởi động lại.
