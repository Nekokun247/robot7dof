# Robot_CANopen v0.1.1-test-460800 • STM32G474VET6

Bản phát triển độc lập từ Control_My_Robot (5).zip, App v0.23. Không dùng chung thư mục build với bản cũ. Mặc định build Release **khóa lệnh chuyển động** (CO_ARM=0). Mọi giá trị commissioning là giả định ban đầu, chưa phải thông số vận hành được nghiệm thu. Bản thử A/B: chỉ đổi USART1 và monitor từ 921600 sang 460800 baud; giữ version giao thức 0.1.1. Chưa thử trên robot ở baudrate mới.

## 1. Build và kiểm tra không chuyển động

Dùng CMake ≥3.22, Ninja, arm-none-eabi-gcc + newlib nano. CMake tự giải nén ba gói vendor chứa thư viện CubeMX cần thiết từ bản gốc; không cần tải mạng. Tại thư mục có Robot_CANopen.ioc chạy:

    cmake --preset Debug
    cmake --build --preset Debug
    cmake --preset Release
    cmake --build --preset Release

Mở đúng thư mục đó trong VS Code. Kiểm tra lại đường dẫn OpenOCD, SVD, GCC và CMake trong .vscode theo máy của bạn. TIM7 và TIM2 do co_port.c quản lý, không tạo thêm hai timer này trong CubeMX. TIM6 vẫn là HAL timebase. Khi regenerate kiểm tra lại CMake, App_Init, hooks, StdFiltersNbr=1 và ExtFiltersNbr=0.

Để kiểm thử logic trên Linux/WSL có GCC, Python 3 và thư viện sanitizer, chạy sh tests/run.sh. Xem TESTS.txt. Các giá trị -D trong tests chỉ là fixture, không dùng cho driver thật.

Thử đầu tiên với board riêng, nguồn công suất cách ly, cơ khí được đỡ, không có master CAN khác. USART1 460800 8N1. Không có lệnh servo đưa về gốc khi boot. Bản khóa vẫn khởi tạo CAN ở normal mode và poll servo qua USART2. Đọc telemetry bằng:

    python -m pip install pyserial
    python tools/monitor.py COM7 --csv capture.csv

Thay COM7 bằng cổng thực, tên CSV phải mới. Monitor chỉ đọc. Khi 6 driver phát heartbeat, sau khoảng 1–2 s mong đợi arm_build=0, phase=0, error=0, heartbeat=0x3f. Heartbeat chứng minh nhận frame, không xác nhận Operation Enabled. Vị trí bằng 0 lúc chưa có TPDO không phải tọa độ hợp lệ. Timestamp PC là thời điểm đọc, không dùng đo jitter CAN.

## 2. Kiến trúc

- App/Src/co.c là master tối giản cho mapping X42S, không phụ thuộc HAL. co.h định nghĩa state, lỗi, nhiệm vụ. Mỗi lần chỉ cho phép một nhiệm vụ CAN. Chuyển chế độ qua HOLD → DISARM → IDLE, không chuyển nóng.
- co_port.c sử dụng TIM7 1 kHz, task ưu tiên 40 phát mỗi 10 tick. FIFO TX theo thứ tự, nạp tiếp bằng ngắt FIFO empty. Sáu RPDO2 rồi một SYNC, kiểm tra cả hai TPDO mỗi trục trước chu kỳ mới. RX FIFO0 IRQ ưu tiên 5, queue 64, cấm block chờ SDO. Giả định TPDO1/2 đồng bộ mỗi SYNC và mapping như EDS. Chưa phân biệt được TPDO trễ vượt chu kỳ bằng sequence trên CAN.
- pc_link.c giữ khung AA55, CRC, DMA hai buffer của v0.23. UART command set thay đổi, không dùng nguyên phần mềm PC cũ. App_main giữ IWDG giám sát task servo/CAN, thống kê stack và ghi lỗi backup. Không còn raw ZDT, zero tự động, bootloader UART, hàng đợi TRAJ/scale/trim quỹ đạo cũ. Chỉ một điểm CSP chờ. Không có cầu ROS 2 trong gói này.
- zl_servo và uart_dma dựa trên bản cũ. Bỏ tự gửi lại tư thế sau khi servo nối lại. J7 và gripper chỉ có nhánh lệnh riêng trong HOLD, khóa mặc định. Chưa phối hợp thời gian 7 DOF hoặc phục hồi home offset/park tự động.
- Dự toán 6 × (6+3+8 byte payload) và SYNC, Classic CAN 11-bit 500 kbit/s, 19 frame/10 ms, khoảng 34% trước stuffing. UART telemetry 198 byte/10 ms ~42,97% chiều TX. SAMPLE 31 byte/10 ms ~6,73% chiều RX. Chưa đo tải, jitter, trễ hoặc độ chính xác thực tế.

## 3. Phân công chế độ và điều kiện mở khóa

Mặc định App/Inc/commission.h đặt CO_ARM=0. Chỉ xem xét build CO_ARM=1 trên bàn thử được bảo vệ sau khi xác minh phanh/đỡ tải, chiều, gốc, giới hạn, thiết bị dừng khẩn độc lập, mapping PDO và hành vi mất nguồn. PB12 phải đóng xuống GND 1 giây và giữ khi chạy. Đây là liên động phần mềm. Không coi PB12, IWDG hay Quick Stop là chức năng an toàn được chứng nhận. Nếu mất CAN, lệnh dừng có thể không đến. Quick Stop hoặc OFF có thể mất lực giữ. Không thử trên tay máy đang treo tải.

- TRACK → CSP 8, một trục hoặc cả sáu. Chỉ dùng khi đã xác minh gốc tuyệt đối. limits[] giữ gear 50/50/50/30/15/15 và giới hạn khớp cũ, giả định dấu +, gốc 0, 51200 count/vòng motor. Đọc lại 2002:05 khớp 333/333/417/300/225/225, kiểm tra 6061 và 60C2:01. Seed 607A từ 6064, đọc lại vị trí sau chuẩn bị (dung sai 32 count). Đưa từng trục đến Switched On, yêu cầu Enable qua RPDO2 đầu tiên. Trình tự này khác phần mềm ZDT, phải kiểm chứng trên một driver trước. Sai lệch 512 count là ngưỡng thử bảo thủ, có thể báo FOLLOW ở tốc độ cao do trễ bám. Cần nhận dạng lại.
- POINT → PP 1, di chuyển đơn trục tuyệt đối hoặc từng bước park đã kiểm tra đường đi. JOG → PV 3, thử chiều một trục. HOME → HM 6, tìm gốc bằng phương pháp đã kiểm chứng. Ba nhánh chỉ dành cho bàn thử, khóa thêm CO_PROFILE. PP cần CO_PP_SPEED và CO_RAMP, PV cần CO_JOG_MAX và CO_RAMP, HM cần CO_HOME_METHOD âm (-1..-5 theo EDS). Không suy ra phương pháp từ mã 3 của giao thức cũ. Xác minh đơn vị 6081/6083/6084/60FF, RPDO3, bit handshake, chiều, tốc độ home và công tắc trên driver. PV có vùng dự phòng cố định 5120 count, chưa tính quãng đường phanh thực. HM phụ thuộc bảo vệ và công tắc driver, bỏ kiểm tra tọa độ tuyệt đối trong tìm gốc. Không có tự đặt zero hoặc chứng nhận đã homed.
- AUX yêu cầu CO_AUX=1 sau khi kiểm tra servo riêng. Không tự phối hợp dừng servo nếu CAN Fault. Không dùng với tải khi chưa tích hợp liên động toàn hệ.

## 4. Giao thức CO01

AA 55 | LEN | CMD | SEQ | DATA[LEN] | CRC16 LE. LEN lệnh PC tối đa 96; LEN chiều STM32 → PC tối đa 192. CRC16 CCITT-FALSE poly 1021 init FFFF từ LEN đến hết DATA. Đa byte little endian. Phản hồi CMD|80, SEQ giữ nguyên, byte status enum Error trong co.h rồi dữ liệu. OK nghĩa là đã tiếp nhận, theo dõi phase/error để biết kết quả. Mã lệnh trong bảng ở HEX.

|CMD|Dữ liệu|Chức năng|
|---|---|---|
|01/02/03/04|rỗng|CO01 / state / chẩn đoán MCU / phiên bản 0.1.1|
|50|ASCII ARM! và tùy chọn u8 ID 1..6|CSP HOLD, thiếu ID sẽ chọn cả 6|
|51/52/53|ARM! + u8 ID + i32 value|PP count tuyệt đối / PV đơn vị 60FF / HM method|
|54|6 × i32 vị trí tuyệt đối count J1..J6|Một mẫu 10 ms, bỏ qua trục không chọn|
|55|rỗng|Dừng nhiệm vụ, giảm tốc CSP rồi giữ, không ngắt SYNC|
|56|rỗng|Từ HOLD, kiểm tra tốc độ rồi yêu cầu 0007 và chờ trạng thái 0023|
|57|rỗng|KEEP cho PP/PV/HM, gửi khi RUN, khoảng cách <100 ms|
|58|u8 servo, u16 us, u16 ms|J7 ID0 560..2410, gripper ID1 1500..2300, 400..9999 ms|

SAMPLE đầu có SEQ tùy chọn, sau đó tăng 1 modulo 256. KEEP đầu tiếp theo SEQ lệnh khởi tạo. Chờ HOLD và phản hồi hợp lệ trước SAMPLE. Điểm kế tiếp cần đến trước tick CSP kế tiếp. Dùng ticks MCU để đồng bộ, không dựa vào sleep trên Windows. Nếu BUSY không tăng SEQ. Kiểm tra chênh vị trí, vận tốc, gia tốc và dự phòng hành trình phanh. Thiếu một điểm khi RUN dẫn tới BRAKE rồi HOLD, expired=1 khóa nhận lại cho tới OFF và khởi tạo mới. Dừng chủ động thì gửi 55 trước khi cạn điểm. Giảm tốc theo trục không bảo đảm tránh vật cản, bộ lập kế hoạch cần dự phòng quãng phanh. OFF chỉ dùng khi đã đỡ tải. Dừng khi SETUP dẫn tới FAULT.

Telemetry C0 mỗi 10 ms, 191 byte (95 byte state cũ + 24 u32 chẩn đoán, xem DIAGNOSTICS.md). SEQ header là byte thấp của telemetry_seq. GET_STATE vẫn trả 95 byte state sau status. 8 u8 phase/error/mode/mask/node/step/expired/permit, 2 u32 cycle/SDO abort, 6 bộ (i32 actual, i32 velocity raw, u16 statusword, u16 EMCY), u16 index, 5 u8 sub/seq/seen1/seen2/flags. Flags bit7 CO_ARM, bit0..5 heartbeat còn mới ≤2500 ms. Seen1/2 là mask phản hồi tại thời điểm chụp. Phase 0..6 tương ứng IDLE SETUP RUN BRAKE HOLD DISARM FAULT.

## 5. Nghiệm thu tiếp theo

Trước tiên thực hiện bài kiểm tra LOCKED 10 phút trong DIAGNOSTICS.md. Các bước chuyển động dưới đây chỉ áp dụng sau khi đạt kiểm tra và hoàn thành điều kiện commissioning.

1. Xác minh trên một X42S độc lập bằng CAN logger timestamp phần cứng. Kiểm tra startup không tự chạy, enable không nhảy, tại HOLD có RPDO2 + SYNC + TPDO1/2 mỗi chu kỳ. Kiểm tra STOP giữ stream, OFF chuyển trạng thái trước khi ngắt. Nếu gặp FF03 thì lưu log, không tự reset.
2. Chỉ sau khi một trục đạt mới thử sáu trục. Tiêu chí đề xuất trong 10.000 chu kỳ liên tục gồm đủ sáu RPDO trước SYNC, đủ 12 TPDO trước chu kỳ tiếp, không FF03, không tràn FIFO, không bỏ deadline, đo sai số bám và thời điểm áp dụng target riêng. Xác minh riêng mất UART, bus-off, PB12 và dừng với tải đã được đỡ. Fault giữ nguyên nguyên nhân đầu, không có tự resume. Kiểm tra phần cứng và khắc phục nguyên nhân trước khi khởi động lại.
