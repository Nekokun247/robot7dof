# Firmware v0.24 — đường truyền sạch và đo được (UART 460800, sửa lỗi phát lại khung, chẩn đoán 100 Hz)

> Các lệnh dưới đây chạy từ thư mục gốc của repo (`robot7dof/`).

v0.24 **không đổi cách điều khiển motor**: cách phát quỹ đạo, lệnh F1/FC/FF, chu kỳ đọc vị trí và
telemetry giữ nguyên như v0.23. Mục tiêu là làm sạch đường truyền và có số đo thật. Nhờ đó các thay đổi
về độ mượt ở v0.25 có số liệu nền để so sánh.

## 1. Lỗi đã sửa: khung lệnh cũ bị thực thi lại (UART RX)

**Hiện tượng.** Khi một cụm byte kết thúc đúng ở mép bộ đệm DMA vòng, HAL STM32G4 gọi
`HAL_UARTEx_RxEventCallback` hai lần với `Size = kích thước bộ đệm`: lần đầu do TC, lần sau do IDLE.
Xem `stm32g4xx_hal_uart.c`, nhánh `nb_remaining_rx_data == RxXferSize` khi DMA chạy vòng.

**Nguyên nhân.** `UartDma_OnRxEvent` của v0.23 đặt con trỏ về 0 sau lần gọi đầu. Ở lần gọi thứ hai, nó thấy
`256 > 0` nên đẩy lại cả 256 byte cũ lên bộ tách khung. Các khung cũ vẫn đúng CRC, nên bị thực thi lại:
điểm quỹ đạo, `TRAJ_BEGIN`, lệnh gripper, `MOVE`…

**Phạm vi ảnh hưởng.**
- Cổng PC (USART1, bộ đệm 256 byte).
- Bus servo (USART2, bộ đệm 128 byte): sinh ra echo và câu trả lời "ma".
- Ở 100 Hz, dữ liệu chạy liên tục, nên trường hợp kết thúc đúng mép xảy ra đều đặn.

**Cách sửa.** `App/Inc/uart_rx_span.h` chuẩn hoá vị trí về `0..size-1` trước khi so sánh. Hai lần báo cùng
một vị trí nghĩa là không có byte mới. Điều này đúng vì HAL báo ít nhất mỗi nửa bộ đệm (HT/TC), nên giữa hai
lần báo không thể có đủ `size` byte mới.

**Kiểm chứng.** `tests/test_uart_rx_span.c` mô phỏng chuỗi sự kiện HT/TC/IDLE của HAL, kể cả trường hợp ngắt
TC bị trễ. Kết quả:
- Bản mới nhận đúng từng byte qua hơn 10 000 cụm kết thúc đúng mép.
- Bản v0.23, chép nguyên vào test, nhận sai đúng như phân tích.

## 2. Bộ tách khung PC mới (`App/Src/pc_frame.c`)

**Vấn đề ở v0.23.** Khi gặp `LEN` quá lớn hoặc sai CRC, bộ tách bỏ luôn mọi byte đã đọc. Nếu nhiễu tạo ra một
`AA 55` giả mang `LEN` lớn, bộ tách nuốt tới khoảng 100 byte phía sau, kể cả các khung đúng.

**Cách làm mới.**
- Giữ byte trong bộ đệm. Khi khung hỏng, tìm lại header từ byte ngay sau `AA`. Đây là cách `pc_tool.py` vẫn làm
  phía PC.
- Đường truyền im lặng `PCF_IDLE_MS` (50 ms) mà còn khung dở dang: coi header đó là giả và tìm lại. Nhờ vậy một
  lệnh đơn như `STOP` không bị giữ chờ mãi sau một header giả.
- Tính CRC bằng bảng tra (nhanh khoảng 8 lần), nên kiểm tra được nhiều header giả liên tiếp mà không tốn CPU.

**Kiểm chứng** (`tests/test_pc_frame.c`):

| Trường hợp | v0.23 | v0.24 |
|---|---|---|
| Luồng sạch, 3000 khung, cắt khúc ngẫu nhiên | 3000 khung, trùng hệt | 3000 khung, trùng hệt |
| Header giả `LEN = 90` đứng trước 5 khung đúng | 0/5 | 5/5 |
| Nhiễu ngẫu nhiên (lật bit, rác, header giả), 21612 khung sạch | 14315 khung | 21612 khung |

## 3. Bộ lọc khung lặp (phòng vệ thứ hai, `PC_DUP_GUARD`)

**Quy tắc.** Một khung lệnh thay đổi trạng thái bị bỏ (không thực thi, không trả lời) khi:
- nó trùng hệt cả `cmd`, `seq`, độ dài và CRC với một trong 32 khung gần nhất; và
- khung kia đến trong vòng 1 s.

Số khung bị bỏ được đếm trong `LINK_DIAG`.

**Vì sao không chặn nhầm khung hợp lệ.**
- `RobotLink` tăng `SEQ` sau mỗi khung, nên một khung hợp lệ không thể trùng cả `SEQ` lẫn nội dung với 255 khung
  trước nó.
- `PING` xoá lịch sử, vì đó là lúc PC mở kết nối mới. Vì vậy chạy lại một script ngay lập tức không bị chặn nhầm.

**Không bao giờ bị lọc:**
- các lệnh đọc: `PING`, `GET_STATE`, `GET_DIAG`, `GET_TASKS`, `TRAJ_STATUS`, `LINK_DIAG`, `SERVO_LOG`;
- các lệnh cấu hình ở dạng chỉ đọc;
- `SET_TELEMETRY`, `SET_FORWARD`;
- **`STOP`**.

Muốn tắt: đặt `PC_DUP_GUARD 0` trong `app_config.h`.

## 4. UART PC 460800 baud

- Firmware chỉ dùng một giá trị: `PC_UART_BAUD` trong `app_config.h`. Đã sửa luôn `usart.c` và `.ioc`.
- Nếu sau này CubeMX sinh lại `usart.c` với baud khác, `PcLink_Init` tự cấu hình lại USART1 theo `PC_UART_BAUD`.
- Phía PC: `pc_tool.DEFAULT_BAUD = 460800`. `robot_bridge`, `bridge_node` và `config/bridge.yaml` dùng giá trị
  này. Với firmware cũ, thêm `--baud 921600`.
- **Không ảnh hưởng bootloader ROM** (`flash_uart.py` nạp ở 115200). Lưu ý: lệnh `BOOT` đầu tiên của
  `flash_uart.py` gửi theo giao thức ứng dụng, nên script đó cũng phải dùng 460800.

Sai số baud ở 170 MHz:

| Baud | Sai số |
|---|---|
| 921600 | +0.25 % |
| 460800 | −0.02 % |

Cả hai đều rất nhỏ. Lợi ích thật của 460800:
- bit dài gấp đôi, nên ít nhạy với sườn xung xấu và nhiễu từ driver;
- bộ USB–UART đỡ tải.

Băng thông cần ở 100 Hz là khoảng 15 kB/s mỗi chiều, trong khi 460800 cho khoảng 46 kB/s.

## 5. Tự hồi phục khi DMA RX dừng

- `UartDma_Service()` được gọi khi `pcRx` chờ quá 50 ms, và ở mỗi vòng lặp của task servo.
- Nếu HAL không còn ở trạng thái "nhận tới IDLE", hàm này khởi động lại việc nhận.
- Trước đây, nếu lần khởi động lại trong ngắt lỗi thất bại, MCU "điếc" vĩnh viễn trên cổng đó. Phía PC sẽ thấy
  như mất kết nối, dù cổng COM vẫn còn.

## 6. Chẩn đoán mới

**Lệnh `LINK_DIAG` (0x2B).**
- PC gửi `[u8 page, u8 clear]`.
- `clear = 1`: MCU xoá bộ đếm của trang đó sau khi trả lời. `GET_DIAG` vẫn báo số tích luỹ từ lúc khởi động.

Trang 0 — đường truyền (90 byte):

| Nhóm | Nội dung |
|---|---|
| UART PC | ORE, FE, NE, PE, DMA, số lần khởi động lại, tràn bộ đệm, số byte nhận |
| Khung PC | đúng CRC, sai CRC, `LEN` sai, byte rác bị bỏ, khung dở dang bị bỏ, khung lặp bị lọc, gói MCU→PC bỏ vì hàng đợi đầy |
| UART servo | ORE, FE, NE, số lần khởi động lại |
| CAN | khung nhận bỏ vì hàng đợi `canRx` đầy, khung mất trong FIFO phần cứng (RF0L, trước đây mất lặng lẽ) |

Trang 1 — nhịp và tuổi dữ liệu (70 byte):

| Nhóm | Nội dung |
|---|---|
| Nhịp vòng phát quỹ đạo | đo bằng DWT->CYCCNT: số chu kỳ, min, max, trung bình (µs), số chu kỳ lệch quá ±1 ms, thời gian làm việc dài nhất. Đặt lại khi mỗi quỹ đạo bắt đầu chạy |
| Vị trí J1..J6 | tuổi số đọc hiện tại, khoảng cách lớn nhất giữa hai số đọc |
| Lệnh CAN điều khiển | độ trễ từ lúc vào hàng đợi tới khi khung cuối vào FIFO phát (max, số lần quá 2 ms), số lệnh, hàng đợi đỉnh |

**Telemetry.** `SEQ` của gói telemetry giờ là bộ đếm 0..255; trước đây luôn bằng 0. `RobotLink.tlm` đếm số gói
nhận và số gói mất. Bố cục 84 byte giữ nguyên, nên GUI và bridge cũ vẫn đọc được.

**Nhịp điều khiển vẫn do `vTaskDelayUntil` quyết định như v0.23**, với tick 1 kHz từ thạch anh. DWT chỉ dùng để
đo, không cần timer mới, không phải sửa CubeMX. Chuyển sang timer phần cứng chỉ đáng làm nếu số đo cho thấy
nhịp lệch.

## File thay đổi

**Firmware** (`firmware/`):

| File | Thay đổi |
|---|---|
| `App/Inc/app_config.h` | 0.24, `PC_UART_BAUD`, `PC_DUP_GUARD`, `PC_DUP_WINDOW_MS` |
| `App/Inc/uart_rx_span.h` | **mới** |
| `App/Inc/pc_frame.h`, `App/Src/pc_frame.c` | **mới** |
| `App/Inc/cycle_stats.h`, `App/Inc/app_time.h` | **mới** |
| `App/Inc/uart_dma.h`, `App/Src/uart_dma.c` | sửa lỗi phát lại, bộ đếm theo loại lỗi, `UartDma_Service` |
| `App/Inc/pc_link.h`, `App/Src/pc_link.c` | bộ tách mới, lọc khung lặp, `LINK_DIAG`, `SEQ` telemetry, kiểm tra baud |
| `App/Inc/zdt_can.h`, `App/Src/zdt_can.c` | bộ đếm CAN nhận, độ trễ lệnh, tuổi vị trí |
| `App/Inc/traj.h`, `App/Src/traj.c` | đo nhịp |
| `App/Inc/zl_servo.h`, `App/Src/zl_servo.c` | bộ đếm UART servo, `UartDma_Service` |
| `App/Src/app_main.c` | bật DWT, telemetry có `SEQ` |
| `Core/Src/usart.c`, `Control_My_Robot.ioc` | USART1 460800 |
| `tests/` | **mới**: `run.sh` cùng các test `uart_rx_span`, `pc_frame`, `cycle_stats` |

**Phía PC** (`robot7dof_bridge/`):

| File | Thay đổi |
|---|---|
| `robot7dof_bridge/pc_tool.py` | `DEFAULT_BAUD`, `LINK_DIAG`, `parse_link_diag`, `TelemetryCounter`, lệnh `linkdiag` |
| `robot7dof_bridge/robot_bridge.py`, `robot7dof_bridge/bridge_node.py`, `config/bridge.yaml` | baud 460800 |
| `test/test_link_diag.py` | **mới** |
| `test/soak_link.py` | **mới**: chạy thử dài, tự chấm đạt / không đạt |

## Đã kiểm chứng (trên máy tính, chưa chạy trên board)

- `bash tests/run.sh`: 3 bộ test, gcc + ASan/UBSan, `-Wall -Wextra -Wconversion -Werror`, 0 lỗi.
- Build Debug và Release bằng arm-none-eabi-gcc: 0 cảnh báo. Thêm cờ `-Wextra -Wshadow -Wundef -Wformat=2` cho
  `App/`: 0 cảnh báo. `clang --analyze` cho `App/Src/*.c`: 0 cảnh báo.
- Stack (`-fstack-usage`): chuỗi gọi của `pcRx` không tăng so với v0.23 (bộ đệm khung chuyển sang biến tĩnh). RAM tĩnh tăng 880 byte.
- `robot7dof_bridge`: `test_link_diag.py` (9 test, gồm chạy `soak_link.py --hold` với MCU giả),
  `test_online.py`, `test_cbf.py`, `test_kin.py`… đều đạt. `test_phase2.py` có
  1 test cần `rclpy`, test này cũng lỗi y như vậy trước v0.24.
- Cây `firmware/` trên repo trước v0.24 build ra file nhị phân trùng từng byte với project của người dùng.

## Kiểm tra trên robot (thứ tự đề xuất)

1. **Nạp và PING.**
   ```
   python robot7dof_bridge/robot7dof_bridge/pc_tool.py COMx ping
   ```
   Đạt khi thấy `fw 0.24` và 6 driver.
2. **Đường truyền 10 phút, robot đứng yên.**
   ```
   python robot7dof_bridge/test/soak_link.py COMx --minutes 10
   ```
   Đạt khi kết luận là **ĐẠT**: mọi bộ đếm lỗi bằng 0, telemetry mất ≤ 0.1 %, không có yêu cầu nào hết giờ.
3. **Giữ tư thế 100 Hz trong 10 phút**, sau khi homing và enable:
   ```
   python robot7dof_bridge/test/soak_link.py COMx --minutes 10 --hold
   ```
   Đạt khi:
   - chu kỳ lệch > 1 ms bằng 0;
   - chu kỳ trung bình 9990..10010 µs;
   - không hụt điểm;
   - khoảng đọc vị trí ≤ 100 ms.

   Ghi lại các dòng "info": độ trễ CAN, thời gian làm việc, khoảng đọc vị trí. Đây là số nền cho v0.25.
4. **Chạy quỹ đạo MoveIt thật như trước**, rồi chạy `python robot7dof_bridge/robot7dof_bridge/pc_tool.py COMx linkdiag`. Đạt khi không có bộ đếm lỗi nào
   tăng.

**Nếu vẫn "mất kết nối".** Chạy `linkdiag` ngay sau khi kết nối lại.
- Cổng COM vẫn còn mà bộ đếm UART hoặc khung tăng: lỗi nằm ở đường truyền, phân tích tiếp theo loại lỗi.
- Cổng COM biến mất mà bộ đếm phía MCU sạch: lỗi nằm ở phía USB. Kiểm tra nhiễu, đất, cáp USB, `usbipd`.
