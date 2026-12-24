# v0.32: truyền thông bền, bớt dừng nhầm

Phạm vi đã thống nhất: tự gửi lại khi mất gói, nới các ngưỡng dừng nhầm, STOP lên đầu hàng đợi CAN, kiểm cả gói điểm.
**Không đổi:** cách chạy quỹ đạo (F1/FC/FF, làm mượt, gửi đích trước), nhịp, tốc độ CAN, cấu hình driver, homing.

## Lỗi tìm thấy khi rà mã

| Lỗi (có từ trước v0.32) | Hậu quả |
|---|---|
| STOP xếp cuối hàng đợi CAN; hàng đợi đầy thì bị **từ chối** | Mô phỏng: trễ tới 18 ms; bus đứt rồi nối lại thì mất hẳn STOP |
| Trực tuyến: PC chờ 150 ms mới gửi lại, watchdog MCU cũng đúng 150 ms | **Mất một gói là cả phiên trực tuyến bị huỷ** |
| MCU bỏ khung gửi lại trong im lặng | Câu trả lời bị mất thì gửi lại cũng vô ích |
| `/robot/home`, `/robot/stop`, `/gripper_us`: hết giờ chờ ném lỗi không ai bắt | Có thể làm sập node bridge |
| `execute()` báo xong khi luồng gửi chưa thoát hẳn | Máy bận thì lệnh kế tiếp bị từ chối "đang chạy quỹ đạo khác" |
| Một gói có điểm hỏng: các điểm đứng trước vẫn được nhận và chạy | Trả lời "từ chối" không đúng việc robot làm |

Trên robot tới nay CAN và UART chưa có lỗi nào, nên phần lớn các lỗi này chưa lộ ra.

## Firmware 0.32.0

| File | Thay đổi |
|---|---|
| `zdt_can.c/.h` | STOP có ô riêng, không qua hàng đợi, không bao giờ bị từ chối. Lệnh chuyển động xếp trước STOP bị bỏ. Không chen giữa một lô `FC…FF`: driver giữ lệnh chờ `FF`, và một `FF` sau này sẽ làm nó chạy (sổ tay 5.3.16) |
| `pc_frame.c/.h`, `pc_link.c/.h` | Nhớ câu trả lời của 32 lệnh gần nhất. Khung gửi lại: phát lại câu trả lời cũ, **không thực thi lần hai**. Trang chẩn đoán 7 |
| `traj.c` | Kiểm hết các điểm của gói rồi mới nhận |
| `motion_gate.h` | Lệnh thô `06`, `08`, `C5`, `C6` cũng phải xin quyền hoặc đòi homing lại |

FLASH 75.5 KB (14 %), RAM 68.9 KB (53 %).

## PC

| File | Thay đổi |
|---|---|
| `pc_tool.py` | Mọi lệnh tự gửi lại (30–100 ms) đúng khung cũ, trong thời hạn MCU còn nhớ; đếm số khung gửi lại |
| `traj_runner.py` | Mở phiên bị từ chối tạm thời thì thử lại 1.5 s; watchdog trực tuyến 150 → 300 ms; một lần mất trả lời không làm hỏng phiên |
| `robot_bridge.py`, `bridge_node.py` | J7 im 0.6 → 1.5 s; telemetry trễ, driver vừa im: chờ 1.5 s; in phiên bản firmware lúc khởi động |
| `online_exec.py` | Bridge im 0.3 s: ngừng gửi điểm và chờ; 1.0 s mới báo lỗi (trước: 0.3 s) |
| `bridge.yaml` | `settle_timeout_s` 0.4 → 1.0. Dung sai vẫn 1.0° |

**Vẫn báo lỗi hoặc dừng ngay:** chưa homing, đang homing, driver mất nguồn, vượt giới hạn, STOP.

**Đánh đổi:** servo J7 hay driver hỏng thật thì báo lỗi muộn hơn khoảng 1 s. Bảng luật chặn của MCU không nới.

## Kiểm chứng (mô phỏng, chưa chạy trên robot)

STM32 ảo (`tests/sim_mcu.c`) chạy nguyên mã firmware với bus CAN và 6 driver mô phỏng, nói chuyện với bridge thật qua cổng nối tiếp ảo.

| | PC cũ | PC mới |
|---|---|---|
| Nhiễu nặng (1 % khung hỏng, đứt 50–300 ms, J7 im tới 0.9 s), mỗi lượt 1 quỹ đạo + 1 gripper | lỗi 35/50 | lỗi **0/100**, gripper chạy đúng 100 lần |
| Trực tuyến 6 s, 1 % khung hỏng | lỗi 3 lần, phiên bị huỷ | **0 lỗi, 0 hụt điểm** |
| STOP tới bus chậm nhất, hàng đợi 25 lệnh | 18 ms (firmware cũ) | **4.2 ms** |

Hai hàng đầu dùng cùng firmware 0.32 nên chỉ so phần PC. Servo, UART, FreeRTOS thật không có trong mô phỏng.
Test firmware đạt hết. Test bridge: 179 đạt, 4 bỏ qua, 1 không chạy được vì máy thử không có `rclpy` (có từ trước).

## Tương thích

Firmware mới chạy được với PC cũ và ngược lại. Firmware cũ + PC mới: chỉ cứu được khi chính lệnh bị mất, không cứu được khi mất câu trả lời.
