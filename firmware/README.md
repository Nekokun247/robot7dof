# firmware v1.0 — STM32G474VET6 (FreeRTOS, CubeMX + CMake)

Thư mục này là **project CubeMX đầy đủ** của firmware đang chạy trên robot (`Control_My_Robot`).
Firmware CANopen (nhánh `gpt/main`, thư mục `firmware/CANopen`) là một firmware khác, phát triển riêng; không dùng chung mã.

| Thư mục / file | Nội dung |
|---|---|
| `App/` | Mã ứng dụng (sửa ở đây). Thông số ở `App/Inc/app_config.h`, bảng khớp ở `App/Src/robot.c`. **Sửa xong phải chạy `tools/gen_config.py`** |
| `Core/`, `Control_My_Robot.ioc`, `cmake/`, `CMakeLists.txt` | Do CubeMX sinh. Mã người dùng chỉ nằm trong các vùng `USER CODE`. |
| `Drivers/`, `Middlewares/` | HAL, CMSIS, FreeRTOS. Chỉ gồm các file CubeMX đã chép (liệt kê trong `.mxproject`); bỏ CMSIS DSP/NN/docs. |
| `tests/` | Test chạy trên máy tính cho các phần mã thuần (không cần board). |
| `tools/` | `robot_gui.py`, `homing_tool.py`, `flash_uart.py` (xem `tools/README.md`). |
| **`HUONG_DAN.md`** | Vận hành, xử lý lỗi, thông số đã chốt, hạn chế đã biết. **Đọc file này trước.** |
| `CHANGES_v1.0.md`, `TEST_v1.0.md` | Bản hiện tại: thay đổi, bài nghiệm thu. |
| `history/` | Nhật ký thay đổi và bài thử của các bản v0.xx. |

## Build

```
cmake --preset Debug          # hoặc Release
cmake --build --preset Debug
```

Kết quả: `build/Debug/Control_My_Robot.elf`. Nạp bằng STM32CubeProgrammer hoặc VS Code (cấu hình trong `.vscode`).

## Test trên máy tính

```
bash tests/run.sh             # gcc + AddressSanitizer + UndefinedBehaviorSanitizer, cảnh báo là lỗi
bash tests/compare_can.sh     # chuỗi lệnh gửi driver có trùng một bản cũ không: STOP=1 bash tests/compare_can.sh <commit>
```

## Một nguồn cấu hình (từ v0.33)

Bảng khớp, giới hạn, baud, mã lệnh... chỉ sửa trong mã firmware, rồi sinh lại phần Python:

```
python3 firmware/tools/gen_config.py
```

Quên chạy thì `tests/run.sh` báo lỗi. `properties.xacro`, `joint_limits.yaml` và URDF của Unity vẫn sửa tay, nhưng được đối chiếu.

## Tải CPU (từ v0.33)

```
python3 robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 cpu       # tắt launch trước; MCU tự cộng dồn lúc robot làm việc
```

## Cổng PC

USART1 (PA9/PA10), **460800 baud** từ v0.24 (`PC_UART_BAUD`). Công cụ phía PC nằm ở
`robot7dof_bridge/robot7dof_bridge/pc_tool.py` (mặc định `DEFAULT_BAUD = 460800`).

## Quyền chuyển động (từ v0.29)

Mọi lệnh gây chuyển động đi qua một bảng luật (`App/Inc/motion_gate.h`). MCU không ra lệnh chuyển động nào lúc khởi động; quỹ đạo chỉ
được nhận sau khi homing; HOME huỷ quỹ đạo đang chạy trước; driver mất nguồn thì robot dừng và phải homing lại.
Thêm lệnh PC mới có thể làm robot chạy: thêm vào `MgAct` và gọi `Motion_Check()` trong `Robot_Lock()`, đừng tự kiểm riêng.

```
python3 robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 motion   # đang ở trạng thái nào, vì sao chưa chạy được
```

Chi tiết và quy trình kiểm tra trên robot: `history/CHANGES_v0.29.md`.

## Đo và ghi (từ v0.30)

`App/Src/monitor.c` đo sai số bám của mỗi quỹ đạo và giữ hộp đen ~5 s. Module này không được gọi hàm nào ra lệnh cho robot
(`tests/check_config_sync.py` kiểm điều đó). Bridge ghi vào `~/robot7dof_logs`.

```
ros2 run robot7dof_bridge track_report          # sai số bám nhiều lượt, so với e_track của CBF
python3 robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 rec       # tải hộp đen sau sự cố
```

Chi tiết: `history/CHANGES_v0.30.md`; bản vá hụt điểm: `history/CHANGES_v0.30.1.md`.

## Mất gói, STOP (từ v0.32)

PC gửi lại nguyên khung khi không thấy trả lời; MCU không thực thi lần hai mà phát lại câu trả lời cũ (`App/Inc/pc_frame.h`). Lệnh mới
có câu trả lời dài hơn `PCF_REPLY_MAX` thì phải là lệnh chỉ đọc (`dup_exempt` trong `pc_link.c`). STOP không đi qua hàng đợi CAN; mọi
lệnh làm motor chạy phải có trong `mg_raw_class()` để STOP bỏ được nó khi còn đang chờ.

**STOP hãm êm (từ v0.34):** khi robot đang chạy quỹ đạo hoặc lệnh MOVE, STOP cho cả tay hãm trong 0.15 - 0.5 s rồi mới gửi FE để chốt.
Mức hãm: `ROBOT_STOP_DPS2` trong `app_config.h` (0 = dừng tức thì như cũ). Vẫn dừng tức thì: driver mất nguồn, STOP giữa homing / về 0, STOP từng
khớp. Trong lúc hãm, lệnh chuyển động mới bị từ chối `ERR_BUSY`. Chi tiết: `history/CHANGES_v0.34.md`.

`tests/sim_mcu.c`: STM32 ảo chạy nguyên mã này qua cổng nối tiếp ảo, dùng cho `robot7dof_bridge/test/test_lossy_link.py`.
Chi tiết: `history/CHANGES_v0.32.md`.

## Bus servo J7 + gripper (từ v0.28.1)

v0.28.2: bus im lặng khi gripper chạy (`history/CHANGES_v0.28.2.md`).

Bus 1 dây, **mạch hiện tại không có echo**. MCU chờ bus yên ≥ 3 ms trước mọi khung, đọc vị trí ≥ 20 ms sau lệnh di chuyển, và gửi lại
lệnh nếu servo không nhúc nhích. J7 đã chết thì quỹ đạo mới bị từ chối. Servo treo: **đừng tắt nguồn vội**, chạy `linkdiag` (mục "Bus
servo"), `servo-log` và đo điện áp tại chân servo. Tìm điều kiện gây treo: `robot7dof_bridge/test/servo_stress.py`.
Chi tiết: `history/CHANGES_v0.28.1.md`, `history/CHANGES_v0.28.md`.

## Bus CAN (từ v0.26)

Giao thức CAN của ZDT dùng **một ID cho cả hai chiều** (`(địa chỉ << 8) | gói`), nên MCU không được bắt đầu một
khung tới driver k khi driver k có thể đang phát. Từ v0.26, MCU là bên khởi xướng duy nhất:

- driver **không** tự gửi vị trí: lúc khởi động firmware gửi lệnh tắt, và gửi lại nếu thấy driver vẫn tự gửi (`App/Inc/auto_off.h`);
- sau mỗi lệnh tới driver k, MCU chờ k trả lời (tối đa `ZDT_REPLY_LOCK_MS`) rồi mới gửi tiếp tới k; sau lệnh
  broadcast thì chờ cả 6;
- khi chạy quỹ đạo, vị trí được đọc theo lịch ngay sau mỗi lô lệnh (`ZDT_PB_*`), mỗi khớp ≤ 20 ms ở dt 10 ms.

```
py robot7dof_bridge\robot7dof_bridge\pc_tool.py COM5 linkdiag   # trang 2: lô lệnh, lỗi CAN; 3: nhật ký lỗi; 4: lập lịch; 5: driver; 6: bus servo; 7: gửi lại, STOP; 8-10: tải CPU
```

**Từ v0.27: đặt `Response = Receive` trên cả 6 driver.** `Both` / `Reached` làm driver tự gửi khung `9F` khi tới đích,
va chạm với lệnh quỹ đạo. Homing và về 0 không cần 9F nữa. Làm theo quy trình ở `history/CHANGES_v0.27.md` mục 3; `linkdiag`
in Response của từng driver và cho biết đã đổi được chưa.

Chi tiết: `history/CHANGES_v0.25.md`, `history/CHANGES_v0.25.1.md`, `history/CHANGES_v0.26.md`, `history/CHANGES_v0.26.1.md`, `history/CHANGES_v0.27.md`.
