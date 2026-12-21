# firmware — STM32G474VET6 (FreeRTOS, CubeMX + CMake)

Thư mục này là **project CubeMX đầy đủ** của firmware đang chạy trên robot (`Control_My_Robot`).
Firmware CANopen (nhánh `gpt/main`, thư mục `firmware/CANopen`) là một firmware khác, phát triển riêng; không dùng chung mã.

| Thư mục / file | Nội dung |
|---|---|
| `App/` | Mã ứng dụng (sửa ở đây). `App/Inc/app_config.h` là nơi duy nhất chứa thông số. |
| `Core/`, `Control_My_Robot.ioc`, `cmake/`, `CMakeLists.txt` | Do CubeMX sinh. Mã người dùng chỉ nằm trong các vùng `USER CODE`. |
| `Drivers/`, `Middlewares/` | HAL, CMSIS, FreeRTOS. Chỉ gồm các file CubeMX đã chép (liệt kê trong `.mxproject`); bỏ CMSIS DSP/NN/docs. |
| `tests/` | Test chạy trên máy tính cho các phần mã thuần (không cần board). |
| `tools/` | `robot_gui.py`, `homing_tool.py`, `flash_uart.py` (xem `tools/README.md`). |
| `CHANGES_v0.xx.md` | Nhật ký thay đổi từng phiên bản. |

## Build

```
cmake --preset Debug          # hoặc Release
cmake --build --preset Debug
```

Kết quả: `build/Debug/Control_My_Robot.elf`. Nạp bằng STM32CubeProgrammer hoặc VS Code (cấu hình trong `.vscode`).

## Test trên máy tính

```
bash tests/run.sh             # gcc + AddressSanitizer + UndefinedBehaviorSanitizer, cảnh báo là lỗi
```

## Cổng PC

USART1 (PA9/PA10), **460800 baud** từ v0.24 (`PC_UART_BAUD`). Công cụ phía PC nằm ở
`robot7dof_bridge/robot7dof_bridge/pc_tool.py` (mặc định `DEFAULT_BAUD = 460800`).

## Bus CAN (từ v0.25)

Mặc định cả 6 driver **tự gửi vị trí mỗi 10 ms** (lệnh ZDT `11 18 36`, `ZDT_AUTO_POS_MS`); MCU chỉ hỏi
`0x36` cho khớp nào không tự gửi. Đọc / đổi lúc chạy (không lưu):

```
py robot7dof_bridge\robot7dof_bridge\pc_tool.py COM5 cancfg            # đọc
py robot7dof_bridge\robot7dof_bridge\pc_tool.py COM5 cancfg --auto 0   # tắt: hỏi 0x36 như v0.24
py robot7dof_bridge\robot7dof_bridge\pc_tool.py COM5 linkdiag          # trang 2: lô lệnh, lỗi CAN, khớp đang tự gửi
```

Firmware tự tắt chế độ này nếu có lỗi CAN trong 3 giây liên tiếp (`ZDT_AUTO_TRIP_*`). `linkdiag` trang 3
(v0.25.1) ghi loại lỗi CAN và khung đang phát lúc lỗi. Chi tiết: `CHANGES_v0.25.md`, `CHANGES_v0.25.1.md`.
