# firmware/tools — công cụ máy tính cho firmware Control_My_Robot

| File | Dùng để |
|---|---|
| `robot_gui.py` | Giao diện Tkinter: kết nối robot hoặc robot ảo, lập quỹ đạo nhiều điểm (bậc 5), chạy qua bộ đệm MCU, vẽ bám quỹ đạo |
| `homing_tool.py` | Homing từng khớp, đo và chỉnh bù lệch, đưa robot vào tư thế homing, gốc 0 servo J7 / gripper (PSCK) |
| `flash_uart.py` | Nạp firmware qua USART1 (bootloader ROM), không cần ST-Link / BOOT0 |

**Module dùng chung** (`pc_tool`, `sim_link`, `traj_runner`, `trajectory`) **không còn chép trong thư mục này**.
Các tool tự thêm `robot7dof_bridge/robot7dof_bridge` vào `sys.path`, nên GUI, homing tool và ROS 2 bridge luôn dùng
cùng một bản giao thức. Sửa giao thức chỉ ở `robot7dof_bridge/robot7dof_bridge/pc_tool.py`.

Cài đặt và chạy (Windows hoặc Linux, Python 3.10+ có Tkinter):

```
pip install pyserial numpy matplotlib
cd firmware/tools
python robot_gui.py
python homing_tool.py
python flash_uart.py COM5 ../build/Debug/Control_My_Robot.elf
```

## Baud

- Firmware **v0.24 trở đi: 460800** (`PC_UART_BAUD`). Đây là giá trị mặc định của ô baud trong GUI, homing tool
  và của `pc_tool.py`.
- Firmware v0.23 trở về trước: gõ 921600 vào ô baud, hoặc thêm `--baud 921600` cho `pc_tool.py`.
- `flash_uart.py` tự thử 460800 rồi 921600 khi gửi lệnh vào bootloader, nên nạp được cả khi chip đang chạy bản cũ.
  Bootloader ROM luôn chạy ở 115200.

Nguồn: các file trong `tools/` của gói firmware v0.20 (10/12/2026), cộng thêm đường dẫn module chung và baud
mặc định của v0.24. Tính năng gripper / servo của v0.18–v0.20 (`gripper`, `servo_cfg`, `servo_log`, `GRIP_STATE`,
lỗi trước lần reset trong `diag`, robot ảo có gripper) đã được gộp vào `robot7dof_bridge`.
