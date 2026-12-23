# v0.33: nhanh và gọn

Phạm vi đã thống nhất: đo tải CPU, bỏ mã không còn dùng, một nguồn cấu hình.
**Không đổi cách robot chạy:** chuỗi lệnh gửi xuống driver và servo trùng từng byte, từng µs với v0.32 (cách kiểm ở dưới).

## Firmware 0.33.0

| File | Thay đổi |
|---|---|
| `cpu_load.c/.h` (mới), `stm32g4xx_it.c`, `FreeRTOSConfig.h` | Đo tải CPU từng task và từng nhóm ngắt, tách riêng lúc chạy quỹ đạo nạp trước và lúc trực tuyến. Hai file CubeMX chỉ sửa trong vùng `USER CODE` |
| `robot.c`, `traj.c` | Bỏ chế độ phát 0, 1, 2 (FB / FD, không dùng từ v0.16) và lệnh `STREAM_POINT` |
| `zdt_can.c`, `auto_off.h` (thay `autorep.h`) | Bỏ phần **bật** driver tự gửi vị trí. **Giữ** phần tắt: gửi lệnh tắt lúc khởi động, gửi lại nếu thấy driver vẫn tự gửi |
| `pc_link.c` | Bỏ lệnh `STREAM_POINT` (0x17) và `CAN_CFG` (0x2C). Trang chẩn đoán 8, 9, 10: tải CPU |

FLASH 74.4 KB (v0.32: 75.3), RAM 67.7 KB (v0.32: 68.9), đã gồm phần đo mới. Bản Release.
Stack xấu nhất tính tĩnh: task nào cũng còn dư ≥ 320 byte sau khi trừ 200 byte cho ngắt.

## Một nguồn cấu hình

Sửa bảng khớp ở `robot.c`, hằng số ở `app_config.h`, mã lệnh ở `pc_link.h` như trước, rồi chạy:

```
python3 firmware/tools/gen_config.py
```

Lệnh này viết lại `robot7dof_bridge/robot7dof_bridge/robot_const.py`. Mọi công cụ Python (bridge, `kin`, `pc_tool`, robot ảo, hai giao diện)
lấy số từ đó, không còn bản chép tay. `tests/check_config_sync.py` báo lỗi khi quên chạy, khi có người chép tay lại, khi `bridge.yaml` có khoá
gõ sai, và khi `properties.xacro`, `joint_limits.yaml` hay URDF của Unity lệch với firmware.

## PC (bridge v0.33.0)

- Bỏ `LegacyStreamRunner`, ô "Cách phát" trong `robot_gui.py`, lệnh `pc_tool cancfg`, tham số `traj_mode` và `online_mode`.
- Mới: `pc_tool cpu`; `stop_online` (tự STOP đúng lúc robot đang chạy trực tuyến rồi chấm điểm).
- Lúc khởi động, bridge cảnh báo nếu firmware trên MCU khác phiên bản với mã nguồn trên máy.

## Lỗi tìm thấy khi dọn

| Lỗi (có từ trước) | Ảnh hưởng |
|---|---|
| Bridge kẹp xung gripper ở 1400 µs, firmware từ chối dưới 1500 | Chưa xảy ra: bảng quy đổi hiện tại không ra tới đó |
| Chuyển giao kiểu nối tiếp luôn báo "chế độ 1", nên bộ điều khiển bỏ trần tốc độ F1 | Chỉ khi bật `handoff_seamless_mode3` (mặc định tắt) |

## Kiểm chứng (máy tính, chưa chạy trên robot)

`tests/compare_can.sh` chạy nguyên firmware v0.32 và v0.33 với cùng một kịch bản: homing, đi tới góc, nạp trước 20 và 40 ms, trực tuyến 10 ms, máy
tính khựng, mất liên lạc, hụt điểm, cắt và làm chậm quỹ đạo, STOP ở 24 thời điểm, về 0.

- 71 573 khung CAN và 564 lệnh servo: **trùng từng byte, từng µs**. Cố ý đổi hệ số gửi trước 1 % thì phép so báo khác ngay.
- 3 672 câu trả lời cho PC cũng trùng, trừ số phiên bản và hai byte tham số của chế độ đã bỏ.
- PC v0.32 với firmware mới, và PC mới với firmware v0.32: chạy được.

**Không có trong phép so:** task đọc định kỳ (`PollTask`) và task servo thật. Tải CPU chỉ có số khi chạy trên robot.
Phần đo tự tốn khoảng 0.3 % CPU (ước tính từ số lệnh máy).
