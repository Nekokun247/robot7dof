# Firmware v0.30.1: hụt điểm một lần không còn làm robot đứng yên

Bản vá, tìm ra nhờ phần D của `TEST_v0.30.md` (23/12/2026). Không đổi giao thức, không đổi cấu hình.

## Lỗi

Chạy trực tuyến: robot đứng yên, chỉ gripper đóng mở, mọi phiên vẫn báo xong. Báo cáo của MCU: 7 phiên, dài tới 13 s, lệnh vị trí gần như không đổi.

Nguyên nhân (`traj.c`, có từ v0.23): khi bộ đệm hết điểm, vị trí giữa hai điểm (`s_frac`) dừng ở mức đầy. Nhịp sau firmware vẫn cộng thêm một nhịp nữa, nên lấy điểm mới ra xong `s_frac` vẫn đầy và điểm đó bị coi là "chưa tới". Từ đó mọi điểm bị lấy ra mà không gửi xuống driver.

- Trực tuyến 10 ms chỉ đệm 2 điểm lúc đầu, nên gần như phiên nào cũng gặp.
- Quỹ đạo nạp trước đệm khoảng 1.3 s: chỉ gặp nếu PC khựng lâu hơn thế giữa đường. 25/25 lượt `pick_loop` không gặp.
- Robot ảo (`sim_link.py`) chép đúng logic này nên mô phỏng không phát hiện được.

## Thay đổi

| File | Thay đổi |
|---|---|
| `firmware/App/Src/traj.c` | Đang chờ điểm thì không cộng thêm; có điểm là phát tiếp |
| `firmware/App/Inc/app_config.h` | Phiên bản 0.30.1 |
| `firmware/tests/test_motion_sim.c` | Test hụt điểm: 10 ms và 20 ms, có và không giảm tốc |
| `robot7dof_bridge/.../sim_link.py` | Sửa cùng lỗi trong robot ảo |
| `robot7dof_bridge/.../online_exec.py` | Hết phiên trực tuyến mà J1–J6 còn cách đích hơn 3°: báo `robot không đi theo lệnh` thay vì đóng gripper vào khoảng không |
| `robot7dof_bridge/.../robot_bridge.py` | Sai số đầu công cụ không còn bị báo nhầm 80–300 mm |
| `robot7dof_bridge/test/*` | 3 test mới |

Lỗi 80–300 mm: ngay khi bắt đầu quỹ đạo mới, telemetry còn mang số điểm của quỹ đạo trước, nên mẫu đầu bị ghép sai chỗ (42/175 quỹ đạo). Số đo từng khớp của MCU không bị ảnh hưởng.

## Đã kiểm trên máy tính

Test hụt điểm trên mã cũ: phát 40/240 điểm, khớp đi 2.44°/15°, vẫn báo DONE. Trên mã mới: 240/240 điểm, tới đích.

Cách thử trên robot: `TEST_v0.30.1.md`.

## Bổ sung 23/12/2026, chỉ ở PC: robot giật khi chạy trực tuyến

Số đo trên robot (4 phiên): cứ 3 điểm hụt một lần, mỗi vòng 48 ms, chỉ 62 điểm/s thay cho 100. CAN, UART và nhịp MCU không có lỗi nào.

Nguyên nhân: luồng nhận trong `pc_tool.py` gọi `ser.read(256)`, đợi đủ 256 byte hoặc hết 50 ms mới trả về. Trả lời của MCU bị giữ lại, trong khi PC gửi mỗi lần một khung 3 điểm (30 ms) rồi chờ trả lời.

| Cổng nối tiếp ảo, 600 điểm | Trước | Sau |
|---|---|---|
| Hỏi – đáp, trung vị | 47 ms | 1.8 ms |
| Hụt điểm | 225 lần | 1 lần (lúc hết đường, bình thường) |

Trên robot thật còn cộng trễ USB / WSL, phải đo bằng `pc_tool rtt`. Mô phỏng: dưới khoảng 20 ms không hụt, 30 ms bắt đầu hụt.

| File (`robot7dof_bridge/robot7dof_bridge/`) | Thay đổi |
|---|---|
| `pc_tool.py` | Đọc ngay khi có byte; lệnh mới `rtt` |
| `traj_runner.py` | `hụt điểm` ở phiên trực tuyến tính riêng từng phiên (trước đây cộng dồn từ lúc MCU khởi động) |
| `online_check.py` | Mới: thử trực tuyến bằng chuyển động 5°, không cần ROS |

Cách thử: `TEST_v0.30.1_online.md`.
