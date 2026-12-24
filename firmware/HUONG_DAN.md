# Hướng dẫn vận hành robot 7 bậc (firmware v1.0, bridge v1.0)

`P` trong các lệnh dưới là `~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge`. `pc_tool.py` và `ros2 launch` dùng chung cổng UART:
**tắt launch trước khi chạy `pc_tool.py`.**

## 1. Chạy hằng ngày

1. Để nút trên robot ở vị trí **nhả**, cấp nguồn. Robot đứng yên.
2. Cần thì jog tay về tư thế chờ homing (`firmware/tools/homing_tool.py` hoặc `robot_gui.py`). Đang jog mà cần dừng: **nhấn nút**.
3. Tay đứng yên, không ai trong tầm với: **nhấn nút, giữ nguyên**. Khoảng 3 s sau robot homing: J7, J4, J6, J2, J1, J3, J5.
4. Mở camera trước nếu dùng thị giác, rồi `ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0`.
5. `ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off` (hoặc chương trình khác).
6. Xong việc: `ros2 service call /robot/park std_srvs/srv/Trigger`, chờ tay về 0, **rồi mới** nhả nút và tắt nguồn.

## 2. Dừng robot

| Cách | Khi nào | Sau đó |
|---|---|---|
| **Công tắc nguồn** | Có người bị kẹp, robot không nghe lệnh | Motor mất lực giữ, **tay có thể rơi**. Phải homing lại |
| **Nhả nút trên robot** | Mọi lúc cần dừng khẩn; không cần PC | Hãm êm ~0.2 s, giữ lực, khoá. Nhấn lại để mở khoá, robot không tự chạy tiếp |
| `/robot/stop` | Dừng từ máy tính | Hãm êm, giữ. Chạy chương trình mới hoặc gọi `/robot/resume` |

Hai cách sau đều là phần mềm: MCU treo hoặc đứt dây CAN thì không có tác dụng. Robot còn đi thêm khoảng 1 - 3° (tới ~2 cm ở đầu công cụ).

## 3. Có lỗi thì xem gì

```bash
python3 $P/pc_tool.py /dev/ttyACM0 motion      # vì sao chưa chạy được, phải làm gì
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag    # đường truyền PC, CAN, servo
python3 $P/pc_tool.py /dev/ttyACM0 drvcfg      # cấu hình và nhiệt độ 6 driver (chỉ đọc)
python3 $P/pc_tool.py /dev/ttyACM0 rec         # hộp đen ~5 s quanh sự cố hoặc lần STOP gần nhất
```

| Thấy | Làm |
|---|---|
| `nút E-STOP đang nhả` | Nhấn nút |
| `CHƯA HOMING` | Nhả nút, đợi tay đứng yên, nhấn lại |
| `ĐÃ NHẬN LỆNH STOP` khi chạy từ RViz | Gọi `/robot/resume` |
| `driver không trả lời` | Kiểm nguồn và dây CAN của khớp được nêu tên |
| `driver đã mất nguồn` | Kiểm nguồn, homing lại |
| `servo J7 không trả lời` | **Đừng tắt nguồn vội.** Kiểm giắc servo (từng bị lỏng), chạy `linkdiag` |
| Trục bị nhả lực khi đang chạy | Driver tự bảo vệ vì kẹt. Đỡ tay, tìm vật cản, `pc_tool.py ... clear`, homing lại |
| Robot tự dừng, báo nút E-STOP mà không ai chạm | Dây nút lỏng hoặc nhiễu: siết giắc, thêm điện trở kéo lên 4.7 kΩ và tụ 100 nF sát chân PB12 |
| `firmware ... hãy nạp lại` lúc mở launch | Mã trên máy và trên MCU khác bản: nạp lại firmware |

## 4. Thông số đã chốt ở v1.0

| | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
|---|---|---|---|---|---|---|---|
| Giới hạn (°) | -90..90 | -20..115 | -40..120 | -120..65 | -120..120 | -180..65 | -125..125 |
| Tốc độ (°/s) | 40 | 40 | 50 | 60 | 90 | 90 | 90 |
| Gia tốc (°/s²) | 60 | 60 | 90 | 120 | 180 | 180 | - |
| Tỉ số truyền | 50 | 50 | 50 | 30 | 15 | 15 | servo |

| Thông số | Giá trị |
|---|---|
| UART PC / CAN / bus servo | 460800 / 500k / 115200 |
| Nhịp phát: nạp trước / trực tuyến | 20 ms / 10 ms |
| Tốc độ nạp trước (`pick.speed` / `speed_slow` của scene, hoặc `--speed` / `--speed-slow`) | đi xa 0.5, đi thẳng 0.4; hai cảnh khe hẹp A01, A02 giữ 0.5 / 0.2 |
| Tốc độ trực tuyến (`--online-speed`) | 0.4 rad/s dọc đường |
| Mất liên lạc PC: nạp trước / trực tuyến | chạy hết ~1.1 s điểm đã nhận / tự hãm sau 300 ms |
| Hãm khi STOP | 120 °/s² (J5, J6: 180), 0.15 - 0.5 s |
| Nút: nhả / nhấn | 30 ms / 1 s |
| Gripper: mở / bình thường / đóng | 1500 / 1800 / 2300 µs |
| Driver ZDT cần | X firmware, vòng kín, `Response = Receive`, `S_PosTDP = Enable`, CAN 500k |

Nguồn duy nhất: `App/Src/robot.c`, `App/Inc/app_config.h`, `robot7dof_bridge/config/bridge.yaml`. Đổi hai file đầu thì phải chạy
`tools/gen_config.py`, biên dịch, nạp lại và **chạy lại bài nghiệm thu**.

## 5. Đã đo trên robot (v0.33 - v0.35, 24/12/2026)

- Lệch đường tối đa 0.07° ở khớp, ≤ 1 mm ở đầu công cụ. **Tính từ encoder motor**: chưa gồm độ rơ hộp số và độ võng khung nhựa.
- Lô lệnh CAN trung bình 2.5 ms, dài nhất 3.0 ms, 0 lỗi UART và CAN. CPU trung bình 7 %, nặng nhất 13 %.

## 6. Hạn chế đã biết

- STOP và nút không phải E-stop theo tiêu chuẩn; không có mạch cắt nguồn động lực riêng.
- Kẹt và bám kém chỉ được ghi lại, firmware không tự dừng. Driver có bảo vệ kẹt riêng, có thể **nhả trục**: xem `drvcfg`.
- J7 khựng khi quay riêng: servo chỉ nhận vị trí kèm thời gian, không có điều khiển tốc độ.
- STOP khi chạy quỹ đạo nạp trước kém êm hơn trực tuyến một chút.
- Trực tuyến với vật cản động chưa thử trên robot thật. Bộ điều khiển có lúc đòi hãm tới 229 °/s², driver chỉ theo 120 °/s².
- Rung nhẹ cuối hành trình, nghi do cơ khí từ J4 trở ra. Chưa đo độ chính xác tuyệt đối ở đầu công cụ.
