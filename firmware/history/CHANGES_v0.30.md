# Firmware v0.30 — robot đi đúng tới đâu, và chuyện gì đã xảy ra trước sự cố

> Lệnh chạy từ thư mục gốc của repo. `pc_tool.py` dùng chung cổng serial với bridge: tắt bridge trước khi chạy.

Bản này **chỉ đo và ghi**. Không thêm trường hợp nào làm robot tự dừng; việc đó thuộc v0.31, với ngưỡng lấy từ số liệu của bản này.

Cổng v0.29 đã đạt trên robot (23/12/2026): 6 bài kiểm tra, `pick_loop` 20/20, 0 lỗi CAN.

## 1. Có gì mới

| Việc | Trước đây | v0.30 |
|---|---|---|
| Sai số bám ở chế độ 3 (F1/FC) | không đo, `max_err` luôn 0 | mỗi quỹ đạo có báo cáo từng khớp |
| `e_track` = 2 mm của CBF | giả định | đo sau mỗi quỹ đạo, `track_report` tổng hợp nhiều lượt |
| Dấu thời gian `/joint_states` khi robot chạy | lúc nhận; mỗi khớp cũ một khác, tới 50 ms | lúc **đo**; 6 khớp nội suy về cùng một thời điểm |
| Sau sự cố | chỉ còn dòng báo lỗi | hộp đen ~5 s: lệnh, vị trí, tuổi số đọc, cờ kẹt |

## 2. Lỗi đã sửa

- **Va chạm CAN lúc mở quỹ đạo** ("Hạn chế đã biết" của v0.29). Có hai nguyên nhân, đều tái hiện được bằng mô phỏng:
  1. Chuỗi lệnh nhiều khung (F1, FD) tới các khớp ID thấp giữ bus, J5 / J6 không trả lời kịp trước khi khoá 4 ms hết hạn. Nay lệnh nhiều
     khung chờ các driver ID cao hơn trả lời xong. Lô lệnh quỹ đạo (FC) không đổi.
  2. Thời gian chờ trả lời tính từ lúc lệnh vào hàng đợi phần cứng, không phải lúc phát. Nay tính từ khung cuối.
  - Kết quả: 24 chuỗi ngẫu nhiên từ 8 va chạm xuống 0; 6000 lần `STREAM_SETUP` ở pha ngẫu nhiên: 0.
- `Zdt_PosAgeMs` có thể ra số âm (thành ~4 tỉ ms) nếu số đọc mới tới đúng giữa phép tính: quỹ đạo có thể bị từ chối nhầm. Rất hiếm.
- `pc_tool` in `Bad file descriptor` khi kết thúc: cổng bị đóng lúc luồng đọc còn đọc. Không liên quan robot.

## 3. Hai con số khác nghĩa

- **Sai số thô**: lệnh và vị trí thật ở cùng thời điểm. Phần lớn là độ trễ, tỉ lệ với tốc độ.
- **Lệch đường**: sau khi bù một độ trễ chung cho cả 6 khớp. Đây là khoảng cách tới đường đã kiểm va chạm, tức `e_track` của CBF.

Phép đo không thấy được: độ rơ hộp số, độ võng tay (encoder nằm ở motor), và J7 (servo không đọc được chính xác lúc chạy).
Sàn của phép đo khoảng 0.05° ở 40 °/s (bước dò độ trễ 2 ms, đồng hồ 1 ms).

## 4. Cách dùng

Bridge tự làm hết: sau mỗi quỹ đạo in một dòng `bám quỹ đạo: ...` và ghi vào `~/robot7dof_logs/track.jsonl`.

```
ros2 run robot7dof_bridge track_report --last 500                     # tổng hợp, so với e_track đang dùng
ros2 service call /robot/blackbox std_srvs/srv/Trigger                # lưu ~5 s vừa qua ra CSV
python3 robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 track     # không cần ROS
python3 robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 rec
```

Hộp đen đóng băng 1 s sau sự kiện:

| Loại | Sự kiện | Giữ tới khi |
|---|---|---|
| Sự cố | driver mất nguồn; mất PC khi trực tuyến; driver báo kẹt; driver im lặng > 0.5 s | PC đã đọc và xoá (bridge tự tải lúc robot rảnh) |
| Thường | STOP khi đang chạy; homing huỷ quỹ đạo; người dùng yêu cầu | quỹ đạo kế tiếp |

`t = 0` trong CSV là lúc xảy ra sự kiện. Vị trí `q` ứng với thời điểm `t - age`.

## 5. Giao thức (chỉ thêm)

| Mục | Nội dung |
|---|---|
| Telemetry 84 → 92 byte | tuổi số đọc J1..J7 (ms, 255 = quá cũ), ms từ điểm quỹ đạo gần nhất |
| Telemetry `flags2` bit 2 | hộp đen đang giữ một sự cố chưa đọc |
| `0x2E` TRAJ_REPORT | 95 byte, `Mon_BuildReport` (`App/Src/monitor.c`) |
| `0x2F` REC | 0 thông tin, 1 đọc, 2 xoá, 3 đóng băng |

PC cũ với firmware mới và ngược lại đều chạy được.

## 6. Tài nguyên

- RAM 66 KB / 128 KB (+18 KB: hộp đen 11.8, đo bám 5.3). Flash Release 72 KB / 512 KB.
- Tính toán nằm trong PollTask (ưu tiên thấp nhất), ngoài vùng găng: ~5500 lệnh máy mỗi số đọc. Task quỹ đạo chỉ thêm việc chép một điểm.

## 7. Kiểm tra trên robot

Các bước chi tiết và dữ liệu cần gửi: [TEST_v0.30.md](TEST_v0.30.md). Bảng dưới là tiêu chí tóm tắt.

| # | Làm | Đạt khi |
|---|---|---|
| 1 | Nạp firmware, `colcon build`, homing, `pc_tool motion` | `Firmware 0.30.0`, `sẵn sàng` |
| 2 | `pick_loop -n 50` như thường lệ | 50/50; bridge in dòng `bám quỹ đạo` sau mỗi đoạn |
| 3 | `track_report` | có bảng 6 khớp; **gửi lại toàn bộ** |
| 4 | `/robot/blackbox` | có file CSV trong `~/robot7dof_logs` |
| 5 | Tắt bridge, `linkdiag` | 0 lỗi CAN, `lệch > 1 ms: 0`, không còn lỗi `Bad file descriptor` |
| 6 | Trực tuyến 10 ms, xem dưới | chạy hết, 0 lỗi CAN |

**Bài 6 là lần đầu chế độ trực tuyến chạy với motor thật** (từ khi Response = Receive). Bỏ hết vật cản, tốc độ thấp, tay ở công tắc nguồn:

```
ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always --online-speed 0.2
ros2 run robot7dof_bridge track_report --kind online
```

Thấy rung hoặc giật thì STOP ngay, rồi gửi file `rec_*.csv` mới nhất (gọi `/robot/blackbox` trước khi chạy lại).

Bài 3 báo `CHƯA ĐỦ` không phải là lỗi firmware: nó nghĩa là biên 2 mm của CBF cần tăng.

Quay lại bản trước: `git switch --detach a662029`, build và nạp lại.

## 8. Đã kiểm trên máy tính

- `bash tests/run.sh`: 13 chương trình test và `check_config_sync.py` đạt. Phép đo được so với lời giải biết trước (`test_track.c`) và với vị trí motor
  thật trong mô phỏng cả robot (`test_motion_sim.c`).
- Cố ý làm hỏng 12 chỗ trong mã: test phát hiện cả 12.
- 20 chuỗi ngẫu nhiên mới x 150 lệnh: 0 vi phạm quyền chuyển động, 0 va chạm CAN.
- Bridge: phần giao thức kiểm bằng byte do chính firmware tạo ra; `bridge_node.py` chạy thật với ROS giả và robot ảo.
- **Chưa kiểm:** ROS / MoveIt thật; độ trễ và sai số bám của driver thật (mô phỏng dùng mô hình bám bậc nhất 25 ms).
