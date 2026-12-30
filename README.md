# robot7dof

Vận hành robot, xử lý lỗi, thông số đã chốt: **`firmware/HUONG_DAN.md`**.

## Thị giác

Thay đổi và cách kiểm thử bản mới nhất v0.3.2: `robot7dof_vision/CHANGES_v0.3.2.md`, `robot7dof_vision/TEST_v0.3.2.md`; v0.3.1: `robot7dof_vision/CHANGES_v0.3.1.md`.

Bộ lập đường CBF-QP ba tầng, không OMPL (`--global cbf+plan`, mặc định từ 25/12/2026; `--global ompl+cbf` để quay về bộ cũ): cách kiểm thử ở `robot7dof_bridge/TEST_cbf_plan.md`.

Mã nguồn tránh vật cản: file nào làm gì, tham số nằm ở đâu, gỡ lỗi từ đâu: `robot7dof_bridge/CODE_MAP_avoidance.md`.

Tự chọn gắp từ trên hay từ bên hông (`--grasp auto`, chưa phải mặc định): cách kiểm thử ở `robot7dof_bridge/TEST_grasp_auto.md`.

## Chạy lặp lại kịch bản gắp thả

```
ros2 run robot7dof_bridge pick_loop -n 50 --scene D01_ban_tinh --vision-gate off
```

Mọi tham số khác được chuyển cho `pick_place`. Dừng ở lượt lỗi đầu tiên; log từng lượt và `summary.csv` nằm trong `~/pick_loop_logs/`.
Dùng `--confirm` để chờ Enter đặt lại vật thật trước mỗi lượt.

## Sai số bám và hộp đen (firmware >= v0.30)

Bridge tự ghi sai số bám của mỗi quỹ đạo vào `~/robot7dof_logs/track.jsonl` và tự tải hộp đen của MCU khi có sự cố.

```
ros2 run robot7dof_bridge track_report --last 500
```

## Dừng robot (bridge >= v0.32.1)

```
ros2 service call /robot/stop std_srvs/srv/Trigger      # dừng và GIỮ, mọi lệnh chuyển động sau đó bị từ chối
ros2 service call /robot/resume std_srvs/srv/Trigger    # bỏ giữ (không làm robot chuyển động); cần khi dùng tiếp RViz
```

Chạy lại `pick_place`, `move_pose`, `/robot/home` hay `/robot/park` cũng tự bỏ giữ. Đây là dừng bằng phần mềm, không thay được công tắc
nguồn: nó cần bridge, cáp UART và MCU còn hoạt động. Phần mềm tự dừng để lập lại đường thì gọi `/robot/halt`, đừng gọi `/robot/stop`.
Từ firmware v0.34, STOP hãm êm trong 0.15 - 0.5 s thay vì khựng tức thì (robot nhựa PETG); mức hãm: `ROBOT_STOP_DPS2`, xem `firmware/history/CHANGES_v0.34.md`.
Từ firmware v0.35, **nhả nút trên robot là E-STOP** (dừng và khoá, không cần PC); nhấn lại để mở khoá. Nhả nút không còn đưa robot về 0: dùng
`/robot/park` trước. Bảng đầy đủ: `firmware/history/CHANGES_v0.35.md`.
Thử STOP lúc đang chạy trực tuyến: `ros2 run robot7dof_bridge stop_online` (tự canh lúc bấm và chấm điểm).

Cổng nối Unity: `ros2 run robot7dof_bridge unity_endpoint`, hoặc thêm `unity:=true` vào `robot.launch.py` (chết thì tự mở lại). Không dùng `ros_tcp_endpoint default_server_endpoint`: bản gốc
cắt kết nối khi đổi kênh ảnh, và chiếm trọn một nhân CPU mỗi lần Unity hỏi cảnh từ MoveIt, làm góc khớp trên màn hình trễ thêm hàng chục ms.
