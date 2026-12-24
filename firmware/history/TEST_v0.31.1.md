# Kiểm thử v0.31.1 trên robot

**Mục đích:** xác nhận hết giật khi chạy trực tuyến. Robot chạy khoảng 10 phút.
Mỗi bước đạt mới sang bước sau. Giật mạnh: `Ctrl+C`, dừng ở đó và gửi dữ liệu.

**An toàn:** không để vật cản hay người trong tầm với, tay ở gần công tắc nguồn.

## 1. Nạp firmware và cập nhật PC (bridge đang tắt)

```bash
mkdir -p ~/v0311_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd firmware && cmake --preset Release && cmake --build --preset Release
python3 tools/flash_uart.py /dev/ttyACM0 build/Release/Control_My_Robot.elf    # hoặc cách nạp bạn vẫn dùng
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

Kiểm tra giắc servo J7, homing, rồi:

```bash
P=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge
python3 $P/pc_tool.py /dev/ttyACM0 motion
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag --clear
```

**Đạt:** `Firmware 0.31.1` và `sẵn sàng`.

## 2. Riêng J7 (không qua ROS)

J7 đi 10° rồi quay về trong 4 s, các khớp khác đứng yên. Nhìn và nghe servo.

```bash
python3 $P/online_check.py /dev/ttyACM0 --joints 7 --deg 10 | tee ~/v0311_test/2_J7.txt
```

**Đạt:** ghi `ĐẠT`, J7 quay liền mạch, không nhích từng nấc.

## 3. Gắp thả trực tuyến, tốc độ 0.2

Cấu hình êm nhất (C) đã là mặc định, **không** thêm `params:=`. Terminal 1:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v0311_test/3_launch.txt
```

Phải thấy dòng `v0.31: làm mượt 4, gửi đích trước 100 %, sàn gia tốc x0.5, trực tuyến 120 °/s²`. Terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
rm -f ~/v0311_test/3_points.csv
ROBOT7DOF_ONLINE_QLOG=~/v0311_test/3_points.csv PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always --online-speed 0.2 2>&1 | tee ~/v0311_test/3_online.txt
```

| Đoạn | Rung/giật (0–3) | Ở khớp nào |
|---|---|---|
| Đi xa (tới vật, mang vật, về home) | | |
| Nâng / hạ | | |
| Cuối hành trình | | |

0 = không, 1 = nhẹ, 2 = rõ, 3 = không chấp nhận được.

## 4. Kiểm lại gắp thả thường (giữ launch)

```bash
ros2 run robot7dof_bridge pick_loop -n 5 --scene D01_ban_tinh --vision-gate off 2>&1 | tee ~/v0311_test/4_pick5.txt
```

**Đạt:** 5/5, êm như cấu hình C lần trước.

## Dữ liệu cần gửi lại

Tắt launch, rồi:

```bash
python3 ~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 linkdiag | tee ~/v0311_test/linkdiag.txt
cp ~/robot7dof_logs/track.jsonl ~/v0311_test/
cd ~ && tar czf v0311_test.tar.gz v0311_test
```

1. File `~/v0311_test.tar.gz` (có `3_points.csv`: chuỗi điểm lệnh, để biết giật do lệnh hay do cơ khí).
2. Bước 2: J7 quay liền hay nhích từng nấc.
3. Bảng điểm ở bước 3.
