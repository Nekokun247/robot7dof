# Thử tốc độ mới (24/12/2026)

**Không nạp lại firmware.** Chỉ mã và cấu hình trên máy tính thay đổi. Khoảng 15 phút.

| | Cũ | Mới | Dự tính |
|---|---|---|---|
| Trực tuyến | 0.5 | **0.4** | 21.8 s -> ~24.4 s mỗi chu trình, hết `LỆNH GIẬT` |
| Nạp trước, đi xa / đi thẳng | 0.5 / 0.2 | **0.7 / 0.4** | 36 s -> ~30 s mỗi chu trình |

Để trống quanh tay máy, tay ở gần nút E-STOP.

## 1. Cập nhật (launch đang tắt)

```bash
mkdir -p ~/v100s_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main 2>&1 | tail -2
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v100s_test/1_launch.txt
```

## 2. Nạp trước, một lượt (terminal 2, đã `source`)

```bash
ros2 run robot7dof_bridge pick_loop -n 1 --log-dir ~/v100s_test/one --scene D01_ban_tinh --vision-gate off
```

**Mã mới đang chạy khi thấy:** `tốc độ nạp trước: đi xa 0.7, đi thẳng 0.4`. Không thấy dòng này thì dừng, làm lại bước 1.
Nhìn và nghe đoạn hạ xuống vật và nhấc lên. Rung hoặc kêu to hơn hẳn trước đây: **dừng, báo tôi**.

## 3. Nạp trước, 10 lượt

```bash
ros2 run robot7dof_bridge pick_loop -n 10 --log-dir ~/v100s_test/loop --scene D01_ban_tinh --vision-gate off
```

**Đạt:** 10/10, khoảng 30 s mỗi chu trình.

## 4. STOP ở tốc độ mới

Terminal 3: `ros2 run robot7dof_bridge stop_online --any 2>&1 | tee ~/v100s_test/4_stop.txt`, rồi ở terminal 2:

```bash
ros2 run robot7dof_bridge pick_loop -n 1 --log-dir ~/v100s_test/stop --scene D01_ban_tinh --vision-gate off
```

**Đạt:** `ĐẠT ... êm`, và bạn thấy lực dừng chấp nhận được cho khung PETG. Lượt gắp này báo lỗi vì bị STOP là đúng.

## 5. Trực tuyến, 3 lượt

```bash
ros2 run robot7dof_bridge pick_loop -n 3 --log-dir ~/v100s_test/online --scene D01_ban_tinh --vision-gate off --online --online-always
grep -c "LỆNH GIẬT" ~/v100s_test/online/run_*.txt
```

**Đạt:** 3/3, log ghi bộ điều khiển `24/12-7`, lệnh `grep` in `0` ở cả ba file.

## Gửi lại cho tôi

```bash
cp ~/robot7dof_logs/track.jsonl ~/v100s_test/; cd ~ && tar czf v100s_test.tar.gz v100s_test
```

Kèm nhận xét: có rung, kêu to hơn không; STOP có gắt không.

**Muốn chạy lại như cũ:** thêm `--speed 0.5 --speed-slow 0.2` (nạp trước) hoặc `--online-speed 0.5` (trực tuyến).
