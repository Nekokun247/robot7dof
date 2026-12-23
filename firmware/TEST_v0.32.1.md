# Kiểm thử v0.32.1 trên robot

**Không cần nạp lại firmware.** Khoảng 25 phút, phần lớn robot tự chạy.
Không để người hay vật cản trong tầm với, tay ở gần công tắc nguồn.

## 1. Cập nhật PC (launch đang tắt)

```bash
mkdir -p ~/v0321_test
cd ~/ros2_ws/src/robot7dof && git pull origin claude/main 2>&1 | tail -2
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v0321_test/1_launch.txt
```

**Đạt:** có dòng `firmware MCU 0.32.0, bridge v0.32.1`. Homing nếu robot chưa homing.

## 2. STOP

Terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
pick() { PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off "${@:2}" 2>&1 | tee ~/v0321_test/$1.txt; }
```

Terminal 3, gõ sẵn, nhấn Enter khi tới lúc STOP:

```bash
source ~/ros2_ws/install/setup.bash
ros2 service call /robot/stop std_srvs/srv/Trigger
```

| Lần | Terminal 2 | Nhấn STOP lúc |
|---|---|---|
| a | `pick 2a` | đang đi xa tới vật (bước 2) |
| b | `pick 2b` | đang tiến thẳng vào vật (bước 3) |
| c | `pick 2c --online --online-always --online-speed 0.2` | đang đi xa tới vật |

**Đạt, cả 3 lần:** robot dừng và **đứng yên**, `pick_place` tự kết thúc với dòng `DỪNG: ĐÃ NHẬN LỆNH STOP`. Đợi 10 s để chắc nó không chạy lại.
Lần sau chỉ cần gõ lệnh tiếp theo, robot chạy lại bình thường.

Nếu STOP lúc đang kẹp vật: lần chạy sau sẽ mở kẹp ngay ở bước 1, đỡ vật trước.

## 3. Máy tính khựng 0.6 s

Terminal 3:

```bash
ros2 run robot7dof_bridge pause_test | tee ~/v0321_test/3_pause.txt
```

Rồi terminal 2: `pick 3_pick`. Chương trình tự chờ robot chạy và tự làm bridge đứng hình 0.6 s, bạn không cần canh.
Trong 0.6 s đó lệnh STOP không tới được robot, nên để tay ở công tắc nguồn.

**Đạt:** chu trình chạy hết, và cửa sổ launch có dòng `MÁY TÍNH KHỰNG 1 lần`, không có chữ `hụt điểm`.

## 4. 25 lượt còn lại

```bash
ros2 run robot7dof_bridge pick_loop -n 25 --log-dir ~/v0321_test/loop --scene D01_ban_tinh --vision-gate off
```

**Đạt: 25/25**, cộng 25 lượt trước là đủ 50.

## Gửi lại cho tôi

```bash
cd ~ && tar czf v0321_test.tar.gz v0321_test
```

| | Kết quả |
|---|---|
| 2a, 2b, 2c: dừng và đứng yên hẳn? | |
| 3: có dòng `MÁY TÍNH KHỰNG` không? Robot có khựng không? | |
| 4: đạt bao nhiêu lượt | |
