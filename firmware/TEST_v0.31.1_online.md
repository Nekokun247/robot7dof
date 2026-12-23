# Thử lại nâng / hạ trực tuyến và J7

**Đã sửa ở PC. Firmware vẫn v0.31.1, không cần nạp lại.** Robot chạy khoảng 10 phút.
Không để vật cản hay người trong tầm với, tay ở gần công tắc nguồn. Giật mạnh: `Ctrl+C`, dừng ở đó và gửi dữ liệu.

## 1. Cập nhật (bridge đang tắt)

```bash
mkdir -p ~/v0311b_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

## 2. Gắp thả trực tuyến, tốc độ 0.2

Homing, rồi terminal 1:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v0311b_test/2_launch.txt
```

Terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
rm -f ~/v0311b_test/2_points.csv
ROBOT7DOF_ONLINE_QLOG=~/v0311b_test/2_points.csv PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always --online-speed 0.2 2>&1 | tee ~/v0311b_test/2_online.txt
```

| Đoạn | Rung/giật (0–3) | Ở khớp nào |
|---|---|---|
| Đi xa | | |
| Hạ (tới vật, xuống chỗ thả) | | |
| Nhấc (nhấc vật, rút lên) | | |
| Cuối hành trình | | |

**Đạt:** hạ và nhấc từ 1 trở xuống.

## 3. J7: so 3 cách gửi lệnh (tắt launch trước)

Lần trước J7 quay liền nhưng còn đoạn khựng. Ba lần chạy giống nhau, chỉ khác nhịp lệnh. Cấu hình này chỉ nằm trong RAM, tắt nguồn là về như cũ.

```bash
P=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge
j7() { python3 $P/pc_tool.py /dev/ttyACM0 servo-cfg --period $1 --lead $2; python3 $P/online_check.py /dev/ttyACM0 --joints 7 --deg 10 | tee -a ~/v0311b_test/3_J7.txt; }
```

| Lần | Lệnh | Khựng (0–3) | Khựng lúc quay nhanh hay lúc chậm (gần chỗ quay đầu) |
|---|---|---|---|
| 1 (đang dùng) | `j7 100 200` | | |
| 2 (lệnh dày hơn) | `j7 60 200` | | |
| 3 (nhìn xa hơn) | `j7 100 300` | | |

Xong thì trả về như cũ: `python3 $P/pc_tool.py /dev/ttyACM0 servo-cfg --period 100 --lead 200`

## Dữ liệu cần gửi lại

```bash
python3 ~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 linkdiag | tee ~/v0311b_test/linkdiag.txt
cp ~/robot7dof_logs/track.jsonl ~/v0311b_test/
cd ~ && tar czf v0311b_test.tar.gz v0311b_test
```

1. File `~/v0311b_test.tar.gz`.
2. Hai bảng điểm ở bước 2 và 3.
