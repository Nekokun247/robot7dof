# Thử lại nâng / hạ trực tuyến

**Chỉ sửa ở PC. Firmware vẫn v0.31.1, không cần nạp lại.** Robot chạy khoảng 3 phút.

> Bản 24/12-4 sửa cú giật lúc bắt đầu nhấc vật. Luôn build từ `~/ros2_ws`, không build trong `~/ros2_ws/src/robot7dof`.

## 1. Cập nhật và KIỂM TRA đúng mã (robot đứng yên)

Tắt hết launch và các terminal ROS cũ, mở terminal mới:

```bash
mkdir -p ~/v0311d_test
cd ~/ros2_ws/src/robot7dof
{ git switch claude/main; git pull origin claude/main; git status -sb; git log --oneline -3; } 2>&1 | tee ~/v0311d_test/1_git.txt
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tee ~/v0311d_test/1_build.txt
source install/setup.bash
python3 -c "import robot7dof_bridge.online_cbf as m; print(m.CONTROLLER_REV, m.__file__)" 2>&1 | tee ~/v0311d_test/1_rev.txt
```

**Đạt:** dòng cuối ghi `24/12-4`.

Báo `has no attribute 'CONTROLLER_REV'`, hoặc `git pull` báo lỗi (`would be overwritten`, `divergent`, `Aborting`...): **dừng, chưa cho robot chạy**, gửi tôi ba file `1_*.txt`. Đừng tự xoá hay reset gì, có thể mất thay đổi trên máy bạn.

## 2. Gắp thả trực tuyến, tốc độ 0.2

Không để vật cản hay người trong tầm với, tay ở gần công tắc nguồn. Homing, rồi terminal 1:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v0311d_test/2_launch.txt
```

Terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
rm -f ~/v0311d_test/2_points.csv
ROBOT7DOF_ONLINE_QLOG=~/v0311d_test/2_points.csv PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always --online-speed 0.2 2>&1 | tee ~/v0311d_test/2_online.txt
```

Ở **terminal 2**, trước khi robot chuyển động, phải thấy `bộ điều khiển trực tuyến bản 24/12-4`. Không thấy thì `Ctrl+C` ngay.
Sau mỗi đoạn có dòng `lệnh [24/12-4]: gia tốc lớn nhất J.. .. °/s², nấc nối ..°`. Bình thường là 15–40 °/s² và 0.00°. Có `LỆNH GIẬT` là chưa đạt.

| Đoạn | Rung/giật (0–3) | Ở khớp nào |
|---|---|---|
| Đi xa | | |
| Hạ | | |
| Nhấc | | |
| Cuối hành trình | | |

## Dữ liệu cần gửi lại

```bash
cp ~/robot7dof_logs/track.jsonl ~/v0311d_test/
cd ~ && tar czf v0311d_test.tar.gz v0311d_test
```

File `~/v0311d_test.tar.gz` và bảng điểm ở trên. Nếu bước 2 đúng bản `24/12-4`, gia tốc lệnh thấp mà robot **vẫn giật**, thì lệnh không phải nguyên nhân: tôi sẽ chuyển sang driver và cơ khí.
