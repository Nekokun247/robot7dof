# Thử lại chế độ trực tuyến (thay cho phần B của TEST_v0.30.1.md)

**Vì sao giật:** chương trình trên PC giữ mỗi trả lời của MCU tới khoảng 48 ms, trong khi một khung chỉ chở 30 ms chuyển động. Robot chạy 30 ms rồi khựng 18 ms, khoảng 21 lần mỗi giây.
**Đã sửa ở PC.** Firmware vẫn là v0.30.1, **không cần nạp lại**.

Mỗi bước đạt mới sang bước sau. Giật thì `Ctrl+C`, dừng ở đó và gửi dữ liệu. Tay ở gần công tắc nguồn.

## 1. Cập nhật (bridge đang tắt)

```bash
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
mkdir -p ~/v0301b_test
P=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge
```

## 2. Đo hỏi – đáp (robot đứng yên)

```bash
python3 $P/pc_tool.py /dev/ttyACM0 rtt | tee ~/v0301b_test/1_rtt.txt
```

**Đạt:** dòng cuối ghi `ĐẠT` (95 % dưới 15 ms). Ghi `CHẬM` thì dừng, gửi tôi kết quả.

## 3. Chuyển động nhỏ (không qua ROS)

Homing trước. Robot đứng ở tư thế sau homing, quanh tay kẹp trống ít nhất 10 cm. Mỗi khớp chỉ đi 5° rồi quay về trong 4 s.

```bash
python3 $P/online_check.py /dev/ttyACM0 | tee ~/v0301b_test/2_J456.txt
python3 $P/online_check.py /dev/ttyACM0 --joints 1,2,3,4,5,6 | tee ~/v0301b_test/3_J1_6.txt
```

**Đạt:** ghi `ĐẠT`, robot đi mượt.

## 4. Gắp thả trực tuyến, chậm

Bỏ hết vật cản. Terminal 1:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v0301b_test/4_launch.txt
```

Terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always --online-speed 0.2 2>&1 | tee ~/v0301b_test/4_pick.txt
```

**Đạt:** đi đủ các bước, không giật. **Chưa** chạy tốc độ 0.4.

## 5. Gắp thả thường với gia tốc × 3.0

Làm theo phần C của `TEST_v0.30.1.md` (10 lượt `pick_loop`). Phần này không dùng chế độ trực tuyến.

## Dữ liệu cần gửi lại

Tắt launch, rồi:

```bash
python3 ~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 linkdiag | tee ~/v0301b_test/linkdiag.txt
cp ~/robot7dof_logs/track.jsonl ~/v0301b_test/
cp ~/v0301_test/C_track.txt ~/v0301b_test/ 2>/dev/null
cd ~ && tar czf v0301b_test.tar.gz v0301b_test
```

1. File `~/v0301b_test.tar.gz`.
2. Bạn dừng ở bước nào; mỗi bước mượt hay còn giật, ở khớp nào.
3. Bước 5: số lượt đạt, mức rung và ồn (0–3).
