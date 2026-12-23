# Kiểm thử v0.30.1 trên robot

**Mục đích:** (1) xác nhận chế độ trực tuyến đã chạy; (2) xem gia tốc × 3.0 có êm ở tốc độ gắp thả thật không.
Thời gian robot chạy: khoảng 15 phút.

**An toàn:** phần B là lần đầu robot **thật sự chuyển động** ở chế độ trực tuyến. Bỏ hết vật cản, không để người trong tầm với, tay ở gần công tắc nguồn. Giật mạnh hoặc kêu lạ: `Ctrl+C`.

## A. Nạp firmware

```bash
mkdir -p ~/v0301_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd firmware && cmake --preset Release && cmake --build --preset Release
python3 tools/flash_uart.py /dev/ttyACM0 build/Release/Control_My_Robot.elf    # hoặc cách nạp bạn vẫn dùng
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

Kiểm tra giắc servo J7, homing, rồi (bridge chưa chạy):

```bash
PCT=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge/pc_tool.py
python3 $PCT /dev/ttyACM0 motion
python3 $PCT /dev/ttyACM0 linkdiag --clear
```

**Đạt:** `Firmware 0.30.1` và `sẵn sàng`.

## B. Trực tuyến 10 ms

> **Không làm theo phần này nữa** (23/12: robot giật do lỗi ở PC). Dùng `TEST_v0.30.1_online.md`.

Terminal 1:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v0301_test/B_launch.txt
```

Terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
T=$(date +%Y-%m-%dT%H:%M:%S)
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always --online-speed 0.2 2>&1 | tee ~/v0301_test/B_pick.txt
ros2 run robot7dof_bridge track_report --kind online --since "$T" | tee ~/v0301_test/B_track.txt
```

Chạy ổn thì lặp lại khối ở terminal 2 một lần nữa với `--online-speed 0.4` và đổi `B_pick.txt`, `B_track.txt` thành `B2_pick.txt`, `B2_track.txt`.

**Đạt:** robot đi đủ các bước gắp thả. Ghi lại: mượt hay giật nhẹ, ở đoạn nào.

## C. Gắp thả với gia tốc × 3.0

Tạo file cấu hình (terminal 2):

```bash
sed "s/^    driver_acc_factor: [0-9.]*/    driver_acc_factor: 3.0/" ~/ros2_ws/src/robot7dof/robot7dof_bridge/config/bridge.yaml > ~/v0301_test/acc_3.0.yaml
grep "driver_acc_factor:" ~/v0301_test/acc_3.0.yaml      # phải thấy 3.0
```

Tắt launch ở terminal 1, mở lại và xem có dòng `F1: vel x1.3, acc x3.0`:

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 params:=$HOME/v0301_test/acc_3.0.yaml
```

Terminal 2:

```bash
T=$(date +%Y-%m-%dT%H:%M:%S)
ros2 run robot7dof_bridge pick_loop -n 10 --scene D01_ban_tinh --vision-gate off
ros2 run robot7dof_bridge track_report --since "$T" | tee ~/v0301_test/C_track.txt
```

Tắt launch, rồi:

```bash
python3 ~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 linkdiag | tee ~/v0301_test/linkdiag.txt
```

**Đạt:** 10/10, rung và ồn không quá mức 1 (thang 0–3 như lần trước). Rung rõ thì dừng, ghi lại mức và đoạn bị rung.

## Dữ liệu cần gửi lại

```bash
cp ~/robot7dof_logs/track.jsonl ~/v0301_test/
cd ~ && tar czf v0301_test.tar.gz v0301_test
```

1. File `~/v0301_test.tar.gz`.
2. Phần B: robot có đi đủ các bước không, mượt hay giật, ở hai tốc độ 0.2 và 0.4.
3. Phần C: số lượt đạt, mức rung và ồn (0–3).

## Quay lại bản trước (v0.30.0)

```bash
cd ~/ros2_ws/src/robot7dof && git switch --detach 09fc527    # build, nạp lại; git switch claude/main để về bản mới
```
