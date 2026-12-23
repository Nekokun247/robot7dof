# Kiểm thử v0.32 trên robot

> **Bước 3 và 4 đã được thay bằng `TEST_v0.32.1.md`.** Ở v0.32, sau STOP `pick_place` tự chạy tiếp (xem `CHANGES_v0.32.1.md`).

**Mục đích:** 50 lượt gắp thả liên tục không dừng nhầm, chuyển động không khác v0.31.1. Khoảng 50 phút, phần lớn robot tự chạy.
Bước trước đạt mới sang bước sau.

**An toàn:** không để người hay vật cản trong tầm với, tay ở gần công tắc nguồn.

## 1. Nạp firmware, cập nhật PC (launch đang tắt)

```bash
mkdir -p ~/v032_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd firmware && cmake --preset Release && cmake --build --preset Release
python3 tools/flash_uart.py /dev/ttyACM0 build/Release/Control_My_Robot.elf    # hoặc cách nạp bạn vẫn dùng
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
```

Kiểm tra giắc servo J7, homing, rồi:

```bash
P=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge
python3 $P/pc_tool.py /dev/ttyACM0 motion | tee ~/v032_test/1_motion.txt
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag --clear > ~/v032_test/1_linkdiag.txt
python3 -c "import robot7dof_bridge.online_cbf as m; print(m.CONTROLLER_REV)" | tee ~/v032_test/1_rev.txt
```

**Đạt:** `Firmware 0.32.0`, `sẵn sàng`, và `24/12-6`.

## 2. Mở launch (giữ tới hết bước 6)

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v032_test/2_launch.txt
```

**Đạt:** có dòng `firmware MCU 0.32.0, bridge v0.32`.

Terminal 2, dùng cho các bước sau:

```bash
source ~/ros2_ws/install/setup.bash
pick() { PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off "${@:2}" 2>&1 | tee ~/v032_test/$1.txt; }
```

## 3. STOP

Chạy `pick 3_stop`. Khi robot đang đi xa, ở terminal 3 gõ:

```bash
source ~/ros2_ws/install/setup.bash
ros2 service call /robot/stop std_srvs/srv/Trigger
```

**Đạt:** trả `success=True`, robot dừng ngay và không tự chạy tiếp. Lặp lại 3 lần.

## 4. Máy tính khựng 0.6 s giữa đường

Mục đích: bộ đệm MCU đủ che, robot không dừng. Terminal 3:

```bash
B='lib/robot7dof_bridge/bridge --ros-args'
pgrep -fc "$B"        # phải in 1; khác 1 thì bỏ qua bước này và báo tôi
```

Chạy `pick 4_khung` ở terminal 2. Khi robot đang đi xa, ở terminal 3:

```bash
pkill -STOP -f "$B"; sleep 0.6; pkill -CONT -f "$B"
```

**Đạt:** robot đi tiếp không khựng, `pick_place` chạy hết. Trong 0.6 s đó lệnh STOP không tới được robot, nên để tay ở công tắc nguồn.

## 5. Trực tuyến, một lần

```bash
pick 5_online --online --online-always --online-speed 0.2
```

**Đạt:** chạy hết, độ êm như lần trước.

## 6. 50 lượt

```bash
ros2 run robot7dof_bridge pick_loop -n 50 --log-dir ~/v032_test/loop --scene D01_ban_tinh --vision-gate off
```

**Đạt: 50/50.** Có lượt lỗi thì chương trình tự dừng. Đừng chạy lại, làm ngay bước 7.

## 7. Lấy số liệu (tắt launch trước)

```bash
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag > ~/v032_test/7_linkdiag.txt      # terminal đã đặt P ở bước 1
python3 $P/pc_tool.py /dev/ttyACM0 servo-log > ~/v032_test/7_servo.txt
cp ~/robot7dof_logs/track.jsonl ~/v032_test/
cd ~ && tar czf v032_test.tar.gz v032_test
```

Mục `Độ bền` trong linkdiag: `STOP ... lâu nhất` nên dưới 10 ms. Số câu trả lời phát lại khác 0 là bình thường. Khi có mất gói, dòng
`arm: xong` trong cửa sổ launch ghi thêm `đường truyền: gửi lại ... khung`.

## Gửi lại cho tôi

1. File `~/v032_test.tar.gz`.
2. Bảng này:

| | Kết quả |
|---|---|
| STOP: dừng ngay cả 3 lần? | |
| Khựng 0.6 s: robot có khựng không? | |
| Trực tuyến: rung/giật (0–3) | |
| 50 lượt: đạt bao nhiêu, dừng ở lượt nào | |
| Có gì khác v0.31.1 (tiếng, rung, chậm hơn)? | |

**Quay lại bản cũ:** `git switch --detach 242a767`, build và nạp lại như bước 1. Xong thì `git switch claude/main`.
