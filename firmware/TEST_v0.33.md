# Kiểm thử v0.33 trên robot

**Mục đích:** robot chạy y như v0.32, có số đo tải CPU, đủ 50 lượt gắp thả. Khoảng 40 phút, phần lớn robot tự chạy.
Không để người hay vật cản trong tầm với, tay ở gần công tắc nguồn.

## 1. Nạp firmware, cập nhật PC (launch đang tắt)

```bash
mkdir -p ~/v033_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main 2>&1 | tail -2
cd firmware && cmake --preset Release && cmake --build --preset Release
python3 tools/flash_uart.py /dev/ttyACM0 build/Release/Control_My_Robot.elf    # hoặc cách nạp bạn vẫn dùng
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
```

Homing, rồi:

```bash
P=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge
python3 $P/pc_tool.py /dev/ttyACM0 motion | tee ~/v033_test/1_motion.txt
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag --clear > ~/v033_test/1_linkdiag.txt
python3 $P/pc_tool.py /dev/ttyACM0 cpu --clear | tee ~/v033_test/1_cpu.txt
```

**Đạt:** `Firmware 0.33.0`, `sẵn sàng`, và bảng tải CPU hiện ra.

## 2. Mở launch (giữ tới hết bước 4)

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee -a ~/v033_test/2_launch.txt
```

**Đạt:** có dòng `firmware MCU 0.33.0, bridge v0.33.0`. Nếu dòng đó kèm "hãy nạp lại" thì firmware chưa phải bản mới, quay lại bước 1.

## 3. STOP khi đang chạy trực tuyến, 3 lần

Terminal 3 (mở trước, tự canh lúc bấm STOP):

```bash
source ~/ros2_ws/install/setup.bash
ros2 run robot7dof_bridge stop_online | tee -a ~/v033_test/3_stop.txt
```

Khi nó in `đợi robot chạy TRỰC TUYẾN ...`, ở terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always 2>&1 | tee -a ~/v033_test/3_pick.txt
```

**Đạt, cả 3 lần:** terminal 3 in `ĐẠT: dừng sau ...`, `pick_place` tự kết thúc với `ĐÃ NHẬN LỆNH STOP`.
Lần 2, 3 thêm `--seg 2` và `--seg 3` vào lệnh `stop_online` để STOP rơi vào đoạn chuyển động khác. Nếu STOP lúc đang kẹp vật thì đỡ vật trước khi chạy lại.

## 4. Một lượt trực tuyến, rồi 20 lượt gắp thả

```bash
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always 2>&1 | tee ~/v033_test/4_online.txt
ros2 run robot7dof_bridge pick_loop -n 20 --log-dir ~/v033_test/loop --scene D01_ban_tinh --vision-gate off
```

**Đạt: 20/20**, cộng 30 lượt trước là đủ 50. Độ êm và tiếng động như v0.32.

## 5. Đọc số đo

**Đừng tắt nguồn hay reset STM32 trước bước này.** Tắt launch, rồi:

```bash
python3 $P/pc_tool.py /dev/ttyACM0 cpu | tee ~/v033_test/5_cpu.txt
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag > ~/v033_test/5_linkdiag.txt
python3 $P/pc_tool.py /dev/ttyACM0 diag > ~/v033_test/5_diag.txt
cp ~/robot7dof_logs/track.jsonl ~/v033_test/
```

(Terminal mới thì đặt lại biến `P` như ở bước 1.)

**Đạt:** `5_cpu.txt` có đủ ba cột `toàn bộ`, `nạp trước`, `trực tuyến`.

## Gửi lại cho tôi

```bash
cd ~ && tar czf v033_test.tar.gz v033_test
```

| | Kết quả |
|---|---|
| 3: ba dòng ĐẠT / KHÔNG ĐẠT | |
| 4: đạt bao nhiêu lượt, có thấy khác v0.32 không | |
