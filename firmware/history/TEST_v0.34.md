# Kiểm thử v0.34 trên robot

**Mục đích:** STOP hãm êm, dừng chắc, và không làm hỏng gì khác. Khoảng 20 phút.
Robot sẽ **đi thêm khoảng 1 - 3° (tới ~2 cm ở đầu công cụ)** sau khi STOP: để trống quanh tay máy, tay ở gần công tắc nguồn.

## 1. Nạp firmware, cập nhật PC (launch đang tắt)

```bash
mkdir -p ~/v034_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main 2>&1 | tail -2
cd firmware && cmake --preset Release && cmake --build --preset Release
python3 tools/flash_uart.py /dev/ttyACM0 build/Release/Control_My_Robot.elf    # hoặc cách nạp bạn vẫn dùng
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
```

Homing, rồi:

```bash
P=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge
python3 $P/pc_tool.py /dev/ttyACM0 motion | tee ~/v034_test/1_motion.txt
```

**Đạt:** `Firmware 0.34.0`, `sẵn sàng`.

## 2. Mở launch (giữ tới hết bước 4)

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee -a ~/v034_test/2_launch.txt
```

**Đạt:** có dòng `firmware MCU 0.34.0, bridge v0.34.0`.

## 3. STOP khi trực tuyến, 3 lần

Terminal 3 mở trước:

```bash
source ~/ros2_ws/install/setup.bash
ros2 run robot7dof_bridge stop_online | tee -a ~/v034_test/3_stop.txt
```

Khi nó in `đợi robot chạy TRỰC TUYẾN ...`, ở terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always 2>&1 | tee -a ~/v034_test/3_pick.txt
```

Lần 2 dùng `stop_online --seg 2`, lần 3 dùng `stop_online --seg 3`.

**Đạt:** in `ĐẠT: ...` và có chữ `êm`; mắt nhìn không còn khựng, tay không rung lắc hay giật lùi. **Thấy bất thường ở lần 1 thì dừng, báo tôi.**

## 4. STOP khi chạy quỹ đạo nạp trước, 2 lần, rồi chạy 5 lượt

```bash
ros2 run robot7dof_bridge stop_online --any | tee -a ~/v034_test/4_stop.txt                      # terminal 3
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off 2>&1 | tee -a ~/v034_test/4_pick.txt    # terminal 2
```

Lần 2 thêm `--seg 3`. Sau đó:

```bash
ros2 run robot7dof_bridge pick_loop -n 5 --log-dir ~/v034_test/loop --scene D01_ban_tinh --vision-gate off
```

**Đạt:** STOP như bước 3; 5/5 lượt, không khác v0.33.

## 5. Lấy số đo của một lần hãm

Làm một lần STOP nữa như bước 4, rồi **tắt launch ngay, không chạy gì thêm** (hộp đen đang giữ lần STOP đó):

```bash
python3 $P/pc_tool.py /dev/ttyACM0 rec --out ~/v034_test/5_stop_rec.csv
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag > ~/v034_test/5_linkdiag.txt
```

**Đạt:** in `Hộp đen: ... STOP khi đang chạy` và lưu được file.

## Gửi lại cho tôi

```bash
cd ~ && tar czf v034_test.tar.gz v034_test
```

| | Kết quả |
|---|---|
| 3: ba dòng ĐẠT / KHÔNG ĐẠT | |
| 3, 4: STOP đã đủ êm chưa (còn gắt / vừa / đi thêm quá xa) | |
| 4: mấy lượt đạt | |
