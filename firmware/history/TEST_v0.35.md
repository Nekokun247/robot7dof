# Kiểm thử v0.35 trên robot (gồm cả v0.34)

**Mục đích:** nút START / E-STOP hoạt động đúng, STOP hãm êm, không làm hỏng gì khác. Khoảng 30 phút.
Bỏ qua `TEST_v0.34.md`: tài liệu này thay thế nó.
Robot sẽ **đi thêm khoảng 1 - 3° (tới ~2 cm ở đầu công cụ)** sau khi STOP: để trống quanh tay máy, tay ở gần công tắc nguồn.

## 1. Nạp firmware, cập nhật PC (launch đang tắt)

```bash
mkdir -p ~/v035_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main 2>&1 | tail -2
cd firmware && cmake --preset Release && cmake --build --preset Release
python3 tools/flash_uart.py /dev/ttyACM0 build/Release/Control_My_Robot.elf    # hoặc cách nạp bạn vẫn dùng
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
```

```bash
P=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge
python3 $P/pc_tool.py /dev/ttyACM0 motion | tee ~/v035_test/1_motion.txt
```

**Đạt:** `Firmware 0.35.1`.

## 1b. Thử nút (launch vẫn tắt)

**Nhớ: nhả nút KHÔNG còn đưa robot về 0.** Sau mỗi dòng, chạy lại lệnh `motion` ở trên để xem trạng thái (thêm `-a` vào `tee`).

| # | Làm | Đạt khi |
|---|---|---|
| 1 | Nhả nút, **tắt rồi bật lại nguồn STM32**, chờ 5 s | robot đứng yên; `motion` báo `CHƯA HOMING` |
| 2 | Jog chậm một khớp bằng công cụ bạn vẫn dùng | jog được |
| 3 | **Nhấn nút lúc khớp đó đang jog**, giữ nguyên 5 s | dừng ngay, **không** homing |
| 4 | Jog tay về tư thế chờ homing (nút vẫn nhấn) | jog được |
| 5 | Nhả nút | `motion` báo `nút E-STOP đang nhả`; jog bị từ chối |
| 6 | Nhấn nút | khoảng 3 s sau homing |
| 7 | **Nhả nút giữa lúc homing** | dừng ngay |
| 8 | Nhấn nút, chờ 5 s | robot **không** chạy |
| 9 | Jog về tư thế chờ nếu cần, nhả, rồi nhấn lại | homing từ đầu; chạy tới xong, `motion` báo `sẵn sàng` |
| 10 | Nhả nút, chờ 5 s, nhấn lại | không về 0, không homing lại; vẫn `sẵn sàng` |

Tắt công cụ jog trước khi chạy lệnh `motion` (hai chương trình không dùng chung cổng được).

**Dòng nào sai thì dừng, báo tôi, đừng làm bước sau.**

## 2. Mở launch (giữ tới hết bước 4)

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee -a ~/v035_test/2_launch.txt
```

**Đạt:** có dòng `firmware MCU 0.35.1, bridge v0.35.1`.

## 3. STOP khi trực tuyến, 3 lần

Terminal 3 mở trước:

```bash
source ~/ros2_ws/install/setup.bash
ros2 run robot7dof_bridge stop_online | tee -a ~/v035_test/3_stop.txt
```

Khi nó in `đợi robot chạy TRỰC TUYẾN ...`, ở terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always 2>&1 | tee -a ~/v035_test/3_pick.txt
```

Lần 2 dùng `stop_online --seg 2`, lần 3 dùng `stop_online --seg 3`.

**Đạt:** in `ĐẠT: ...` và có chữ `êm`; mắt nhìn không còn khựng, tay không rung lắc hay giật lùi. **Thấy bất thường ở lần 1 thì dừng, báo tôi.**

## 4. STOP khi chạy quỹ đạo nạp trước, 2 lần, rồi chạy 5 lượt

```bash
ros2 run robot7dof_bridge stop_online --any | tee -a ~/v035_test/4_stop.txt                      # terminal 3
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off 2>&1 | tee -a ~/v035_test/4_pick.txt    # terminal 2
```

Lần 2 thêm `--seg 3`. Sau đó:

```bash
ros2 run robot7dof_bridge pick_loop -n 5 --log-dir ~/v035_test/loop --scene D01_ban_tinh --vision-gate off
```

**Đạt:** STOP như bước 3; 5/5 lượt, không khác v0.33, không lần nào tự dừng.

## 4b. E-STOP bằng nút khi đang gắp thả, 2 lần

```bash
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off 2>&1 | tee -a ~/v035_test/4b_estop.txt
```

Lần 1: nhả nút khi tay đang chạy. Chờ 5 s, nhấn lại, chờ thêm 10 s. Lần 2: làm lại với `--online --online-always`.

**Đạt:** tay hãm êm rồi đứng; `pick_place` tự kết thúc với `ĐÃ NHẬN LỆNH STOP từ nút E-STOP`; nhấn nút lại **robot không tự chạy tiếp**;
chạy `pick_place` lần nữa thì gắp thả bình thường, không phải homing lại.

## 5. Lấy số đo của một lần hãm

Làm một lần STOP nữa như bước 4, rồi **tắt launch ngay, không chạy gì thêm** (hộp đen đang giữ lần STOP đó):

```bash
python3 $P/pc_tool.py /dev/ttyACM0 rec --out ~/v035_test/5_stop_rec.csv
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag > ~/v035_test/5_linkdiag.txt
```

**Đạt:** in `Hộp đen: ... STOP khi đang chạy` và lưu được file.

## Gửi lại cho tôi

```bash
cd ~ && tar czf v035_test.tar.gz v035_test
```

| | Kết quả |
|---|---|
| 3: ba dòng ĐẠT / KHÔNG ĐẠT | |
| 3, 4: STOP đã đủ êm chưa (còn gắt / vừa / đi thêm quá xa) | |
| 4: mấy lượt đạt | |
| 1b: dòng nào không đạt | |
| 4b: hai lần đạt không, có lần nào robot tự dừng khi không ai chạm nút không | |
