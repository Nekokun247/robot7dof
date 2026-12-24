# Nghiệm thu v1.0.0 trên robot

**Mục đích:** chạy lại mọi bài quan trọng trên đúng một bản, rồi đóng băng. Khoảng 2 giờ, trong đó 1 giờ robot tự chạy.
Để trống quanh tay máy, tay ở gần công tắc nguồn. **Bài nào không đạt thì dừng, báo tôi.**
Tốc độ mặc định đã đổi ngày 24/12: chạy `TEST_v1.0_speed.md` đạt trước, rồi mới chạy bài này.

## 1. Nạp và kiểm phiên bản (launch đang tắt)

```bash
mkdir -p ~/v100_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main 2>&1 | tail -2
cd firmware && cmake --preset Release && cmake --build --preset Release
python3 tools/flash_uart.py /dev/ttyACM0 build/Release/Control_My_Robot.elf    # hoặc cách nạp bạn vẫn dùng
cp build/Release/Control_My_Robot.elf ~/v100_test/
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
P=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge
```

Tắt nguồn robot, để nút ở vị trí nhả, cấp nguồn lại. **Đạt:** không khớp nào tự chạy. Rồi:

```bash
python3 $P/pc_tool.py /dev/ttyACM0 motion | tee ~/v100_test/1_motion.txt
python3 $P/pc_tool.py /dev/ttyACM0 drvcfg | tee ~/v100_test/1_drvcfg.txt
```

**Đạt:** `Firmware 1.0.0`; `drvcfg` in `ĐẠT: cả 6 driver`. Gửi tôi bảng này dù đạt hay không: tôi cần dòng `bảo vệ kẹt`.

## 2. Nút và homing

Jog về tư thế chờ, nhấn nút, homing xong. **Đạt:** vị trí 0 đúng như trước.

```bash
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag --clear > /dev/null
python3 $P/pc_tool.py /dev/ttyACM0 cpu --clear > /dev/null
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee -a ~/v100_test/2_launch.txt
```

**Đạt:** `firmware MCU 1.0.0, bridge v1.0.0`. Giữ launch mở tới hết bài 5.

## 3. STOP và E-STOP (terminal 2, đã `source`)

| Lần | Chế độ | Dừng bằng |
|---|---|---|
| 1 | trực tuyến (thêm `--online --online-always`) | `ros2 run robot7dof_bridge stop_online` mở trước ở terminal 3 |
| 2 | nạp trước | `ros2 run robot7dof_bridge stop_online --any` mở trước ở terminal 3 |
| 3 | nạp trước | nhả nút khi tay đang chạy nhanh; chờ 5 s, nhấn lại |

```bash
ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off 2>&1 | tee -a ~/v100_test/3_pick.txt
```

Ngay sau lần 2, **trước khi chạy gì khác**: `ros2 service call /robot/blackbox std_srvs/srv/Trigger`, rồi `ls -t ~/robot7dof_logs/rec_*.csv | head -1 | xargs -I{} cp {} ~/v100_test/3_stop_rec.csv`

**Đạt:** `ĐẠT ... êm` ở lần 1, 2; cả ba lần `pick_place` tự kết thúc; nhấn nút lại robot không tự chạy.

## 4. Trực tuyến 5 lượt

```bash
ros2 run robot7dof_bridge pick_loop -n 5 --log-dir ~/v100_test/online --scene D01_ban_tinh --vision-gate off --online --online-always
```

**Đạt: 5/5.**

## 5. Chạy liên tục 1 giờ

```bash
ros2 run robot7dof_bridge pick_loop -n 110 --log-dir ~/v100_test/loop --scene D01_ban_tinh --vision-gate off
```

Ở lại trông robot. Khoảng 15 phút một lần, nhìn và nghe; sờ thử vỏ nhựa quanh motor **khi tay đứng yên giữa hai lượt**: nóng rát tay hoặc nhựa mềm
thì nhả nút, dừng bài.

**Đạt: 110/110**, không tự dừng, vị trí thả không trôi dần.

Xong thì tắt launch, **đừng tắt nguồn**:

```bash
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag > ~/v100_test/5_linkdiag.txt
python3 $P/pc_tool.py /dev/ttyACM0 cpu > ~/v100_test/5_cpu.txt
python3 $P/pc_tool.py /dev/ttyACM0 diag > ~/v100_test/5_diag.txt
python3 $P/pc_tool.py /dev/ttyACM0 drvcfg | tee ~/v100_test/5_drvcfg.txt
```

**Đạt:** 0 lỗi CAN, 0 lỗi UART, MCU không khởi động lại (thời gian chạy trong `linkdiag` hơn 1 giờ).

## 6. Mất liên lạc PC và mất nguồn driver

1. Mở lại launch, chạy `pick_place` trực tuyến, **rút cáp USB** của STM32 khi tay đang chạy. **Đạt:** tay tự dừng trong chưa tới 1 s, không rơi.
   (STM32 đang lấy nguồn qua chính cáp USB này thì **bỏ qua** mục này, ghi lại cho tôi.) Cắm lại cáp, mở lại launch.
2. Robot **đứng yên**, một người **đỡ chắc cánh tay**. Tắt nguồn driver 5 s, bật lại. **Đạt:** không khớp nào tự chạy; `motion` báo `CHƯA HOMING`.

## Gửi lại cho tôi

```bash
cp ~/robot7dof_logs/track.jsonl ~/v100_test/; cd ~ && tar czf v100_test.tar.gz v100_test
```

| | Kết quả |
|---|---|
| 1, 2: không tự chạy, vị trí 0 đúng | |
| 3: ba lần dừng | |
| 4: mấy lượt / 5 | |
| 5: mấy lượt / 110, có nóng bất thường không | |
| 6.1 rút cáp, 6.2 mất nguồn driver | |
