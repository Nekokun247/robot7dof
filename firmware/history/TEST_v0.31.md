# Kiểm thử v0.31.0 trên robot

**Mục đích:** xem cách chạy mới có hết rung ở cuối hành trình, ở bước nâng/hạ và ở cổ tay không.
Robot chạy khoảng 25 phút. Mỗi bước đạt mới sang bước sau. Giật mạnh hoặc kêu lạ: `Ctrl+C`, dừng ở đó và gửi dữ liệu.

**An toàn:** không để vật cản hay người trong tầm với, tay ở gần công tắc nguồn. Phần này **chưa** thử với vật cản động.

## 1. Nạp firmware và cập nhật PC (bridge đang tắt)

```bash
mkdir -p ~/v031_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd firmware && cmake --preset Release && cmake --build --preset Release
python3 tools/flash_uart.py /dev/ttyACM0 build/Release/Control_My_Robot.elf    # hoặc cách nạp bạn vẫn dùng
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

Kiểm tra giắc servo J7, homing, rồi:

```bash
P=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge
python3 $P/pc_tool.py /dev/ttyACM0 motion
python3 $P/pc_tool.py /dev/ttyACM0 linkdiag --clear
```

**Đạt:** `Firmware 0.31.0` và `sẵn sàng`.

## 2. Chuyển động nhỏ, cách chạy mới (không qua ROS)

Robot ở tư thế sau homing, quanh tay kẹp trống ít nhất 10 cm. Mỗi khớp đi 5° rồi quay về.

```bash
python3 $P/online_check.py /dev/ttyACM0 --lead 100 --acc-dps2 120 | tee ~/v031_test/2_J456.txt
python3 $P/online_check.py /dev/ttyACM0 --lead 100 --acc-dps2 120 --joints 1,2,3,4,5,6 | tee ~/v031_test/2_J1_6.txt
```

**Đạt:** ghi `ĐẠT`, robot đi mượt, không vọt quá chỗ quay đầu.

## 3. So 3 cấu hình với `pick_loop`

Tạo file cấu hình một lần:

```bash
CFG=~/ros2_ws/src/robot7dof/robot7dof_bridge/config/bridge.yaml
mk() {   # mk <tên> <smooth> <lead> <sàn gia tốc> <gia tốc trực tuyến>
  sed -e "s/^    driver_smooth: [0-9]*/    driver_smooth: $2/" -e "s/^    driver_lead_pct: [0-9]*/    driver_lead_pct: $3/" \
      -e "s/^    driver_acc_min_factor: [0-9.]*/    driver_acc_min_factor: $4/" -e "s/^    online_f1_acc_dps2: [0-9.]*/    online_f1_acc_dps2: $5/" $CFG > ~/v031_test/$1.yaml
}
mk A 0 0 1.0 0.0
mk B 4 100 1.0 120.0
mk C 4 100 0.5 120.0
grep -E "driver_(smooth|lead|acc_min)|acc_dps2:" ~/v031_test/[ABC].yaml
```

Với mỗi cấu hình A, B, C, terminal 1:

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 params:=$HOME/v031_test/A.yaml
```

Xem dòng `v0.31: làm mượt ..., gửi đích trước ... %` đúng với bảng. Terminal 2 (đổi `A` cho đúng cấu hình):

```bash
source ~/ros2_ws/install/setup.bash
K=A; T=$(date +%Y-%m-%dT%H:%M:%S)
ros2 run robot7dof_bridge pick_loop -n 3 --scene D01_ban_tinh --vision-gate off 2>&1 | tee ~/v031_test/3_pick_$K.txt
sleep 2; ros2 run robot7dof_bridge track_report --since "$T" | tee ~/v031_test/3_track_$K.txt
```

| Cấu hình | Dòng khởi động | Rung cuối hành trình (0–3) | Rung lúc nâng/hạ (0–3) | Ồn ở tay kẹp (0–3) |
|---|---|---|---|---|
| A: cũ, × 1.0 | làm mượt 0, gửi trước 0 % (tắt) | | | |
| B: mới, × 1.0 | làm mượt 4, gửi trước 100 %, sàn x1.0 | | | |
| C: mới, tới × 0.5 | làm mượt 4, gửi trước 100 %, sàn x0.5 | | | |

0 = không, 1 = nhẹ, 2 = rõ, 3 = không chấp nhận được.

**Đạt:** B hoặc C êm hơn A; `lệch đường` lớn nhất ở B, C không quá một nửa của A.

## 4. Chạy dài với cấu hình êm nhất

Mở launch với B hoặc C, rồi:

```bash
ros2 run robot7dof_bridge pick_loop -n 20 --scene D01_ban_tinh --vision-gate off 2>&1 | tee ~/v031_test/4_pick20.txt
```

**Đạt:** 20/20.

## 5. Trực tuyến, tốc độ 0.2 (giữ launch của bước 4)

```bash
PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always --online-speed 0.2 2>&1 | tee ~/v031_test/5_online.txt
```

**Đạt:** đi đủ các bước; bước nâng/hạ không còn giật rõ như lần trước.

## Dữ liệu cần gửi lại

Tắt launch, rồi:

```bash
python3 ~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 linkdiag | tee ~/v031_test/linkdiag.txt
cp ~/robot7dof_logs/track.jsonl ~/v031_test/
cd ~ && tar czf v031_test.tar.gz v031_test
```

1. File `~/v031_test.tar.gz`.
2. Bảng điểm ở bước 3, và bước 4 chạy cấu hình nào.
3. Bước 5: nâng/hạ còn rung không, ở khớp nào.

Trở về cấu hình cũ: chạy launch không có `params:=`.
