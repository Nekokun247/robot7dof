# Kiểm thử v0.30.0 trên robot

**Mục đích:** (1) xác nhận v0.30 chạy ổn định; (2) đo sai số bám ở 4 mức gia tốc driver để quyết định cách làm v0.31.
**Không đổi:** phần cứng, dây, menu driver, tốc độ CAN. Các mức gia tốc dùng file cấu hình tạm, không sửa `bridge.yaml`.

| Phần | Nội dung | Bắt buộc |
|---|---|---|
| A | Nạp firmware | có |
| B | Chạy lặp 50 lượt | có |
| C | So 4 mức gia tốc | có |
| D | Trực tuyến 10 ms | để sau cũng được, v0.31 không phụ thuộc |

**An toàn:** không để người và vật cản lạ trong tầm với. Tay ở gần công tắc nguồn. Thấy rung mạnh, kêu lạ hoặc giật: `Ctrl+C` lệnh đang chạy, không thử mức cao hơn.

## A. Nạp firmware

```bash
cd ~/ros2_ws/src/robot7dof
git switch claude/main && git pull origin claude/main

cd firmware
cmake --preset Release && cmake --build --preset Release
python3 tools/flash_uart.py /dev/ttyACM0 build/Release/Control_My_Robot.elf    # hoặc cách nạp bạn vẫn dùng

cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
mkdir -p ~/v030_test
```

Homing bằng công tắc Start như thường lệ. Khi bridge **chưa** chạy:

```bash
PCT=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge/pc_tool.py
python3 $PCT /dev/ttyACM0 motion
python3 $PCT /dev/ttyACM0 linkdiag --clear
```

**Đạt:** `Firmware 0.30.0` và `sẵn sàng`.

## B. Chạy lặp 50 lượt

Terminal 1:

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0
```

Terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
T=$(date +%Y-%m-%dT%H:%M:%S)
ros2 run robot7dof_bridge pick_loop -n 50 --scene D01_ban_tinh --vision-gate off
ros2 run robot7dof_bridge track_report --since "$T" | tee ~/v030_test/B_track.txt
ros2 service call /robot/blackbox std_srvs/srv/Trigger
```

Tắt launch ở terminal 1, rồi:

```bash
PCT=~/ros2_ws/src/robot7dof/robot7dof_bridge/robot7dof_bridge/pc_tool.py
python3 $PCT /dev/ttyACM0 linkdiag | tee ~/v030_test/B_linkdiag.txt
```

**Đạt:** 50/50; 0 lỗi CAN; `lệch > 1 ms: 0`; có file CSV trong `~/robot7dof_logs`.
`track_report` báo `CHƯA ĐỦ` **không** phải lỗi: đó là số liệu cần cho v0.31.

## C. So 4 mức gia tốc

Mỗi mức chạy cùng một chuyển động qua lại. Riêng mức 1.0 chạy thêm ở nửa tốc độ, để biết sai số có tăng theo bình phương tốc độ hay không.

**Chuẩn bị một lần** (terminal 2, giữ nguyên terminal này tới hết phần C):

```bash
CFG=~/ros2_ws/src/robot7dof/robot7dof_bridge/config/bridge.yaml
for a in 1.0 1.5 2.0 3.0; do
  sed "s/^    driver_acc_factor: [0-9.]*/    driver_acc_factor: $a/" $CFG > ~/v030_test/acc_$a.yaml
done
grep "driver_acc_factor:" ~/v030_test/acc_*.yaml      # phải thấy đủ 1.0, 1.5, 2.0, 3.0

go() { ros2 run robot7dof_bridge move_pose go $1 --frame world --speed $2 | tee -a ~/v030_test/C_move.txt; return ${PIPESTATUS[0]}; }
do_acc() {   # do_acc <mức> <tốc độ>
  local A="330 120 150 180 0 0" B="330 -150 120 180 0 0" T i
  go "$A" $2 || return 1
  sleep 2; T=$(date +%Y-%m-%dT%H:%M:%S)
  for i in 1 2 3; do go "$B" $2 || return 1; go "$A" $2 || return 1; done
  sleep 2
  { echo "=== acc $1, speed $2"; ros2 run robot7dof_bridge track_report --since "$T"; } | tee -a ~/v030_test/C_track.txt
}
```

**Chạy theo thứ tự trong bảng.** Với mỗi file cấu hình: mở lại launch ở terminal 1 với `params:=` tương ứng, xem dòng `F1: vel x1.3, acc x...` đúng mức, rồi chạy lệnh ở terminal 2.

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 params:=$HOME/v030_test/acc_1.0.yaml
```

| Lần | File cấu hình | Lệnh ở terminal 2 | Rung (0–3) | Ồn (0–3) | Ghi chú |
|---|---|---|---|---|---|
| 1 | `acc_1.0.yaml` | `do_acc 1.0 0.15` | | | |
| 2 | `acc_1.0.yaml` (giữ launch) | `do_acc 1.0 0.3` | | | |
| 3 | `acc_1.5.yaml` | `do_acc 1.5 0.3` | | | |
| 4 | `acc_2.0.yaml` | `do_acc 2.0 0.3` | | | |
| 5 | `acc_3.0.yaml` | `do_acc 3.0 0.3` | | | |

Thang điểm: 0 = không, 1 = nhẹ, 2 = rõ, 3 = không chấp nhận được. Một mức bị 3 thì dừng ở đó, bỏ các mức cao hơn.
Robot báo chưa homing khi mở lại launch thì homing lại rồi chạy tiếp.

Xong thì tắt launch. Lần sau chạy launch như phần B (không có `params:=`) là trở về cấu hình cũ.

## D. Trực tuyến 10 ms (để sau cũng được)

Lần đầu chế độ này chạy với motor thật. Bỏ hết vật cản, chạy launch như phần B:

```bash
ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always --online-speed 0.2
ros2 run robot7dof_bridge track_report --kind online | tee ~/v030_test/D_track.txt
```

**Đạt:** chạy hết, không giật. Nếu giật: dừng, rồi gọi `ros2 service call /robot/blackbox std_srvs/srv/Trigger` trước khi chạy lại.

## Dữ liệu cần gửi lại

```bash
cp ~/robot7dof_logs/track.jsonl ~/v030_test/
cp ~/robot7dof_logs/rec_*.csv ~/v030_test/ 2>/dev/null
cd ~ && tar czf v030_test.tar.gz v030_test
```

1. File `~/v030_test.tar.gz`.
2. Kết quả `pick_loop`: bao nhiêu lượt đạt; nếu lỗi thì dòng `DỪNG:` hoặc `lỗi:`.
3. Bảng rung / ồn ở phần C.

## Quay lại bản trước (v0.29)

```bash
cd ~/ros2_ws/src/robot7dof && git switch --detach a662029    # build, nạp lại; git switch claude/main để về bản mới
```
