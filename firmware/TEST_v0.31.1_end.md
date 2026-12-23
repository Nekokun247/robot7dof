# Tìm nguyên nhân rung ở cuối hành trình (trực tuyến)

**Firmware không đổi, không cần nạp lại.** Bốn lần gắp thả, mỗi lần khoảng 35 s, mỗi lần chỉ đổi một thứ.
Không để vật cản hay người trong tầm với, tay ở gần công tắc nguồn.

## 1. Cập nhật và kiểm tra (robot đứng yên)

Tắt launch, mở terminal mới:

```bash
mkdir -p ~/v0311e_test
cd ~/ros2_ws/src/robot7dof && git pull origin claude/main 2>&1 | tail -2
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
python3 -c "import robot7dof_bridge.online_cbf as m; print(m.CONTROLLER_REV, m.__file__)" | tee ~/v0311e_test/1_rev.txt
```

**Đạt:** ghi `24/12-5`. Không đúng thì dừng, gửi tôi kết quả.

## 2. Chạy 4 lần

Terminal 1 (mở một lần, giữ cho cả 4 lần), homing:

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v0311e_test/2_launch.txt
```

Terminal 2:

```bash
run() {   # run <lần> <gia tốc F1> <thời gian hãm>
  ros2 param set /robot_bridge online_f1_acc_dps2 $2 || return 1
  ROBOT7DOF_ONLINE_QLOG=~/v0311e_test/points_$1.csv PYTHONUNBUFFERED=1 ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --vision-gate off --online --online-always --online-speed 0.2 --online-stop $3 2>&1 | tee ~/v0311e_test/run_$1.txt
}
```

| Lần | Lệnh | Rung cuối hành trình (0–3) | Rung TRƯỚC khi dừng, hay LẮC tắt dần SAU khi dừng | Thấy ở điểm dừng nào |
|---|---|---|---|---|
| 1 | `run 1 120.0 0.8` (như hiện tại) | | | |
| 2 | `run 2 60.0 0.8` (chỉ hạ gia tốc driver) | | | |
| 3 | `run 3 120.0 1.6` (chỉ hãm dài hơn) | | | |
| 4 | `run 4 60.0 1.6` (cả hai) | | | |

"Điểm dừng nào": trên vật, lúc kẹp, sau khi nhấc, trên chỗ thả, lúc nhả, hay về home. Rung ở mọi điểm dừng thì ghi "tất cả".

Nếu tiện, quay video chậm (slow-motion) đầu công cụ ở lần 1 để bạn dễ phân biệt cột thứ tư. Không cần gửi video.

## Dữ liệu cần gửi lại

```bash
cp ~/robot7dof_logs/track.jsonl ~/v0311e_test/
cd ~ && tar czf v0311e_test.tar.gz v0311e_test
```

File `~/v0311e_test.tar.gz` và bảng ở trên.

`ros2 param set` chỉ có tác dụng tới khi tắt launch. **Đừng** dùng 60 khi có vật cản động: robot phanh yếu hơn.
