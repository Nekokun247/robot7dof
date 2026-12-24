# Thử `--grasp auto` trên robot thật

`--grasp auto`: robot tự chọn gắp từ trên hay từ bên hông. Mặc định vẫn là `top`; chỉ bật khi thêm cờ này.

| Cờ | Ý nghĩa |
| --- | --- |
| `--grasp top` / `side` | chỉ xét một kiểu |
| `--grasp auto` | xét cả hai, chọn theo điểm phạt chung; kiểu này hỏng thì sang kiểu kia |
| `--rpy roll pitch [yaw]` | đặt hướng cố định (không dùng chung với `--grasp`) |

`--grasp` trên dòng lệnh thắng `grasp` và `grasp_rpy` trong file kịch bản.

## Chuẩn bị

```bash
cd ~/ros2_ws/src/robot7dof && git pull origin claude/main
cd ~/ros2_ws && colcon build --packages-select robot7dof_bridge && source install/setup.bash
mkdir -p ~/grasp_auto
```

Vật: hộp thật 28x28x92 mm, dựng đứng. Tọa độ hệ world (mm). Luôn có người cầm nút dừng khẩn: gắp hông đưa gripper xuống gần ván.

## Bài 1. Không có vật thật (D01)

Để trống mặt ván. Terminal 1: `ros2 launch robot7dof_bridge robot.launch.py`. Terminal 2:

```bash
ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --grasp auto --global cbf+plan --speed 0.2 --speed-slow 0.1 --step 2>&1 | tee ~/grasp_auto/b1.txt
```

✓ Có hai dòng `gắp từ trên: ...` và `gắp từ hông: ...`, rồi `chọn tư thế ... (từ hông, ... chúi xuống 30° ...)`.
✓ Ở bước [3], gripper và cổ tay không chạm ván (mô hình: chỗ thấp nhất cách ván khoảng 37 mm). Đo bằng thước; dưới 25 mm thì dừng và báo lại.

## Bài 2. Có vật (D01)

Đặt vật tại (470, 400), cạnh song song với mép ván.

```bash
for i in 1 2 3; do ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --grasp auto --global cbf+plan --step 2>&1 | tee ~/grasp_auto/b2_auto_$i.txt; done
for i in 1 2 3; do ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --grasp top  --global cbf+plan --step 2>&1 | tee ~/grasp_auto/b2_top_$i.txt; done
```

Mỗi lần đặt vật về chỗ cũ. ✓ Cả 6 lần `XONG`; vật không trượt, không xoay trong tay; đứng vững ở (400, 90).
Ghi lại: vật có xoay trong tay không, lệch chỗ thả bao nhiêu mm.

## Bài 3. Dưới kệ (G01), chỉ làm khi bài 2 đạt

Kệ có thể chỉ là phần mềm. Nếu dựng thật: mặt kệ 140x200 mm, mặt dưới cao 215 mm, tâm (450, 330); chân kệ là tấm dày 10 mm tại x = 515.
Đặt vật tại (440, 330).

```bash
ros2 run robot7dof_bridge pick_place --scene G01_duoi_ke --grasp top  --global cbf+plan --step 2>&1 | tee ~/grasp_auto/b3_top.txt
ros2 run robot7dof_bridge pick_place --scene G01_duoi_ke --grasp auto --global cbf+plan --step 2>&1 | tee ~/grasp_auto/b3_auto.txt
```

✓ `top`: `DỪNG: không có nghiệm IK ...`, robot chỉ mở gripper. ✓ `auto`: chọn `từ hông`, `XONG`.

## Gửi lại

```bash
cd ~ && tar czf grasp_auto.tar.gz grasp_auto
```

Kèm số đo khe hở ở bài 1 và ghi chú vật có xoay / trượt ở bài 2.
