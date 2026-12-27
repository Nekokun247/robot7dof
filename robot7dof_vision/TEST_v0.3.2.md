# Kiểm thử thị giác v0.3.2

**Mục đích:** xác nhận khối bao không còn kẹt sau khi rút tay, và tốc độ khung tăng sau khi nâng bộ đệm mạng. Khoảng 20 phút.
Không cần chụp lại ảnh nền, không cần nạp firmware.

## 1. Cập nhật

```bash
mkdir -p ~/v032_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd ~/ros2_ws && colcon build --packages-select robot7dof_vision robot7dof_bridge --symlink-install && source install/setup.bash
```

## 2. Bộ đệm mạng và tốc độ khung

Ghi lại giá trị hiện tại trước khi đổi:

```bash
sysctl net.core.rmem_max | tee ~/v032_test/fps.txt
```

Nếu nhỏ hơn 8388608 thì nâng lên (chỉ làm một lần):

```bash
echo net.core.rmem_max=33554432 | sudo tee /etc/sysctl.d/60-ros-camera.conf && sudo sysctl --system | grep rmem
```

Tắt hết launch, mở lại (bộ đệm chỉ có tác dụng với chương trình mở sau khi đổi):

```bash
ros2 launch robot7dof_vision camera.launch.py obstacles:=true view:=true 2>&1 | tee ~/v032_test/camera.txt
```
```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v032_test/robot.txt
```

Đo:

```bash
for t in /camera/depth/image_raw /camera/depth_fast/image_raw /camera/color/image_raw; do echo $t; timeout 20 ros2 topic hz $t 2>&1 | grep average | tail -1; done | tee -a ~/v032_test/fps.txt
```

**Đạt:** cả ba ≥ 25 Hz (lần trước 8.4 và 8.8). Khởi động lại WSL rồi chạy `sysctl net.core.rmem_max`: vẫn phải là 33554432.
**Chưa đạt:** tắt cửa sổ xem (`view:=false`), đo lại và gửi cả hai số.

## 3. Khối bao cạnh robot

Robot đứng yên ở home. Dùng đúng hộp trong ảnh lần trước.

| # | Làm | Đạt khi |
|---|---|---|
| 1 | Tay kéo hộp tới sát robot (cách 1–3 cm), rút tay ra. Làm 10 lần, đổi hướng tay | sau ~2 s khối về cỡ hộp, lệch ≤ 10 mm, cả 10 lần |
| 2 | Như trên nhưng giữ tay trên hộp 5 s rồi mới rút, 5 lần | như trên |
| 3 | Đẩy hộp để robot che khoảng một nửa, rút tay, chờ 10 s | khối vẫn còn và không co lại còn nửa hộp |
| 4 | Lấy hộp ra hẳn | khối mất trong ~2 s |

Lần nào không đạt: bấm `s` trong cửa sổ xem **ngay lúc khối còn sai**. Thư mục `snap_...` có ảnh độ sâu thật, tôi cần nó hơn ảnh chụp màn hình.

## 4. `pick_place` một lần

Tốc độ khung tăng làm máy tính bận hơn, nên chạy lại một chu trình có vật cản, tay gần công tắc nguồn:

```bash
ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh 2>&1 | tee ~/v032_test/pick_d01.txt
```

## 5. Hai việc còn lại từ v0.3.1

- `verify_calib` với marker rời 40-43: `ros2 run robot7dof_vision verify_calib --ros-args -p mode:=ruler 2>&1 | tee ~/v032_test/calib.txt`
- Đặt vài vật đen hoặc bóng lên ván, bấm `s`. Hiện chúng **chưa được nhận là vật cản**.

## 6. Gửi lại

```bash
cd ~ && mkdir -p v032_test/snap && find ~/.ros/robot7dof_vision -maxdepth 1 -name "snap_*" -newer v032_test/fps.txt -exec cp -r {} v032_test/snap/ \; ; zip -r v032_test.zip v032_test
```
