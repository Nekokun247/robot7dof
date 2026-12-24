# Kiểm thử thị giác v0.3.1

**Mục đích:** xác nhận độ sâu tự bù trôi, khối bao không kẹt, tốc độ khung, và `pick_place` vẫn chạy như trước. Khoảng 60 phút (30 phút là để máy tự ghi).
Camera giữ nguyên chỗ. Không cần nạp firmware.

## 1. Cập nhật

```bash
mkdir -p ~/v031_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main 2>&1 | tail -2
cd ~/ros2_ws && colcon build --packages-select robot7dof_vision robot7dof_bridge --symlink-install 2>&1 | tail -2 && source install/setup.bash
```

## 2. Chụp lại ảnh nền (hai lần, robot ở hai tư thế)

Dọn hết vật trên ván. Mở camera trước, robot sau, mỗi lệnh một terminal:

```bash
ros2 launch robot7dof_vision camera.launch.py obstacles:=true view:=true 2>&1 | tee ~/v031_test/camera.txt
```
```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/v031_test/robot.txt
```

Robot ở home, chụp lần 1:

```bash
ros2 run robot7dof_vision capture_background 2>&1 | tee ~/v031_test/nen1.txt
```

Quay tay sang bên khoảng 60° (tay gần công tắc nguồn), rồi chụp lần 2 có gộp:

```bash
ros2 run robot7dof_bridge move_pose go --frame base_link 136 235 197 180 0 60 --speed 0.2
ros2 run robot7dof_vision capture_background --ros-args -p merge:=true 2>&1 | tee ~/v031_test/nen2.txt
ros2 run robot7dof_bridge move_pose go --frame base_link 272 0 197 180 0 0 --speed 0.2
```

**Tắt và mở lại lệnh camera** để nạp ảnh nền mới.

**Đạt:** lần 2 in `đã gộp với ảnh nền trước (2 lần chụp ...)`. Ván trống thì cửa sổ xem không có khung nào.

## 3. Độ trôi trong 30 phút

```bash
timeout 1800 ros2 topic echo /depth_filter_fast/status --field data | tee ~/v031_test/troi.txt
```

Cứ để chạy và làm bước 4, 5 trong lúc đó.

**Đạt:** `"ok": true` gần như suốt; `drift_mm` đổi từ từ; ván trống không hiện vật cản. `drift_mm` khác 0 là bình thường: đó là phần đã được bù.
**Báo tôi nếu:** `drift_mm` vượt 15, hoặc `ok` là `false` lâu dù ván không bị che.

## 4. Hộp carton 170 x 210 x 43 mm

| # | Làm | Đạt khi |
|---|---|---|
| 1 | Đặt hộp, rút tay ra | sau ~2 s khối còn đúng cỡ hộp: dài/rộng lệch ≤ 8 mm, cao lệch ≤ 5 mm |
| 2 | Dùng tay kéo hộp sang chỗ khác, làm 5 lần (robot đứng yên) | lúc có tay thì khối phình; rút tay ~2 s là hết |
| 3 | Đặt hộp để robot che một phần, rồi lặp lại việc kéo bằng tay | khối không kẹt ở cỡ lớn |
| 4 | Đặt hộp vào chỗ robot đứng lúc chụp nền lần 1 (robot đang quay sang bên) | có khối bao |
| 5 | Lấy hộp ra | khối biến mất trong ~2 s |

Chụp màn hình các lần không đạt.

## 5. Tốc độ khung

Để ảnh nền và hộp như cũ, chạy 20 s mỗi lệnh:

```bash
echo "RMW=$RMW_IMPLEMENTATION" | tee ~/v031_test/fps.txt
for t in /camera/depth/image_raw /camera/depth_fast/image_raw; do echo $t; timeout 20 ros2 topic hz $t 2>&1 | grep average | tail -1; done | tee -a ~/v031_test/fps.txt
```

Nếu dưới 25 Hz và dòng `RMW=` trống hoặc là `rmw_fastrtps_cpp`: tắt **hết** launch, thêm dòng này vào `~/.bashrc`, mở terminal mới, chạy lại camera và đo lại:

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=~/ros2_ws/src/robot7dof/robot7dof_vision/config/fastdds_large_image.xml
```

Không nhanh hơn thì xóa dòng đó đi. Tôi chưa biết máy bạn có bị nghẽn ở chỗ này không, nên cần số đo trước và sau.

## 6. `pick_place` (kiểm tra hồi quy)

Đặt vật và vật cản như kịch bản, tay gần công tắc nguồn:

```bash
ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh 2>&1 | tee ~/v031_test/pick_d01.txt
```

Chạy 3 lần. **Đạt:** cả 3 lần `XONG`, tốc độ như trước, vật cản không tự cao lên khi robot đi qua.

## 7. Sai số hiệu chuẩn

Đặt các marker rời 40-43 lên ván như lần kiểm chứng Phần B:

```bash
ros2 run robot7dof_vision verify_calib --ros-args -p mode:=ruler 2>&1 | tee ~/v031_test/calib.txt
```

## 8. Gửi lại cho tôi

```bash
cd ~ && zip -r v031_test.zip v031_test
```

1. `v031_test.zip` và ảnh chụp màn hình các lần không đạt ở bước 4.
2. **Ảnh vật đen hoặc bóng:** đặt vài vật như vậy lên ván, bấm phím `s` trong cửa sổ xem, gửi thư mục `snap_...` vừa tạo. Tôi cần nó để làm phần còn thiếu:
   vật không có độ sâu hiện **không được nhận là vật cản**.

**Quay lại bản cũ nếu cần:** `git switch --detach 4e1a43f`, build lại như bước 1, rồi chụp lại ảnh nền (`capture_background`, ván trống, robot ở home).
