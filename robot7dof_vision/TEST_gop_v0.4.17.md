# Gộp thị giác v0.4.17 từ gpt/main vào claude/main: cách chạy và thử trên robot thật

Nguồn: `gpt/main` tại `fc51fbb` (01/01/2027). Chỉ lấy phần thị giác và chỗ nối của nó ở `robot7dof_bridge`. Firmware CANopen không lấy.
Các tệp `TEST_v0.4.x.md` chép nguyên từ `gpt/main`: gặp lệnh `git switch gpt/main` thì thay bằng `claude/main`.

## 1. Cái gì đổi ngay, cái gì phải bật

| | Khi KHÔNG bật cờ nào | Khi bật đủ cờ |
|---|---|---|
| Tuổi dữ liệu | tính từ lúc CHỤP ảnh; vật cản quá 0.20 s, vật gắp quá 0.35 s bị bỏ | như bên trái |
| Bộ xử lý ảnh | như trước khi gộp, thêm chặn ảnh cũ (`capture_guard`) | làn nhanh, hàm C++, bớt sao chép ảnh, chia tải theo hạn |
| Khi máy quá tải | robot chờ hoặc dừng chờ camera, KHÔNG đi tiếp bằng dữ liệu cũ | như bên trái, nhưng ít xảy ra hơn |

Các cờ phải bật cả chuỗi; thiếu một cờ thì launch báo lỗi ngay, không chạy nửa vời.

## 2. Cập nhật và build

```bash
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd ~/ros2_ws && colcon build --packages-select robot7dof_description robot7dof_vision robot7dof_bridge --symlink-install && source install/setup.bash
ros2 run robot7dof_vision vision_engine --version        # phải là 0.4.17
```

## 3. Lượt A: 5 lần gắp, KHÔNG bật cờ

```bash
ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true
```

Đặt vật cản SAU khi tay đã lên tư thế chờ (`move_pose go --frame base_link 272 0 197 180 0 0`), rồi:

```bash
ros2 run robot7dof_bridge pick_place --from-yolo --scene R01_ban_trong --target-class hop --target-size 28 28 92 \
  --max-tilt 15 --vision-gate on --speed 0.3 --speed-slow 0.2 2>&1 | tee ~/gop_A_1.log
```

## 4. Lượt B: 5 lần gắp, bật đủ cờ

```bash
V17="dynamic_obstacles:=true align:=sw"; for i in 49 410 411 412 413 414 415 416 417; do V17="$V17 vision_v0$i:=true"; done
ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true $V17
```

Lệnh gắp như lượt A, đổi tên log thành `gop_B_1.log`. Đang dùng thêm `yolo_backend:=trt`, `vision_dds_rx:=true` như bài T23, T24 thì cứ thêm vào CẢ hai lượt.

## 5. Đạt khi nào

- Cả 5 lần ra `XONG`, vật vào giữa hai ngón như trước khi gộp.
- Đếm dòng `CHỜ thị giác` và `mất luồng camera` trong log: `grep -cE "CHỜ thị giác|mất luồng camera" ~/gop_*.log`. Lượt B không được nhiều hơn lượt A.
  Lượt A có 1-2 dòng mà vẫn `XONG` là bình thường. Robot DỪNG hẳn vì camera là hỏng: gửi lại log.
- Khi đang mang vật không có vật cản lạ `cam_obs_*` hiện ở chỗ vật vừa được gắp.

## 6. Điều cần biết

- `best.engine` không có tệp xác thực đi kèm (`vision_engine`) sẽ bị bỏ qua, YOLO tự chạy `best.pt` và chậm hơn. Đã xuất engine theo hướng dẫn v0.4.4b trở đi thì không sao.
- `vision_v0413` chỉ giữ lớp `hop` đúng cỡ. Sau này thêm lớp `tay` thì phải sửa chỗ này trước.
- `known_mask_keep_s` (mặc định 1.0 s, `obstacle_detector`): vật gắp đã có trong Planning Scene mà YOLO đứt quãng thì giữ viền gần nhất ngần này giây,
  để nó không bị đăng thành vật cản ngay chỗ tay sắp kẹp. Đặt 0 để tắt.
- Unity: `vision_preview_hz` (0 = không giới hạn) và `unity_shared_subscriptions` (tắt) của `unity_endpoint` mặc định giữ cách cũ.

## 7. Quay lại bản trước khi gộp

```bash
cd ~/ros2_ws/src/robot7dof && git fetch origin && git switch --detach 29a0116   # claude/main ngay trước khi gộp
cd ~/ros2_ws && colcon build --packages-select robot7dof_description robot7dof_vision robot7dof_bridge --symlink-install && source install/setup.bash
```

Về lại bản mới: `git switch claude/main` rồi build như mục 2.
