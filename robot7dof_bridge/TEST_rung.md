# Tìm nguồn rung nhẹ khi di chuyển (25/12/2026)

Khoảng 10 phút, không nạp lại firmware. Mỗi lượt để ý robot rung ở **bước số mấy** ([2], [3], [6], [7], [8], [11], [12]) và chấm 0–3 (0 = không rung).

## 1. Cập nhật (launch đang tắt)

```bash
mkdir -p ~/rung_test
cd ~/ros2_ws/src/robot7dof && git pull origin claude/main
cd ~/ros2_ws && colcon build --symlink-install --packages-select robot7dof_bridge && source install/setup.bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee -a ~/rung_test/launch.txt
```

## 2. Hướng gắp mới ở trụ tròn, một lượt chậm

Vật thật dựng đứng tại (470, 420), xoay 30°.

```bash
ros2 run robot7dof_bridge pick_place --scene S02_tru_tron --vision-gate off --speed 0.3 2>&1 | tee ~/rung_test/2_cham.txt
```

✓ Dòng `chọn tư thế` có `quanh y tool`, không có `CẢNH BÁO ... kẹp LỆCH`. Hai ngón áp phẳng hai mặt vật.

## 3. Bật rồi tắt null-space, mỗi kiểu 3 lượt

```bash
ros2 run robot7dof_bridge pick_loop -n 3 --confirm --log-dir ~/rung_test/null_on  --scene S02_tru_tron --vision-gate off --speed 0.7 --null on
ros2 run robot7dof_bridge pick_loop -n 3 --confirm --log-dir ~/rung_test/null_off --scene S02_tru_tron --vision-gate off --speed 0.7 --null off
```

| Kết quả | Nghĩa |
|---|---|
| Tắt thì các bước [3], [6], [8], [11] êm hơn rõ | rung do khớp đảo chiều qua độ rơ hộp số; sửa được một phần bằng phần mềm |
| Hai kiểu như nhau | nghiêng về cơ khí (rơ, khung mềm) hoặc servo J7 |

## 4. Lắc tay tìm độ rơ

Robot đứng yên ở home, motor vẫn giữ. Giữ từng khâu, lắc nhẹ ngang và dọc, từ J1 tới J7. Ghi khớp nào có tiếng "cạch" hoặc lỏng.

## Gửi lại cho tôi

Bảng chấm theo bước, khớp nào rơ ở bước 4, và:

```bash
cp ~/robot7dof_logs/track.jsonl ~/rung_test/; cd ~ && tar czf rung_test.tar.gz rung_test
```
