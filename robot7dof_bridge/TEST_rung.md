# Thử đường nâng / hạ êm (26/12/2026)

Khoảng 10 phút, không nạp lại firmware.

Lần thử trước (3 lượt bật, 3 lượt tắt null-space): tắt thì êm hơn một chút, rung chủ yếu ở các bước nâng / hạ. Encoder motor lệch dưới 0.08° ở cả hai kiểu, nên phần rung nằm sau motor. Từ bản này, đoạn thẳng được lập sao cho mỗi khớp chỉ quay một chiều. Trên robot ảo, góc khớp "quay đi rồi quay lại" ở một đoạn nâng / hạ giảm từ trung bình 4.3° còn 0.2°.

## 1. Cập nhật (launch đang tắt)

```bash
mkdir -p ~/rung2_test
cd ~/ros2_ws/src/robot7dof && git pull origin claude/main
cd ~/ros2_ws && colcon build --symlink-install --packages-select robot7dof_bridge robot7dof_vision && source install/setup.bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee -a ~/rung2_test/launch.txt
```

## 2. Một lượt chậm

Vật thật dựng đứng tại (470, 420), xoay 30°, như lần trước.

```bash
ros2 run robot7dof_bridge pick_place --scene S02_tru_tron --vision-gate off --speed 0.3 2>&1 | tee ~/rung2_test/2_cham.txt
```

✓ Bốn dòng `đường thẳng` đều có `khớp quay lui` không quá 0.3°. Trước khi hạ, đế quay thêm khoảng 1.5° rồi mới hạ: đó là lấy rơ J1, không phải lỗi.

## 3. Ba lượt bình thường, ba lượt tắt lấy rơ J1

```bash
ros2 run robot7dof_bridge pick_loop -n 3 --confirm --log-dir ~/rung2_test/moi       --scene S02_tru_tron --vision-gate off --speed 0.7
ros2 run robot7dof_bridge pick_loop -n 3 --confirm --log-dir ~/rung2_test/khong_ro  --scene S02_tru_tron --vision-gate off --speed 0.7 --j1-takeup 0
```

Chấm rung 0–3 cho từng bước [3], [6], [8], [11] ở mỗi kiểu (0 = không rung).

| Kết quả | Nghĩa |
|---|---|
| êm hơn hẳn lần trước | rung do khớp đổi chiều qua độ rơ, coi như xong |
| vẫn rung như cũ | nguyên nhân là cơ khí: làm tiếp bước 4 |

## 4. Chỉ làm nếu vẫn rung: lắc tay tìm độ rơ

Robot đứng yên ở home, motor vẫn giữ. Giữ từng khâu, lắc nhẹ ngang và dọc, từ J1 tới J7. Ghi khớp nào lỏng hoặc có tiếng "cạch".

## Gửi lại cho tôi

Bảng chấm, khớp nào rơ (nếu làm bước 4), và:

```bash
cp ~/robot7dof_logs/track.jsonl ~/rung2_test/; cd ~ && tar czf rung2_test.tar.gz rung2_test
```
