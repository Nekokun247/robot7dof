# Khử độ rơ J1 bằng phần mềm (25/12/2026)

Trục J1 thẳng đứng nên trọng lực không ép bánh răng về phía nào, và encoder nằm ở motor nên không thấy độ rơ. Đầu công cụ lệch khoảng 2 mm
(0.27° ở bán kính 425 mm) tuỳ J1 vào đích theo chiều nào. Bản cũ còn để J1 đổi chiều 0.2-1.2° ngay trong đoạn hạ.

## Cách làm

1. Đoạn đi xa dừng ở phía trên vật với J1 lùi lại 1° (đầu công cụ lệch ngang tối đa khoảng 7 mm, vẫn cao hơn vật 80 mm).
2. J1 quay chậm 1° theo chiều **dương** tới đúng góc đích.
3. Hạ thẳng với **J1 đứng yên**, 6 khớp còn lại lo cả vị trí lẫn hướng. Gần tư thế duỗi không khoá được thì J1 chỉ được quay tiếp theo chiều dương.

Áp dụng cho cả hạ gắp và hạ thả của `pick_place` (mọi `--global`, với `--line cbf`), và cho `verify_calib mode:=approach`. Không đổi firmware.

| Tham số | Nghĩa |
|---|---|
| `pick.j1_takeup` trong file kịch bản, hoặc `--j1-takeup` | góc lấy rơ (độ), mặc định 1; dấu = chiều vào đích; 0 = tắt, chạy như bản cũ |
| `-p j1_takeup_deg:=1.0` của `verify_calib` | như trên |

Terminal in `(J1 phải đổi chiều khi hạ ...)` hoặc `(không đủ chỗ quay lấy rơ J1 ...)` khi một lần hạ không khử được rơ. Robot vẫn chạy như bản cũ.

## Đo trên robot thật

Mở `robot.launch.py` và `camera.launch.py obstacles:=true` như `robot7dof_vision/TEST_v0.3.4.md`. Chạy ba lượt, mỗi lượt chỉ đo marker 42 và 43
(gõ `s` ở marker 40, 41). **Đặt vật một lần cho mỗi marker, đừng dời vật giữa các lượt nếu được.**

```bash
mkdir -p ~/v035_test
V="ros2 run robot7dof_vision verify_calib --ros-args -p mode:=approach"
PYTHONUNBUFFERED=1 $V -p j1_takeup_deg:=1.0  2>&1 | tee -i ~/v035_test/duong1.txt
PYTHONUNBUFFERED=1 $V -p j1_takeup_deg:=-1.0 2>&1 | tee -i ~/v035_test/am.txt
PYTHONUNBUFFERED=1 $V -p j1_takeup_deg:=1.0  2>&1 | tee -i ~/v035_test/duong2.txt
```

Vật che marker nên lúc `verify_calib` đo camera phải nhấc vật ra; đánh dấu chỗ đặt bằng bút chì để đặt lại đúng chỗ.

| So sánh ở marker 43, trục y | Đạt khi | Không đạt nghĩa là |
|---|---|---|
| `duong1` với `duong2` | lệch nhau ≤ 0.5 mm | độ rơ không lặp lại: đầu ra trôi trong khe, cần xử lý cơ khí (mặt bích trục ra, lò xo kéo) |
| `duong1` với `am` | lệch nhau khoảng 1.5-2.5 mm: chính là độ rơ | gần 0: sai số không phải do rơ J1, tìm nguyên nhân khác |
| `duong1`, cả hai marker | dy gần 0 hơn -2.1 mm lần trước | gốc 0 của J1 ứng với phía âm: thử đặt `j1_takeup: -1` |

Sau đó chạy `pick_place` như thường. Mỗi chu trình lâu hơn khoảng 1-2 s.
