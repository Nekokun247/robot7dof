# v0.3.7: bù lệch đều camera / robot, bật lấy rơ J1

Lượt 2 của v0.3.6: robot vượt tâm marker đều +2.0 mm (x) và +1.9 mm (y) ở cả ba marker, nên chỉ cần tịnh tiến, không phải sửa góc J1.
Bù ở hiệu chuẩn camera vì lần so với thước ngày 25/12, camera báo lớn hơn thước +2.06 và +1.75 mm, trùng với độ lệch này.

## 1. Bù (một lần)

```bash
ros2 run robot7dof_vision shift_calib -2.0 -1.9
ros2 run robot7dof_vision shift_calib --show      # phải thấy đúng MỘT lần dời
```

Chạy nhầm: `shift_calib --undo`. Sau đó đóng và mở lại `camera.launch.py`, vì TF chỉ phát lúc mở. Chạy lại `camera_calib` sẽ mất phần bù này.

## 2. Kiểm tra

```bash
mkdir -p ~/v037_test
PYTHONUNBUFFERED=1 ros2 run robot7dof_vision verify_calib --ros-args -p mode:=approach 2>&1 | tee -i ~/v037_test/approach.txt
```

Đo marker 40, 42, 43 (gõ `s` ở 41). Hộp phải đứng thẳng: kê giấy dưới đáy cho hết bập bênh. Nghiêng 1° đã làm lệch 1.2-1.6 mm.

| Kết quả | Làm gì |
|---|---|
| mọi khe hai bên lệch nhau ≤ 2 mm (sai số ≤ 1 mm) | đạt, chạy gắp thả |
| vẫn lệch đều | gửi file; không tự dời thêm |
| lệch khác nhau từng marker | hộp nghiêng hoặc J1; gửi file, KHÔNG dùng shift_calib |

## 3. Thước quyết định camera hay gốc robot

Đo tâm marker 40 từ mép 0 của ván. Sau khi bù, camera báo khoảng (266.2, 55.0). Thước cũng ra như vậy: camera từng lệch, đã sửa đúng chỗ.
Thước ra khoảng (268.2, 56.9): gốc robot mới là chỗ lệch; gắp vẫn đúng nhưng điểm THẢ khai báo theo tọa độ ván sẽ lệch khoảng 2 mm.
