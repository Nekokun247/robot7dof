# Thị giác v0.3.9 (27/12/2026): tâm và góc vật gắp lấy từ ảnh màu

**Lỗi:** hộp đứng yên nhưng góc YOLO trôi, kẹp lệch tâm và xoay.

**Nguyên nhân:** `targets.py` tính tâm và góc bằng `cv2.minAreaRect` trên mặt trên trong ảnh **độ sâu**. Camera độ sâu bo tròn 4 góc và ăn mòn
không đều mép mặt trên 28x28 mm, phần còn lại gần tròn: góc không xác định, tâm bị kéo về phía mép còn đủ điểm.

**Sửa:** `color_pose.py` dò hình chữ nhật đúng cỡ hộp trên **ảnh màu**, sao cho 4 cạnh trùng cạnh mặt trên và bóng cả hộp trùng viền mặt nạ
YOLO. Độ sâu chỉ còn cho chiều cao. Không khớp đủ rõ thì giữ số đo độ sâu và báo `"pose_src": "depth"`.

| Kiểm chứng | Độ sâu (cũ) | Ảnh màu (mới) |
|---|---|---|
| 10 ảnh thật 27/12, hộp đứng yên: góc | -0.7..+6.3° | -4.1..-2.9° |
| như trên: tâm lệch so với ảnh màu | khoảng 3.8 mm | dao động 0.3 mm |
| 370 hộp có nhãn s01-s06 (so với nhãn) | không có độ sâu | tâm tb 0.9 mm, góc tb 1.4°; 7 hộp (tối / bị che) không khớp được |

Tham số `yolo_detector`: `color_box_mm` [28, 28, 92] (cỡ vật; [0, 0, 0] = tắt), `color_max_per_frame` 2.
`/targets/json` thêm `pose_src`. `pick_place` in CẢNH BÁO khi vật bị khóa bằng số đo độ sâu.

Giới hạn: chỉ áp dụng cho vật đúng cỡ `color_box_mm`; nhãn dùng để so là nhãn nháp nên bản thân có sai số khoảng 1-2 mm.
