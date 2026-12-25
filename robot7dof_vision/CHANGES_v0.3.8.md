# Thị giác v0.3.8 (26/12/2026): rà soát chuỗi YOLO

Đã chạy trọn chuỗi với YOLO26 thật (ultralytics 8.4.257) trên ảnh giả lập: ảnh → nhãn → chia tập → huấn luyện → `yolo_detector` → gắp trên robot ảo.
Hướng dẫn từng bước: tài liệu "Giai đoạn 6 – Nhận dạng vật bằng YOLO".

| Lỗi | Hậu quả | Sửa | Kiểm chứng |
|---|---|---|---|
| `yolo_detector` chạy ngay khi ảnh màu tới, lúc đó mới có độ sâu của khung TRƯỚC | camera 8-10 khung/s: vật bị báo "chưa có ảnh độ sâu", không gắp được | giữ các ảnh màu gần nhất, độ sâu tới thì ghép với ảnh màu chụp cùng lúc (`FramePairer`) | robot ảo, camera giả 8 khung/s: 0/6 → 10/10 lượt gắp xong |
| X-AnyLabeling 4 không cho xuất nhãn YOLO vào thư mục ảnh, công cụ lại đòi `.txt` cạnh ảnh | không đưa được nhãn vào tập huấn luyện | `check_labels`, `split_dataset` đọc thẳng `.json`; `prelabel` ghi `.json`, mở thư mục là thấy | mã của X-AnyLabeling mở được 54/54 vật |
| `capture_dataset` so ảnh ở 160x90 | hộp chỉ xoay tại chỗ thì ảnh bị bỏ (25/25) | so ở 640x360, ngưỡng 0.03 %; Space luôn lưu | 0/25 bị bỏ, cảnh đứng yên vẫn bỏ |
| ảnh nền phải tự tạo file nhãn rỗng | dễ quên | phím `n` | test |
| kẹp đi qua MoveIt, không bỏ qua khối camera là bóng của chính vật (`pick_place.gripper`) | `gripper 10.0 mm: FAILURE`, vật còn gắn vào tay | có khối bóng thì gửi thẳng quỹ đạo kẹp; khối cao hơn vật > 25 mm (tay người) vẫn chặn | đặt khối bóng cố định: mã cũ hỏng, mã mới xong 2/2 |
| `half=True` đã bị ultralytics bỏ | cảnh báo khi chạy, sẽ lỗi ở bản sau | dùng `quantize=16` nếu có | test CPU; GPU chưa thử |

Tham số `min_change_pct` của `capture_dataset` đổi mặc định 0.5 → 0.03. Nhãn `.txt` cũ vẫn dùng được; có cả hai thì `.json` thắng.
