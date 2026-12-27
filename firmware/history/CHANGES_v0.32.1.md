# v0.32.1: STOP là dừng hẳn (chỉ sửa phần PC, firmware vẫn 0.32.0)

## Kết quả v0.32 trên robot (24/12/2026)

| Mục | Kết quả |
|---|---|
| Gắp thả liên tục | 25/25 (yêu cầu 50, còn 25 lượt) |
| CAN, UART, servo | 0 lỗi, 0 khung phải gửi lại; quỹ đạo nạp trước 0 lần hụt điểm (trực tuyến: 1 lần lúc hết mỗi phiên, như trước) |
| Bám đường | lệch ≤ 0.07°, đầu công cụ ≤ 0.35 mm |
| Trực tuyến | không rung (0) |
| STOP tới bus CAN | lâu nhất 2.0 ms |
| **STOP rồi robot có đứng yên không** | **KHÔNG ĐẠT** |

## Lỗi STOP

Nhật ký có 5 lần STOP. Lần nào robot cũng dừng, nhưng 4 lần nó **tự chạy lại** sau 0.6–5.6 s.

Bridge báo quỹ đạo bị STOP là `CONTROL_FAILED`, giống hệt một quỹ đạo lỗi. `pick_place` được viết để tự cứu khi quỹ đạo lỗi: lùi về điểm chờ, chọn lại tư thế, đi tiếp. Nó không có cách nào biết đó là lệnh của người dùng. Lỗi có từ trước v0.32; tài liệu thử v0.32 ghi "không tự chạy tiếp" mà chưa kiểm nhánh này.

## Thay đổi

- **`/robot/stop` dừng và GIỮ.** Bridge từ chối mọi lệnh chuyển động sau đó: quỹ đạo, trực tuyến, gripper, kể cả lệnh từ RViz. Chương trình đang chạy kết thúc (mã thoát 3), `pick_loop` dừng cả vòng lặp.
- **Cho chạy lại:** gõ lại `pick_place` / `move_pose`, hoặc `/robot/home`, `/robot/park`. Muốn dùng RViz sau STOP thì gọi `/robot/resume` trước (lệnh này không làm robot chuyển động).
- **`/robot/halt` (mới):** chỉ dừng, không giữ. Tầng giám sát vật cản dùng lệnh này để dừng rồi lập lại đường, vẫn như cũ.
- `/robot/info` có thêm trường `held`.
- **Máy tính khựng tự ghi vào kết quả:** `MÁY TÍNH KHỰNG 1 lần (lâu nhất ... ms, bộ đệm MCU lúc đó còn ... ms)`. Lệnh `pause_test` làm phép thử này tự động.

Nút **Stop trong RViz** không phải `/robot/stop`: nó chỉ huỷ quỹ đạo, `pick_place` vẫn có thể đi tiếp. Dùng `/robot/stop`.

## Kiểm chứng

Chạy mã thật của `pick_place` với ROS giả, STOP ở từng chuyển động của chu trình: không có lệnh nào được gửi thêm. Bỏ phần sửa ra thì bài thử hỏng đúng như trên robot. Quỹ đạo lỗi thật (không phải STOP) vẫn được thử lại. Test bridge: 202 đạt, 4 bỏ qua, 1 không chạy được vì máy thử không có `rclpy`.

## Kết quả v0.32.1 trên robot (24/12/2026)

| Mục | Kết quả |
|---|---|
| STOP | 3/3: robot đứng yên, `pick_place` kết thúc (lúc hạ vào vật, lúc mang vật, lúc bắt đầu đóng kẹp) |
| Máy tính khựng 600 ms giữa đường đi xa | Chu trình chạy hết, không hụt điểm |
| Gắp thả | 5/5, cộng v0.32 là 30/30 (mục tiêu 50) |

Chưa thử trên robot: STOP khi robot đang **chuyển động trực tuyến** (lần 2c rơi vào lúc đóng kẹp). Mô phỏng thì đạt.

## v0.32.2 (chỉ PC)

Sau khi chạy trực tuyến, mọi quỹ đạo thường đều ghi `hụt điểm 7 lần`. Đó là số cộng dồn từ lúc MCU khởi động (mỗi phiên trực tuyến kết thúc
bằng một lần hết điểm: 5 phiên ở lần thử v0.32, 2 phiên ở 2c), không phải lỗi của quỹ đạo đó. Giờ chỉ báo phần của chính quỹ đạo đang chạy.
