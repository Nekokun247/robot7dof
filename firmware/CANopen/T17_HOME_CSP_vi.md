# v0.3.8 · T17 mô phỏng Homing → HOLD → CSP

**LOCKED.** T17 là kiểm thử phần mềm trên host Linux. Không cần nạp firmware, kết nối COM, đo góc hay chạy lại T16. Không có lệnh UART T17. Không gửi yêu cầu mô phỏng tới driver thật. Các cấu hình bench cũ có chức năng riêng, không dùng để chạy T17.

Chạy từ thư mục firmware/CANopen bằng GCC có ASan/UBSan và Python 3.

```sh
bash tests/run.sh
```

Mã thoát phải bằng 0. Kiểm tra hai dòng PASS bắt đầu bằng T17 và installed T16 replay. Kết quả đã chạy nằm trong [verification/t17_native.log](verification/t17_native.log). Có 76 dòng PASS, một số bài được chạy ở nhiều cấu hình. Các lỗi mô phỏng có chủ đích xuất hiện trong log. Chưa build hoặc link bằng GNU Arm Embedded, chưa đo RAM, stack, độ trễ hoặc thử dừng trên phần cứng v0.3.8.

## Bằng chứng từ thiết bị

tests/t16_raw.json chứa 6 hàng × 36 giá trị raw theo thứ tự tools/home_preflight.py, trích từ capture_t16_v037_20261220_172221.json. T16 trên firmware 0.3.7 có 216 phản hồi trong 4302 ms, 0 abort, 6 PRE-OP/Disabled. Test phát lại qua scanner C và UART giả lập. Không phát lại timing thực. Bài T17 dùng trạng thái drive tổng hợp độc lập, bắt đầu từ HOLD đã được xác minh. Không chuyển trực tiếp dữ liệu PRE-OP thành quyền chạy.

| Node | Timeout T16 (ms) | Trần phần mềm cũ (ms) | Ứng viên (ms) |
|---|---:|---:|---:|
| J1–J3 | 50000 | 60000 | 50000 |
| J4 | 50000 | 45000 | 45000 |
| J5–J6 | 50000 | 30000 | 30000 |

hc_timeout_plan lấy giá trị nhỏ hơn, từ chối thời gian dưới một chu kỳ. Đây là trần đề xuất, chưa tính thời gian dừng vật lý. Không tăng trần host, không ghi 0x2004:5. Mỗi khớp cần đọc lại đúng timeout đã phê duyệt. T16 còn cho thấy 0x60C2 = (60, −3) ở sáu node. Mô hình đòi (10, −3) đã được xác minh trong phiên. Không đổi cấu hình lưu trên driver. Hai trường mới trong báo cáo host là timeout_candidate_ms và period_requires_setup. T16 PASS chỉ xác nhận thu thập.

## Hợp đồng của bộ điều phối

- HomeController phải được khởi tạo bằng 0 cho từng phiên với session khác 0, không tái sử dụng mã phiên khi còn phản hồi cũ. Đầu vào hc_open phải có sáu trục đã enable ở CSP, đứng yên, target trùng actual, xác nhận setup và đủ các mặt nạ HomeConfig. T17 không thực hiện enable từ PRE-OP.
- hc_tick nhận phản hồi đồng bộ mỗi 10 ms, gồm cả trạng thái drive, quyền điều khiển, lease và guard độc lập. verified đại diện cho cấu hình đã đọc lại, phải mất hiệu lực khi reset hoặc cấu hình thay đổi. Không đọc SDO mỗi 10 ms. Giới hạn tìm gốc, giới hạn bước và chiều được cung cấp từ bên ngoài. Không tự bỏ qua bước nhảy tọa độ khi HM đổi gốc.
- Chỉ có một khớp chủ động theo J4 → J6 → J2 → J1 → J3 → J5. Các khớp khác duy trì HOLD với target đã xác nhận. Đọc hc_request nhiều lần không làm tăng generation. Mỗi cặp session/generation chỉ thực hiện một lần. node và applied bằng 0 khi chưa có bằng chứng. Khi có, cả hai phải khớp yêu cầu hiện tại, kể cả các mẫu tiếp theo dùng để xác nhận hoàn tất. Không dùng ACK truyền CAN làm bằng chứng drive thực thi.
- HM yêu cầu bit 12 đã xóa, sau đó thấy một mẫu bit 10 và 12 cùng thấp trước khi chấp nhận cả hai cùng cao và vận tốc bằng 0. limit_seen phải là bằng chứng công tắc của đúng khớp trong limit_generation hiện tại. PP yêu cầu target tuyệt đối đúng, cạnh ACK bit 12, nhả yêu cầu và thấy bit 10 thấp trước khi nhận hoàn tất. Điều kiện này có thể loại một chuyển động quá nhanh để quan sát. Không nới điều kiện bằng suy đoán.
- HI_OFFSET dùng RPM và RPM/s vật lý. Không coi các số đó là giá trị thô 0x6081/83/84. HcRequest chỉ là yêu cầu logic, cần lớp vận chuyển xác minh đơn vị, cấu hình, thứ tự ghi và đọc lại trước khi báo applied. Các controlword HM/PP trong mô hình là giả thuyết SIL theo [HM](https://doc.synapticon.com/node/sw5.1/motion_control/operation_modes/homing_modes.html) và [PP](https://doc.synapticon.com/node/sw5.6/motion_control/operation_modes/profiled_modes/profile_position_56.htm) của một triển khai CiA 402 khác. Chưa có xác nhận tương đương trên X42S.
- Khi khớp cuối hoàn tất, dùng actual đã ổn định làm gốc, giữ nguyên target đã đọc lại để tránh bước nhảy. hc_hold cung cấp controlword 15 và sáu target trong HC_ADOPT. Sau 10 epoch liên tiếp hợp lệ, HC_READY bàn giao cho csp_session_tick_raw từ epoch tiếp theo. Không tiếp tục gọi hc_tick sau bàn giao. Một chủ sở hữu duy nhất phát lệnh ở mỗi chu kỳ.
- HC_FAULT chốt lỗi, hủy quyền xuất đề xuất và đặt stop_required. Đây là yêu cầu dừng, không xác nhận dừng vật lý. Khi không còn tick phải có watchdog độc lập. Không tự động reset, không tự resume. Chưa có đường phát CAN từ module này, không thay đổi băng thông UART, PDO, SYNC, J7, gripper hoặc giao thức ROS.

## Giới hạn kiểm chứng

Mô hình kiểm tra 36 thế hệ yêu cầu cho sáu trục, mất lease/guard, sai phiên/node, ACK cũ, timeout, mất mẫu, tràn epoch, vượt biên tìm gốc, nhảy vị trí, đảo chiều, target sai, lệch một count khi chuyển HOLD và đổi cấu hình trong bàn giao. Dữ liệu offset tuyến tính chỉ là kích thích cho test.

Trước khi tích hợp chuyển động cần xác minh quy ước dấu và đơn vị 0x6064/607A, method −4, tín hiệu công tắc, giới hạn tìm gốc, hành lang offset, giới hạn vận tốc/gia tốc và đường dừng độc lập. T16 có quick stop option 0. Không mặc định nó giữ được tải. Chưa nối module vào co_port.c hoặc pc_link.c.
