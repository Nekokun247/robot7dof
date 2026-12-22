# Firmware v0.28.1 — sửa v0.28 theo log servo thật và sơ đồ mạch 1 dây

> **Không dùng v0.28.0**: nó sẽ dừng quỹ đạo giữa chừng vì hiểu nhầm J7 im lặng là J7 chết.
> Các lệnh chạy từ thư mục gốc của repo (`robot7dof/`).

## 0. Log v0.27 lúc servo treo (22/12/2026) cho biết gì

| Thời điểm | Sự kiện | Ý nghĩa |
|---|---|---|
| 357.6 → 361.0 s | J7 "mất liên lạc" 3.9 s, trả lời lại ở 1658 µs | J7 **vẫn chạy đúng** 1486 → 1658 (lệnh 1665), chỉ không trả lời PRAD trong quỹ đạo |
| 362.2 → 365.7 s | lặp lại y hệt ở quỹ đạo kế | có hệ thống: PRAD được gửi < 1 ms sau lệnh của chính J7 |
| 367.14 / 367.21 s | **J7 và gripper chết cách nhau 70 ms**, ngay sau lệnh đóng gripper đầu tiên (1800 → 2148) | không bao giờ sống lại trong 2 giờ sau đó, dù MCU hỏi ~275 000 lần |
| suốt 2 giờ | firmware báo J7 = 1485 µs (0.00°) | lần đọc thật cuối là 1639 µs ≈ **20.8°**: đúng lỗi v0.28 đã sửa |
| lúc khởi động | "echo đúng 0, SAI 8", lệnh đầu gửi lặp 3 lần | mạch không có echo |

Hai servo chết cùng lúc khi gripper bắt đầu chạy → nghi thứ chúng dùng CHUNG: **nguồn hoặc dây DAT**. Chưa chứng minh.

## 1. Sơ đồ mạch 1 dây

- S1 (phát): kéo DAT xuống khi TX = 0, thả nổi khi TX = 1 (kéo lên bằng R2 = 10 kΩ). S2 (nhận): bị khoá khi TX = 0.
  → MCU không bao giờ thấy echo. Khi MCU không phát, chân RX = mức thật của DAT.
- **Mức logic**: nếu mạch được cấp 5 V, IC cần mức cao ≥ 0.7 × VCC = 3.5 V, còn STM32 chỉ ra ~3.3 V: ngoài thông số. DAT 5 V cũng đi
  thẳng vào PA3 đang bật điện trở kéo lên. Cấp mạch bằng **3.3 V** giải quyết cả hai (74LVC1G125: 1.65–5.5 V).
- **Nguồn servo qua diode SS54**: điện áp thấp hơn ~0.3–0.5 V, và dòng servo trả về khi hãm không quay lại mạch hạ áp được, chỉ có C2 hấp thụ
  → điện áp tại servo có thể vọt lên trên 8.4 V, đúng bằng giới hạn trên của servo (5–8.4 V).
  (Chỉ đúng nếu servo lấy nguồn qua cổng POR2 của mạch này.)

## 2. Thay đổi

- Tắt kiểm tra echo (`SERVO_ECHO_VERIFY 0`). Thay bằng kiểm tra vị trí: servo không nhúc nhích sau lệnh → gửi lại tối đa 2 lần; vẫn không →
  gripper báo BỊ CHẶN. Trước đây lệnh đóng bị mất sẽ bị báo nhầm là **ĐANG KẸP VẬT**.
- Đọc vị trí ≥ 20 ms sau mọi lệnh di chuyển (`SERVO_READ_AFTER_MOVE_MS`).
- Servo im lặng **trong lúc đang chạy** không bị tính là chết; chỉ kết luận khi nó đáng lẽ đứng yên. Bỏ việc dừng quỹ đạo giữa chừng;
  vẫn từ chối quỹ đạo mới khi J7 đã chết.
- LINK_DIAG trang 6: 80 byte, thêm "gửi lại" và "im lặng khi đang chạy". Câu kết luận dùng mức chân RX để biết DAT có bị giữ thấp không.
- `pc_tool.py`: lệnh một lần không còn bị telemetry in đè; hết lỗi "Fatal Python error: _enter_buffered_busy".
- Mới: `robot7dof_bridge/test/servo_stress.py` tìm điều kiện gây treo (chỉ J7 + gripper chạy).

## 3. Kiểm tra trên robot

1. Nạp v0.28.1, tắt / bật nguồn servo.
2. `python3 robot7dof_bridge/test/servo_stress.py /dev/ttyACM0` (tắt node ROS trước; không để gì trong gripper, quanh J7 trống).
3. Nếu treo: ghi lại pha, đo điện áp tại chân servo khi CHƯA tắt nguồn.
4. Đổi MỘT thứ mỗi lần rồi chạy lại: (a) mạch hạ áp 7.4 V, (b) tụ ≥ 1000 µF / 16 V sát servo, (c) cấp mạch 1 dây bằng 3.3 V.

Đã kiểm trên máy tính (80 kiểm tra, 60 hạt ngẫu nhiên), gồm J7 im lặng cả quỹ đạo, lệnh bị mất, kẹp vật thật, servo chết. 

## 4. Kết quả trên robot (22/12/2026, `servo_stress.py`, không có vật trong gripper, J1-J6 đứng yên)

| Pha | Kết quả |
|---|---|
| idle 40 × 0.5 s | 0 lần đọc hụt |
| gripper 40 chu kỳ | gripper hụt 25 lần khi đang chạy; **J7 đứng yên cũng hụt 6 lần** |
| J7 40 chu kỳ ±15° | J7 hụt 0 lần, gripper hụt 2 lần |
| cả hai 40 chu kỳ | J7 hụt 2 + 6, gripper hụt 0 + 4 |
| tổng | **không treo, không mất liên lạc, không phải gửi lại lệnh nào** |

- J7 trả lời đủ khi đang chạy; ở v0.27 nó im lặng cả quỹ đạo. Phù hợp với giả thuyết khoảng nghỉ giữa hai khung của v0.27 quá ngắn.
- Gripper chạy làm J7 đang đứng yên hụt trả lời: có nhiễu hoặc sụt áp trên đường dùng chung, nhưng ở mức này chưa gây treo.
- Servo không trả lời `PRTE` (lệnh này không có trong manual bản 250508), nên không đọc được điện áp qua bus.
- CHƯA thử: quỹ đạo thật (J1-J6 chạy, J7 nhận lệnh liên tục) và gripper kẹp vật. Lần treo đã ghi log xảy ra trong tình huống này.

## 5. Chạy gắp thả thật với v0.28.1 (22/12/2026): VẪN TREO

- Treo sau 604 s kể từ lúc MCU khởi động, trong đợt chạy 10 lượt.
- 604.165 s: J7 mất liên lạc khi đang ĐỨNG YÊN đúng vị trí (lệnh 1692, đọc 1692).
- 604.594 s: gripper mất liên lạc; lệnh NHẢ 1952, lần đọc cuối 2146 (vị trí đang kẹp): không đọc được lần nào nó đã nhúc nhích.
  Firmware chỉ tính lần hụt sau T + 100 ms, nên lệnh nhả được gửi vào khoảng 604.0-604.1 s: cùng lúc J7 chết.
- Lần treo trước (v0.27) giống vậy: J7 đứng yên và gripper cùng chết ngay khi gripper bắt đầu ĐÓNG.
- Trong 72 s sau đó không servo nào trả lời, dù MCU chỉ thăm dò mỗi 0.5 s; chân RX mức cao; UART servo có fe 2, ne 1.

Kết luận: khoảng nghỉ giữa hai khung KHÔNG phải nguyên nhân duy nhất. Nghi nhất là xung điện trên nguồn / GND chung lúc gripper khởi động
(chưa đo). Firmware không cứu được servo đã treo nếu không cắt được nguồn của nó.

Đã đổi trong cấu hình: `gripper_time_ms` 400 -> 800, `allowed_goal_duration_margin` 1.0 -> 3.0. Chưa kiểm trên robot.
