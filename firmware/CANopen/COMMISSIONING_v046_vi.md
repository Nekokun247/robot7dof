# v0.4.6 — Axis commissioning & homing readiness (LOCKED)

## Định hướng

T22 v0.4.5 PASS: 1000 epoch đủ sáu cặp PDO, 48 SDO upload, 6000 RPDO,
PRE-OP restored, 6000 mẫu vận tốc raw bằng 0. J3 đổi 6064 từ -5 sang -3
ở epoch 347..369 rồi về -5; quiet tail J3=631, nhóm=631. Các trục khác
tail=1000. Không suy ra đứng yên cơ khí. T21 có 288 cặp 6063/6064 phù
hợp ứng viên -25/32, chỉ 5 giá trị 6063 khác nhau, lấy mẫu không đồng thời.
Không dùng tỷ lệ này làm counts/rev hoặc dấu motor.

T19 (v0.4.0) đọc 216 SDO trên driver thực: 6098=-4, 2004:05=50000 ms,
60C2:01=60, 60C2:02=-3 trên cả sáu node. Timeout legacy J1..J6:
60000,60000,60000,45000,30000,30000 ms; xung đột tại J4..J6.
60/-3 khác lịch MCU 10 ms. Đây là quan sát lịch sử ở phiên khác, không
phải readback hiện tại, không được tự sửa tham số hoặc tăng timeout.
T22 xác nhận lại 6098 raw 252, không đọc 2004:05 hoặc 60C2.

v0.4.6 xây dựng giao diện commissioning thống nhất trong runtime mặc
định và build T20/T22. Không kết nối vào HomeSequence/HomeController,
CSP session, không thêm đường enable, ghi OD, NMT, lệnh motor hay J7/gripper.
Không đổi lịch CAN/UART, ngưỡng, legacy profile hoặc ABI các trang cũ.
Không cấp quyền ngay cả khi tất cả raw samples yên lặng. Chưa có cơ chế
nạp/promote bằng chứng VERIFIED từ host; đây là chủ đích trong bản này.

## Bằng chứng trên từng trục

13 trường (bit 0..12), enum trạng thái UNKNOWN/CANDIDATE/VERIFIED.
Bit candidate và verified không chồng nhau; unknown = required & ~(candidate|verified).
Bảng căn cứ kế thừa RobotProfile, còn các trường mới luôn UNKNOWN.

| Bit | Trường | Trạng thái | Điều cần xác minh |
|---|---|---|---|
| 0 | Mechanics | CANDIDATE | Tỉ số truyền, giới hạn và hệ quy chiếu khớp thực |
| 1 | Position scale | CANDIDATE | Đo góc độc lập so với delta 6064, không dùng 51200 mặc định |
| 2 | Velocity scale | UNKNOWN | Đơn vị và dấu 606C theo chuyển động đo độc lập |
| 3 | Motor polarity | UNKNOWN | Dấu raw theo chiều motor legacy/chiều khớp URDF |
| 4 | Home method | CANDIDATE | Hành vi thực của -4, công tắc và chuyển trạng thái HM |
| 5 | Stop path | UNKNOWN | Phương án dừng, đỡ tải và ngắt độc lập |
| 6 | Limit polarity | UNKNOWN | Trạng thái vật lý công tắc và tín hiệu raw |
| 7 | Search corridor | UNKNOWN | Giới hạn tìm home trước switch, theo từng trục |
| 8 | Offset corridor | UNKNOWN | Giới hạn sau switch và offset motor legacy, kiểm tra dấu |
| 9 | Timeout | UNKNOWN | Giải quyết xung đột J4..J6, xác nhận readback mới |
| 10 | Interpolation | UNKNOWN | Xác nhận ngữ nghĩa 60C2 và chu kỳ tương ứng |
| 11 | Profile units | UNKNOWN | Đơn vị 6081/6083/6084, không suy ra từ giá trị 1000 |
| 12 | Settle threshold | UNKNOWN | Tốc độ/độ dịch chuyển vật lý, độ phân giải và thời gian settle |

Raw quiet candidate không nằm trong mask VERIFIED. T09 hoàn tất chỉ
là kiểm kê SDO tuần tự. Snapshot quá 500 ms không thể dùng cho probe;
không có live paired feedback để cung cấp HomeObservation.stationary.
T22 kết thúc về PRE-OP; dù cùng boot cũng chỉ là historical feedback.

## RPC CO01 0x41 (0xC1)

Trang 0..6 không đổi. Trang 7 (14 byte, <10B2H) gồm ABI=1, page,
runtime phase, fault, observed mask, diagnostic inventory eligible,
config blocked mask, historical raw quiet mask, homing_ready=0,
motion capabilities=0, historical epochs, historical group tail.
Trang 8..13 (14 byte, <2B6H): ABI, page, required, candidate, verified,
historical tail, position changes, nonzero velocity (uint16 LE).
Mask hiện tại required=0x1FFF, candidate=0x0013, verified=0.
History = 0 nếu không có T22 hoàn tất thành công và restored trong boot
này. Không chép kết quả boot trước vào RAM; T22 trace thực được lưu ở host.
Fault vẫn sticky. Không phải cơ chế authorize; không có lệnh ghi evidence.
Các trang chỉ được tạo khi host hỏi, không thêm computation mỗi epoch,
không tăng kích thước RobotRuntime hoặc trace buffer.

## Offline review và bước tiếp theo

`tools/commissioning_evidence.py` đọc hai capture T18/T19 và T22 khác
phiên, kiểm tra cấu trúc/trạng thái, replay trace độc lập và xuất blockers,
timeout conflict và interpolation mismatch theo từng trục. Không mở COM,
không nạp cấu hình. SHA-256 hai file được ghi trong kết quả CLI.

```powershell
python tools/commissioning_evidence.py path/to/capture_t19.json path/to/capture_t22.json
```

`tests/commissioning_observed.json` là bản trích rút từ log T19/T22 thực,
giữ raw SDO và toàn bộ 6000 code (hex lossless), tên và SHA-256 nguồn.
C/Python replay từ dữ liệu này; không tự tạo mẫu. Không xác minh độc lập
độ đúng của thiết bị đo bằng replay.

## T23 kiểm tra ABI/runtime trên STM32

Dùng build mặc định LOCKED, không bật probe, audit, bench hoặc motion.
T23 chỉ tái dùng T09 để có kiểm kê rồi đọc các trang mới, không chạy lại
T22. Đỡ tải cơ khí độc lập, drive đã disabled/PRE-OP, START nhả, single
CAN master, có ngắt nguồn độc lập; không dựa vào firmware để giữ tải.
Nếu không đáp ứng thì không chạy. Một boot mới, không chạy scan khác trước.

```powershell
cmake --preset Release -B build/T23_v046 -DCO_PDO_PROBE=OFF -DCO_HOME_WIRE=OFF -DCO_FEEDBACK_WINDOW=OFF -DCO_HOME_AUDIT=OFF -DCO_FEEDBACK_AUDIT=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
cmake --build build/T23_v046
```

Flash `build/T23_v046/Robot_CANopen.elf`; dùng tool cùng commit:

```powershell
python tools/group_test.py COM5 --t23-readiness
```

Đổi COM5 theo cổng thực tế. PASS = T09 thành công, UNHOMED, fault 0,
observed=63, config_blocked_mask=63, không history từ boot trước, mọi
verified=0, motion/homing false, UART sạch. Không yêu cầu inventory
vẫn trong 500ms khi đọc xong nhiều trang. Gửi capture_t23_v046_*.json.
T23 PASS không phải Homing PASS. Không cần chạy lại T22 để xác nhận
lịch sử: dữ liệu thực v0.4.5 đã replay; nếu chạy T22 v0.4.6 thì host sẽ
đối chiếu các trang history với trace.

Sau T23, ưu tiên hoàn thiện hồ sơ trục từ đo độc lập/nguồn tài liệu đã
xác minh. Chỉ thực hiện phép đo chuyển động sau khi thống nhất điều kiện
cơ khí, giới hạn và cách ngắt độc lập riêng; không dùng bản này để thử
homing thật. Không triển khai ROS2 trajectory trước khi có mapping và
home/stop được kiểm chứng.

## Kiểm thử

`sh tests/run.sh` gồm native ASan/UBSan, parser UART giả lập, hồi quy T09
đến T22, ABI và corner cases mới, replay dữ liệu thực. Host GCC syntax
kiểm tra tích hợp STM32 ở nhiều build. Chưa có ARM compiler/board trong
môi trường này; chưa xác minh link ELF, WCET, RAM/flash target, hay T23
vật lý.
