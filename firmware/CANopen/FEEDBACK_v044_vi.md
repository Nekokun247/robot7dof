# v0.4.4 — T21 PRE-OP Feedback Acquisition

## Vì sao cần T21

T20 v0.4.2 dừng tại J2, epoch 539, velocity +1 raw; T20C v0.4.3
(capture_t20c_v043_20261220_231415.json) dừng tại J3 epoch 151 vì
hai mẫu -1 liên tiếp, dù position tại lỗi bằng target -5. J2 cũng có
một mẫu +1 ở epoch 95; J2/J3 có drift tối đa 2 count. 150 epoch đầy đủ,
8/48 SDO, SYNC 10000..10006 us, không ghi nhận lỗi UART/CAN/deadline,
6/6 PRE-OP sau phục hồi. Chưa nghiệm thu T20/T20C trên phần cứng.
Không thể phân biệt nhiễu ước lượng với chuyển động thật từ log này.

T21 tách acquisition khỏi qualification. Không nới ngưỡng T20/T20C,
không sửa Homing/CSP, ROS 2, PDO mapping, UART framing hoặc chu kỳ SYNC.
Không chuyển NMT, không phát SYNC/RPDO, không ghi SDO, không cấp quyền
chuyển động. Chỉ sáu driver CAN J1..J6; ngoài phạm vi J7/tay gắp.

## Build độc lập và interlock

T21 yêu cầu CO_HOME_AUDIT=ON và CO_FEEDBACK_AUDIT=ON; trong build này
RPC audit cũ không được chấp nhận, scan T09 và các đường bench/trajectory
bị khóa. Dùng cùng CAN owner và heartbeat PRE-OP hiện có. Cổng TX cuối
chỉ chấp nhận SDO upload đúng node, index, subindex và độ dài trong slot
đang chờ. Không thêm FreeRTOS task hoặc cấp phát động cho acquisition.

Mỗi khớp được đọc 48 lượt, tuần tự J1..J6 theo round, 7 OD/lượt:

| Slot | OD | Kiểu | Mục đích |
|---|---|---|---|
| 0 | 6041:00 | uint16 | disabled trước |
| 1 | 6040:00 | uint16 | Controlword = 0 |
| 2 | 603F:00 | uint16 | Error code = 0 |
| 3 | 6063:00 | int32 | giá trị internal |
| 4 | 6064:00 | int32 | vị trí raw |
| 5 | 606C:00 | int32 | vận tốc raw |
| 6 | 6041:00 | uint16 | disabled sau |

Vận tốc khác 0 (kể cả liên tiếp) không phải điều kiện dừng T21.
Giữ cổng drift vị trí 6064 không quá 4 raw count so với mẫu đầu từng
trục như một điều kiện giới hạn phạm vi khảo sát; không phải ngưỡng
an toàn vật lý. Firmware dừng và chốt FAIL khi vi phạm cổng này, driver
không còn Switch On Disabled, Controlword/error code khác 0, mất PRE-OP,
heartbeat, START nhấn, lỗi transport, SDO abort, khung sai hoặc timeout.
Mẫu SDO đúng cấu trúc nhưng vi phạm cổng được giữ trong báo cáo.
Không retry hoặc restart phiên. T21 không phát lệnh phục hồi NMT:
bài thử không chủ động đổi NMT từ đầu.

## Độ phân giải và ngân sách

2016 SDO upload, khoảng cách xếp hàng tối thiểu 20 ms như audit cũ,
timeout từng SDO 100 ms và toàn phiên 60 s (lịch danh định khoảng 40,3 s).
Một lượt đủ 7 slot kéo dài danh định 120 ms từ yêu cầu đầu đến cuối;
khoảng thời gian giữa hai mẫu velocity cùng trục danh định 840 ms.
Mỗi giá trị có timestamp riêng theo ms khi CAN owner xử lý phản hồi,
không phải thời điểm đo bên trong driver hay timestamp phần cứng SOF.
Các OD và các khớp không được đọc đồng thời. Không được dùng T21 để
suy ra các xung vận tốc 10 ms, vận tốc vật lý, hoặc chứng minh đứng yên.
T21 là baseline PRE-OP lấy mẫu thưa, cần đối chiếu với dữ liệu PDO
và đo độc lập sau này. Không có kết luận vận tốc từ tỷ lệ 48 mẫu.

2.016 giá trị uint32 và 2.016 timestamp uint16 (deadline < 65536 ms),
tổng 12.096 byte dữ liệu tĩnh, cộng metadata (sizeof native 12.152 byte).
Không có bản ARM link/map hoặc đo stack/WCET tại thời điểm phát triển.
Lưu lượng bổ sung chỉ 2.016 yêu cầu/2.016 phản hồi CAN cộng heartbeat.
SDO không mang session ID; chỉ một yêu cầu đang chờ, kiểm tra ID,
index, subindex, DLC, chiều rộng và deadline, không thể loại trừ tuyệt đối
khung trùng khớp đến muộn đúng cửa sổ hợp lệ. Không có CAN master khác.

## Chuẩn bị và chạy một lần

Chỉ thử khi tải được đỡ độc lập với mô-men motor, robot đứng yên, cả
sáu driver PRE-OP/Switch On Disabled, có ngắt độc lập, START nhả, không
có master khác. Nếu chưa bảo đảm điều kiện, không chạy. Không dùng T21
thay cho kiểm chứng dừng vật lý hoặc bảo vệ cơ khí.

Trong firmware/CANopen trên gpt/main, đồng bộ đúng commit, build thư mục mới:

```powershell
cmake --preset Release -B build/T21_v044 -DCO_HOME_AUDIT=ON -DCO_FEEDBACK_AUDIT=ON -DCO_HOME_WIRE=OFF -DCO_PDO_PROBE=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
cmake --build build/T21_v044
```

Nạp build/T21_v044/Robot_CANopen.elf sau build thành công, khởi động
mới. Thay COM5 bằng cổng thực. Giữ START nhả suốt phiên:

```powershell
py tools/group_test.py COM5 --t21-feedback
```

Không cần chạy T09/T20/T20C trước đó. Gửi capture_t21_v044_*.json,
kể cả FAIL. Không tự chạy lại. Nếu mất UART, bản ghi có thể thiếu;
không suy ra trạng thái vật lý từ việc mất giao tiếp. Khi UART mất,
acquisition chỉ đọc có thể tiếp tục đến giới hạn thời gian đã đặt,
không có cơ chế tự cấp quyền motion.

## Giao thức và báo cáo

RPC 0x3F token T21! bắt đầu, payload 0 đọc report; payload 1 + row
uint16 little-endian đọc dữ liệu tại DONE/FAIL. Không ghi lại/hủy mẫu.
Header ABI 1, 26 byte (<8B2H2IHI):
abi, state (0 idle/1 run/2 done/3 fail), reason (0 none/1 interlock/
2 timeout/3 format/4 bus/5 abort/6 drift), axes, rounds, fields,
pending, anchor_mask, received, requests, started_ms, elapsed_ms,
fault_id, detail (abort code, OD index hoặc raw vi phạm tùy lỗi).
Trang có 4 byte header (<BHB: abi,row,count), sau đó count cặp <II:
elapsed_ms, raw. Tối đa 60 byte. Row index 0..287, node=row%6+1,
round=row/6+1. Trang cuối có thể thiếu slot; không giả lập mẫu chưa đọc.
Các timestamp tính theo modulo tick ở MCU, lưu tương đối tới lúc start.
Host đối chiếu báo cáo trước/sau đọc trang để phát hiện lỗi muộn;
mẫu đã lưu không đổi, trạng thái terminal DONE có thể chuyển FAIL
nếu mất interlock khi đang đọc báo cáo.

PASS chỉ có nghĩa acquisition_complete=true với đủ 2016 phản hồi,
288 lượt, cổng guard và UART đạt. feedback_summary chỉ thống kê raw;
standstill_qualified, homing_ready, motion_authorized luôn false.
T20/T20C vẫn có chính sách riêng như v0.4.3, không nâng hạng chứng cứ.

## Kiểm chứng

Native C với ASan/UBSan kiểm thử bản ghi signed, tick wrap, whitelist,
timeout, abort, foreign CAN, drift, trạng thái disabled và không chạy lại.
Python đọc trang C qua UART mô phỏng, kiểm tra phiên bản, timestamp,
trang hỏng, báo cáo không ổn định, FAIL và UART. Đã chạy toàn bộ regression
firmware (mã thoát 0, 93 dòng PASS gồm ca gộp/lặp) và syntax check 7 cấu hình. Xem verification/v044_native.log.
Chưa build/link ARM, đo RAM/stack hay thử T21 trên STM32 thật.
