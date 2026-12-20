# v0.4.5 — T22 raw feedback qualification (diagnostic only)

## Bằng chứng

- T20 v0.4.2: J2 epoch 539, velocity +1 raw, drift 1.
- T20C v0.4.3: J2 epoch 95 +1, J3 epoch 150–151 -1; dừng do run=2,
  drift tại lỗi 0. 150 epoch đủ, 8/48 SDO, phục hồi PRE-OP.
- T21 v0.4.4: PASS 2016/2016 SDO trong PRE-OP, 288 lượt đọc, 40.302 s,
  không lỗi UART/CAN/deadline. J2 lượt 14, thời điểm 11162 ms, 606C=+1,
  6063=6, 6064=-5, SW=0x0040. J2/J3/J4 biến thiên 6064 tối đa 2 count.
  Mẫu 606C cách nhau 839..841 ms, không đại diện chuỗi PDO 10 ms.
- Các cặp 6063/6064 đã quan sát phù hợp ứng viên -25/32 làm tròn nearest
  (288/288, chỉ 5 giá trị internal phân biệt); T15A cũng có ratio gần
  1.28 và dấu ngược. Đọc SDO không đồng thời; không chốt đơn vị,
  dấu/scale điều khiển, hay nguyên nhân nhiễu/chuyển động vật lý.

Fixture tests/feedback_observed.json trích đúng các raw/timestamp từ hai
capture trên, không tạo mẫu chưa đo. Kiểm thử PDO dùng dấu và epoch của
sự kiện T20C, các epoch/vị trí còn lại là tổng hợp, không phải trace thực.

## Kiến trúc và phạm vi

T22 build mới tùy chọn CO_FEEDBACK_WINDOW=ON, yêu cầu CO_HOME_WIRE=ON
và mọi guard build disabled đã có. Không nối estimator vào đường Homing,
CSP Session, ROS 2, controlword hoặc motion capabilities. Runtime vẫn
UNHOMED/DIAGNOSTIC/FAULT và LOCKED. J7/gripper ngoài phạm vi. T21 và
T20/T20C giữ nguyên chính sách và định dạng cũ, không cần bật tùy chọn
T22 khi dùng chúng. Python v0.4.5 tương thích cả các bản trước.

T22 tái dùng T09, NMT, sáu RPDO2 target=anchor T09 + Controlword 0,
SYNC, 12 TPDO và 48 SDO upload T20. Không đổi mapping, lịch 10 ms,
TX event, cổng timing, status, mode, heartbeat, lease, START, CRC và
phục hồi PRE-OP. Không ghi SDO, không enable. T09 preflight giữ nguyên.
Trong pha PDO T22 chỉ khảo sát delta position trong [-4,4] và velocity
raw trong [-1,1]. Bất kỳ giá trị ngoài envelope vẫn FOLLOW/FAIL.
Khác T20C, không dừng chỉ vì tần suất hoặc số mẫu ±1 liên tiếp;
các mẫu đó vẫn được ghi nhận là activity trong estimator.
Đây là giới hạn quan sát từ bằng chứng trước đó, **không phải giới
hạn vận tốc an toàn, ngưỡng nhiễu hoặc đứng yên vật lý**. T22 FAIL
do envelope không chứng minh transport hỏng; công cụ tách failure_domain
raw_observation_envelope khỏi transport_or_interlock khi có lỗi MCU.
Không sử dụng PASS T22 để đổi quyền motion.

## Feedback estimator

Chỉ commit epoch khi toàn bộ 6 cặp TPDO, status, sequence, timing và
SDO theo lịch đã qua kiểm tra ở biên cuối epoch. TPDO2 sau guard được
đóng gói lossless dưới dạng 1 byte/node/epoch:
code=(position_raw-anchor+4)*3+(velocity_raw+1), 0..26.
Các mẫu sai envelope được ghi trong first_rx_fault và thống kê cũ;
epoch lỗi hoặc chưa đầy đủ không được commit. 1000*6 = 6000 byte trace,
metadata cố định (sizeof native FeedbackWindow = 6062 byte). Mọi thao tác per-axis/per-epoch hữu hạn, không cấp
phát động hoặc tăng tải CAN, không ghi toàn bộ position int32 lặp lại.
Tính toán tại CAN owner ở biên epoch (sau khi hoàn tất). Cần đo chi phí
trên STM32, nhất là slack tới compare SYNC; chưa xác minh WCET.

Raw quiet streak từng axis: nếu velocity khác 0, tail=0; nếu velocity
bằng 0 và vị trí không đổi so với mẫu zero liền trước, tail++; nếu
vị trí đổi hoặc vừa hết nonzero, tail=1. Các mẫu phải thuộc epoch
liên tiếp, đầy đủ và disabled; không nối qua gap, duplicate hoặc fault.
Group tail=min(tail_j), group maximum là đỉnh lịch sử.
Cửa sổ ứng viên 101 mẫu (100 khoảng SYNC, danh định 1 s). Lựa chọn này
chỉ để đo tính duy trì của feedback, không phải settle time đã hiệu chuẩn.
Không suy ra vị trí vật lý đứng yên từ quiet streak. Giá trị ±1 kéo dài
không cho quiet candidate, nhưng không tự làm FAIL acquisition nếu mọi
cổng còn lại đạt. Cửa sổ cuối là lịch sử trước khi phục hồi PRE-OP,
không chứng minh freshness sau khi kết thúc hoặc tại một phiên motion mới.

Host giải mã trace và kiểm tra độc lập window, extrema/count/step/drift
với báo cáo C, xác nhận header ổn định sau đọc trang. Khi FAIL giữ prefix
và kiểm tra độ dài; summary cũ có thể chứa thêm mẫu của epoch lỗi.
Bổ sung thống kê span, net change, count nonzero và max magnitude cho
cửa sổ cuối. Đây là replay của dữ liệu MCU, không phải một phép đo CAN
độc lập. Không có velocity scale, noise floor, hoặc stop path verified.

## Chuẩn bị và chạy

Chỉ chạy khi cơ khí đỡ tải độc lập với mô-men giữ, cả sáu driver đang
PRE-OP/Switch On Disabled, robot đứng yên, có ngắt độc lập, START nhả,
không có master khác. Không chạy nếu chưa bảo đảm được. T22 có phát
NMT Operational, RPDO và SYNC khi driver disabled như T20, không phải
read-only PRE-OP như T21.

Trong firmware/CANopen, build mới:

```powershell
cmake --preset Release -B build/T22_v045 -DCO_PDO_PROBE=ON -DCO_HOME_WIRE=ON -DCO_FEEDBACK_WINDOW=ON -DCO_HOME_AUDIT=OFF -DCO_FEEDBACK_AUDIT=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
cmake --build build/T22_v045
```

Nạp build/T22_v045/Robot_CANopen.elf sau khi build thành công,
khởi động mới, thay COM5 bằng cổng thực. Giữ START nhả:

```powershell
py tools/group_test.py COM5 --t22-qualify
```

T09 chạy tự động; không cần chạy lại T21/T20/T20C trước.
Gửi capture_t22_v045_*.json bất kể PASS/FAIL. Không tự retry.
Nếu mất UART/CAN không suy ra đã phục hồi PRE-OP hay đứng yên.

## ABI và tiêu chí

0x38 token T22. Các trang 0..14 của 0x39 giữ ABI; riêng T22 trang 8
mode=2, budget=0/run_limit=0 nghĩa là không dừng vì số mẫu/run, magnitude=1.
Trang 15 header 58 byte (<2B4H24H): ABI=1,page=15,window=101,
epochs,group_tail,group_max, rồi 6 bộ (tail,longest,changes,nonzero)
uint16 từng trục; changes là số lần vị trí đổi giữa hai epoch đầy đủ,
không tính từ anchor. Trang 16..99: <2BHB> ABI, page, first_epoch
(1-based), count, tiếp theo count*6 code, tối đa 12 epoch/page (77 byte).
Chỉ đọc terminal, trang cuối 4 epoch khi đủ 1000, không tạo mẫu thiếu.

PASS = transport_completed=true, đủ 1000 epoch, 48 SDO, 6 PRE-OP,
trace replay và UART đạt. feedback_qualification.raw_quiet_candidate
chỉ true nếu PASS và last group tail>=101; vẫn historical/observation_only.
PASS có thể đồng thời raw_quiet_candidate=false. Trường
standstill_qualified, homing_ready, motion_authorized luôn false.
FAIL vẫn xuất raw frame, trace prefix nếu UART cho phép; không thể
chứng minh transport hoàn chỉnh nếu dừng vì envelope.

## Kiểm chứng

Native GCC/ASan/UBSan + Python: T20/T20C cũ, T22 đủ 1000 epoch
với sự kiện ±1 kiểu T20C, sustained activity, raw window met/not met,
magnitude/drift reject, thiếu/duplicate/gap, trace prefix khi FAIL,
header/page/code hỏng, replay, guard build, signed extremes, T21
fixture. Toàn bộ suite mã thoát 0, 103 dòng PASS (gồm ca gộp/lặp),
syntax PASS 8 cấu hình. Chưa build/link ARM hoặc xác minh thời gian thực T22 trên
board thật. Xem verification/v045_native.log. Không nghiệm thu Homing.
