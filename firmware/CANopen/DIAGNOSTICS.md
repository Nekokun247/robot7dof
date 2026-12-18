# Chẩn đoán v0.1.1-test-460800

## Mục tiêu

Định vị các khoảng gián đoạn telemetry quan sát trong hai capture v0.1.0.
Giữ CO_ARM=0, CO_PROFILE=0, CO_AUX=0 trong lần thử này.
Các chế độ chuyển động CSP/PP/PV/HM giữ logic từ v0.1.0;
không chủ động phát SYNC ở IDLE.

- Scheduler dùng thời gian đã trôi qua thay cho điều kiện now % 10 == 0.
  Nếu bỏ qua nhiều mốc, chỉ gửi một mẫu mới, tăng sequence theo số mốc
  đã trôi qua và ghi nhận số mốc không có mẫu. Không gửi bù mẫu cũ.
- TIM2 32 bit chạy tự do 1 MHz, không ngắt. TIM7 vẫn tạo tick 1 ms.
  TIM2 độc lập với việc task có được lập lịch hay không.
- UART TX task có cùng ưu tiên với PC RX, thấp hơn CAN task.
  UART TX vẫn dùng DMA và hai buffer.
- FDCAN TX event FIFO chỉ ghi nhận frame SYNC do STM32 gửi.
  Timestamp SOF phần cứng có bước 2 us ở 500 kbit/s. Chu kỳ SYNC
  dài từ 120 ms trở lên theo TIM2 bị loại khỏi thống kê để tránh
  mơ hồ khi bộ đếm FDCAN 16 bit quay vòng. Nếu mất TX event,
  hủy chuỗi đo liên tiếp. Thống kê cộng dồn theo lần boot.
  Cần xác minh timestamp bằng CAN logger phần cứng trong bài thử CSP.

## Build

Trong thư mục chứa CMakeLists.txt, dùng toolchain arm-none-eabi-gcc,
CMake, Ninja như v0.1.0:

    cmake --preset Release
    cmake --build --preset Release
    arm-none-eabi-objcopy -O binary build/Release/Robot_CANopen.elf Robot_CANopen_LOCKED_v0.1.1-test-460800.bin

Nạp ELF hoặc BIN Release sau khi xác nhận commission.h vẫn khóa.
Không nạp file v0.1.0 để thử v0.1.1.
Kiểm thử máy tính Linux/WSL: sh tests/run.sh.

## Thử nghiệm A/B

Giữ nguyên CH340, dây, cổng USB, 6 driver, trạng thái LOCKED, 100 Hz và frame 198 byte. So sánh với capture_locked_v011.csv (921600 baud: 2868/60000 mẫu thiếu, 2666 CRC). Mục tiêu: 0 CRC, 0 sequence gap, không tăng các counter MCU; nếu còn lỗi, so sánh tỷ lệ trên số sequence kỳ vọng. Không mở khóa hoặc gửi setpoint.

Tại thư mục tools, với kết nối USART1 460800 8N1 và 6 driver:

    python monitor.py COM5 --csv capture_locked_v011_460800.csv --duration 600 --quiet

Hoặc dùng lệnh tương tác quen thuộc và dừng Ctrl+C sau 10 phút:

    python monitor.py COM5 --csv capture_locked_v011_460800_manual.csv

Tên file phải chưa tồn tại. Gửi trực tiếp CSV gốc từ ổ đĩa, không lưu
lại từ Excel. host_ns, mcu_us và mcu_tick_ms là số nguyên. Monitor
không gửi lệnh xuống STM32. Vẫn đọc được C0 dạng cũ 95 byte nhưng
các cột chẩn đoán MCU sẽ trống. Monitor v0.1.0 không đọc được C0 mới.

## Giao thức

Khung AA55 LEN CMD SEQ DATA CRC16 như trước. Lệnh 0x04 trả version
ASCII "0.1.1" sau status OK. Lệnh GET_STATE (02) vẫn giữ layout cũ.
C0 mới: 191 byte payload gồm 95 byte state cũ, và 24 u32 little-endian
theo thứ tự sau (198 byte cả khung, 42.97% UART TX ở 100 Hz).

| Tên | Ý nghĩa |
|---|---|
| telemetry_seq | Số mốc 10 ms cộng dồn từ boot, tăng cả khi không gửi được |
| mcu_tick_ms | Tick TIM7 tại đầu lần xử lý CAN task |
| mcu_us | TIM2 tại lúc chuẩn bị mẫu, modulo 2^32 (~71.58 phút) |
| telemetry_skipped | Mốc 10 ms bỏ qua trong scheduler |
| missed_ticks | Tổng notification TIM7 dồn thêm vào lần thức task |
| telemetry_late_max_us | Max lệch thời điểm tạo mẫu TIM2 so với mốc TIM7 danh định, bao gồm lệch khởi tạo và tick bị mất |
| can_rx_lost | Sự kiện mất FIFO0 và số frame không vào được RX queue (cộng gộp) |
| can_tx_errors | Lỗi nạp CAN TX và lần từ chối batch |
| bus_error | Cờ lỗi bus chốt từ boot |
| sync_events | TX event SYNC hợp lệ đã quan sát |
| sync_periods | Số khoảng SYNC đủ điều kiện thống kê |
| sync_min_us | Min khoảng SYNC |
| sync_avg_us | Trung bình khoảng SYNC, làm tròn xuống us |
| sync_max_us | Max khoảng SYNC |
| sync_excluded | Số khoảng dài bị loại |
| sync_event_lost | Số lần phát hiện mất hoặc lỗi đọc TX event FIFO |
| control_deadline_misses | Số lần chuyển sang FAULT với nguyên nhân LATE |
| reset_cause | Mã nguyên nhân reset (app_main.h) |
| heap_min_free | Heap trống thấp nhất từ boot, byte |
| tx_queue_drop | Số C0 không vào được TX queue |
| dma_tx_timeouts | Số lần chờ DMA TX trước quá hạn, có abort |
| dma_tx_start_errors | Số lần HAL_UART_Transmit_DMA thất bại |
| uart_hal_errors | Số callback lỗi HAL USART1 |
| tx_failed_frames | Số frame thuộc batch không khởi động được DMA TX |

Các counter là cộng dồn, so sánh chênh lệch trong phiên đo.
Các lỗi HAL UART có thể liên quan RX hoặc TX; tx_failed_frames tính
mọi frame trong batch thất bại (kể cả reply), không đếm chính xác
số frame bị cắt bởi abort. TX start thành công không bảo đảm PC nhận.
SYNC min/avg/max bằng 0 khi chưa có khoảng đo; 0 ở LOCKED là bình thường.
Các cột host_crc_errors và host_discarded_bytes là thống kê parser PC,
host_seq_gap đếm các mốc giữa hai mẫu, bao gồm scheduler skipped,
queue drop, DMA hoặc mất phía PC. host_seq_reset đánh dấu gián đoạn
sequence/tick, không khẳng định chắc chắn reset. Không tính trùng
host_seq_gap với các counter MCU khi lập tổng mất mẫu.

## Tiêu chí đề xuất cho lần thử LOCKED

- phase=0, error=0, flags=63 và arm_build=0 sau khi heartbeat ổn định;
  cycle=0, sync_events=0. Không có chuyển động.
- Không tăng telemetry_skipped, missed_ticks, tx_queue_drop,
  dma_tx_timeouts, dma_tx_start_errors, uart_hal_errors,
  tx_failed_frames, can_rx_lost, can_tx_errors, control_deadline_misses.
- Không tăng host_crc_errors, host_discarded_bytes, host_seq_gap,
  host_seq_reset trong phần capture ổn định. Kiểm tra heap dự phòng.
- Đối chiếu chênh mcu_us với host_ns; mục tiêu chu kỳ tạo mẫu
  khoảng 10 ms. Phân bố thời gian tại PC không thể thay thế phép đo CAN.
- Nếu mcu_us và sequence đều liên tục nhưng host_ns có khoảng trễ,
  kiểm tra buffering/OS PC. Nếu sequence bị hụt và counter MCU tăng,
  dùng counter tương ứng để khoanh vùng. Nếu hụt nhưng mọi counter
  MCU vẫn sạch, kiểm tra đường UART/USB và parser PC. Quan sát
  reset_cause, tick và sequence để phát hiện lần khởi động lại.

## v0.1.2 — T03 Read-only commissioning

Bản này giữ nguyên C0 và CRC, 460800 baud; version command 04 trả "0.1.2".
Các lệnh mới chỉ dùng trong trạng thái khóa. Lệnh 05 khởi tạo đúng một
lần quét mỗi lần boot, 06 truy vấn kết quả đã lưu, 07 trả chẩn đoán RX UART.
Tất cả lệnh chuyển động trả LOCKED; lớp CAN TX kiểm tra cả whitelist
index/subindex, COB-ID 601..606, len=8 và command 40, không có ghi.

| CMD (hex) | Payload | Reply extra sau status |
|---|---|---|
|05|rỗng|rỗng; BUSY khi đã quét, BUS khi bus/master fault|
|06|u8 node 1..6, u8 page 0..4|11-byte page header + tối đa 8 bản ghi x 9 byte|
|07|rỗng|9 u32 LE: ore, fe, ne, pe, dma_errors, rx_restart_errors, rx_overflow, rx_crc_errors, rx_frames_ok|

Page header: u8 state (0 idle, 1 running, 2 done, 3 aborted), node,
page, count, heartbeat_live, heartbeat_state; u32 heartbeat_age_ms
(UINT32_MAX khi không live), u8 total_objects=36.
Record: u16 index, u8 sub, u8 expected_size, u8 result, u32 value.
Result: 0 unread, 1 OK, 2 timeout, 3 abort (value=abort code),
4 invalid upload format (value=response command), 5 bus failure.
Kết quả raw unsigned; Python chuyển sang signed theo datatype EDS.
Khi sai node/index/sub, bỏ qua và chờ timeout. Không retry, mỗi object
chỉ được đọc một lần mỗi boot. 20 ms giữa các lần phát, timeout 100 ms,
tối đa 216 uploads; khoảng 4.3 s khi tất cả phản hồi nhanh, khoảng
22 s nếu tất cả timeout và bus vẫn ACK. Nếu bus không ACK, có thể abort sớm.

UART 07 là số lần callback chứa từng bit lỗi, có thể nhiều bit/callback;
counter tổng HAL vẫn có trong C0. Không thay thế kiểm tra tín hiệu vật lý.
Bandwidth dự kiến thêm tối đa hai frame CAN 8 byte/mốc 20 ms, khoảng
2.7% bus 500 kbit/s với giả định 135 bit/frame (gồm overhead/stuffing bảo thủ),
ngoài heartbeat. UART page reply tối đa 91 byte cả frame, được poll <=10 Hz;
C0 vẫn 42.97% tải TX. Không phải số đo thực tế.

T02 baseline: 60,000 samples, zero CRC/sequence gaps, MCU period 9.989–10.011 ms.
Các mục v0.1.1 phía trên chỉ là tài liệu lịch sử; thực hiện T03 theo README.

## v0.1.3b — T04b

C0 size/layout unchanged. Flags bit 7 = single-node bench build.
In a T04b run, step is HoldStage (not legacy co.c step); cycle counts all
scheduled RPDO2/SYNC batches, including enable and shutdown. Only selected
axis is populated with T04b raw PDO position/velocity; the five unselected
statuswords reflect the latest guard SDO read (zero until observed). During setup the position is the
SDO-captured value; only cyclic feedback is fresh during HOLD.

GET_HOLD (0x08, empty request) response after OK: 80 bytes little endian; first 68 bytes unchanged from v0.1.3a
`<4BiII4B`: configured_node, stage, error, node, reference (i32),
hold_cycles (u32, confirmed HOLD only), cycles (u32, scheduled),
emergency_attempted, emergency_queued, nmt, seen (bit 0 TPDO1, bit 1 TPDO2).
Appended layout `<2BI6B6H6I`: guard_mask, guard_fault_node,
guard_reads, nmt1..6, guard_sw1..6, guard_age_ms1..6 (UINT32_MAX if unread).
New appended layout `<2BH8B`: scan_state, scan_pending, scan_ok_count,
admission, last_start_reason, last_start_status, permit, live, preop,
tx_idle, bus_fault. Scan states IDLE=0, RUNNING=1, DONE=2, ABORTED=3.
Admission reason enum: 0 READY, 1 LOCKED, 2 PREVIOUS, 3 SCAN_RUNNING,
4 SCAN_ABORTED, 5 SCAN_ERRORS, 6 SCAN_QUIET, 7 TX_BUSY, 8 BUS,
9 HEARTBEAT, 10 PREOP, 11 PERMIT, 12 SCAN_UNKNOWN, 13 NOT_IDLE.
Last-start reason/status are 255 until a syntactically valid matching
HOLD request is evaluated; they latch the result at that request,
whereas admission is the live gate. 216 SCAN_OK means transport-level
success; HOLD still performs its previous independent semantic preflight.
Selected-node guard status/age is unused; selected statusword via C0.
Guard faults record culprit node, error enum, and abort code if applicable.
Emergency queued is not a wire ACK or drive confirmation.
Stage values: 0 IDLE, 1 CHECK, 2 CHECK_STATUS, 3 MODE_W, 4 MODE_R,
5 PERIOD_W, 6 PERIOD_R, 7 EXP_R, 8 POS_R, 9 VEL_R, 10 SEED_W,
11 SEED_R, 12 STATUS_R, 13 NMT_START, 14 WAIT_OPERATIONAL,
15 SHUT, 16 SWITCH, 17 ENABLE, 18 HOLD, 19 DISABLE, 20 READY,
21 VOLTAGE, 22 NMT_PREOP, 23 WAIT_PREOP, 24 DONE, 25 FAIL.
Error values follow co.h. 0x50 payload ASCII HOLD + configured node
(5 bytes); 0x57 empty, sequence must increment modulo 256 from START or
last KEEP; 0x55 empty STOP. All other motion commands rejected.
Default build only supports read-only commissioning; bench build accepts
read-only scan before HOLD, with no reboot after all 216 reads OK and
100 ms quiet interval. Failed/aborted scans and pending TX block HOLD.
T04b requires all six heartbeats live (flags 0xbf), all PRE-OP at start.
Unselected nodes remain PRE-OP and switch-on disabled.
Guard SDO statusword 6041 round-robin at ~100 requests/s, 25 ms response
timeout, 150 ms freshness limit, scheduled only in spare cyclic slots.
No write/RPDO/NMT to unselected nodes. Status checks supplement but do not
replace independent power cutoff or mechanical isolation. No automatic retries. Timestamp correlation uses FDCAN
RX/TX SOF 16-bit counter; both TPDOs must have a positive offset <10 ms
from that cycle's TX SYNC. Hardware trace required to verify timestamp
assumptions and actual drive feedback timing, not merely MCU counters.

## v0.1.4 — T05
C0 remains 191 bytes; 100 Hz, no new periodic UART/CAN frames.
Version reply is ASCII 0.1.4. Command 0x50 accepts existing HOLD + node
or MOVE + node + direction (0x01 / 0xff) only with CO_MOTION_TEST=1 and
matching CO_HOLD_NODE. Same KEEP/STOP/admission and one attempt per boot.
Status cmd 0x08 grows from 80 to 86 bytes:
offset 80 motion_enabled u8; 81 direction u8 (0 HOLD, 1 positive, 255
negative); 82..85 peak correlated position error u32 LE (counts).
Reference at offset 4 remains initial seed, not instantaneous target.
The hold_cycles field counts completed profile cycles for MOVE; stage 18
remains H_HOLD internally, C0 phase=RUN for MOVE. Use updated host scripts;
older version-specific HOLD tool refuses this firmware.

## v0.1.5 — T05b
C0 V3 extends the 191-byte V2 prefix by 16 bytes; 207 payload, 214 wire,
100 Hz at UART 460800 8N1 = 46.44% nominal TX utilization (V2 42.97%).
No periodic CAN traffic growth. New little-endian fields:
191 i32 sample_target (paired to latest accepted TPDO2)
195 u32 sample_cycle (0 = no correlated position yet)
199 u32 sample_delta (absolute position difference between correlated samples)
203 u8 sample_stage
204 u8 sample_supervision (0 none / 1 standstill / 2 moving / 3 settling)
205 u8 recovery
206 u8 recovery_sw_valid
CSV following_error_counts = sample_target - actual position of selected
node; blank when sample_cycle=0. sample_cycle can trail the current TX
cycle, or repeat during terminal telemetry; never pair with next target.
The failure-causing TPDO2 sample is retained, even after stage becomes 25.
Raw velocity remains uncalibrated; 8 is provisional moving/settling
plausibility cap, 2 at standstill. Position delta independently capped at
4 counts/10 ms for MOVE. No arbitrary target accepted.

0x08 status 94 bytes: 86 byte v0.1.4 prefix then 86 recovery u8,
87 recovery_sw_valid u8, 88 recovery_sw u16 LE, 90 peak_delta u32 LE.
Response with status byte is 95 bytes (within existing 96 byte cap).
Recovery states: 0 NONE, 1 WAIT_TX, 2 WAIT_ACK, 3 WAIT_READ,
4 WAIT_STATUS, 5 DISABLED_STATUS_OBSERVED, 6 UNCONFIRMED, 7 NO_SELECTED_WRITE.
On failure retain stage=25, original error, target/position/sample and
abort code; cancel prior queued traffic. One 6040=0 attempt, exact ACK,
20 ms settle, one 6041 upload and 300 ms overall deadline. Late/unrelated
responses are ignored; selected status observation is not a safety claim.
No automatic retry or rearm. Fault report remains FAIL in every case.
Host prints independent cutoff instruction immediately, then polls only
diagnostics for bounded recovery. Firmware does not depend on host for
recovery. V3 monitor retains V1/V2 decode; motion/HOLD tool requires 0.1.5.

## v0.1.6 — T05c
Version 0.1.6; C0 V3 unchanged (207-byte payload, 214 wire, 46.44% UART
TX utilization at 100 Hz / 460800 8N1). No new periodic CAN frames.
0x50 command MOVE+node+direction is fixed linear baseline; QUIN+node+
direction fixed quintic. Direction 0x01/0xff as before; both require
compile-time CO_MOTION_TEST=1 and selected node admission. No host
positions, speeds, durations or arbitrary trajectories.
0x08 status is now 95 bytes: previous 94-byte prefix plus profile u8 at
offset 94 (0 linear or HOLD; 1 quintic). ACK status+95 fits original
96-byte reply payload exactly. C0 sample_stage still H_HOLD=18, sample
supervision unchanged. Expected profile cycles: 812 linear, 1324 quintic.
New fault codes 18 SUSTAINED_RATE, 19 NO_PROGRESS. Instantaneous position
step <=8 for moving/settling and <=4 standstill, full 10 correlated steps
absolute sum <=30, progress >=2 counts/25 intervals if |error|>16 in
a consistent direction while moving. Raw velocity caps retained. No
filtered sample may bypass hard cap or tracking/settling checks.
Host reports fully observed window metrics only; firmware evaluates
every correlated sample. Onset/RMS/settling are count-domain
characterization, not calibrated physical delay. Quintic has no linear
error/constant-speed lag estimate. Fault recovery status remains the
v0.1.5 bounded readback, not safety acknowledgement.

## v0.1.7 — T05f
Version 0.1.7. 0x08 status remains 95 bytes; C0 V3 remains 207-byte
payload / 214 wire bytes (46.44% of 460800 baud at 100 Hz).
Stage 26 = H_POST_DISABLE; terminal stages unchanged (24/25).
sample_supervision=4 denotes confirmed-disabled sample, excluded from
active tracking/rate metrics, included in CSV and separate release metrics.
H_VOLTAGE sample may be passive only with the correlated disabled TPDO1.
Errors 20 POST_RELEASE (envelope/absolute travel/raw velocity) and
21 POST_UNSTABLE (final 100 ms stationary band not met).

GET_POST (0x09, empty request, read-only) OK payload 29 bytes LE:
0 profile_complete u8, 1 disabled_observed u8 (historical observation,
not a guarantee of current state), 2 release_warning u8,
3 post_samples u8 (excludes initial release), 4 post_stable u8
(consecutive final stationary samples), 5 pre_disable_q i32,
9 released_q i32, 13 post_peak_drift u32, 17 post_peak_step u32,
21 post_travel u32, 25 post_peak_velocity u32.
Release metrics valid only if disabled_observed=1. Neither GET_POST nor
GET_HOLD authorizes motion. Host requests GET_POST after terminal status,
not during the timed KEEP stream. Active profile completion is independent
of post-release acceptance; shutdown PASS requires successful PRE-OP and
disabled status, not a physical safety claim.

## v0.1.8 — T06a bounded persistent session
Version 0.1.8; C0 V3, 0x08 and 0x09 remain byte-identical layouts.
New stage 27 H_SESSION_HOLD (phase HOLD), sample_supervision=1.
TRACK 0x50 payload SESS + node u8 + direction i8 (fixed quintic only,
same admission as QUIN), NEXT + node u8 (same immutable reference,
direction and profile; once, only after 100 verified HOLD samples).
STOP 0x55 empty: in stationary session HOLD latch no NEXT and keep torque
only within the bounded session; elsewhere latch abort. OFF 0x56 empty:
only in qualified session HOLD; then existing normal shutdown.
NEXT/STOP-in-HOLD/OFF consume sequence and refresh KEEP on acceptance.
Rejected/ambiguous commands are not retried. No arbitrary trajectory API.
Read-only GET_SESSION 0x0A, empty request, 43 bytes LE:
0 session u8, 1 session_completed u8, 2 session_holds u8 (100 samples),
3 session_stopped u8, 4 session_off u8, 5 session_hold_cycles u16,
7 session_total_hold u32, 11 session_peak_hold_error u32,
15 active_sync_min u32, 19 active_sync_max u32, 23 active_sync_periods u32,
27 transition_sync_us u32 (first SYNC-only interval),
31 passive_sync_min u32, 35 passive_sync_max u32, 39 passive_sync_periods u32.
Zero counts mean unobserved. Hardware TX event timestamps partition
actual periods; global stats in C0 remain unchanged. No timing compensation
or threshold relaxation in v0.1.8. Host queries 0x0A after terminal, not
during timed KEEP stream. Terminal failure can retain profile/HOLD PASS.

## v0.1.9 — T06b phase diagnostics
C0, 0x08, 0x09, 0x0A byte layouts unchanged; version 0.1.9.
Read-only GET_PHASE 0x0B empty request, 41 bytes LE:
0 phase_error u8 (first scheduler fault, 0=none),
1 phase_us u32 (700), 5 slot_count u32 (SYNC TX requests successfully queued),
9 slot_misses u32 (phase/event/period violations),
13 slot_late_max_us u32 (accepted compare lateness),
17 rpdo_count u32 (matched RPDO TX events),
21 rpdo_gap_count u32 (completed paired event cycles),
25 rpdo_gap_min_us u32, 29 rpdo_gap_max_us u32 (actual SOF-to-SOF),
33 last_paired_rpdo_stamp u32, 37 last_paired_sync_stamp u32
(raw 16-bit FDCAN counter zero-extended; tick 2 us, wrap-safe subtraction).
Counts distinguish observed versus requested. Existing global/phase
SYNC period statistics remain based on actual TX events; no excluded
transition or widened threshold. Host queries 0x0B at session terminal.
JSON driver_status_result = DISABLED_STATUS_OBSERVED only on confirmed
recovery SDO 6041 or normal terminal disabled paired TPDO; source via
driver_status_evidence. Historical paired observation is flagged
separately. shutdown_sequence_result = PASS/INCOMPLETE; prior
shutdown_result retained for compatibility. post_disable_result stays
independent. No physical safety or torque measurement inferred.

## v0.2.0 — T07 normal controlled stop

Version RPC returns 0.2.0. Wire sizes and nominal 100 Hz traffic unchanged.
Within SESS, TRACK 0x50 with ASCII BRAK + selected node (5 bytes) requires
the next sequence, active quintic H_HOLD with pending cycle, enabled SW and
valid permit. One-shot. The in-flight pair completes unchanged. Empty 0x55
during motion remains an abort. STOP in stationary HOLD cancels NEXT.
OFF requires stopped latch and >=100 verified HOLD cycles. KEEP cannot renew
an expired lease. No new command applies to fault handling.

hold_cycles freezes at the zero-based index k of the in-flight target.
For t=1..20 advance the original ramp by floor((40t-t²+20)/40) indices,
clamped within that ramp. No advance in dwells. Maximum +10 indices from k,
<=1 count per adjacent target. These describe commands, not physical stopping
distance, torque or latency from a PC request. No acceleration guarantee.
Next 100 commands stay fixed, final 50 under standstill checks. Stage 27 and
shutdown retain this target. reference remains the original admission seed.
A stopped partial profile has profile_complete=0 and does not increment
session_completed. The host checks the stop trace independently and reports
hold_target_counts and endpoint_error relative to the retained target.
When POST_RELEASE interrupts passive observation after at least one sample,
consistent timing for the observed subset yields INCOMPLETE. Actual timing
violations still fail. No partial record can pass the full test.

## v0.2.1 — T07b bounded CAN history

C0 and 0x08..0x0B unchanged. Version 0.2.1. Guard reads only at owner
offset +3..4 ms (previously +3..5); normal response and guard freshness
deadlines unchanged. No new CAN frames or changes to SYNC phase/limits.

0x0C GET_TRACE, payload one page (0..11), terminal only. NACK if not frozen
or invalid page. Response after status byte: `<4B` = schema 1, total records
(1..48), page, number on page (1..4); followed by n * `<IIIHHHBB` records
(20 bytes) in observation order, oldest first. Maximum payload 84 bytes
excluding ACK status. Fields: TIM2 us, full selected cycle, aux, CAN ID,
hardware SOF stamp, sampled CAN TSCV, event kind, detail.
Kinds: 1 ARM (aux=TIM2 compare due, detail=marker), 2 REQUEST (aux=TXBRP
before queue submission, detail=marker; no SOF stamp), 3 TX_EVENT
(aux=event type, detail=marker), 4 RX (detail=length), 5 FAULT
(aux=origin enum in can_trace.h, detail=error), 6 TERMINAL
(aux=stage, detail=error). TERMINAL records full cycle matching 0x08.
SOF stamp valid only for RX/TX_EVENT, 2-us ticks; TSCV sampled near TIM2,
wrap 131.072 ms. Request-to-SOF delta includes software submission and
bus access; TX callback time includes frame duration and ISR latency.
CAN RX filters remain as configured, so not a complete wire capture.
HAL invokes TX callback before RX, so observation order can differ from
SOF order. First phase fault marker retained until owner freezes the ring
after IRQ service and before recovery; at extreme rates old entries can
be overwritten. Terminal marker always closes the trace. No trace paging
during active motion, no added CAN load. No PSR reads.

Tools validate schema, page length/order, terminal cycle/error/stage and
report trace errors separately. Trace missing fails full session acceptance
without overwriting a real MCU reason. NOT_RUN distinguishes unexecuted
phase from FAIL; existing POST_RELEASE / INCOMPLETE timing stays unchanged.
The synthetic 10,114-us replay checks classification and trace arithmetic;
an example competing CAN ID in tests is fabricated, not an observed root cause.

## v0.2.2 — T08 CONT and persistent peak jitter trace

TRACK payload CONT + node + signed direction byte uses the same admission as
SESS, with a maximum of three fixed profiles. NEXT remains sequenced, requires
>=100 completed hold cycles and rejects late starts that would exhaust the
70 s budget. The T08 host waits for >=600 samples per HOLD, requires complete
profile groups and healthy telemetry before NEXT. No changes to 100 Hz C0,
guard scheduling, physical permit, single-node whitelist or post-release limits.

GET_TRACE 0x0C page bit 7 selects the peak bank, lower 7 bits are the
zero-based page echoed in the reply. Original terminal bank remains intact.
The first largest absolute deviation from 10,000 us wins, including passive
cycles. The TX IRQ selects the peak, the owner copies the ring under a short
critical section after IRQ service. Extra storage ~1 KiB. The final PEAK
record (kind 7) is metadata: cycle and aux=period_us, other fields zero.
The host reconstructs the adjacent SYNC pair, checks it against the marker
and global extrema, and saves peak_trace, peak_cycle and peak_period_us.
Unavailable/invalid evidence fails full session acceptance. No trace reads
during motion. The ring covers filtered events only. Measure ISR latency
and timing on the MCU; native tests do not establish real-time bounds.

ACTIVE_CSP requires complete contiguous profile/HOLD groups, requested
STOP/OFF, active timing and link integrity through the OFF request. Active
period count also checks the last paired disable event. It is a diagnostic
verdict only. A passive fault such as POST_RELEASE may coexist with
ACTIVE_CSP=PASS, while full result remains FAIL.
