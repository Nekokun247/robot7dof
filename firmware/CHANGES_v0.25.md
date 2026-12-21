# Firmware v0.25 — vị trí 10 ms từ driver, đo bus CAN, homing báo lỗi sớm, UART không dừng vì nhiễu

> Các lệnh dưới đây chạy từ thư mục gốc của repo (`robot7dof/`), trên Windows dùng `py`.

v0.25 **không đổi cách phát quỹ đạo** (F1/FC/FF, nhìn trước, bù vòng kín giữ nguyên như v0.24). Thay đổi nằm ở
nguồn số đọc vị trí, phần đo đạc bus CAN, homing và lớp nhận UART. Giao thức PC chỉ **thêm** (trang LINK_DIAG 2,
lệnh `CAN_CFG 0x2C`, mã lỗi homing 8); trang 0/1 và mọi lệnh cũ giữ nguyên bố cục.

## 1. Driver tự gửi vị trí mỗi 10 ms (thay cho MCU hỏi 0x36)

**Vì sao.** Số đo v0.24 trong phiên MoveIt: khoảng đọc vị trí lớn nhất ≈ 200 ms khi đang chạy quỹ đạo (chu kỳ
hỏi `ZDT_POLL_PERIOD_STREAM_MS` chia cho 6 khớp). Bù vòng kín và telemetry dùng số đọc cũ tới 200 ms.
Thử trên J4 (21/12/2026): `01 11 18 36 00 0A 6B` → driver xác nhận `11 02`, khoảng đọc J4 còn 10 ms, CAN không
mất khung nhận.

**Cách làm (`zdt_can.c`, `App/Inc/autorep.h`).**
- Khởi động: PollTask gửi `11 18 36 00 0A` cho mọi driver đang online (`ZDT_AUTO_POS_MS = 10`). Lần thử trên J4
  cho thấy sau khi tắt/bật nguồn driver quay về 48 ms (chưa rõ cấu hình có được lưu không), nên firmware **luôn
  đặt lại** lúc khởi động và khi driver online trở lại.
- Phân loại số đọc 0x36: MCU đánh dấu `pos_req_pending` khi gửi lệnh đọc; 0x36 tới mà không có lệnh chờ là
  báo cáo tự gửi (`auto_tick`). `Zdt_AutoPosAlive()` = có báo cáo tự gửi trong `ZDT_AUTO_STALE_MS` (60 ms).
- PollTask bỏ lệnh đọc 0x36 cho khớp đang tự gửi; vẫn đọc cờ 0x3C như cũ. Khớp nào ngừng tự gửi (driver reset,
  firmware driver cũ) tự quay về được hỏi 0x36 trong ≤ 60 ms.
- Gửi lại 0x11: tối đa 1 lần / `ZDT_AUTO_RETRY_MS` (1 s) cho mỗi khớp; sau `ZDT_AUTO_RETRY_MAX` (5) lần liền không
  thành công thì 1 lần / 10 s. Driver không hỗ trợ 0x11 chỉ tốn 1 khung mỗi 10 s.
- Báo cáo tự gửi **không** chuyển tiếp về PC qua `SET_FORWARD` (600 khung/s sẽ làm ngập UART). Câu trả lời của
  lệnh đọc 0x36 do PC yêu cầu (`zdtraw`) vẫn chuyển tiếp như cũ.
- Phản hồi `11 xx` không ghi đè `last_code/last_status`: lệnh 0x11 có thể được gửi lại giữa lúc homing đang chờ
  phản hồi 0A / FD / 9A.
- Đổi lúc chạy: `pc_tool.py COM5 cancfg --auto N` (N = 0 tắt, 5..100 ms; từ chối khi quỹ đạo đang chạy).

**Rủi ro đã biết và cơ chế bảo vệ.** Driver ZDT trả lời bằng **đúng ID** mà MCU dùng để gửi lệnh tới nó
(`(addr << 8) | pkt`). Nếu báo cáo của driver k và lệnh của MCU tới driver k bắt đầu cùng lúc (cả hai chờ bus rảnh
sau một khung khác), hai nút phát cùng ID nhưng khác dữ liệu → lỗi bit, khung lỗi, cả hai phát lại, TEC tăng.
Chưa đo được xác suất này trên robot (v0.24 chưa đếm lỗi giao thức CAN). Vì vậy v0.25:
- đếm lỗi giao thức (`ECR.CEL`, cộng dồn), TEC/REC hiện tại và lớn nhất, đã từng Warning / Passive / Bus-off
  (LINK_DIAG trang 2);
- **tự tắt** chế độ tự gửi nếu trong 1 s có hơn `ZDT_AUTO_TRIP_ERRS` (20) lỗi hoặc TEC ≥ 96 (mức Error Warning),
  quay về hỏi 0x36 như v0.24, và giữ tắt tới khi PC bật lại. Số lần tự tắt hiện trong `linkdiag`.

**Tải bus (ước lượng, cần đo).** Khung báo cáo: ID mở rộng + 7 byte dữ liệu ≈ 135 bit ≈ 0.27 ms ở 500 kbit/s;
6 khớp × 100 Hz ≈ 1.6 ms mỗi 10 ms (≈ 16 % bus). Hỏi 0x36 ở chế độ trực tuyến của v0.24 tốn ≈ 0.5 ms mỗi 10 ms.
Báo cáo của driver ID thấp thắng phân xử trước lệnh MCU tới driver ID cao, nên độ trễ lô lệnh (mục 2) có thể tăng.
Đây là lý do có mục 2 và bước thử A/B ở mục 8.

## 2. Đo độ trễ cả lô lệnh của một nhịp quỹ đạo

`Robot_TrajSendPoint(..., t0_cyc)` nhận thời điểm task traj thức dậy (DWT). Lệnh `FF` cuối lô
(`Zdt_SyncStartBatch`) mang mốc này; `CanTxTask` đo từ lúc thức dậy tới lúc `FF` vào FIFO phát:
n / max / trung bình / số lô > `ZDT_BATCH_LATE_US` (1.5 ms). Đây là thời gian thật từ nhịp 10 ms tới lúc mọi khớp
được lệnh chạy cùng lúc, gồm cả thời gian tính, chờ mutex, xếp hàng và phân xử bus.
Mục tiêu: max < 1.5 ms. v0.24 chỉ đo từng lệnh (max 2.9–4.9 ms trên robot), chưa đo cả lô.

## 3. LINK_DIAG trang 2 (42 byte, `layout = 1`)

```
u8 page=2 | u8 layout=1 | u32 uptime_ms
u32 batch_n, batch_max_us, batch_mean_us, batch_late
u8 auto_cfg_ms | u8 alive_mask (bit j = J(j+1)) | u32 số lệnh 0x11 đã gửi | u8 số lần tự tắt
u32 lỗi giao thức CAN | u8 tec, rec, tec_max, rec_max | u8 psr_seen (bit0 warning, bit1 passive, bit2 bus-off)
u32 bus-off tích luỹ
```
`linkdiag --clear` xoá cả trang 2 (bus-off tích luỹ không xoá; GET_DIAG vẫn báo số từ lúc khởi động).

## 4. Homing / park báo lỗi sớm (`home_seq.c`, `App/Inc/motion_watch.h`)

**Vì sao.** Thử 21/12/2026: driver ở `Response = Reached` **không** gửi `FD E2` khi từ chối lệnh FD (J4: FD với
vmax 0 và FD mode 05 đều im lặng; J5 ở `Both` thì có `FD E2`). Với firmware cũ, lệnh bù lệch / park bị bỏ qua chỉ
lộ ra khi hết giờ (tới vài chục giây).

**Bù lệch và park (FD).** Trước khi gửi FD, ghi vị trí motor. Sau 800 ms, nếu có số đọc vị trí **lấy sau mốc
gửi + 800 ms** mà motor chưa đi được min(½ quãng đường, 0.5° trục motor) và chưa báo tới đích → lỗi mới
`HS_ERR_NO_MOTION` (8). Thấy motor chuyển động một lần là thôi theo dõi; không có số đọc mới (driver offline) thì
không kết luận, để thời gian chờ cũ xử lý. Biên: tăng tốc nhỏ nhất đang dùng (park J1: 18 °/s² khớp = 900 °/s²
motor) cần ≈ 33 ms để đi 0.5°; 800 ms dư hơn 20 lần. Quãng đường < 0.1° motor: không theo dõi.

**Homing (9A).** Không dùng cách theo dõi chuyển động: khi khớp đã nằm sẵn ở công tắc, driver có thể xong ngay mà
không chạy, và chưa thử xem `Reached` có giữ phản hồi `9A 12/22` không. Thay vào đó dùng cờ `Org_CF`
(0x3B/0x3C bit3 "homing failed", manual 5.4.4) đọc **sau** mốc gửi 9A + 300 ms, khi `Org_SF` (đang homing) = 0
→ `HS_ERR_HOME_FAIL`. Bắt được trường hợp driver tự hết `O_Tmo` mà không gửi `9E`.

`pc_tool.HOME_ERR` thêm `"NO_MOTION"`; GUI và homing_tool hiển thị theo bảng này.

## 5. UART: lỗi nhiễu / khung không còn dừng DMA (`uart_dma.c`)

**Vì sao.** Trong một phiên trên robot: PC UART `ne = 11`, `rx_restarts = 11`, `skipped_bytes = 2`. HAL STM32G4
coi mọi FE/NE/ORE khi nhận bằng DMA là lỗi chặn: huỷ DMA RX rồi gọi ErrorCallback; firmware khởi động lại và mất
các byte đang tới.

**Cách sửa.** Sau mỗi lần `HAL_UARTEx_ReceiveToIdle_DMA` thành công, tắt `USART_CR3_EIE`. Trong HAL G4, nhánh xử lý
lỗi của `HAL_UART_IRQHandler` chỉ chạy khi `CR3.EIE/RXFTIE` hoặc `CR1.RXNEIE/PEIE/RTOIE` bật; ở chế độ DMA
không parity, chỉ còn EIE, nên tắt EIE thì DMA tiếp tục nhận. Byte kèm cờ lỗi vẫn được chuyển, khung PC (CRC16)
và servo (checksum) loại byte hỏng ở lớp trên. `UartDma_Service` đọc `ISR.ORE/NE/FE/PE`, cộng vào bộ đếm cũ rồi
xoá cờ qua `ICR`; PcRxTask gọi nó **mỗi vòng** (trước đây chỉ khi im lặng 50 ms). Lỗi DMA (TE) vẫn qua
ErrorCallback và khởi động lại như cũ.

Ý nghĩa bộ đếm thay đổi nhẹ: `ne/fe/ore` là số lần **phát hiện** (nhiều lỗi giữa 2 lần đọc cờ chỉ đếm 1);
`rx_restarts` từ nay chỉ tăng khi DMA thật sự dừng (lỗi DMA hoặc HAL không ở trạng thái nhận). Kỳ vọng:
`rx_restarts` không còn tăng theo `ne`.

## 6. Giới hạn gia tốc trên MCU: hoãn, có căn cứ

Đã đề xuất ở phạm vi v0.25 "giới hạn gia tốc + phanh có kiểm soát khi hụt điểm". Sau khi phân tích mã, **chưa
làm** ở v0.25:
- Phía PC đã giới hạn gia tốc: `trajectory.py` co giãn thời gian theo `DEFAULT_AMAX = [60, 60, 90, 120, 180, 180,
  360] °/s²`, đúng bằng `acc_default` trong bảng khớp firmware; `online_cbf.py` giới hạn 2 rad/s² trong QP
  (`_box_with_accel`).
- Ở chế độ 3 (F1/FC) driver tự tăng/giảm tốc theo tham số gia tốc của lệnh. Khi hụt điểm (STARVED), traj.c giữ
  điểm cuối nên driver giảm tốc về điểm đó theo đúng gia tốc ấy.
- Thêm một lớp lọc gia tốc trên MCU với giới hạn **nhỏ hơn** giới hạn của driver làm khớp trễ so với quỹ đạo
  rồi vượt lố khi đuổi theo; lớp lọc đơn giản không xử lý được điều này nếu không có mô hình driver.
- Chưa có số đo trên robot cho thấy vấn đề mà lớp lọc này giải quyết. Sẽ xem lại khi có số liệu bù vòng kín
  (`max_err`) với vị trí 10 ms.

## 7. Chuyển 6 driver sang `Response = Reached` (tuỳ chọn, làm sau khi bước A/B ở mục 8 ổn)

Tác dụng: driver không gửi phản hồi `02` ngay khi nhận lệnh chuyển động, chỉ gửi khi tới đích. Bus CAN bớt
khung trả lời cho các lệnh F1/FC/FD.

Hệ quả đã kiểm chứng trên J4 (21/12/2026): homing qua được (ZERO → JOINT_DONE), `0A 02` vẫn có; `FD E2` không
còn (firmware v0.25 bù bằng NO_MOTION, mục 4). Chưa kiểm chứng: phản hồi `9A 12/22` khi khớp nằm sẵn ở công tắc.

Cách làm (từng driver, như đã làm với J4): menu trên driver → mục `Response` → chọn `Reached` → lưu. Sau đó:
1. Tắt / bật nguồn, kiểm tra lại menu vẫn là `Reached`.
2. Homing cả robot; đặt một khớp ở sát công tắc rồi homing lần nữa để thử trường hợp chưa kiểm chứng ở trên.
3. `pc_tool.py COM5 linkdiag` trong lúc chạy quỹ đạo: so `CAN lệnh điều khiển` và `Lô lệnh` với trước khi đổi.

## 8. Kiểm tra trên robot

| Bước | Lệnh | Đạt khi |
|---|---|---|
| 1. Khởi động | `pc_tool.py COM5 cancfg` | `auto_ms=10`, đang tự gửi J1..J6 |
| 2. Đứng yên 10 phút | `soak_link.py COM5 --minutes 10` | mọi tiêu chí ĐẠT; lỗi giao thức CAN = 0; không tự tắt |
| 3. Giữ tư thế 100 Hz | `soak_link.py COM5 --minutes 10 --hold` | khoảng đọc vị trí max ≤ 20 ms; lô lệnh max < 1.5 ms; TEC max < 96 |
| 4. A/B | lặp bước 3 sau `cancfg --auto 0` (như v0.24) và `cancfg --auto 20` | so lô lệnh, CAN ctl latency, lỗi CAN |
| 5. Homing + park | homing_tool hoặc nút Start, rồi park | xong như v0.24, **không** báo `NO_MOTION` nhầm (đường báo lỗi đã kiểm bằng test trên máy tính) |
| 6. MoveIt | chạy phiên thường, rồi `linkdiag` | khoảng đọc vị trí max ≤ 20 ms khi chạy quỹ đạo (v0.24: ≈ 200 ms) |

Nếu bước 3 có lỗi CAN tăng đều hoặc firmware tự tắt: chạy lại với `--auto 20`, gửi kết quả `linkdiag` của cả hai.

`soak_link.py` với firmware ≥ v0.25 ghi thêm 5 cột CSV: `batch_max_us, batch_late, auto_mask, can_err, tec_max`.

## 9. Tương thích

- Firmware v0.25 + `pc_tool` v0.24: mọi lệnh cũ chạy; mã lỗi homing 8 hiển thị dạng số.
- Firmware v0.24 + `pc_tool` v0.25: `linkdiag` in trang 0/1 và báo trang 2 "cần firmware ≥ v0.25";
  `cancfg` báo `ERR_UNKNOWN`.
- Bridge ROS 2 không đổi.

## 10. Đã kiểm tra ở đây (chưa có phần cứng)

- `bash firmware/tests/run.sh`: thêm `test_autorep` (lịch gửi lại, giãn 10 s, quay vòng bộ đếm ms) và
  `test_motion_watch` (200 000 trường hợp ngẫu nhiên so với công thức tham chiếu, biên, quay vòng). ASan/UBSan đạt.
- Build Debug/Release: 0 cảnh báo; thêm `-Wextra -Wshadow -Wundef`: 0 cảnh báo trong `App/`;
  `clang --analyze` trên 9 file `App/Src`: 0 phát hiện.
- `robot7dof_bridge`: `test_link_diag.py` 12 test (trang 2, `can_cfg`, soak với MCU giả v0.24 và v0.25) đạt;
  toàn bộ test bridge đạt trừ `test_phase2` cần `rclpy` (như trước).
- Chưa kiểm chứng được ở đây: va chạm cùng ID trên bus thật, độ trễ lô lệnh thật, hành vi `Org_CF` của driver.
