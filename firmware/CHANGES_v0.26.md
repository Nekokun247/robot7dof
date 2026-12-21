# Firmware v0.26 — MCU là bên khởi xướng duy nhất trên bus CAN (phương án B)

> Các lệnh dưới đây chạy từ thư mục gốc của repo (`robot7dof/`), trên Windows dùng `py`.

## 0. Vì sao

Nhật ký lỗi của v0.25.1 (robot, 22/12/2026) ghi được:
```
16 lỗi bit1, MCU đang phát, TEC 8 → 128, khung MCU ID 0x400 (driver 4, mã 0x3C), trong 2 ms
```
- Giao thức CAN của ZDT dùng **một ID cho cả hai chiều**: `(địa chỉ << 8) | gói`.
- Khi MCU và driver k cùng bắt đầu một khung, cả hai cùng thắng phân xử rồi lệch nhau ở DLC/dữ liệu. Kết quả là
  lỗi bit, cả hai cùng phát lại, va chạm lặp lại tới khi MCU vào Error Passive (16 × 8 = 128). Bus bị chặn vài ms.
- Có hai trường hợp gây ra điều này:
  1. Driver tự phát không đồng bộ với MCU (báo cáo tự gửi của v0.25). Khi robot rảnh, va chạm xảy ra kéo dài và
     bảo vệ đã tắt chế độ tự gửi 3 lần.
  2. MCU gửi lệnh tới driver k trong khi k còn đang trả lời lệnh trước. Đây là loạt 16 lỗi lúc chuyển chế độ, đã
     thấy cả khi tắt tự gửi.

## 1. Thay đổi

**a. Tắt driver tự gửi** (`ZDT_AUTO_POS_MS = 0`). Lúc khởi động, firmware vẫn gửi `11 18 36 00 00` để tắt chắc
chắn, vì chưa biết driver có lưu cấu hình qua tắt nguồn không. `cancfg --auto N` vẫn có, chỉ để thử nghiệm.

**b. Khoá theo từng driver** (`App/Inc/can_sched.h`, `zdt_can.c`):
- Sau một lệnh unicast tới driver k, CanTxTask không gửi gì thêm tới k cho tới khi CanRxTask nhận **đủ** một khung
  trả lời từ k (đa gói thì chờ gói cuối), hoặc hết `ZDT_REPLY_LOCK_MS`. Thời gian chờ thực tế là 3–4 ms, vì tick
  1 ms (`txlock_ticks`).
- Khoá được đặt **trước** khi đưa khung vào FIFO phát. CanRxTask có ưu tiên cao hơn, nên nếu đặt khoá sau, trả lời
  có thể tới trước và bị tính nhầm là khung tự phát. Gửi lỗi thì huỷ khoá.
- Sau lệnh broadcast (FF đồng bộ…): **khoảng yên lặng** cho cả 6 driver trong cùng thời gian đó. Lý do: không biết
  driver nào sẽ trả lời và trả lời mấy khung, nên khung nhận được trong khoảng này không mở khoá sớm.
- Hàng đợi lệnh điều khiển giữ nguyên thứ tự: lệnh đầu hàng tới một driver đang khoá thì cả hàng chờ, để FF luôn
  đi sau các lệnh của lô.
- Dùng tick FreeRTOS (quay vòng sau 49 ngày), không dùng DWT (quay vòng sau 25 s): một khoá không ai kiểm tra
  trong > 25 s sẽ bị hiểu sai nếu dùng DWT.

**c. Đọc theo lịch sau mỗi lô lệnh quỹ đạo:**
- `Robot_TrajSendPoint` gắn lịch đọc vào khung FF cuối lô. Nhịp không có lô (chế độ 1/2 khi không khớp nào đổi)
  thì gắn vào một mục "đánh dấu" không phát khung nào.
- CanTxTask đọc sau `ZDT_PB_DELAY_MS` (3–4 ms), khi mọi phản hồi của lô đã xong, và vẫn tôn trọng khoá.
- Số khớp đọc vị trí mỗi nhịp = ceil(6 / floor(20 / dt)):
  - dt 10 ms → 3 khớp/nhịp, mỗi khớp 20 ms;
  - dt 11–100 ms → cả 6 khớp mỗi nhịp.

  Công thức "ceil(6·dt/20)" thoạt nhìn đúng nhưng **sai** khi không chia hết: dt 15 ms cho 5 khớp/nhịp, khoảng đọc
  thành 30 ms. Test trên máy tính đã bắt được lỗi này.
- Đọc cờ `0x3C`: thêm 1 khớp sau một số nhịp, để mỗi khớp có cờ mới sau khoảng 120 ms (như v0.21–v0.25 ở chế độ
  trực tuyến).
- Tải thêm ở dt 10 ms: 3 × (lệnh đọc ≈ 0.19 ms + trả lời ≈ 0.27 ms) ≈ 1.4 ms / 10 ms. Xong ở khoảng +5 ms, trước
  lô kế tiếp ở +10 ms. Nếu một driver không trả lời, khoá hết ở khoảng +8 ms, vẫn trước lô kế tiếp.
- Khi đang có lịch (có lô trong 150 ms gần nhất), PollTask không đọc gì, và lệnh đọc cũ còn trong hàng đợi chờ tới
  khi quỹ đạo dừng.

**d. LINK_DIAG trang 4** (52 byte): số lần lệnh phải chờ khoá và thời gian chờ lớn nhất; số lần hết giờ chờ trả
lời, tách lệnh đọc (luôn có trả lời → bất thường) khỏi lệnh điều khiển (tuỳ `Response`); độ trễ trả lời max/trung
bình; **số khung driver tự phát** cùng địa chỉ/mã gần nhất; số nhịp/lệnh đọc/lệnh bỏ dở của lịch.

**e. Công cụ:**
- `linkdiag` in trang 4.
- `soak_link.py`:
  - in dòng "Lập lịch CAN";
  - với firmware ≥ v0.26, **lỗi giao thức CAN trong lần chạy là tiêu chí ĐẠT (== 0)**;
  - "Tự gửi bị tắt" chấm theo phần **tăng thêm** trong lần chạy (v0.25.1 chấm nhầm con số cộng dồn từ lúc khởi động).

## 2. Ảnh hưởng tới chức năng khác

| Chỗ | Thay đổi |
|---|---|
| Lô lệnh quỹ đạo | Không đổi: FC tới 6 driver khác nhau không chờ nhau, FF broadcast không chờ khoá |
| Lệnh liên tiếp tới **cùng** một driver mà driver không trả lời (vd. `Reached`) | Lệnh sau chờ 3–4 ms |
| Lệnh dừng / jog khi driver đang trả lời một lệnh đọc | Chờ tối đa 3–4 ms |
| Homing / park | Không đổi logic; các lệnh đọc khi rảnh vẫn do PollTask gửi, nay có khoá |
| Giao thức PC | Chỉ thêm trang 4; mọi lệnh / trang cũ giữ nguyên |

Rủi ro còn lại, đã biết:
- Thông báo "tới đích" (`9F`) driver gửi muộn sau lệnh chuyển động (Response = `Reached`/`Both`) vẫn không báo
  trước. Trang 4 đếm các khung này ("khung driver tự phát"), trang 3 ghi va chạm nếu có.
- Nếu trả lời tới sau 3–4 ms, nó cũng bị tính là tự phát. Độ trễ trả lời max ở trang 4 cho biết có cần nới
  `ZDT_REPLY_LOCK_MS` không.

## 3. Kiểm tra trên robot (khoảng 6 phút)

| Bước | Lệnh | Đạt khi |
|---|---|---|
| 1 | `pc_tool.py COM5 cancfg` ngay sau khi bật nguồn | `auto_ms=0`, không khớp nào tự gửi |
| 2 | `soak_link.py COM5 --minutes 2 --hold` | KẾT LUẬN ĐẠT; lỗi CAN trong lần chạy = 0; khoảng đọc vị trí max ≤ ~25 ms |
| 3 | `pc_tool.py COM5 linkdiag` khoảng 1 phút sau bước 2 (robot rảnh) | lỗi CAN 0; "hết giờ chờ trả lời: đọc" = 0; ghi lại số khung tự phát |
| 4 | Homing + một phiên MoveIt ngắn, rồi `linkdiag` | lỗi CAN 0; khoảng đọc vị trí max khi chạy quỹ đạo ≤ ~25 ms (v0.24: ≈ 200 ms) |

Gửi lại phần in ra của bước 2–4. Hai dòng "Lập lịch CAN" và "Nhật ký lỗi CAN" là quan trọng nhất.

## 4. Đã kiểm tra ở đây

- `bash firmware/tests/run.sh`: thêm `test_can_sched`, gồm:
  - khoá chờ trả lời / khoảng yên lặng / hết giờ báo đúng một lần / trả lời muộn bị tính là tự phát / quay vòng
    tick / khoá rất cũ;
  - với **mọi dt 1..100 ms** (600 nhịp mỗi dt): khoảng đọc vị trí mỗi khớp ≤ max(20 ms, dt), khoảng đọc cờ đúng
    như thiết kế;
  - biên của danh sách đọc.

  Tất cả đạt với ASan/UBSan.
- Build Debug/Release 0 cảnh báo; `-Wextra -Wshadow -Wundef` 0 cảnh báo trong `App/`; `clang --analyze` 0 phát hiện.
- Stack (Release): CanTxTask 168 B + send_cmd 128 B, trong 1024 B của task; theo dõi được bằng `diag`.
- `robot7dof_bridge`: thêm test trang 4 và soak với MCU giả v0.26. Mọi test đạt, trừ `test_phase2` cần `rclpy`
  (như trước).
- Chưa kiểm chứng được ở đây: hành vi thật của bus (bước 3 ở trên).
