# Firmware v0.21 — an toàn cho điều khiển trực tuyến (giai đoạn 3, vật cản động)

Thay đổi so với v0.20 (6 file):

- `App/Inc/app_config.h`
- `App/Inc/pc_link.h`
- `App/Inc/traj.h`
- `App/Src/traj.c`
- `App/Src/pc_link.c`
- `App/Src/app_main.c`

Quỹ đạo cũ (bộ đệm ~1.1 s, `pick_place` không có `--online`) chạy y như v0.20: mỗi `TRAJ_BEGIN` đặt mọi chức năng
mới về TẮT. Máy tính chỉ bật chúng cho phiên trực tuyến bằng lệnh mới `SAFETY_CFG`.

## 1. Lệnh mới `SAFETY_CFG` (0x28)

| Hướng | Nội dung |
|---|---|
| PC → MCU | `u16 wd_ms, u8 vlim_pct, u8 flags` (4 byte), hoặc rỗng = chỉ đọc |
| MCU → PC | `u16 wd_ms, u8 vlim_pct, u8 flags, u32 số lần dừng, u8 lý do cuối, u32 số nhịp SLS kéo chậm` |

- Chỉ nhận khi quỹ đạo `TRAJ` đang chạy (FILL / RUN / STARVED), ngược lại `ERR_PARAM`.
- `wd_ms`: 0 = tắt, hoặc 50..2000 ms.
- `vlim_pct`: 5..100.
- `flags` bit 0 = ONLINE.
- Firmware cũ trả `ERR_UNKNOWN`; `traj_runner.OnlineRunner` bỏ qua và chạy như trước.

## 2. Watchdog liên lạc trong quỹ đạo (dừng có điều khiển)

Đang phát quỹ đạo mà quá `wd_ms` không nhận được khung nào từ máy tính:

- task `traj` bỏ mọi điểm còn chờ trong bộ đệm và coi như `TRAJ_END`;
- đích của driver vẫn là điểm vừa phát, nên driver tự giảm tốc theo gia tốc F1 (chế độ 3) rồi đứng yên;
- tăng bộ đếm số lần dừng, lý do = 1 (mất liên lạc PC).

Đây là dừng loại 2 theo IEC 60204-1 (giảm tốc có điều khiển, giữ nguồn), thực hiện ngay trên MCU, không phụ thuộc
máy tính hay số điểm còn trong bộ đệm. Bridge đặt `wd_ms = 150` cho phiên trực tuyến (`SERVO_WD_MS`).

Khác `PC_WATCHDOG_MS` cũ: watchdog cũ dừng mọi khớp bằng `Robot_Stop` và áp dụng cả lúc đứng yên, nên vẫn để tắt.

## 3. Giới hạn tốc độ an toàn trên MCU (SLS)

- Khi `vlim_pct < 100` hoặc cờ ONLINE bật, mỗi nhịp `dt` mỗi khớp chỉ được đi tối đa `vlim_pct % × vmax × dt` so
  với điểm đã gửi trước.
- Điểm nhanh hơn bị kéo chậm lại: robot tụt sau quỹ đạo chứ không nhảy, và không vượt tốc độ cho phép dù máy tính
  gửi điểm sai.
- Bridge đặt `vlim_pct` theo tầng giám sát SSM khi có NGƯỜI trong tầm: giảm tốc → tỉ lệ `v_cho_phép / 0.5 m/s`, dừng
  bảo vệ → 5 %.
- Với vật cản thường, bridge giữ 100 %, để robot còn đủ tốc độ lùi tránh.

## 4. Đọc vị trí dày hơn trong phiên trực tuyến

`ZDT_POLL_PERIOD_ONLINE_MS = 30`: đọc vị trí mỗi khớp sau 30 ms thay cho 200 ms khi stream.

Ước lượng tải bus CAN 500 kbps:

- điểm 10 ms: ~35 %;
- đọc vị trí 30 ms: ~10 %;
- còn dư ~55 %.

Cần đo lại trên robot thật: `pc_tool.py COMx diag`, đếm lỗi gửi CAN.

## Kiểm chứng

- **Biên dịch thử:** `gcc -fsyntax-only -Wall -Wextra` cho `traj.c` và `pc_link.c`, dùng header giả của HAL và
  FreeRTOS. Không có cảnh báo. `app_main.c` chỉ đổi một dòng.
- **Robot ảo (`sim_link.py`)** cài cùng hai chức năng, có kiểm thử trong `robot7dof_bridge/test/test_online.py`:
  - `test_sim_mcu_link_watchdog_halts_trajectory`;
  - `test_sim_mcu_safety_limited_speed`.

**Chưa kiểm trên STM32 thật.** Cần chạy:

1. Nạp firmware, `pc_tool.py COMx ping` → báo v0.21.
2. `pick_place --online` không vật cản. Đạt khi:
   - `TRAJ_STATUS` không có `underruns`, `late`;
   - không có lỗi gửi CAN.
3. Thử watchdog: rút cáp USB khi robot đang chạy trực tuyến. Đạt khi robot dừng êm trong khoảng 0.15 s cộng quãng
   giảm tốc, và `SAFETY_CFG` đọc lại báo `halts = 1, reason = 1`.
