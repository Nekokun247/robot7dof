# Firmware v0.22 — TRAJ_TRIM: chuyển từ quỹ đạo nạp trước sang điều khiển trực tuyến không dừng

Thay đổi so với v0.21 (5 file):

- `App/Inc/app_config.h` (phiên bản 0.22)
- `App/Inc/pc_link.h`
- `App/Inc/traj.h`
- `App/Src/traj.c`
- `App/Src/pc_link.c`

Mọi lệnh cũ chạy y như v0.21. Lệnh mới chỉ được máy tính gửi ở chế độ lai (`pick_place --online`) khi vật cản động
tới gần trong lúc robot đang chạy quỹ đạo nạp trước.

## Lệnh mới `TRAJ_TRIM` (0x29)

| Hướng | Nội dung |
|---|---|
| PC → MCU | `u16 keep, u8 flags` (3 byte) |
| MCU → PC | `u8 state, u32 next_index, u32 played, u16 số điểm giữ, 7 × i32 điểm cuối giữ lại, 7 × i32 điểm trước đó` (0.01°, 67 byte) |

- Chỉ nhận khi quỹ đạo `TRAJ` đang chạy (FILL / RUN / STARVED), ngược lại `ERR_PARAM`.
- MCU giữ `keep` điểm kế tiếp trong bộ đệm, bỏ phần còn lại. `next_index` lùi về sau điểm cuối giữ lại.
- Phiên **không** bị huỷ, driver không nhận lệnh dừng. Máy tính gửi tiếp `TRAJ_POINTS` từ `next_index` mới.
  Điểm gửi tiếp được kiểm tra nhảy cóc so với điểm cuối giữ lại.
- `flags` bit 0 = END: coi như `TRAJ_END` ngay sau các điểm giữ lại. Robot đi nốt `keep` điểm dọc đường rồi dừng
  (dừng êm, thay cho lệnh dừng ngay).
- Điểm cuối giữ lại và điểm trước nó cho máy tính biết robot sẽ ở đâu, với vận tốc nào, khi bộ đệm còn lại phát hết.
  Từ đó CBF-QP trực tuyến nối tiếp.
- Firmware cũ trả `ERR_UNKNOWN`: máy tính quay về cách cũ (dừng ngay bằng `/robot/stop`).

## Đồng bộ

- `Traj_Trim` chạy trong task pcRx, cùng task với `Traj_Push`, task duy nhất ghi `s_head`. Vì vậy lùi `s_head` ở đây
  không tranh chấp với bên ghi.
- Task traj chỉ lấy điểm trong vùng găng (`pop`), nên không lấy được điểm đã bỏ.
- `window()` / `j7_ahead()` đọc trước không khoá. Trong tối đa một nhịp chúng có thể còn thấy điểm vừa bỏ. Dữ liệu vẫn
  hợp lệ, chỉ làm cửa sổ tốc độ của nhịp đó rộng hơn một chút.

## Giới hạn

- Chế độ 3 (F1/FC): F1 của cả phiên = 1.3 × đỉnh vận tốc quỹ đạo, khớp ít chạy chỉ có trần ~1 °/s. CBF-QP nối tiếp
  trong phiên đó sẽ bị trần này giới hạn. Vì vậy bridge mặc định dùng `flags = END` (dừng êm dọc đường) ở chế độ 3 và
  chỉ nối tiếp không dừng khi quỹ đạo nạp trước chạy chế độ FB (`traj_mode: 1`).
- Đã kiểm tra cú pháp (`gcc -fsyntax-only -Wall -Wextra`) và chạy trên robot ảo (`sim_link.py` có cùng lệnh). Chưa chạy
  trên STM32.

## Kiểm tra trên robot thật

1. Nạp v0.22, `ping` thấy phiên bản 0.22.
2. Đặt `ROBOT7DOF_FORCE_HANDOFF_S=1.0` rồi chạy `pick_place --scene D01_ban_tinh --online`, không cần vật cản.
   Log phải có `>> … dừng êm dọc đường` (chế độ 3) hoặc `>> … nối tiếp` (`traj_mode: 1`), và chu trình XONG.
