# Firmware v0.23 — TRAJ_SCALE: chậm lại / dừng ngay TRÊN quỹ đạo đang đệm

Thay đổi so với v0.22 (5 file):

- `App/Inc/app_config.h` (phiên bản 0.23, `TRAJ_SCALE_RAMP_MAX_MS`)
- `App/Inc/pc_link.h`
- `App/Inc/traj.h`
- `App/Src/traj.c`
- `App/Src/pc_link.c`

Mọi lệnh cũ chạy y như v0.22. Hệ số mặc định là 1000 ‰: task traj lấy và phát đúng một điểm mỗi nhịp, giống hệt v0.22.

## Vì sao

MCU giữ sẵn tới 64 điểm (~1.3 s ở 20 ms). Trước v0.23, muốn robot chậm lại hay dừng thì máy tính phải cắt bộ đệm
(`TRAJ_TRIM`) hoặc dừng hẳn (`STOP`). Robot tự hành làm khác: vật lọt vào vùng cảnh báo thì giảm tốc ngay, đường đi
giữ nguyên. `TRAJ_SCALE` làm đúng việc đó với một khung UART: phát chậm lại theo hệ số thời gian, đường đi không đổi,
nên vẫn tránh được vật cản tĩnh như lúc lập.

## Lệnh mới `TRAJ_SCALE` (0x2A)

| Hướng | Nội dung |
|---|---|
| PC → MCU | `u16 permille, u16 ramp_ms` (4 byte), hoặc rỗng = chỉ đọc |
| MCU → PC | `u8 state, u16 r hiện tại ‰, u16 đích ‰, u32 played, u8 fill` (10 byte) |

- `permille`: 0..1000. 1000 = bình thường, 0 = dừng trên đường, bộ đệm giữ nguyên. Gửi lại 1000 để chạy tiếp.
- `ramp_ms`: thời gian đổi cả quãng 0 ↔ 1000 ‰ (0 = tức thì, tối đa 10000). Hệ số r tiến về đích tối đa
  `dt / ramp_ms` mỗi nhịp, nên gia tốc dọc đường bị chặn. Gia tốc thật còn bị trần F1 của driver (chế độ 3) chặn tiếp.
- Chỉ nhận khi quỹ đạo `TRAJ` đang chạy, ngược lại `ERR_PARAM`. `TRAJ_BEGIN` đặt lại 1000 ‰.
- Firmware cũ trả `ERR_UNKNOWN`: máy tính bỏ qua (cách cũ).

## Cách phát

Mỗi nhịp: r tiến về đích theo dốc, chỉ số nguồn tăng r. Khi phần lẻ vượt 1 thì lấy một điểm khỏi bộ đệm. Điểm ra được
nội suy tuyến tính giữa điểm vừa lấy và điểm kế tiếp (chỉ đọc, không lấy).

- `played` đếm số điểm **lấy khỏi bộ đệm** (như v0.22), không đếm số nhịp phát.
- Lệnh gripper của một điểm chỉ phát một lần, đúng lúc lấy điểm đó ra.
- Khi r < 1: đích FB của driver (chế độ 1, 2) là chính điểm ra, không nhìn trước; J7 không đi trước. Robot dừng thật
  sự khi r = 0, không trôi tới điểm xa trong cửa sổ nhìn trước.
- Điểm kế tiếp chưa tới (hoặc vừa bị `TRAJ_TRIM` cắt): giữ nguyên, không lùi về điểm vừa lấy.
- `END` + r = 0 + đích 0: phiên kết thúc (`DONE`), dùng khi chuyển giao kiểu dừng êm sau lệnh dừng trên đường.

## Máy tính dùng thế nào (robot7dof_bridge)

- Topic `/robot/traj_scale` (JSON `{"permille", "ramp_ms"}`) → bridge gửi `TRAJ_SCALE`.
- Chế độ lai `pick_place --online` với `traj_mode: 3` (mặc định, chuyển giao kiểu dừng êm):
  - **Vùng chậm:** vật cản động dự đoán cách robot dưới ngưỡng chuyển giao + 0.30 m thì hệ số giảm tuyến tính tới
    0.7. Thấp nhất 0.7 để thời lượng không vượt `allowed_execution_duration_scaling` 2.0 của MoveIt.
  - **Chuyển giao:** dừng trên đường với dốc `scale_stop_ms` (100 ms), chỉ giữ số điểm còn đi trong phần dốc, rồi
    CBF-QP mở phiên mới.
- `traj_mode: 1` (nối tiếp) không dùng hệ số thời gian: CBF-QP giả định mỗi điểm phát đúng dt.
- Tắt hẳn: `scale_ramp_ms: 0` trong `bridge.yaml`.

## Kiểm tra trước khi dùng trên robot thật

1. `ping` báo 0.23.
2. Chạy một quỹ đạo dài, giữa chừng gửi `{"permille": 0, "ramp_ms": 300}` rồi `{"permille": 1000}`. Kỳ vọng: robot
   chậm dần, dừng trên đường, chạy tiếp tới đúng điểm cuối, `played` cuối bằng số điểm đã gửi.
3. Gửi `{"permille": 0, "ramp_ms": 0}` ở tốc độ cao: driver phải tự phanh theo F1, không mất bước.

Đã kiểm: `gcc -fsyntax-only -Wall -Wextra` (traj.c, pc_link.c) sạch; cùng thuật toán trong MCU giả lập (`sim_link.py`)
đạt kiểm thử dừng trên đường / chạy tiếp / END + 0. **Chưa nạp lên STM32.**
