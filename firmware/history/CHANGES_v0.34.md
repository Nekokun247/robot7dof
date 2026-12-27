# v0.34: STOP hãm êm

**Lý do:** robot 24/12 (v0.33) dừng đúng nhưng quá gắt với khung in PETG. STOP cũ là lệnh `FE`: driver dừng tức thì, không có dốc giảm tốc.
Ba lần đo: robot đứng sau 20 - 40 ms, tức hãm cỡ 1000 °/s² (ước tính), trong khi quỹ đạo bình thường không quá 120 °/s².

## Cách dừng mới

1. Nhận STOP, MCU huỷ quỹ đạo ngay như cũ: không điểm nào được gửi thêm.
2. MCU biết đường và tốc độ của từng khớp ở đúng lúc đó, nên gửi một lệnh `FD` có gia tốc giới hạn cho cả 6 khớp, chạy cùng lúc bằng `FF`.
   Mọi khớp dừng cùng lúc, tay đi tiếp gần đúng hướng đang chạy. J7 được giảm nửa tốc độ rồi đứng.
3. Hết thời gian hãm + 0.1 s, MCU luôn gửi `FE` để chốt. Lỡ một driver không nhận được lệnh hãm thì nó vẫn dừng ở bước này.

| | v0.33 | v0.34 |
|---|---|---|
| Hãm lớn nhất | cỡ 1000 °/s² (ước tính) | 120 °/s² (J5, J6: 180) |
| Thời gian tới lúc đứng | 0.02 - 0.04 s | 0.15 - 0.5 s |
| Đi thêm sau STOP, khớp đang chạy 16 / 25 °/s | 0.45° / - | khoảng 1.5° / 3.4° |
| Đầu công cụ đi thêm khi đang chạy 0.2 m/s | vài mm | khoảng 20 mm |

120 °/s² là gia tốc driver mà chế độ trực tuyến đang dùng hằng ngày trên robot này. Chỉnh ở `ROBOT_STOP_DPS2` (`app_config.h`):
lớn hơn = dừng nhanh hơn, gắt hơn; 0 = dừng tức thì như cũ.

**Đánh đổi:** robot đi thêm một quãng trước khi đứng, cả với `/robot/halt` của tầng giám sát vật cản. Quãng này vẫn khớp với giả định
`a_stop = 1.0 m/s²` của mô hình khoảng cách an toàn (120 °/s² ở tầm với 0.5 m là 1.05 m/s²); tầm với ngắn hơn thì hãm chậm hơn giả định.
Khi có người bị kẹp hoặc nguy hiểm thật: ngắt nguồn, đừng trông vào STOP phần mềm.

## Vẫn dừng tức thì (FE)

- Driver mất nguồn giữa chừng: toạ độ của nó không còn tin được, không thể ra lệnh vị trí.
- STOP giữa chuỗi homing / về 0, và trước khi nhảy vào bootloader.
- STOP từng khớp riêng; hai lệnh MOVE nối nhau khi robot chưa đứng; hàng đợi CAN đầy.

## Đang hãm thì sao

- Lệnh chuyển động mới bị từ chối `ERR_BUSY` với lý do "đang hãm sau STOP". Bridge tự chờ và gửi lại, không cần làm gì.
- STOP gửi lặp lại không làm robot khựng. Bridge vốn gửi 2 - 3 lệnh STOP cho một lần bấm.

## File thay đổi

| File | Thay đổi |
|---|---|
| `App/Inc/stop_plan.h` (mới) | Phép tính thời gian hãm, đích hãm |
| `App/Src/robot.c`, `robot.h` | Hãm êm, chốt bằng FE, `Robot_StopNow()` cho các trường hợp trên |
| `App/Src/traj.c` | Báo điểm và tốc độ của từng nhịp cho lớp robot |
| `motion_gate.h`, `motion.c`, `pc_link.c`, `app_config.h` | Lý do từ chối mới, thông số `ROBOT_STOP_*` |
| `pc_tool.py`, `stop_online.py`, `bridge_node.py`, `robot_const.py` | Hiện lý do mới; `stop_online` in mức hãm và "êm" / "GẮT"; bridge v0.34.0 |
| `test_stop_hold.py` | Sửa bộ giả lập cho khớp phần phát đường dự tính của commit 96fb896 (chỉ là test) |

## Kiểm chứng (máy tính, chưa chạy trên robot)

- 100 lần STOP ở thời điểm ngẫu nhiên trong quỹ đạo 10 và 20 ms: hãm lớn nhất 121 °/s², không quay đầu quá 0.1°, không trôi sau khi chốt.
- 60 lần STOP giữa lệnh MOVE; STOP lúc hụt điểm, hàng đợi CAN đầy, driver mất nguồn trong lúc hãm, homing trong lúc hãm.
- Ngoài các đoạn có STOP, 45 673 khung CAN và 349 lệnh servo **trùng từng byte** với v0.32.

**Chưa kiểm được trên máy tính:** driver thật chuyển từ `FC` sang `FD` khi đang chạy có êm không. Manual mục 5.1.3 nói là êm; robot mới trả lời được.
