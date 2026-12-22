> **Đã thay bằng v0.28.1** (`CHANGES_v0.28.1.md`): bản này dừng nhầm quỹ đạo khi J7 im lặng lúc đang chạy.

# Firmware v0.28 — bus servo J7 + gripper: không gây treo, không che lỗi treo, tự khôi phục phần MCU làm được

> Các lệnh chạy từ thư mục gốc của repo (`robot7dof/`), trên Windows dùng `py`.

## 0. Hiện tượng (22/12/2026)

Cả hai servo không nhận lệnh trong suốt 10 lượt `pick_place`; LED xanh của J7 sáng đứng, của gripper tắt. Hay gặp; có khi
rất lâu sau tự khỏi, có khi không. **Không ai báo lỗi**: `linkdiag` ghi UART servo 0 lỗi, ROS vẫn báo chạy xong.

**Nguyên nhân gốc chưa được chứng minh** (chưa có `servo-log` / `servo-cfg` lúc treo). Dưới đây tách rõ lỗi đã xác nhận trong
mã và giả thuyết.

## 1. Lỗi đã xác nhận trong mã (chạy nguyên `zl_servo.c` trên bus 1 dây mô phỏng: `tests/test_servo_bus_sim.c`)

| Lỗi | v0.27 | v0.28 |
|---|---|---|
| Khoảng nghỉ của bus trước khung MCU | ngắn nhất 0.15 ms (ngay sau byte cuối của servo) | luôn ≥ 3 ms |
| MCU phát khi servo còn nợ trả lời (servo trả lời > 5 ms, lúc bắt đầu quỹ đạo) | có, gây va chạm | 0 |
| J7 chết: góc J7 báo cho PC | **góc lệnh, giữ mãi** → PC tưởng đã tới đích | số đọc thật cuối cùng |
| Quỹ đạo khi J7 chết | vẫn nhận, vẫn chạy | từ chối; đang chạy thì dừng có điều khiển |
| Gripper chết | bridge báo thành công sau khi hết giờ | báo lỗi, theo vị trí đọc về |
| Mất echo liên tiếp (UART / DMA / dây) | gửi mãi, không làm gì | khởi tạo lại USART2, giãn dần 0.5 → 8 s |
| HAL từ chối phát (trạng thái DMA kẹt) | chỉ trả quyền, có thể hỏng mãi | huỷ rồi phát lại |
| Servo chết: MCU vẫn hỏi mỗi 25 ms và chạy vòng bù | có | thăm dò mỗi 0.5 s |

Rủi ro an toàn của dòng 3–4: khi J7 đứng yên mà PC tưởng nó đã quay, hình dạng tay thật khác hình đã kiểm va chạm.

## 2. Giả thuyết về vì sao servo treo (cần số đo)

1. **MCU phát quá sát / đè lên servo** lúc servo chuyển phát → nhận, làm bộ thu của servo kẹt. v0.28 loại bỏ điều kiện này.
2. **Servo hiểu nhầm UART là PWM**: dòng ZP nhận cả PWM lẫn UART trên một dây (manual, chương 6). v0.28 không để MCU tạo khoảng nghỉ
   0.5–2.5 ms (độ dài xung PWM) trước khung của mình.
3. **Nguồn servo sụt** khi hai servo cùng kéo tải → vi điều khiển trong servo treo. Firmware **không** sửa được.
4. **Một servo treo và giữ dây bus** → servo kia mất liên lạc theo. Firmware không sửa được, nhưng nay phân biệt được (mất echo).

Nếu nguyên nhân là 3 hoặc 4, cách duy nhất để cứu là **cắt nguồn servo rồi cấp lại**: cần MOSFET / công tắc tải cho nguồn servo.

## 3. Hành vi mới cần biết

- Servo sống lại sau khi mất **> 3 s**: không tự chạy về lệnh cũ (có thể có tay người / vật ở đó). Mất ≤ 3 s: tự gửi lại như v0.20.
- `TRAJ_REQUIRE_J7 0` (`app_config.h`) để chạy thử khi không lắp J7.
- `servo-log` có thêm: SERVO CHẾT (kèm MCU còn thấy khung của mình không, cả hai có cùng chết không), KHỞI TẠO LẠI USART2,
  SỐNG LẠI KHÔNG TỰ CHẠY.
- LINK_DIAG trang 6 (72 byte): `linkdiag` in mục "Bus servo" và câu kết luận lỗi ở dây / MCU hay ở phía servo. `soak_link.py` tính
  servo mất liên lạc là KHÔNG ĐẠT.

## 4. Kiểm tra trên robot

1. Nạp v0.28, tắt / bật nguồn servo, `linkdiag --clear`, đợi 1 phút, `linkdiag`: "cả hai servo trả lời bình thường", ghi lại
   "trả lời max".
2. Chạy lặp kịch bản gắp thả, rồi `linkdiag` + `servo-log`. Đạt: mất liên lạc 0 lần ở cả hai servo.
3. **Nếu còn treo: đừng tắt nguồn**, chạy `linkdiag`, `servo-log`, `servo-cfg` và đo điện áp ngay tại chân servo.

Đã kiểm trên máy tính: mô phỏng servo trả lời 0.3–15 ms, servo chết giữa quỹ đạo, sống lại, UART kẹt, dây kẹt; 60 hạt ngẫu nhiên.
**Chưa chạy trên robot.** Khởi tạo lại USART2 bằng HAL mới chỉ được biên dịch, chưa thử trên chip.
