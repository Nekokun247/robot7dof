# v0.4.8 — Homing J1–J6 và giữ gốc bằng CSP

Cấu hình HOME dùng ngay hồ sơ sáu trục từ T19 và firmware cũ. Một phiên duy nhất thực hiện T09, chờ 2 giây, lần lượt bật từng trục, tìm cảm biến, chờ 3 giây, bù, kiểm tra ổn định trong 2 giây và giữ tại gốc. Thứ tự J4 → J6 → J2 → J1 → J3 → J5 lấy từ `HOME_ORDER` của firmware cũ. Các trục đã home giữ gốc trong khi trục tiếp theo chạy. Các trục chưa tới lượt giữ trạng thái disabled.

| Trục | O_Dir | O_Vel (rpm motor) | Dir | Timeout STM32 tối đa (s) | Offset cũ (° motor) | Bù CSP (count) |
|---|---:|---:|---:|---:|---:|---:|
| J1 | 0 | 50 | 1 | 60 | −150 | −21.333 |
| J2 | 1 | 50 | 1 | 60 | +330 | +46.933 |
| J3 | 1 | 50 | 1 | 60 | +280 | +39.822 |
| J4 | 0 | 30 | 1 | 45 | −238,5 | −33.920 |
| J5 | 1 | 15 | 1 | 30 | +89,25 | +12.693 |
| J6 | 1 | 15 | 0 | 30 | −87,75 | +12.480 |

Số count giả định chung 51.200 count/vòng motor theo kết quả J5. Dấu lấy J5 làm chuẩn và áp dụng quy ước chiều đọc của firmware cũ. J6 đảo dấu chuyển đổi vì có cấu hình Dir ngược J5. Phần suy rộng cho các trục còn lại cần đối chiếu trên máy. STM32 kiểm tra Dir, O_Dir, O_Vel, mode tìm cảm biến, phương pháp −4, pin limit, tốc độ, cờ tự home và lỗi driver trước khi bật trục. Nó dùng timeout nhỏ hơn giữa giá trị đang đọc và giới hạn cũ. Với 50 s trên cả sáu driver, timeout thực sẽ là 50/50/50/45/30/30 s. Hồ sơ lưu trong driver giữ nguyên.

HM dùng 0x6060 = 6 và cạnh 0x6040 = 0x000F → 0x001F, với lệnh kích 0x001F gửi qua SDO như log ZDT J4. Sau phát SDO, RPDO giữ bit start trong khi tìm để các lệnh tuần hoàn không xóa bit. Phản hồi có thể đến qua nhiều chu kỳ 10 ms. Phải có ACK, trạng thái HM mới và vị trí gần 0 khi hoàn tất. Trong lúc tìm, giới hạn bước theo tốc độ đọc từ T19 và giới hạn tổng quãng đường theo toàn dải góc khớp cũ. Giới hạn tổng là chặn vượt hành trình thô khi chưa có tọa độ tuyệt đối. Driver vẫn chịu trách nhiệm phát hiện cảm biến.

Bù dùng CSP và đa thức bậc năm 4 giây. Gốc được thiết lập trong RAM STM32 bằng raw count đã ổn định sau bù. Driver tiếp tục giữ đúng target, và `zero_raw` ghi giá trị raw tương ứng với 0° khớp. Phạm vi phiên này kết thúc tại homing và giữ gốc J1–J6. Luồng park riêng, điều khiển J7 và chuyển quyền sang ROS 2 thuộc các phần tích hợp khác.

## Chạy một phiên HOME

Mỗi lần khởi động STM32 nhận một phiên HOME. Nếu cần chạy lại sau khi đã dừng và xác nhận trạng thái driver, khởi động lại bộ điều phối với START tắt.

Dùng preset Release trong thư mục `firmware/CANopen`. Giữ đủ sáu node trên bus và dùng STM32 làm CAN master duy nhất.

```sh
cmake --preset Release -B build/HOME_v048 -DCO_GROUP_BENCH=3
cmake --build build/HOME_v048
python tools/group_test.py COMx --home-mask 63 --confirm-isolated-bench
```

Bật START theo nhắc nhở trong T09, giữ START và kết nối UART trong suốt phiên. Khi thấy `HOME COMPLETE`, các trục sẽ tiếp tục giữ tại 0. Sau khi đã đỡ cơ khí các trục có thể rơi khi mất mô-men, nhấn Ctrl+C để yêu cầu disable. Giữ START đến khi chương trình xác nhận PRE-OP và in PASS. Lỗi trong lúc homing hoặc mất START/UART khiến firmware yêu cầu dừng và disable. Cần phương tiện ngắt độc lập khi thao tác thật vì mất CAN có thể ngăn lệnh dừng đến driver.

Nếu cần chạy riêng J5, thêm `-DCO_HOME_MASK=16` khi cấu hình và dùng `--home-mask 16`. Tất cả sáu node vẫn được đọc và giám sát, chỉ J5 được bật. Bản build thông thường giữ `CO_GROUP_BENCH=0`.

## Xác minh

[Nơi lưu kết quả native](verification/v048_native.log). Mô phỏng dùng hồ sơ thật để xác minh logic, với phản hồi động cơ tổng hợp. Lệnh HM qua SDO, thời gian đáp ứng CAN và độ lặp lại cơ khí cần xác minh trên STM32 và driver thật. Môi trường kiểm thử chưa có toolchain ARM để build/link ELF.
