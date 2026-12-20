# v0.4.7 — Homing và bù offset bằng CSP

## Phạm vi

Bản mặc định giữ khóa chuyển động. Cấu hình riêng `CO_GROUP_BENCH=3` bổ sung một phiên HOME trên bàn thử không tải cho J1–J6. J7, gắp, nhận quỹ đạo ROS 2 và lưu gốc qua reset nằm ngoài phiên này. Sau HOLD khoảng 3 giây, bộ điều khiển **ngắt mô-men**. Cần đỡ cơ khí độc lập, ngắt nguồn độc lập và đủ khoảng trống kể cả khi mất truyền thông. Không chạy với tay máy đang chịu trọng lực.

Theo xác nhận của người vận hành, HM dừng ở cảm biến và cần bù riêng. Trên J5, ±51 200 count ứng với ±360° trục động cơ và chiều dương khớp phù hợp URDF. Góc đầu ra còn phụ thuộc tỷ số truyền. Không suy ra dấu của các trục khác hay chiều tìm cảm biến từ phép đo này.

CSV ZDT gộp theo khung, có số lần và thời điểm cuối. Ví dụ HM J4 có 0x6060 = 6, phương pháp −4 và Controlword 0x000F → 0x001F qua SDO. Firmware phát cạnh này qua RPDO2 đồng bộ và yêu cầu phản hồi TPDO. Phải xác minh cách driver thực thi trên phần cứng. CSV không chứng minh thứ tự từng chu kỳ, thời gian chuyển mode hoặc độ lặp lại. STM32 không có xác nhận cảm biến độc lập trong luồng này.

## Hồ sơ lắp đặt

Trong `App/Src/home_install.c`, `installed_mask=0` và bảng rỗng cố ý chặn HOME. Bit 0 là J1, bit 5 là J6. Chỉ đưa trục đã xác minh vào mask. Mọi trục được chọn đều enable và giữ vị trí trong lúc lần lượt homing. Cả sáu node phải hiện diện, kể cả khi chỉ chọn J5. Phần setup ghi CSP, chu kỳ và target ban đầu cho cả sáu. Controlword của trục ngoài mask luôn bằng 0 trong RPDO.

| Trường RunAxis | Dữ liệu cần xác nhận cho từng trục |
|---|---|
| search_sign, motor_sign | Dấu thay đổi 6064 khi tìm cảm biến và dấu đổi góc motor firmware cũ sang count CANopen, mỗi giá trị ±1 |
| origin_dir, rpm, timeout_ms | Hướng, tốc độ và timeout thực ở 2004h. Kiểm tra cả 6098h, hai tốc độ 6099h và tắt tự homing khi cấp nguồn |
| travel, max_step | Hành trình tối đa từ tư thế xuất phát đã kiểm tra và bước lớn nhất trong 10 ms, đơn vị count. Phải chừa quãng dừng cơ khí |
| offset_lo, offset_hi | Giới hạn count sau khi driver đặt lại 6064 gần 0, bao trùm đường bù và sai số bám |
| follow, settle | Sai số bám và dung sai tại điểm dừng, đơn vị count. Giới hạn phần mềm lần lượt 64 và 4 |

Không dùng dữ liệu tổng hợp trong tests cho máy thật. Không suy ra hành trình an toàn từ giới hạn URDF khi chưa có gốc. Phải kiểm tra vị trí xuất phát và đường đi trước mỗi phiên. T19 ghi nhận 50 000 ms trên cả sáu trục. Giới hạn kế thừa lần lượt là 60 000, 60 000, 60 000, 45 000, 30 000, 30 000 ms. Nếu vẫn giữ cấu hình này, J4–J6 bị chặn. Firmware không ghi đè timeout hay tự nới giới hạn.

## Luồng thực thi

1. Host kiểm tra phiên bản, hồ sơ và mask qua 0x3B trước T09. Sau T09, cần START liên tục và lệnh 0x38 gồm ASCII HOME cùng một byte mask trùng khớp. Chu kỳ giám sát 0x39 gia hạn quyền điều khiển trong 500 ms. Giới hạn toàn phiên điều khiển là 500 s.
2. Seed CSP từ vị trí hiện tại, xác minh các node và giữ đứng yên. Chọn theo thứ tự J4 → J6 → J2 → J1 → J3 → J5, bỏ qua bit tắt. Mỗi 10 ms có sáu RPDO, một SYNC và 12 TPDO. Chuyển mode bằng một SDO khi đã đủ phản hồi ở mốc +6 ms. Cần ACK trước RPDO tiếp theo và mode đúng trong tối đa 10 chu kỳ.
3. HM cần quan sát chuyển động đúng chiều và trạng thái đang tìm trước khi nhận cả hai bit 10, 12 cùng vận tốc 0 và vị trí gần 0. Trường hợp đã ở cảm biến mà không quan sát được chuyển động sẽ bị từ chối. Bước nhảy tọa độ chỉ được miễn kiểm tra bước ở thời điểm báo hoàn tất. Giới hạn phần mềm không thể phát hiện độc lập chuyển động vật lý bị che bởi lần đặt lại tọa độ này.
4. Chờ 300 chu kỳ, chuyển CSP với target tại điểm dừng, kiểm tra 10 chu kỳ rồi bù theo đa thức bậc năm trong 400 chu kỳ. Độ dịch bằng góc motor cũ tính theo 0,01° nhân motor_sign và 51 200/36 000, làm tròn một lần. Sau 200 mẫu ổn định liên tiếp, kiểm tra tính hợp lệ của ánh xạ gốc và ghi zero_raw trong RAM.
5. HOLD 300 chu kỳ theo bộ đếm, disable, xác minh đứng yên và trở về PRE-OP. PASS cần đủ mask homed, đủ cặp TPDO, thời gian SYNC đạt yêu cầu, cả sáu disabled, PRE-OP và kiểm tra UART thành công. Mất START, STOP 0x12, mất lease hoặc lỗi trong chuyển động kích hoạt xử lý lỗi và cố gắng disable. Nếu mất CAN thì không thể bảo đảm dừng bằng lệnh phần mềm.

## Build và xác minh

Dùng thư mục build mới từ firmware/CANopen với toolchain ARM của dự án.

```sh
cmake --preset Release -B build/HOME_v047 -DCO_GROUP_BENCH=3
cmake --build build/HOME_v047
```

Chỉ sau khi thẩm định hồ sơ, có ngắt độc lập và cô lập cơ khí, ví dụ cho mask chỉ J5 là `python tools/group_test.py COMx --home-mask 0x10 --confirm-isolated-bench`. Thay COMx bằng cổng thực. Giữ START theo nhắc nhở đến DONE. Lưu capture_home_v047_*.json. Nếu báo lỗi hoặc mất phản hồi, dùng ngắt độc lập, kiểm tra vị trí và trạng thái driver trước khi thử lại.

Chạy `bash tests/run.sh` cho kiểm thử native. Xem [kết quả](verification/v047_native.log). Mô phỏng không đo jitter trên STM32, không tái tạo tải trọng, cảm biến, quán tính hay xác nhận driver chấp nhận đổi mode khi enable. Chưa build/link ARM, chưa chạy trên phần cứng.
