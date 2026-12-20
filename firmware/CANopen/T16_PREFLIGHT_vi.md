# Robot_CANopen v0.3.7 · T16 kiểm tra trước homing

**Trạng thái LOCKED.** T16 chỉ đọc J1–J6, mỗi lần khởi động cho phép một lượt T16. J7 và tay gắp dùng giao tiếp riêng, ngoài phạm vi bài này. Không cần chạy lại T14/T15/T15A, đổi S_PosTDP hoặc di chuyển trục. Không có lệnh homing thật trong T16.

## Cách chạy một lượt

Dùng CMake, Ninja và GNU Arm Embedded Toolchain như bản trước. Từ thư mục chứa CMakeLists.txt, tạo thư mục build riêng.

```powershell
cmake --preset Release -B build/T16 -DCO_HOME_AUDIT=ON -DCO_PDO_PROBE=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
cmake --build build/T16
```

Chỉ dùng ảnh build/T16/Robot_CANopen.elf sau khi build thành công. Giữ cơ cấu được đỡ độc lập, các driver ở PRE-OP, Switch On Disabled, START nhả, robot đứng yên. Dừng nếu có trục đang chịu tải có thể rơi, có bộ điều khiển khác trên bus hoặc chưa xác định trạng thái driver. Sau khi khởi động mới, chạy lệnh dưới đây với Python có pyserial. Thay COM5 bằng cổng thực tế.

```powershell
py tools/group_test.py COM5 --t16-preflight
```

Tệp capture_t16_v037_*.json được tạo trong thư mục chạy lệnh. Chỉ xem kết quả thu thập là đạt khi result là PASS và acquisition_complete là true. Xem home_summary từng trục, timeout_conflicts và t14_changed_nodes. Các trường motion_authorized, homing_ready và mapping_confirmed luôn false trong kết quả T16. Không tự động áp dụng thông số hoặc cho phép chạy khi PASS.

Khi FAIL, giữ nguyên log. Xem reason, home_audit, home_verified nếu có, cùng home_rows. node đánh số từ 1, object từ 0. Lỗi UART trước khi có phản hồi có thể chỉ có last_rpc. Trạng thái HA_FAIL được chốt cho đến lần khởi động mới. Công cụ không tự thử lại.

## Căn cứ và phần còn thiếu

- T14 v0.3.5 ngày 20/12/2026 có 216 phản hồi. Driver đặt 50 s trên cả sáu trục. Giới hạn cũ lần lượt là 60, 60, 60, 45, 30, 30 s. J4–J6 chưa đáp ứng. Giữ nguyên giới hạn, không ghi 0x2004:5.
- T15A v0.3.6a dừng ở J1 chiều âm, slot 10, 0x606C bằng 1 raw. Giữ ngưỡng vận tốc bằng 0. Chưa có bằng chứng phân biệt chuyển động dư với nhiễu. Bước dương có Δ6063 = −201890 và Δ6064 = +157726. Độ lớn tỷ số gần 1,28 và hai dấu ngược nhau. Không ngoại suy sang trục khác.
- Theo EDS, 0x2003:7 là serialParams_S_PosTDP kiểu UNSIGNED8. Manual X42S V1.1.0 mô tả độ phân giải lệnh X. Chưa đủ căn cứ suy ra đơn vị hoặc chiều của 0x6064 hay 0x607A. T16 lưu giá trị thô. So sánh cửa sổ 0x6067 với 0x2002:0B chỉ là kiểm tra chéo với giả thuyết 51200, dung sai một count. Giá trị 0 cho kết quả chưa biết.
- Chưa xác minh chức năng thực của method −4, cực tính công tắc, giới hạn tìm gốc, hành lang offset, đường dừng và dấu/scale CANopen. Không ánh xạ bit riêng của hãng sang điều kiện hoàn tất homing. Không sử dụng 0x6063 thay 0x6064.

## Thay đổi kỹ thuật

Gói UART 0x3F nhận T16! trên firmware 0.3.7. Báo cáo lúc IDLE dùng ABI 1, sau khi bắt đầu T16 dùng ABI 3. T14/T15 giữ ABI 1, T15A giữ ABI 2. Bốn slot 3–6 của T14 (identity bằng 0 trên log cũ) chuyển thành 0x2003:7, 0x6063, 0x6067 và 0x2002:0B. Vì không đọc định danh, so sánh cấu hình theo node ID không xác nhận được việc thay driver.

36 mục × 6 node, cách nhau tối thiểu 20 ms, lần lượt từng yêu cầu SDO upload 0x40. Tối thiểu 4,30 s từ lần gửi đầu đến lần gửi cuối. Timeout từng SDO 100 ms, toàn lượt 15 s. PC đọc 30 trang, tối đa 76 byte dữ liệu mỗi trang, kiểm tra trạng thái rồi đối chiếu lại báo cáo cuối để bắt reset hoặc mất điều kiện trong lúc tải. Không đổi UART 460800, DMA, chu kỳ SYNC, PDO, gói ROS hay các ngưỡng T13. T16 không phát SYNC. Các mẫu đầu và cuối không chứng minh robot đứng yên ở mọi thời điểm giữa hai mẫu.

Lõi home_sequence giữ J4 → J6 → J2 → J1 → J3 → J5. Offset dùng centidegree trục motor, không nhân hộp số. Tọa độ khớp q dùng centidegree trước offset DH, gốc phần mềm tại HOLD đã xác minh. Công thức và bảng giới hạn nằm trong HOME_COORDINATES.md và HOME_CSP_SESSION.md. Kiểm tra mới chặn offset quá nhỏ hoặc lớn hơn hành lang trước khi bắt đầu, chặn ra ngoài hành lang khi chờ ổn định và giữ trục, chặn phản hồi vượt hai đầu đoạn offset quá dung sai, loại ACK không có lệnh. Các kiểm tra đoạn offset không đảm bảo chuyển động đơn điệu bên trong đoạn. Lõi này vẫn độc lập với đường phát lệnh drive.

## Kiểm chứng

Chạy bash tests/run.sh từ thư mục gốc trên Linux có GCC, ASan, UBSan và Python 3. tests/t14_raw.json chứa các giá trị thô từ capture_t14_v035_20261220_004722.json. Bài test thay bốn slot mỗi trục bằng dữ liệu tổng hợp, chạy bộ quét C, chuyển báo cáo và trang thực của bộ quét sang mô phỏng UART cho Python. Giá trị S_PosTDP in trong test không phải số đo trên robot. Các ca lỗi gồm sai phiên bản, báo cáo nhầm phiên, timeout, reset, START, ABI sai, SDO abort, sai độ rộng và lệch vị trí. Kiểm tra chuyển đổi hai chiều quét toàn bộ q theo bước 0,01° cho hai giả thuyết dấu, dùng 51200 giả lập. Các thử nghiệm không xác nhận tỉ lệ vật lý, độ trễ thực hoặc khả năng dừng của cơ cấu.
