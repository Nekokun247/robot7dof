# Robot_CANopen v0.4.8 — STM32G474VET6

[v0.4.8 — Homing sáu trục theo trình tự cũ, bù offset và giữ gốc bằng CSP.](HOME_v048_vi.md)

[v0.4.7 — Homing và bù offset bằng CSP trên bàn thử, mặc định khóa.](HOME_v047_vi.md)

[v0.4.6 — Hồ sơ commissioning từng trục và điều kiện homing, vẫn khóa chuyển động (T23).](COMMISSIONING_v046_vi.md)

[v0.4.5 — T22 cửa sổ feedback raw khi driver disabled, chưa cấp quyền motion.](FEEDBACK_v045_vi.md)

[v0.4.4 — T21 thu thập feedback chỉ đọc trong PRE-OP; chuyển động vẫn LOCKED.](FEEDBACK_v044_vi.md)

[v0.4.3 — Đo đặc tính feedback disabled (T20C), giữ T20 nghiêm ngặt, chuyển động vẫn LOCKED.](FEEDBACK_v043_vi.md)

[ v0.4.2 — Runtime khóa chuyển động, kiểm kê T09 và chẩn đoán lỗi đầu tiên của T20.](RUNTIME_v042_vi.md)

[T20 kiểm tra PDO và SDO trên CAN thật](T20_HOME_WIRE_vi.md) chuyển NMT, phát SYNC và RPDO với Controlword bằng 0. Chuyển động vẫn khóa.

[T19 mô phỏng trên STM32](T19_HOME_SHADOW_vi.md) sử dụng cấu hình đọc từ sáu driver. Chuyển động vẫn LOCKED.

[T18 kiểm tra giao tiếp CANopen](T18_TRANSPORT_vi.md) gồm một lượt đọc trên STM32 và mô phỏng riêng trên máy tính. Chuyển động vẫn LOCKED.

Xem [Hợp đồng tương thích ROS 2 và tiêu chí nghiệm thu](ROS2_COMPATIBILITY.md) để biết các phần cần hoàn thiện và kiểm thử hồi quy offline. Bổ sung này không yêu cầu nạp lại firmware.

> **Bản Việt hóa README.** Giữ nguyên tên lệnh, cờ cấu hình, tên biến/trạng thái, mã lỗi, giá trị số và điều kiện an toàn để đối chiếu với mã nguồn. **LOCKED** = khóa không cho chuyển động; **PRE-OP** = Pre-operational; **PASS/FAIL** = đạt/không đạt; **HOLD** = giữ vị trí.


## v0.3.5 — Kiểm chứng Homing và quản lý phiên CSP sáu khớp

T13 v0.3.4a PASS trên STM32, 900/900 điểm, reference hash 3766415542,
1000 chu kỳ 10 ms. Không thay đổi UART/CAN/PDO/SYNC đã kiểm chứng.
Bổ sung lõi trạng thái CSP với kiểm tra đủ sáu khớp, mốc tọa độ và
seed đã xác nhận, enable/hold/STOP/OFF và fault lock. Lõi chưa nối
với điều khiển drive thực. T14 đọc 216 tham số từ driver lắp trên
robot, không ghi SDO, không chạy motor, không đổi NMT.
Không mặc định mã Homing CANopen hay gốc tọa độ.
Xem [HOME_CSP_SESSION.md](HOME_CSP_SESSION.md) để build và chạy T14 một lần.

## v0.3.4a — Bản vá chẩn đoán lỗi SYNC cuối T13

Log T13 v0.3.4: 900/900 điểm, hash 3029160592, 999 tick shadow,
1000 SYNC phát, chu kỳ SOF cuối 10114 µs (>10100 µs).
Giữ nguyên ngưỡng 9900..10100 µs, pha SYNC +2200 µs,
guard 500 µs, compare late 50 µs, lõi CSP, mapping PDO và
UART. Chưa đủ căn cứ quy lỗi cho MCU hoặc thay đổi pha phát.
Bản vá bổ sung trace 48 sự kiện T13-only, chốt lỗi đầu tiên,
thu báo cáo terminal và PRE-OP, model, UART ngay cả khi shadow FAIL.
Đọc [T13_TIMING.md](T13_TIMING.md) trước khi chạy lại.
Đây là bản vá chẩn đoán và phục hồi báo cáo, không khẳng định
đã loại bỏ jitter vật lý trên bus. Không mở khóa chuyển động.

## v0.3.4 — Lõi tham chiếu CSP 100 Hz và ánh xạ tọa độ

- T12 v0.3.3 đã PASS 3/3 trên thiết bị; không sửa PDO mapping, SYNC,
  UART DMA, cấu trúc gói quỹ đạo cũ hay mã ROS 2 bridge.
- Lõi `csp_reference` xử lý sáu trục đồng thời, chuyển cdeg sang raw
  bằng hệ số hữu tỉ có dấu và mốc đo độc lập. Kiểm tra giới hạn, delta
  và gia tốc từng 10 ms, dự trữ quãng dừng, tính mới của feedback và
  trạng thái CSP. Toàn bộ điểm được chấp nhận hoặc từ chối cùng lúc.
- END giữ nguyên đích; STOP/thiếu điểm thực hiện giảm delta có giới hạn
  tới HOLD. OFF_PENDING khác OFF; FAULT được chốt. Đây là mô hình
  tham chiếu, **chưa điều khiển mô-men hay drive thực**.
- T13 là tùy chọn kiểm chứng model với feedback và hệ số **giả lập**,
  trên transport disabled của T12. Không thay đổi RPDO target/Controlword,
  không chạy J7/gripper. Mặc định LOCKED.

Chi tiết điều kiện hiệu chuẩn và T13 xem [CSP_REFERENCE.md](CSP_REFERENCE.md).
Không cần lặp lại T12; chỉ chạy T13 nếu có điều kiện disabled an toàn như T12.

## v0.3.3 — T12 truyền quỹ đạo UART song song CANopen 100 Hz (shadow)

Bản dựng mặc định vẫn LOCKED. T12 là bản dựng riêng, dựa trên T10 đã PASS:
bộ đệm vòng 64 điểm nhận dữ liệu 7 khớp và gripper theo định dạng legacy,
tiêu thụ 900 điểm giả lập trong 1000 epoch PDO 10 ms hoàn chỉnh. Kiểm tra
thứ tự, số điểm, giá trị giới hạn góc legacy, dữ liệu trùng, tràn bộ đệm,
thiếu điểm, hash chính xác trên byte đã tiêu thụ. Thời gian nguồn 10..100 ms
theo bội số 10, không nội suy hay chuyển đổi sang lệnh motor trong bản này.

**T12 không điều khiển chuyển động:** không bật mô-men, không gửi vị trí
quỹ đạo thử đến driver, không phát lệnh J7/gripper. RPDO vẫn dùng vị trí
raw đo ban đầu của T09 và controlword 0 như T10. Trạng thái DONE của shadow
chỉ là tiêu thụ dữ liệu, tuyệt đối không phải robot hoàn thành quỹ đạo.
Đây chưa phải xác nhận điều khiển đa trục có mô-men.

Chỉ chạy nếu đáp ứng điều kiện của T10: một CAN master, các khớp đứng yên
và có hỗ trợ cơ khí độc lập với mô-men giữ, drive disabled, bộ ngắt nguồn
độc lập, START nhả. Không chạy nếu không xác nhận được. Không cần tháo
động cơ nếu cấu hình hiện tại đã đáp ứng điều kiện này.

```powershell
cmake --preset Release -B build/T12 -DCO_PDO_PROBE=ON -DCO_TRAJ_SHADOW=ON -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
cmake --build build/T12
# Nạp build/T12/Robot_CANopen.elf, khởi động mới
py tools/group_test.py COM5 --t12-shadow
```

T12 đã bao gồm T09 và các tiêu chí thời gian/độ toàn vẹn T10; không cần
chạy lại T10 trước. Gửi `capture_t12_v033_*.json` sau một lần chạy đầu.
Nếu FAIL, gửi JSON để chẩn đoán, không tự động chạy lại. PASS yêu cầu 900
điểm nhận và tiêu thụ, 1000 epoch shadow, 100 epoch sau hoàn tất, hash
FNV-1a khớp, không lỗi shadow, đỉnh bộ đệm 60 và toàn bộ cổng T10 PASS.
Timeout lease 500 ms vẫn do 0x39 gia hạn, không do lệnh quỹ đạo gia hạn.
Không chạy ROS 2 thật với bản này; bridge legacy vẫn chặn CO01.

## v0.3.2b — sửa DMA RX vòng trên STM32

Hai bản ghi T10 dùng host v0.3.2a cùng dừng ở T09, chu kỳ 1010, với
`Unexpected UART response`, bộ đếm CRC/mất gói bằng 0 và chưa có SYNC.
HAL STM32G4 trong repo có thể báo TC rồi IDLE cùng vị trí cuối buffer.
Con trỏ cũ bị đặt về 0 sau TC, khiến callback lặp lại chép lại toàn bộ
buffer DMA. Bản vá giữ vị trí cuối buffer, tránh lỗi lặp dữ liệu trên
USART1 và USART2. Nhật ký cũ chưa có nội dung phản hồi sai nên chưa
thể khẳng định đây chính là nguyên nhân vật lý của hai lượt FAIL.
Host vẫn từ chối phản hồi cũ và nay ghi thêm lệnh/SEQ mong đợi, dữ liệu
nhận, số RPC và tổng byte đã truyền.

**Cần build và nạp lại firmware v0.3.2b**. Cả host và STM32 báo 0.3.2b.
Giữ nguyên timing CANopen, controlword, giới hạn chuyển động và chân
phần cứng. Giữ quy trình đồng bộ UART v0.3.2a. Chạy lại T10 với cấu hình
bên dưới, lưu tệp `capture_pdo_v032b_*.json`.

## v0.3.2a — bản vá khởi tạo UART phía PC

Trong bản vá host-only v0.3.2a trước đây, firmware STM32 giữ nguyên **0.3.2**. Khi đó chỉ cần cập nhật script
`tools/group_test.py`, không cần build hay nạp lại firmware hoặc thay đổi
phần cứng.

Trước lệnh đầu tiên, script nhận telemetry thụ động và yêu cầu 100 mẫu
hợp lệ liên tiếp (khoảng 1 giây), với thời hạn tối đa 5 giây. CRC sai hoặc
byte bị loại bỏ trước khung telemetry hợp lệ đầu tiên được ghi riêng
trong `uart_startup`. Sau khi đã đồng bộ, mọi lỗi CRC, byte bị loại bỏ,
thiếu/trùng mẫu hoặc gián đoạn số thứ tự đều làm phép thử FAIL.
Bộ đệm và số thứ tự được duy trì xuyên suốt phiên chạy; không xóa bộ đệm
hoặc tự thử lại để che lỗi.

- `host_version`: 0.3.2a; `version`: phiên bản STM32 (thông thường 0.3.2).
- `uart_startup`: số lỗi lúc bắt đầu nhận, thông tin mẫu đầu/cuối và
  `qualified` xác nhận đã đủ chuỗi mẫu hợp lệ.
- `uart`: bộ đếm từ lệnh đầu tiên đến cuối phép thử; tất cả bộ đếm lỗi
  phải bằng 0 để PASS. `first_crc` ghi lệnh đang chờ khi phát hiện CRC sai.
- `mcu_uart_before` / `mcu_uart_after`: chẩn đoán UART phía MCU qua lệnh
  0x07 trước T09 và sau khi hoàn thành; lỗi khác 0 khiến phép thử FAIL.
- Khi có lỗi UART sau đồng bộ, script dừng truy vấn. Cơ chế timeout MCU
  vẫn giữ nguyên. Với thử nghiệm có cấp mô-men, phải dùng ngắt nguồn
  độc lập theo các điều kiện bên dưới.

CRC phát sinh lúc bắt đầu nhận chỉ cho biết có ứng viên khung không hợp lệ;
chưa xác định được nguyên nhân vật lý. Bản vá không sửa nhiễu UART phần cứng.

Chạy T10 bằng lệnh cũ và lưu các tệp `capture_pdo_v032a_*.json`.

## T11 — kiểm định sáu bộ truyền động có cấp nguồn trên bàn thử

Bản dựng mặc định luôn ở trạng thái **LOCKED**. T11A và T11B là hai ảnh firmware riêng, phải chủ động bật khi dựng. Không có thực thi quỹ đạo ROS, homing, điều khiển J7 hay kẹp gắp. T11 ngắt mô-men khi kết thúc. **Không chạy trên cánh tay đã lắp ráp hoặc các khớp chịu tải trọng lực.** Chỉ dùng sáu động cơ không tải, được cố định chắc chắn, cách ly cơ khí, có bộ ngắt nguồn độc lập và chỉ một CAN master. Nếu không đáp ứng, không bật T11. Chỉ dùng T09/T10 đúng các điều kiện được nêu. Không cần đi lại dây hay thay đổi PB12.

Trước tiên chạy lại T10 trên v0.3.2b khi START đang nhả. Xử lý mọi lỗi UART sau đồng bộ, lỗi UART phía MCU hoặc lỗi timing trước khi thử có cấp nguồn.

Mỗi lượt chạy có cấp nguồn phải bắt đầu sau một lần khởi động mới, với các drive đang disable và ở PRE-OP. Giữ START ở trạng thái nhả cho đến khi script yêu cầu trong T09. Giữ PB12 ở mức LOW liên tục cho đến PASS. Sau khi quét thành công, script tự động yêu cầu bài thử có cấp nguồn đã chọn. Khi có lỗi, hành vi bất thường hoặc mất kết nối máy chủ, **ngắt nguồn độc lập ngay lập tức**. Không chờ chẩn đoán UART và không mặc định PRE-OP sẽ loại bỏ mô-men.

Build/flash T11A, sau đó chạy:

```bash
cmake --preset Release -B build/T11A -DCO_GROUP_BENCH=1 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_PDO_PROBE=OFF -DCO_TRAJ_RX=OFF
cmake --build build/T11A
# Flash build/T11A/Robot_CANopen.elf: giữ cả sáu ở vị trí đã đo.
py tools/group_test.py COM5 --t11-hold --confirm-isolated-bench
```

Kiểm tra JSON T11A trước khi cân nhắc T11B. Chỉ tiếp tục khi thao tác HOLD và nhả được lặp lại ổn định cho mọi động cơ. Kiểm tra dấu và hành trình giá trị thô của từng node. Bài thử dùng mức cố định **-256 encoder counts/động cơ**, không phải góc khớp.

Chỉ sau khi T11A đạt điều kiện mới xét T11B, từ lần boot mới:

```bash
cmake --preset Release -B build/T11B -DCO_GROUP_BENCH=2 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_PDO_PROBE=OFF -DCO_TRAJ_RX=OFF
cmake --build build/T11B
# Flash build/T11B/Robot_CANopen.elf. Mỗi lượt phải boot mới.
py tools/group_test.py COM5 --t11-move --confirm-isolated-bench
# Thử STOP riêng (tùy chọn): dừng sớm, không về gốc.
py tools/group_test.py COM5 --t11-move --stop-test --confirm-isolated-bench
```

### Thời gian, tiêu chí chấp nhận và xử lý lỗi

- T09 xác nhận 216 đối tượng và 1200 lần đọc. T11 yêu cầu độ trôi ≤4 counts, START được giữ ≥1 s, kết quả quét mới (<500 ms sau hoàn thành), và bộ đếm CRC nhận của MCU không tăng. Lệnh `0x38` yêu cầu token tương ứng T11A/T11B.
- Mỗi drive thực hiện 11 giao dịch SDO, gồm cấu hình CSP, chu kỳ 10 ms, vận tốc bằng 0, seed và xác minh trạng thái. Các thiết lập này **không được khôi phục**. Sau NMT Operational có 10 chu kỳ ở trạng thái disabled trước chuỗi controlword `6, 7, 15`. Mỗi chuyển trạng thái chờ statusword của cả sáu drive, tối đa 10 chu kỳ.
- Lịch và các cổng kiểm tra thời gian T10 được áp dụng tại 100 Hz. Loại truyền RPDO 255 cho phép áp dụng bất đồng bộ. Gửi sáu khung trước một SYNC **không đảm bảo** các động cơ tác động đồng thời. Một burst bị gián đoạn có thể đã tác động đến một số động cơ.
- T11A giữ trong 300 tick. T11B giữ 200 tick, chạy hành trình khứ hồi quintic T08 dài 1324 tick rồi giữ thêm 300 tick. STOP (`0x12`) khi đang chuyển động dùng thao tác hãm T08 và sau đó giữ 100 tick. Quy trình tắt thông thường dùng `7, 6, 0`, rồi quan sát 50 tick, trong đó ít nhất 10 tick cuối ổn định.
- Poll `0x39` để gia hạn lease 500 ms; `0x3B` đọc báo cáo drive 86 byte nhưng không gia hạn. Xem bố cục trong `tools/group_test.py`. Trường phase của telemetry cũ **không phải** trạng thái T11. Kiểm tra `probe.error`, `fault_id`, `drive.fault_stage`, `node/step` (thiết lập SDO), `held/moved`, và độ lệch cực đại khi bám, giữ và nhả của từng trục, theo raw counts.
- Lỗi sẽ ngăn các burst tiếp theo đã lên lịch. Firmware cố ghi `6040=0` cho từng node, đọc `6041` và yêu cầu PRE-OP. Các mask ACK/disabled khi có lỗi chỉ phản ánh phản hồi, **không chứng minh mô-men đã mất**. Bus bị treo, reset hoặc mất nguồn có thể cản trở phục hồi. Không xem STOP bằng phần mềm hoặc lease là chức năng an toàn độc lập. Không tự động thử lại.
- PASS đòi hỏi phản hồi cặp đầy đủ, đáp ứng giới hạn thời gian T10, disabled mask `0x3F`, PRE-OP mới xác nhận, telemetry sạch và số đếm đúng bài thử. Chạy `sh tests/run.sh` để thử nghiệm native. Các bài này không xác nhận timing vật lý, độ toàn vẹn điện, giới hạn cơ khí hay hành vi watchdog khi MCU reset.

## T10 — đo thời gian PDO/SYNC thực tế khi drive bị vô hiệu hóa

Bản dựng mặc định là LOCKED; T10 là bản dựng riêng cần chủ động bật. Script trước hết chạy T09 trong cùng lần khởi động. Chỉ khi quét và read probe thành công, còn mới, mới được gửi lệnh T10 trong 500 ms. Dùng một CAN master, đúng sáu drive đã commissioning, bộ ngắt nguồn độc lập và các trục đứng yên, được cơ khí đỡ, drive đã disabled. Để START nhả. NMT Operational cho phép xử lý PDO. Bài thử gửi target thực bằng giá trị đọc raw mới nhất của T09 và controlword `0` (disable voltage). **Không dựa vào mô-men giữ trong thử nghiệm này.** Không có ghi SDO, enable, đổi mode, target tùy ý từ host hoặc lệnh tới bus servo ZL.

Lệnh build và chạy T10 (flash `build/T10/Robot_CANopen.elf` trước):

```bash
cmake --preset Release -B build/T10 -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_PDO_PROBE=ON -DCO_TRAJ_RX=OFF
cmake --build build/T10
py tools/group_test.py COM5 --t10-disabled
```

Mỗi lần khởi động chỉ chạy một lượt. Dự kiến khoảng 30 s. Lưu `capture_pdo_v032b_*.json`. Lệnh `0x38` với chuỗi ASCII `T10` khởi động targeted NMT cho node 1..6. Heartbeat mới từ từng node xác nhận Operational. Lệnh `0x39` đọc snapshot 80 byte và gia hạn lease 500 ms. Ngừng poll khi UART lỗi. MCU cố chuyển từng node về PRE-OP khi kết thúc, lỗi hoặc lease hết hạn. Thiếu cờ restored hoặc capture bị ngắt nghĩa là chưa xác nhận phục hồi. Kiểm tra trạng thái toàn bộ drive trước lượt khác. Không thử lại khi lỗi vẫn đang diễn ra.

FIFO TX phần cứng STM32G4 sâu ba phần tử. Mỗi TX event khớp sẽ kích hoạt khung tiếp theo, tối đa sáu khung. TIM2 compare tại +2200 µs yêu cầu đủ sáu TX event trước +1700 µs, bộ phát rỗi và compare trễ ≤50 µs. Dấu thời gian SOF FDCAN có bước 2 µs. Mỗi TPDO phải đến đúng một lần cho từng node và loại, với SOF sau SYNC và trước burst tiếp theo. Bài thử không chứng minh việc lấy mẫu đồng thời bên trong drive hoặc độ chính xác khi có mô-men. Mã trạng thái 1..7: START, chờ Operational, RUN, phục hồi, chờ PRE-OP, DONE, FAIL. Kiểm tra `failed_state`, `phase`, `fault_id` (CAN ID thập phân), mask `rx1/rx2`, các cặp của từng trục và statusword. `min_gap_us` là từ SOF của RPDO cuối đến SOF SYNC; `max_span_us` là từ SOF RPDO đầu đến SOF SYNC. PASS yêu cầu 6000 RPDO, 1000 SYNC, 999 khoảng chu kỳ trong 9900..10100 µs, 1000 bộ cặp/node, trạng thái disabled và xác nhận PRE-OP mới. Lệnh chỉ chạy T09 bên dưới không thay đổi NMT.

## Nhận quỹ đạo legacy (tùy chọn, chỉ ghi vào RAM)

Giao tiếp `460800 8N1`, framing CO01. Bản chẩn đoán này nhận tối đa 64 điểm mà **không phát lại**. Lệnh legacy: BEGIN `0x34` (5/8 byte, dt 10..100 ms, prefill 1..32); POINTS `0x35` (u32 first + 1..3 bản ghi, mỗi bản gồm bảy i32 có dấu với đơn vị centidegree và một u16 xung gripper, little-endian); END `0x36`; STATUS `0x37`. Gửi lại đúng nội dung không làm thay đổi kết quả. Các bản trùng xung đột, khoảng trống và gói vượt giới hạn đều bị từ chối nguyên tử. END đóng băng bản ghi cho đến BEGIN hoặc STOP `0x12`. Đọc lại một điểm dùng `0x3a` với chỉ số u8 bắt đầu từ 0. STATUS vẫn là FILL, `played=0`, các trường tracking không dùng. Gain và mode chỉ là metadata. Không có xác minh vị trí, vận tốc hoặc homing để thực thi. **Không coi ACK ghi nhận dữ liệu là quyền gửi tới cơ cấu chấp hành.** Streaming ROS 2, playback, J7 và điều khiển gripper vẫn chưa triển khai. Không nối đường ghi nhận này với PDO probe.

Build bản nhận quỹ đạo RAM tùy chọn (chỉ ghi nhận, không playback):

```bash
cmake --preset Release -B build/RX -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_PDO_PROBE=OFF -DCO_TRAJ_RX=ON
cmake --build build/RX
```

## T09 — bộ lập lịch sáu trục trong RAM và commissioning chỉ đọc trên phần cứng

T08 đã xác minh một động cơ cách ly. T09 thử sáu tham chiếu độc lập với đồng hồ quintic chung trong RAM. Các drive thật ở PRE-OP. Cổng TX LOCKED chỉ chấp nhận các SDO upload trong danh sách cho phép. Không có SYNC/RPDO/NMT/enable vật lý cho nhóm, không ghi interpolation hoặc điều khiển nhóm có cấp nguồn trong bản dựng này. Bản dựng T08 cho một động cơ cách ly vẫn có sẵn.

Chỉ sử dụng hệ thống được đỡ cơ khí, drive đã disabled, có ngắt nguồn độc lập, node 1..6 hiện diện, không có master khác. Không dựa vào mô-men để chống đỡ. T09 không thể disable drive vốn đã enabled. Từ `firmware/CANopen`, build bằng bộ công cụ STM32 ARM và flash ELF tại `build/T09`. Mỗi lượt phải khởi động MCU mới. Để START nhả. Không thực hiện commissioning scan khác trước đó.

Build/flash `build/T09/Robot_CANopen.elf`, đóng host COM5 khác, chạy:

```bash
cmake --preset Release -B build/T09 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0
cmake --build build/T09
py tools/group_test.py COM5
```

Dự kiến ~17 s; lưu `capture_group_v030_YYYYMMDD_HHMMSS.json`, kể cả khi lỗi. Không tự động khởi động lại. Chuỗi đọc hữu hạn có thể hoàn tất dù PC mất kết nối. Sau mỗi lần khởi động mới lại dùng chính script đó.

- Lệnh `13` với ASCII `T09` bắt đầu một lượt quét và probe có giới hạn. Lệnh `14` đọc snapshot 88 byte little-endian (xem `tools/group_test.py`). Trạng thái: 0 idle, 1 scan, 2 probe, 3 done, 4 failed. Lỗi dùng enum `Error` trong `App/Inc/co.h`. Khi lỗi, kiểm tra node, index, sub và detail; detail chứa giá trị scan raw bị từ chối hoặc mã SDO abort nếu có.
- MCU xác minh đủ 216 mục bằng quy tắc preflight T08 cho từng node. Mỗi 10 ms chỉ có một SDO upload chưa hoàn tất, luân phiên giữa sáu lần đọc statusword và sáu lần đọc position. Mỗi đối tượng mỗi node được lấy mẫu sau 120 ms. Yêu cầu đủ 1200/1200 phản hồi trước slot tiếp theo, trạng thái disabled, heartbeat PRE-OP, các bộ đếm timing/CAN/UART sạch. `max_ms` là tuổi phản hồi lớn nhất được tác vụ quan sát, độ phân giải 1 ms. `position` và `peak_drift` chỉ là số đo raw so với seed quét, không suy ra giới hạn trôi cơ khí đã hiệu chuẩn. Byte bị loại trong đồng bộ host ban đầu ghi riêng.
- Mô hình RAM thực hiện 512 tick đi, 88 HOLD, 512 tick về, 88 HOLD với biên độ có dấu độc lập. Sáu ảnh RPDO chứa controlword 0 đi trước một SYNC mô phỏng duy nhất. Bất cứ completion thiếu, trùng, cũ hoặc muộn đều bị loại. Mức dẫn trước 2200 µs và khoảng bảo vệ 500 µs là giả định thiết kế. T08 đo được 666–682 µs từ SOF một RPDO đến SYNC, không đủ cho burst sáu khung.
- CAN Classic 500 kbit/s, ID chuẩn, tính cả intermission và bit stuffing bảo thủ. Ở 100 Hz, lưu lượng nhóm đề xuất tối đa `6 × (115 + 85 + 135) + 55 = 2065 bit/10 ms (41,3%)`, chưa tính heartbeat, SDO, tranh chấp và gửi lại. Sáu RPDO cần tới 1380 µs thời gian truyền trên dây, chỉ để lại 320 µs trước guard để nạp tiếp hàng đợi/tranh chấp. T09 thực tế chỉ truyền một cặp SDO/slot trong probe (tới 5,4% cộng heartbeat). UART 460800 8N1 chuyển 21400 B/s telemetry và dưới 2100 B/s poll/reply. Không đổi bố cục telemetry C0.

PASS chỉ chứng minh truyền thông đọc và lập lịch mô phỏng. Trước khi enable nhóm vẫn phải đo: việc nạp lại FIFO TX thực, sáu mốc SOF trước SYNC, độ mới của TPDO cặp cho mọi node, xử lý lỗi khi tải, hiệu chuẩn khớp và đỡ tải trọng lực. Không có đường lệnh trục thứ bảy ở đây. Chạy `sh tests/run.sh` cho native sanitizer, UART giả lập và kiểm thử hồi quy.

## T08 — CSP liên tục có giới hạn trên một động cơ cách ly không tải

Bản dựng mặc định vẫn chỉ đọc; không tự enable khi cấp nguồn. Không chạy trên cánh tay lắp ráp hoặc dùng mô-men đỡ trọng lực. Giữ đủ sáu node hiện diện, PRE-OP, không có CAN master khác. Dùng một động cơ không tải, cố định, cách ly cơ khí, có ngắt nguồn độc lập; đáp ứng điều kiện T03/T07b. START chỉ là quyền cho phép bằng phần mềm. Lỗi và hết hạn có thể khiến mất mô-men.

Từ `firmware/CANopen`, build trong thư mục riêng, flash ảnh T08 rồi chạy một lượt mỗi lần khởi động:

```bash
cmake --preset Release -B build/T08 -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=1
cmake --build build/T08
# Flash build/T08/Robot_CANopen.elf
py tools/motion_test.py COM5 --node 1 --direction -1 --session --continuous --confirm-isolated-bench
``` Giữ START theo lời nhắc tới DONE. Dùng ngắt nguồn độc lập ngay nếu có lỗi/hành vi không an toàn. Có ba hành trình khứ hồi quintic cố định 256 counts (mỗi hành trình 13,24 s), sau mỗi hành trình HOLD enabled 6 s. Hai yêu cầu NEXT tường minh, không disable ở giữa hay lấy seed lại. Host chốt STOP ở trạng thái đứng yên, sau 10 mẫu nữa thì gửi OFF. Dự kiến ~58 s hoạt động, chưa tính chuẩn bị/tắt. CONT cho phép tối đa 8 s/HOLD và 70 s tổng cộng; KEEP hết hạn sau 500 ms. Không có chế độ vô hạn và không thay đổi giới hạn SESS legacy hoặc biên chuyển động. Dùng `--session --stop-test` không kèm `--continuous` cho T07b.

Đọc riêng `active_csp_result`, `post_disable_result` và kết quả toàn bài. POST_RELEASE vẫn khiến cả bài FAIL. Lịch sử CAN đỉnh/cuối được đọc sau lượt chạy. Xem `DIAGNOSTICS.md` để xác minh trace. Giữ CSV và `motion.json` ngay cả khi FAIL. Hồi quy native: `sh tests/run.sh`.

## T07b — chẩn đoán thời gian CAN với dừng có kiểm soát (v0.2.1)

T07 trên v0.2.0: một PASS hoàn chỉnh; một LATE tại chu kỳ 800 (SYNC thực 10.114 µs, compare trễ ≤5 µs); một POST_RELEASE (17 counts) sau STOP/HOLD thành công. Thay đổi v0.2.1 chuyển cửa sổ SDO guard từ +3..5 ms sang +3..4 ms tính từ từng chu kỳ owner 10 ms. Không đổi nhịp guard 10 ms, timeout phản hồi 25 ms, tuổi guard tối đa 150 ms, pha SYNC 700 µs, giới hạn chu kỳ thực 9900..10100 µs, độ dẫn RPDO hoặc cơ chế phục hồi. Lưu lượng bên ngoài vẫn có thể làm trễ SOF CAN; chưa chứng minh sửa được sự kiện 10.114 µs. Không đổi heartbeat, driver, CubeMX hoặc dây nối.

Firmware lưu 48 bản ghi CAN chẩn đoán mới nhất vào RAM cấp phát tĩnh (960 byte cộng metadata vòng). Chúng ghi thời gian đơn điệu cục bộ, đồng hồ CAN, ID khung, TX yêu cầu/TX event thực/RX SOF, chu kỳ và nguồn lỗi. Owner đóng băng ring trước phục hồi hoặc khi DONE bình thường. GET_TRACE (`0x0C`) trả tối đa bốn bản ghi/trang và chỉ sau khi đã kết thúc. Kiểm thử phiên bằng Python thêm `can_trace` (bản ghi raw + chu kỳ SYNC gần nhất và độ trễ từ yêu cầu đến SOF được dựng lại) vào JSON hiện tại, không poll RPC này khi đang chuyển động. PASS T07b đầy đủ bắt buộc trace cuối khớp nhau. LATE sớm khiến Controlled Stop, HOLD, Post Disable là NOT_RUN nếu chưa đến các pha đó; lỗi thực vẫn là FAIL.

## T07b — dừng phiên có kiểm soát trên một động cơ thử nghiệm cách ly, không tải

Mặc định chỉ đọc; không tự enable, không chạy đa trục hoặc target tùy ý. Chỉ dùng trên động cơ được cố định, cách ly cơ khí khỏi cánh tay, có ngắt nguồn độc lập và đã đạt preflight T03/T06; nếu không, giữ LOCKED. Không dựa vào HOLD để đỡ trọng lực. Mất quyền cho phép, KEEP hết hạn, lỗi bus, vi phạm guard hoặc timeout có thể làm mất mô-men. PB12 chỉ là quyền cho phép thử nghiệm.

Từ `firmware/CANopen`, chạy hồi quy native qua `sh tests/run.sh`. Dùng thư mục build riêng để tránh cờ motion còn trong cache mặc định. Build/flash T07b trước bước Python:

```bash
cmake --preset Release -B build/T07b -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=1
cmake --build build/T07b
py tools/motion_test.py COM5 --node 1 --direction -1 --session --stop-test --confirm-isolated-bench
``` Giữ START vật lý theo lời nhắc tới DONE. Ngắt nguồn độc lập ngay khi có lỗi/hành vi bất thường. Một lượt mỗi lần khởi động.

Script chạy một hành trình khứ hồi quintic cố định, HOLD, yêu cầu NEXT, sau đó yêu cầu BRAK lúc đang tăng tốc đi ở lượt thứ hai. MCU giảm tốc đồng hồ profile qua 20 lệnh, quan sát 100 chu kỳ target cố định và vào HOLD enabled. Host quan sát ít nhất 300 mẫu HOLD (~3 s) rồi chủ động yêu cầu OFF để kiểm tra tắt trên bàn thử. Target vẫn có độ lệch so với seed. Không tự quay về hoặc khởi động lại. Giới hạn phiên: 5 s/HOLD, 45 s tổng, KEEP <500 ms. Đây không phải chế độ mô-men vô hạn hoặc dừng an toàn đã xác minh. Phiên không có `--stop-test` chạy hồi quy T06b gốc. Các thử nghiệm MOVE/QUIN đơn và HOLD legacy vẫn tự tắt như trước.

Chấp nhận khi target trong đoạn tăng tốc thứ hai chính xác, điểm cuối đứng yên, đủ cả hai cửa sổ HOLD, đạt mọi kiểm tra thời gian/guard và hoàn tất OFF gồm 50 mẫu thụ động. Lỗi nhả vẫn là FAIL dù timing là INCOMPLETE. Xem `DIAGNOSTICS.md`.

## Các bài thử bàn thử và điều kiện tiên quyết trước đây

**T04b — CSP HOLD một động cơ trên CAN sáu node (thử nghiệm).** Bản dựng mặc định vẫn khóa. T05c thêm quỹ đạo quintic giới hạn, giám sát nhiều lớp và đặc trưng hóa; giữ lại chẩn đoán lỗi. Đọc phần dưới trước khi sửa cờ build.

## T03 — tính tương thích của cả hai bản dựng (trước HOLD)

**T03 — commissioning chỉ đọc.** Dựa trên v0.1.1-test-460800 (T02: 60.000 khung/600 s, không lỗi CRC host hoặc đứt chuỗi). Bản mặc định `CO_HOLD_NODE=0` không phải firmware điều khiển chuyển động. Duy trì cách ly tầng công suất/nút dừng khẩn độc lập, chống đỡ bằng phần cứng, không có CAN master khác; khóa phần mềm không phải chức năng an toàn. Drive đã enabled hoặc CAN master ngoài vẫn có thể gây chuyển động.

- USART1 `460800 8N1`, CAN Classic `500 kbit/s`, USART2 không đổi.
- Telemetry C0 tại 100 Hz, payload 207 byte/khung 214 byte (V3); giữ tiền tố V2 và thêm trường mẫu có liên kết; không truyền SYNC/PDO trong commissioning chỉ đọc.
- `CO_ARM`, `CO_PROFILE`, `CO_AUX` phải bằng 0. Có guard lúc biên dịch, từ chối lệnh và whitelist CAN TX. Bản LOCKED không chấp nhận NMT, SDO download, PDO, SYNC hay yêu cầu chuyển động servo. Logic motion trong `co.c` vẫn dùng cho mô phỏng/hồi quy.
- Mỗi lần boot chỉ quét đọc một lần, do host ra lệnh: 36 đối tượng × 6 node = 216 SDO expedited upload, tối đa 50 yêu cầu/s, mỗi thời điểm một yêu cầu đang chờ. Timeout 100 ms, không retry, không segmented transfer. Lỗi bus hoặc không thể xếp hàng CAN sẽ hủy quét; không cố cấu hình lại driver.
- Telemetry chính 100 Hz độc lập với quét SDO. Kết quả quét lưu riêng, không chép sang các trường PDO legacy; `pos/vel/sw` có thể vẫn bằng 0 hoặc là giá trị TPDO tự phát chưa xác minh.
- Có thể truy vấn heartbeat state/age, index/subindex chính xác, trạng thái upload và giá trị raw; PC kiểm tra giá trị EDS mặc định và in các quan sát.
- Chẩn đoán USART1 tách HAL ORE/FE/NE/PE/DMA, lỗi khởi động lại RX, tràn stream và bộ đếm CRC khung nhận. Truy xuất riêng để không tăng kích thước khung 100 Hz/CSV cũ.

## Build

Yêu cầu CMake ≥3.22, Ninja, `arm-none-eabi-gcc` + newlib nano. Các bản lưu thư viện vendor trong repo chứa thư viện CubeMX cần thiết và được tự khôi phục khi cấu hình lần đầu. Sử dụng cài đặt Cube/VS Code tại máy và xác nhận USART1 = 460800 trước khi flash. Không nạp lại `.elf/.bin` cũ. Commit hiện tại không kèm binary mới: phải cross-build tại máy, xem `TESTS.txt`. Hồi quy trên Linux/WSL: `sh tests/run.sh`.

## Quy trình thử T03

- Khởi động lại MCU với sáu node X42S (ID 1–6), có bảo vệ tầng nguồn độc lập, không master khác. Chờ heartbeat (cờ `0x3f` LOCKED / `0xbf` bench), không dùng quyền cho phép vật lý.
- Chạy tại gốc dự án (đổi cổng COM, chọn tên file mới):

```bash
python -m pip install pyserial
python tools/monitor.py COM5 --csv capture_locked_v016.csv --commission commission_v016.csv --duration 600 --quiet
```

Lệnh khởi động quét một lần, poll kết quả và tiếp tục ghi telemetry chính. Lưu `commission_v016.csv` và `commission_v016.uart.json` (bộ đếm UART trước/ngay sau quét, không phải suốt 600 s). Không có `--commission` thì monitor chỉ quan sát thụ động. Khi liên lạc lỗi, kiểm tra console/capture đã lưu; reboot trước lần quét khác.

- Kiểm tra offline (capture khoảng 600 s; có thể dùng min-samples để chấp nhận chênh tại ranh giới lấy mẫu):

```bash
python tools/analyze_capture.py capture_locked_v016.csv --min-samples 59900
```

Gửi ba file và lỗi console (nếu có). **Không enable chuyển động.**

## Ý nghĩa của PASS

- Heartbeat cả sáu node đang hoạt động (Operational/Pre-operational); 216 lần đọc SDO expedited đều OK; không báo driver fault hoặc operation enabled từ `6041`; so sánh chính xác COB-ID, transmission type, PDO map/map count với `ZDT-X.eds` được cung cấp; lệch được ghi lại, không tự sửa.
- Telemetry 100 Hz không bị mất mẫu/CRC/lỗi; bộ đếm không tăng trong khoảng đo (host có thể đã loại byte ban đầu, UART HAL có thể đã có lỗi nhưng số không được tăng).
- Chu kỳ đo ở MCU nằm trong ±50 µs đề xuất (tiêu chí LOCKED); không có SYNC hoặc chu kỳ chuyển động. Timestamp host chỉ biểu thị lúc nhận.
- Chu kỳ nội suy `60C2:01`, mode display, vị trí, vận tốc, heartbeat period, định danh và giới hạn tốc độ động cơ là số liệu quan sát, không phải yêu cầu PASS/FAIL theo mặc định EDS. `60C2:02` được so với giá trị EDS `-3`. Trước chuyển động, xác nhận chủ động nội suy 10 ms và giới hạn tốc độ theo trục; ảnh này không thay đổi chúng.
- T03 không chứng minh ID node duy nhất, an toàn vật lý của drive, truyền PDO, theo bám chuyển động hoặc SYNC thời gian thực. Cần CAN logger để xác minh TX. Xem `DIAGNOSTICS.md` về giao thức, trường và baseline T02.


## T04b — thử nghiệm giữ vị trí cố định trên bàn thử

**Không dùng trên cánh tay đã lắp ráp hay bất kỳ khớp nào chịu tải trọng lực.** Cả sáu X42S vẫn nối vào CAN như T03 (ID 1–6, đều PRE-OP và switch-on disabled); chỉ động cơ được chọn phải tháo ghép cơ khí, không tải và cố định tránh dịch chuyển. Không có master khác. Luôn có sẵn bộ ngắt nguồn vật lý độc lập. START là quyền cho phép phần mềm, **không phải E-stop đạt chuẩn an toàn**; ngay cả target cố định cũng có thể làm động cơ chạy nếu driver hiểu đơn vị hoặc trạng thái nội bộ khác dự kiến. Thao tác disable khi lỗi là cố gắng tối đa, không hoạt động khi CAN hoặc MCU đã chết.

Bài thử không nhận vị trí, quỹ đạo, mô-men hay vận tốc do người dùng cung cấp. Nó kiểm tra lại mapping/giới hạn T03, đặt CSP và chu kỳ nội suy 10 ms (đọc xác nhận), lấy vị trí encoder, yêu cầu vận tốc bằng 0, ghi seed `607A` bằng vị trí đã lấy và đọc lại. Chỉ khởi động node được chọn và chuyển trạng thái CiA 402 theo phản hồi trạng thái. Mỗi cặp 10 ms gồm một RPDO2 (target cố định + controlword) rồi SYNC. Mỗi chu kỳ bắt buộc có hai TPDO đồng bộ và sự kiện SYNC TX thật. Guard raw tạm thời: `|position-reference| ≤64 counts`, `|velocity| ≤2` đơn vị raw. Không remap PDO, homing, lưu tham số lâu dài, hoặc enable những trục khác.

Trước khi thiết lập node được chọn, đọc SDO `6041` ở cả năm node không chọn, yêu cầu switch-on disabled; kiểm tra luân phiên suốt T04b. Mỗi ~10 ms poll một lần: khi hoạt động chu kỳ, chỉ poll ở +3..5 ms sau RPDO/SYNC, khi đã nhận đủ hai TPDO của node chọn và TX rỗi. Timeout 25 ms, tuổi tối đa 150 ms; bất kỳ heartbeat bất thường của node khác, TPDO1/2, EMCY, trạng thái thiếu/không an toàn hoặc trạng thái cũ đều hủy HOLD của node chọn. Đây là giám sát chẩn đoán, không phải interlock được chứng nhận ngăn mọi chuyển động. Chỉ node chọn nhận SDO write, targeted NMT hoặc RPDO. SYNC là toàn cục nên các node còn lại phải PRE-OP; không master khác.

Bản bench cũng từ chối NMT/SYNC ngoại lai, RPDO chung và yêu cầu SDO quan sát được khi thiết lập/chạy HOLD. Đây không phải phát hiện master ngoài đầy đủ. Lỗi node khác không phải lệnh disable nó: phải ngắt nguồn độc lập. Tải CAN danh định bổ sung: 100 yêu cầu SDO/s + 100 phản hồi/s, thêm 400 khung chu kỳ/s và heartbeat. Dự toán ~16,4% ở 500 kbit/s với 135 bit/khung bảo thủ; arbitration/retry/độ trễ driver thực tế chưa thử. Ghi chu kỳ làm thay đổi cấu hình runtime; liệu có giữ sau tắt nguồn phụ thuộc driver. Kiểm tra ở lần quét chỉ đọc tiếp theo.

Ví dụ build T04b chỉ khi node 1 là động cơ cách ly. Kiểm tra giá trị trong `CMakeCache.txt` trước khi flash ELF mới. Khởi động MCU với cả sáu drive ở Pre-operational / switch-on disabled; nếu không thì ngừng. Để dựng T04b trên bench, xem ví dụ:

```bash
cmake --preset Release -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=0
cmake --build --preset Release
python tools/hold_test.py COM5 --node 1 --csv capture_hold_v016.csv --confirm-isolated-bench
```

Với ảnh LOCKED mặc định, luôn cấu hình rõ `-DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0` vì CMake cache được giữ qua các lần build. Chạy với COM5 và node chọn khớp cấu hình build.

T03 chỉ đọc được hỗ trợ trước HOLD ngay trên bản bench. v0.1.3b cho phép HOLD sau khi quét hoàn tất và cả 216 phản hồi SDO đều OK, có 100 ms yên tĩnh sau scan, CAN TX rỗi và tất cả interlock đang áp dụng. Chặn SCAN_RUNNING, SCAN_ABORTED và SCAN_DONE có SDO thất bại. Kết quả scan vẫn sẵn có; không quét mới hoặc thử HOLD lần hai trong cùng lần khởi động. HOLD kiểm tra lại độc lập node chọn và trạng thái node khác; 216 lần đọc thành công chưa đảm bảo giá trị đúng hoặc an toàn. Cánh tay đã lắp hoặc chịu trọng lực chỉ nên commissioning chỉ đọc đến khi đánh giá rủi ro cơ học.

Host kiểm tra version/config, đợi heartbeat ổn định của sáu node và PRE-OP, giữ START vật lý ≥1 s, rồi gửi HOLD tường minh. Giữ START tới DONE; tự dừng sau 10.000 chu kỳ HOLD được xác nhận (~100 s). KEEP khoảng mỗi 100 ms, watchdog 500 ms. Nhả START, mất kết nối, thiếu phản hồi, trạng thái bất thường, trôi, EMCY hoặc trễ deadline sẽ chốt FAULT. Khi STOP hoặc hoàn thành, kiểm tra chuyển trạng thái CiA 402 `0x23 -> 0x21 -> 0x40`, sau đó targeted NMT Pre-operational và heartbeat 127. Không khởi động lại nếu chưa reboot.

Khi lỗi hoặc không chắc chắn, ngắt nguồn độc lập và xem log, không lặp lại thử nghiệm liên tục. Host tạo `capture_hold_v016.csv` và `capture_hold_v016.hold.json`. Nếu tên đã có, script dùng cặp hậu tố `_r02`, `_r03`,... chưa dùng; có thể bỏ `--csv` để lấy tên dựa trên thời gian. HOLD NACK tường minh đi kèm nguyên nhân không được cho chạy đã chốt; không tự retry HOLD. Mất ACK không rõ ràng kích hoạt cơ chế STOP/KEEP watchdog best-effort. Ctrl+C là hủy, **không phải xác nhận đã tắt**.

T04b PASS: 10.000 chu kỳ HOLD đã xác nhận, DONE, error=0, heartbeat 127, statusword cuối ở switched-on-disabled, năm node khác PRE-OP và đã kiểm tra trạng thái disabled còn mới, bộ đếm lỗi/gap không tăng, mỗi chu kỳ phát có một SYNC TX event, đo chu kỳ SYNC 9,9–10,1 ms và không vượt giới hạn bám raw. PASS trên host chỉ có tính tạm thời: dùng CAN logger để kiểm tra thứ tự khung, chu kỳ, target, tương quan TPDO, disable và quan sát động cơ thực tế đứng yên. FAIL không chứng minh dừng an toàn. Cross-build và thử T04b trên phần cứng chưa được thực hiện trong môi trường phát triển.

## T05c — v0.1.6 đặc trưng hóa chuyển động CSP

**Chỉ một động cơ cách ly, cố định, không tải.** Cả sáu node CAN vẫn nối; các node còn lại ở Pre-operational / switch-on disabled. Không chạy trên cánh tay đã lắp, ghép nối hay khớp chịu tải trọng lực. Nếu không cách ly được, dùng bản LOCKED chỉ đọc tới khi có đánh giá rủi ro và kế hoạch commissioning riêng. Bộ cắt nguồn vật lý độc lập phải dễ tiếp cận; PB12 START không phải E-stop đạt chuẩn. Ngắt nguồn ngay khi lỗi, không chờ chẩn đoán. Không đổi dây, CubeMX, mapping PDO, giới hạn tốc độ hay CAN bitrate. Không PP, PV, HM hoặc target tùy ý từ bên ngoài.

Chỉ build cho node bench cách ly (ví dụ node 1):

```bash
cmake --preset Release -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=1
cmake --build --preset Release
# Sau khi flash: quintic mặc định
py tools/motion_test.py COM5 --node 1 --direction 1 --profile quintic --confirm-isolated-bench
# Baseline tuyến tính nếu cần, trên lần boot mới
py tools/motion_test.py COM5 --node 1 --direction 1 --profile linear --confirm-isolated-bench
``` Xác minh ELF/cờ build mới. Reboot khi sáu drive PRE-OP/disabled, không master khác. T05c mặc định quintic; có baseline tuyến tính dùng lịch lệnh như v0.1.4/v0.1.5 khi cần, sau khi xem kết quả đầu và reboot. Hai profile do firmware tạo, cố định, một lần thử mỗi boot. Hướng là dấu encoder raw, không phải chiều khớp đã hiệu chuẩn. HOLD vẫn dùng `hold_test.py` v0.3.2. `CO_MOTION_TEST=0` từ chối MOVE/QUIN.

| Pha | Chu kỳ tuyến tính | Chu kỳ quintic |
|---|---:|---:|
| Nghỉ đầu | 100 | 100 |
| Tăng hành trình ra | 256 | 512 |
| Nghỉ ở biên ngoài | 100 | 100 |
| Hành trình về | 256 | 512 |
| Nghỉ cuối | 100 | 100 |
| Tổng | 812 (8,12 s) | 1324 (13,24 s) |

Cả hai có hành trình 256 counts so với seed `6064` đã ghi, chu kỳ 10 ms. Quintic `p(s)=256*(10s^3-15s^4+6s^5)`, `s=k/512`, tính bằng `uint64_t` với làm tròn số nguyên gần nhất (không cần FPU); thời gian ramp 5,12 s. Vận tốc cực đại mô hình liên tục `1,875*256/5,12 = 93,75 counts/s`; gia tốc cực đại `(10/sqrt(3))*256/5,12^2 = 56,4 counts/s²`. Vận tốc tuyến tính 100 counts/s. Cổng TX thứ hai của firmware kiểm tra setpoint cố định chính xác và mỗi bước chênh không quá một count so với target đã liên kết trước. Setpoint rời rạc làm tròn tăng 0/1 count; không bảo đảm vận tốc/gia tốc vật lý trơn. Kiểm thử native xác minh đủ 512 mẫu quintic, tính đối xứng tới sai số làm tròn và điểm cuối; không tăng biên lệnh hoặc bước setpoint lớn nhất.

T05b ghi các bước raw: chu kỳ 153, target 53, thực tế 42, giá trị thực trước 37, raw `606C=4`. Ngưỡng cứng 4 counts cũ bị kích hoạt khi sai số bám đang giảm. Phát lại các chu kỳ 104..153 trên v0.1.6 đạt. **Không chứng minh** an toàn vật lý hoặc hoàn thành cả quỹ đạo.

Giám sát nhiều lớp (giới hạn counts native, mang tính thử nghiệm):

- Sai số bám ≤64 counts ở mỗi chu kỳ đã liên kết, sai số điểm cuối ≤16 counts trong 50 chu kỳ cuối của mỗi pha nghỉ. Toàn bộ hành trình và dung sai phải nằm trong giới hạn vị trí cấu hình trước enable.
- Kiểm tra hợp lý raw `606C`: ≤8 khi ramp/đầu giai đoạn ổn định, ≤2 khi đứng yên, không đổi. Chưa biết hệ số quy đổi CANopen `606C` của drive này.
- Bước vị trí tuyệt đối tức thời ≤8 counts khi ramp/ổn định dần, ≤4 counts khi đứng yên (ngưỡng sau không đổi).
- Cửa sổ trượt 10 bước mẫu liên kết: tổng hành trình tuyệt đối ≤30 counts/100 ms; dao động không thể che bằng vận tốc ròng bằng 0.
- Khi chuyển động, nếu sai số bám >16 counts theo một chiều ổn định thì trong 25 khoảng lấy mẫu kế tiếp (250 ms) phải tiến về target ít nhất 2 counts. Reset theo dõi khi sai số vào dải hoặc đổi dấu. Encoder đứng im trong khi sai số bám kéo dài vẫn hủy.
- Năm node khác: giữ kiểm tra PRE-OP và disabled chỉ đọc, KEEP, START, một SYNC rồi TPDO tương quan; không tăng lưu lượng CAN định kỳ.

Giới hạn tức thời 8 counts và cửa sổ 30 counts là quyết định tạm thời trên bàn thử dựa vào bước ngắn 5 counts và chuyển động bắt kịp đã quan sát, không phải giới hạn vận tốc/dòng điện đã hiệu chuẩn. Chúng vẫn được giữ hữu hạn và độc lập profile lệnh. Không tự tinh chỉnh/thử lại.

Mã mới `SUSTAINED_RATE=18`, `NO_PROGRESS=19`, các mã cũ không đổi. Vi phạm nào cũng chốt FAIL. Phục hồi lỗi đúng như v0.1.5: hủy traffic đang chờ, ghi `6040=0` một lần cho node chọn, chờ ACK đúng, đợi 20 ms, đọc `6041` một lần, tổng timeout 300 ms. Không tự quay về khi lỗi, không enable lại, không khẳng định dừng cơ khí an toàn. Khi hoàn tất bình thường, quay về seed rồi tắt theo T04b, đưa node chọn về NMT Pre-operational.

Host PASS: profile chọn khớp, chu kỳ profile đã xác nhận, hành trình đo có dấu 240..320 counts, hành trình target 256, sai số bám đỉnh ≤64, vị trí mẫu cuối cách tham chiếu ≤64, bước đỉnh ≤8, tổng hành trình đủ quan sát trong 10 bước ≤30, DONE, mọi drive disabled/Pre-operational và đạt kiểm tra timing/counter/guard. Bố cục CSV V3 giữ nguyên, gồm target/actual cặp và chu kỳ mẫu. JSON bổ sung profile chọn, thời điểm bắt đầu chuyển động (từ lệnh khác 0 đầu tiên đến khi dịch ≥2 counts đúng chiều), RMS sai số bám khi chạy, tổng hành trình tuyệt đối 100 ms cực đại, RMS vận tốc đo so với lệnh trên 100 ms theo counts/s, ước lượng ổn định tại điểm cuối. Bỏ qua cửa sổ thiếu mẫu. Chỉ báo tương đương độ trễ cực đại cho ramp tuyến tính, nơi tính được sai số/tốc độ lệnh; đây không phải hiệu chuẩn trễ cơ cấu chấp hành. Không dùng một giá trị đơn lẻ làm mô hình trễ CBF-QP.

Kết quả: `capture_motion_v016_*.csv` và `.motion.json`. Xem cả hai trước lượt khác. Không cần chạy T04b lại nếu không điều tra hồi quy. Sau khi hoàn thành, khôi phục cờ khóa rõ ràng:

```bash
cmake --preset Release -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_GROUP_BENCH=0 -DCO_PDO_PROBE=OFF -DCO_TRAJ_RX=OFF
cmake --build --preset Release
```

## T05f — v0.1.7 đặc trưng hóa nhả theo trạng thái

T05e (quintic âm) hoàn tất đủ 1324 chu kỳ profile hai lần, rồi lỗi ở chu kỳ 1330 (`H_VOLTAGE`): vị trí raw từ 6 -> -3 và 3 -> -9; raw `606C=-6`, Statusword `0x0240`. Đây là bằng chứng tín hiệu phản hồi dao động thoáng qua lúc disable voltage, không chứng minh trục cơ khí thực sự chuyển động hoặc đã dừng an toàn. Không có mẫu vị trí sau đó trong các file ấy.

Chỉ thay đổi motion (MOVE/QUIN); HOLD T04b giữ nguyên. Giám sát khi enabled/chuyển trạng thái giữ các giới hạn tracking/rate/velocity, tiến triển, điểm cuối. Mẫu disable voltage chỉ được coi là thụ động khi **cả hai TPDO liên kết đã đến** và Statusword AND `0x006f` bằng `0x0040` (không có bit fault, mode 8). Trước đó dùng giới hạn bình thường, bất kể thứ tự PDO đến.

Sau disable được xác nhận, `H_POST_DISABLE (26)` chỉ gửi **SYNC** để quan sát thêm 50 mẫu cặp (500 ms, không RPDO hay target node chọn). Năm node khác vẫn được giám sát PRE-OP/disabled. Tiếp tục yêu cầu START, KEEP, bus, deadline, heartbeat, phát hiện master ngoài và phản hồi. Sau đó yêu cầu NMT PRE-OP cho node chọn, xác minh heartbeat và kết thúc. Khi lỗi vẫn chốt và chạy đường disable voltage/đọc lại một lần best-effort cũ; không re-enable hay tự retry.

Ngưỡng chấp nhận raw tạm thời trên bench (không phải an toàn vật lý đã hiệu chuẩn):
- Bước nhả đầu ≤16 counts, raw `|606C| ≤8`; ghi `release_warning` nếu bước >4 hoặc `|606C| >2`, kể cả khi toàn bài qua.
- Trong thời gian quan sát, `|q-pre_disable_q|` và `|q-reference| ≤16 counts`; tổng hành trình tuyệt đối kể cả nhả ≤30 counts, raw `|606C| ≤8`.
- Các bước sau ≤4 counts; yêu cầu 10 mẫu liên tiếp cuối có bước ≤2 và raw `|606C| ≤2`. Không tự kéo dài cửa sổ.
- Thiếu TPDO cặp/hỏng, trạng thái hoặc NMT bất thường, trôi quá mức, không ổn định hay mất quyền cho phép đều FAIL. Không nới giới hạn khi mô-men còn enabled.

T05f dùng cờ build và điều kiện bàn thử cách ly như T05c. Bắt đầu bằng quintic âm, một lần mỗi reboot:

```bash
py tools/motion_test.py COM5 --node 1 --direction -1 --profile quintic --confirm-isolated-bench
``` Chu kỳ profile kỳ vọng vẫn 1324; tổng SYNC bình thường 1380; tuyến tính 812/868; T04b 10000/10006 không đổi. Drive có thể ngừng TPDO khi disabled; nếu vậy bài thử phải FAIL, không được bỏ kiểm tra phản hồi. CSV ghi mẫu thụ động; JSON ghi riêng `motion_result`, `shutdown_result`, `post_disable_result`, `release_warning`. PASS chỉ là đặc trưng hóa trong giới hạn trên bàn thử, không chứng nhận an toàn động cơ. Nếu WARNING, kiểm tra trôi/ổn định sau nhả kể cả khi PASS.

## T06a — v0.1.8 phiên CSP duy trì có giới hạn (phải chủ động bật)

**Chỉ một động cơ cách ly, cố định, không tải; bắt buộc có ngắt nguồn vật lý độc lập. Không dùng với robot đã lắp, ghép nối hoặc chịu trọng lực.** Bản mặc định vẫn LOCKED. Không đổi dây, mapping PDO, bitrate UART/CAN. T05f tái hiện hai lần lỗi nhả (chu kỳ 1331: bước 7 >4; chu kỳ 1346: độ trôi 17 >16). Trên v0.1.8 các lỗi vẫn FAIL; không nới guard khi nhả.

Dùng bản dựng chuyển động chọn một node bench hiện có:

```bash
cmake --preset Release -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=1
cmake --build --preset Release
py tools/motion_test.py COM5 --node 1 --direction -1 --profile quintic --session --confirm-isolated-bench
``` SESS bắt đầu tường minh một lượt quintic cố định (256 counts, 1324 chu kỳ). Xong thì vẫn operation-enabled ở `H_SESSION_HOLD (27)`, gửi seed gốc không đổi với `CW=15`. Không start/disable NMT giữa các profile. Sau ít nhất 100 mẫu HOLD liên kết được hoàn tất, NEXT được phép một lần cho cùng seed/chiều/profile. Whitelist TX node chọn và mọi guard motion hiện có tiếp tục hoạt động, cùng kiểm tra PRE-OP/disabled của năm node kia; thêm sai số điểm cuối ≤16 khi HOLD. Host chờ 110 mẫu HOLD quan sát được trước NEXT/STOP, rồi ít nhất 120 ở HOLD thứ hai trước OFF.

STOP khi HOLD đứng yên chốt không chạy profile tiếp theo, giữ target hiện tại và xóa NEXT chờ. OFF chỉ cho phép khi session HOLD đứng yên đã xác minh sau 100 mẫu; thực hiện chuỗi `H_DISABLE -> H_READY -> H_VOLTAGE -> H_POST_DISABLE -> NMT PREOP` hiện có. Chưa triển khai STOP giảm tốc bình thường khi đang chuyển động: STOP ngoài session HOLD vẫn là đường abort/recovery chốt lỗi, không bao giờ resume. OFF khi đang chạy bị từ chối. Các đường T04 HOLD và T05 MOVE/QUIN cũ không đổi.

Tối đa hai profile cố định, tối đa 500 chu kỳ mỗi session HOLD, tổng phiên tối đa 45 s (kể cả admission), mỗi boot một phiên. Mất START/KEEP, lỗi guard, sai trạng thái, CAN master ngoài, thiếu phản hồi/deadline, timeout phiên/HOLD: chốt lỗi và chỉ disable khẩn cấp/đọc lại với giới hạn thời gian như cũ. Không tự retry, không mô-men vô hạn, không target tùy ý hay nhiều node chọn. Luôn tiếp cận được ngắt nguồn độc lập và giữ START liên tục.

Chấp nhận T06a phân biệt motion (hai profile đầy đủ), session HOLD, shutdown/post-disable, timing SYNC đang active và timing toàn bộ SYNC. PASS chỉ khi **tất cả** đạt. Lỗi nhả có thể xảy ra đồng thời với motion/HOLD PASS; điều đó không nói lên an toàn vật lý. Giữ hiển thị khoảng chuyển 9784 µs raw: GET_SESSION ghi các khoảng timestamp TX phần cứng ở trạng thái active, chuyển lần đầu sang passive và các kỳ passive kế tiếp. Không chèn khung CAN giả hay nới dung sai thời gian. Phải xác minh giả thuyết lệch pha trên phần cứng trước khi sửa scheduler. Nếu lỗi nhả còn lặp lại, không thử tiếp chỉ để tìm PASS; kiểm tra log.

## T06b — v0.1.9 SYNC cố định theo pha và chẩn đoán vòng đời drive

**Chỉ dùng cùng bàn thử một động cơ không tải, cố định và cách ly cơ khí. Bắt buộc có ngắt nguồn vật lý độc lập.** Không dùng trên robot đã lắp/ghép, trục chịu trọng lực hoặc khi không có ngắt nguồn riêng. Bản mặc định LOCKED. Không đổi dây nối, chân/xung clock CubeMX, mapping PDO hay bitrate. TIM2 vốn là bộ đếm thời gian 1 MHz tự chạy, nay thêm kênh compare nội bộ 1 (không GPIO). TIM7 vẫn đánh thức owner mỗi 1 ms.

T06a quan sát 9784 µs ở chu kỳ đầu chỉ có SYNC, cả hai thử nghiệm. Các chu kỳ active và passive tiếp theo nằm trong 9900..10100 µs. Điều này ủng hộ giả thuyết bỏ RPDO khiến SOF SYNC đến sớm hơn 216 µs. v0.1.9 tách các yêu cầu TX:

- Mỗi chu kỳ owner 10 ms, chuẩn bị và xác minh một RPDO nếu cần.
- Đặt compare TIM2 ở pha lưới TIM7 cố định +700 µs. Yêu cầu RPDO vào hàng đợi trước ≥350 µs, riêng SYNC cần ≥50 µs. Xác nhận đúng TX event RPDO (khớp dấu chu kỳ) và hàng đợi CAN TX rỗng trước yêu cầu SYNC.
- Compare chỉ cho phát SYNC nếu chu kỳ/quyền cho phép/KEEP hợp lệ, không fault, compare trễ ≤50 µs. Không phát bù hoặc chèn khung CAN.
- Ghi dấu thời gian SOF thực của cặp RPDO/SYNC. Mọi khoảng SYNC đo được vẫn phải 9900..10100 µs; vi phạm nay chốt LATE ở tick owner kế tiếp. Thời gian yêu cầu cố định **không bảo đảm** SOF vật lý cố định khi CAN arbitration. Cần xác minh bằng phần cứng.
- TX event thiếu/cũ, CAN đang pending/busy hoặc trạng thái không hợp lệ sẽ chặn slot; fault hủy traffic chờ và dùng đường disable khẩn/đọc lại có giới hạn đã có. Lỗi pha không chặn SDO phục hồi.

Pha 700 µs và các giá trị lead/lateness là lựa chọn kỹ thuật tạm thời cho một node trên bàn thử; không suy ra đủ lead cho sáu RPDO. Mọi ngưỡng motion và post-release v0.1.8 giữ nguyên. STOP khi đang chạy vẫn abort; STOP giảm tốc bình thường, hoạt động có tải hoặc đa trục được hoãn lại, chưa triển khai. Lỗi nhả 17 counts vẫn là fault. Thử nghiệm 16 counts chỉ PASS nếu các tiêu chí khác đạt. Báo cáo riêng bằng chứng disabled theo driver với NMT shutdown đã hoàn tất và độ ổn định sau nhả; không statusword nào chứng minh an toàn vật lý.

Cùng lệnh kiểm thử phiên sau khi cập nhật/build v0.1.9:

```bash
py tools/motion_test.py COM5 --node 1 --direction -1 --profile quintic --session --confirm-isolated-bench
```

Gọi là T06b. Giữ START đến khi kết thúc; dùng ngắt nguồn độc lập ngay khi bất thường. Không tự retry. Lỗi pha phải làm bài thử FAIL, ngay cả khi quỹ đạo trước đó hoàn tất. Xem riêng kết quả motion, HOLD, trạng thái drive, shutdown, post-release và timing. PASS tổng thể vẫn cần **toàn bộ** tiêu chí chấp nhận gốc cộng chẩn đoán pha.

### v0.3.6
Xem [HOME_COORDINATES.md](HOME_COORDINATES.md): logic homing, gốc tọa độ phần mềm, chuyển HOLD sang CSP không ngắt moment và T15 đọc hai vị trí tĩnh. T15 không điều khiển động cơ; chưa cho phép homing thực.

### v0.3.6a
Ưu tiên [T15A](T15A_DIRECTION.md) thay T15 nếu không đo được góc khớp. Không cần nhập góc hoặc tháo động cơ; có thể kiểm tra riêng khớp còn thiếu. Chỉ đọc SDO, chưa cho phép chuyển động.
