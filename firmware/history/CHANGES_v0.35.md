# v0.35: một nút vừa START (homing) vừa E-STOP

Nút trên robot là loại tự giữ, thường mở, nối PB12 xuống GND. **Không đổi dây, không đổi CubeMX.**

## Nút làm gì

| Thao tác | Lúc đó | Robot làm |
|---|---|---|
| **Nhả ra** (30 ms) | đang chạy quỹ đạo hoặc MOVE | hãm êm 0.15 - 0.5 s, đứng, giữ lực, **khoá** |
| | đang homing hoặc về 0 | dừng ngay, khoá |
| | đang đứng yên | khoá |
| **Nhấn vào** (giữ 1 s) | chưa homing, lần nhả trước robot đứng yên | mở khoá, chờ 2 s, homing |
| | lần nhả trước là dừng khẩn | **chỉ mở khoá**, robot không chạy |
| | đã homing | chỉ mở khoá |
| Đứt dây, tuột giắc nút | bất kỳ | như nhả nút |
| Cấp nguồn | nút đang nhấn sẵn | không khoá, không tự chạy |
| | nút đang nhả | **chờ**: jog được, chưa homing được từ PC (v0.35.1, xem dưới) |

Dừng khẩn giữa lúc homing thì phải làm lại từ đầu: nhấn (mở khoá), nhả, nhấn lần nữa mới homing. Cố ý như vậy: nhấn lại nút sau một lần dừng
khẩn không được làm robot chạy.

## Đưa tay về tư thế chờ homing (v0.35.1)

v0.35.0 khoá luôn từ lúc cấp nguồn, nên không có lúc nào để jog trước khi homing. Đã sửa:

1. Cấp nguồn với **nút đang nhả**. Jog bằng `homing_tool.py` hoặc `robot_gui.py` như trước. Lệnh khớp (GUI, `move`) bị giới hạn 15 % tốc độ
   vì chưa homing; lệnh thô của `homing_tool` chạy theo tốc độ đặt trong công cụ.
2. Tay đã ở tư thế chờ và **đứng yên**: nhấn nút, 3 giây sau homing.

Ở giai đoạn này nút đang nhả nên không nhả ra để dừng được. Thay vào đó, **nhấn nút lúc tay đang jog là dừng ngay**, không homing.
Từ lần nhấn đầu tiên trở đi, nhả nút luôn là E-STOP.

Dừng khẩn giữa homing mà cần jog lại: nhấn (mở khoá), jog, đứng yên, nhả, nhấn lại để homing.

## Khi khoá

MCU từ chối mọi chuyển động (kể cả gripper và lệnh từ PC, Unity) với mã `ERR_ESTOP`. Còn được: STOP, bật / nhả lực motor.

## Thay đổi phải nhớ

- **Tắt nút KHÔNG còn đưa robot về 0.** Muốn về 0 thì gọi `ros2 service call /robot/park std_srvs/srv/Trigger` (hoặc nút Home trên Unity) TRƯỚC khi nhả nút.
- Homing từ PC cũng cần nút đang nhấn.
- Sau E-STOP, bridge giữ robot như `/robot/stop`: `pick_place` đang chạy kết thúc, nhấn nút lại không làm nó chạy tiếp. Chạy lệnh mới, hoặc gọi `/robot/resume`.

## Giới hạn: đây KHÔNG phải E-stop an toàn theo tiêu chuẩn

Nút do MCU đọc rồi MCU gửi lệnh dừng qua CAN. Hơn `/robot/stop` ở chỗ không cần PC, WSL hay cáp UART. Nhưng nếu MCU treo, dây CAN đứt hoặc driver
lỗi thì nút không có tác dụng. **Vẫn phải với tới được công tắc nguồn.** Cắt nguồn thì motor mất lực giữ, tay có thể rơi: đỡ tay nếu kịp.

## Lỗi sửa kèm

`HOME` từng khớp (homing_tool) bị MCU **từ chối** mà vẫn xoá trạng thái "đã homing". Nay chỉ xoá khi lệnh thật sự được gửi.

## File thay đổi

| File | Thay đổi |
|---|---|
| `home_seq.c/.h` | Ý nghĩa mới của nút, khoá, đo thời gian bằng đồng hồ thay vì đếm nhịp |
| `motion_gate.h`, `motion.c`, `robot.c/.h` | Luật E-STOP đứng trên mọi luật khác; mã `RB_ERR_ESTOP`; chặn gripper; lỗi sửa kèm |
| `app_config.h` | `ESTOP_OPEN_MS` 30 (thay `START_RELEASE_MS`), phiên bản 0.35.0 |
| `robot_bridge.py`, `pc_tool.py`, `hmi_reason.py`, `bridge_node.py` | Giữ robot sau E-STOP, lý do "nút E-STOP đang nhả"; Unity hiện như STOP |

## Kiểm chứng (máy tính, chưa chạy trên robot)

- Nhả nút ở thời điểm ngẫu nhiên giữa quỹ đạo, MOVE, homing, về 0: luôn dừng; huỷ quỹ đạo chậm nhất 45 ms sau khi nhả.
- 1200 lệnh ngẫu nhiên kèm bấm nút ngẫu nhiên: không lần nào robot chạy khi đang khoá.
- Tiếp điểm chập chờn dưới 16 ms: không dừng nhầm.
- Chuỗi CAN ngoài các đoạn STOP vẫn trùng từng byte với v0.32.
