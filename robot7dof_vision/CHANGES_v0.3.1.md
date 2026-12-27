# Thị giác v0.3.1 (24/12/2026)

Phiên bản của gói `robot7dof_vision` (trước đó 0.1.0), kèm hai sửa trong `robot7dof_bridge`. Firmware, UART, CAN không đổi.
Kiểm thử trên máy thật: `TEST_v0.3.1.md`.

## Đã sửa

| Lỗi | Trước | Nay | File |
|---|---|---|---|
| Độ sâu trôi theo thời gian (16/12: ván ra z = -8..-9 mm) | `inv_offset` cố định | mỗi giây đo lại mặt ván, so với z = 0 của world và bù ngay. Ảnh nền cũng được dịch theo | `board_ref.py` (mới), `depth_filter.py`, `obstacles.py`, `targets.py` |
| Khối bao phình theo tay, kẹt tới 60 s khi robot che | giữ nguyên khối | phần thấy được mà trống > 15 % diện tích khối thì thôi giữ | `obstacles.py` |
| Vùng mù chỗ robot đỗ lúc chụp nền | không bao giờ thấy vật cản ở đó | tự vá sau ~3 s thấy ván trống; `capture_background merge:=true` gộp hai lần chụp | `obstacles.py`, `capture_background.py` |
| Hụt TF một khâu trong một khung | mọi vật đang bị robot che bị xóa | giữ TF cũ 0.3 s; chỉ hủy xác nhận khi thiếu > 1 s | `obstacle_detector.py` |
| Vật YOLO chưa tới lượt gắp | bị bỏ qua, robot có thể va | là vật cản bình thường; chỉ vật đang gắp / đang cầm / đã thả được bỏ qua | `obstacle_detector.py`, `pick_place.py`, `hmi_monitor.py` |
| Kích thước vật gắp đo thiếu ~4 mm | mặt nạ YOLO hụt viền | nở 4 px rồi loại theo độ cao | `targets.py` |
| Thời gian giữ tính theo số khung | 30 fps giữ ngắn hơn 10 fps 3 lần | tính theo giây | `obstacles.py` |
| Bù độ sâu sau khi căn ảnh | lệch ngang ~0.7 px | bù ngay trong phép chiếu | `preprocess.py` |
| Đoạn đi xa bị nén thời gian (xem dưới) | 3.55 s còn 0.66 s | đúng thời gian | `move_pose.py`, `robot_bridge.py` |

**Đoạn đi xa bị nén (lỗi cũ, thấy khi chạy lại kịch bản S03).** Khi đường làm mượt có hàng trăm điểm sát nhau, `time_law` tạo gai vận tốc
(J7 494 °/s), bridge lấy gai đó làm giới hạn và nén cả đoạn. Thường MCU từ chối (`CONTROL_FAILED`, "điểm vượt giới hạn / nhảy quá xa"),
nhưng cũng có lần robot ảo đã chạy đoạn 3.41 s trong 1.04 s. Nay `time_law` không còn gai, và bridge không bao giờ vượt bảng vận tốc /
gia tốc khớp của firmware. 12 đoạn bình thường đem so vẫn cùng thời gian và cùng đỉnh vận tốc, gia tốc như trước.

## Giảm tải

- Luồng độ sâu HD nghỉ khi không ai dùng (chỉ chạy 1 khung/s để đo trôi); có làn nhanh thì tối đa 15 khung/s.
- `camera_view` xem độ sâu của làn nhanh (640x360). Muốn xem / chụp độ sâu đã lọc ở HD: `view_hd:=true`.
- `config/fastdds_large_image.xml` (tùy chọn, chưa bật): vùng nhớ chung 64 MB cho ảnh HD. Trên máy thử nhận 2-4 Hz → 30.8 Hz.

## Hành vi thay đổi cần biết

- `yolo:=true`: vật gắp chưa tới lượt hiện là vật cản. Muốn như cũ: `ros2 param set /obstacle_detector exclude_all_targets true`.
- Tấm phẳng che gần hết ván và dày dưới ~20 mm sẽ bị hiểu là mặt ván đã trôi. Chỉ đặt vật rời lên ván.
- Tự bù trôi cần hiệu chuẩn Phần B (`camera_world.yaml`). Không có thì chạy như trước. Tắt: `auto_offset:=false`.
- **Khi hiệu chuẩn lại Phần B phải chạy camera với `auto_offset:=false`**, nếu không độ sâu bị ép theo hiệu chuẩn cũ và phép so "độ sâu − PnP" mất ý nghĩa.

## Tham số mới

`camera.launch.py`: `auto_offset` (true), `hd_rate` (15), `view_hd` (false), `yolo_params` (trống). Với `enhance:=false`, YOLO nay nhận ảnh màu gốc.
`depth_filter`: `board_rect_mm`, `board_z_mm`, `board_exclude_mm`, `auto_offset_max`, `skip_idle`, `max_hz`; topic trạng thái `/depth_filter_fast/status`.
`obstacle_detector`: `hold_s`, `free_s`, `empty_frac`, `track_bg`, `heal_checks`, `exclude_all_targets`, `robot_tf_hold_s`, `robot_tf_grace_s`.
`/task/state` có thêm `known`, `held`; các trường cũ không đổi.

## Chưa làm

- Vật đen / bóng không có độ sâu vẫn **không được thấy**. Cần ảnh thật để làm.
- Khối bao vật lõm (chữ L) vẫn lớn hơn vật thật.
- Đường có góc gấp sát vật cản vẫn có thể vượt bảng gia tốc khớp tại chỗ gấp (một đoạn S03: 5.3 lần trong mô phỏng, trước 6.8 lần).

## Đã kiểm chứng (chỉ mô phỏng, chưa có camera / robot thật)

- `pytest`: thị giác 116 đạt; bridge 276 đạt, 1 hỏng, 26 bỏ qua. Bài hỏng (`test_lossy_link`, mất gói ngẫu nhiên) cũng hỏng thất thường với mã cũ.
- 9/9 kịch bản `pick_place` trên robot ảo; S03 thêm 6/6.
- Vòng kín: `test/sim/fake_camera.py` (độ sâu thô 1280x800 có nhiễu, lỗ, trôi, robot che) → lọc → vật cản + YOLO giả → `pick_place --from-yolo --loop`:
  gắp 2/2 vật; độ sâu nhảy 7 mm giữa chu trình không sinh vật cản giả, không làm robot dừng.
