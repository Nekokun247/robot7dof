# Firmware v0.31.1: hết giật khi chạy trực tuyến

## Kết quả v0.31.0 trên robot (24/12/2026)

| | A: cũ | B: mới × 1.0 | C: mới, tới × 0.5 |
|---|---|---|---|
| Rung cuối hành trình (người dùng chấm) | 3 | 2 | **1** |
| Lệch đường lớn nhất J1–J6 | 1.34° | 0.05° | 0.05° |
| Đầu công cụ (tính từ encoder motor) | 9.5 mm | 0.2 mm | 0.3 mm |

`pick_loop` 20/20 với C, 0 lỗi CAN/UART. **Từ bản này C là cấu hình mặc định.**

Trực tuyến vẫn giật, dù J1–J6 bám sát (lệch ≤ 0.07°, trễ 10 ms) và không hụt điểm. Vậy lệnh gửi xuống bị giật, hoặc khớp giật là J7, khớp duy nhất không có trong báo cáo bám.

## Nguyên nhân

1. **J7 chạy rồi đứng, 10 lần/s (firmware, có từ v0.19).** Mỗi 100 ms J7 nhận đích ở trước 200 ms. Quỹ đạo nạp trước có 1.3 s trong bộ đệm nên đủ. Trực tuyến chỉ có khoảng 70 ms, nên J7 tới đích sớm rồi đứng chờ. Mô phỏng ở 5 °/s: đứng yên 40 % thời gian khi đệm 7 điểm, 80 % khi đệm 3 điểm, giữa các lần đứng vọt tới 9–27 °/s.
2. **Tăng và hãm tốc đột ngột (PC, `online_cbf.py`).** Tốc độ dọc đường tăng thẳng trong 0.3 s, gia tốc nhảy bậc ở mỗi đầu đoạn. Vận tốc khớp còn đi bậc thang ở từng đỉnh của đường 80 điểm. Mô hình khung đàn hồi 4 Hz: lắc gấp khoảng 2–3 lần quỹ đạo nạp trước.

Cả hai không phải do v0.31.0, và nằm ngoài phần v0.31.0 đã sửa.

## Thay đổi

| File | Thay đổi |
|---|---|
| `firmware/App/Src/traj.c` | Bộ đệm ngắn hơn 200 ms mà quỹ đạo chưa hết: đích J7 kéo dài theo tốc độ đang có, trong giới hạn khớp. Mô phỏng: 4.6–5.3 °/s, không lúc nào đứng |
| `firmware/App/Src/robot.c` | Hết quỹ đạo: J7 được chốt đúng điểm cuối |
| `robot7dof_bridge/.../online_cbf.py` | Tăng và hãm tốc dạng chữ S trong 0.8 s; đổi hướng dần quanh đỉnh. Mỗi đoạn trực tuyến dài thêm khoảng 0.3 s |
| `robot7dof_bridge/config/bridge.yaml` | Cấu hình C là mặc định (`driver_smooth` 4, `driver_lead_pct` 100, `driver_acc_min_factor` 0.5, `online_f1_acc_dps2` 120). **Cần firmware từ v0.31** |
| `online_check.py` | Thử được riêng J7: `--joints 7` |
| Test | J7 trực tuyến trong `test_motion_sim.c`; 2 test tốc độ và đổi hướng trong `test_online.py` |

Phản ứng khi né vật cản không đổi: giới hạn gia tốc của CBF-QP giữ nguyên.
Mất liên lạc giữa đường: J7 đi thêm tối đa khoảng 200 ms rồi đứng.

## Bổ sung (24/12/2026, chỉ ở PC): giật mạnh ở nâng / hạ khi trực tuyến

**Firmware không đổi, vẫn v0.31.1, không cần nạp lại.**

Robot thật: đi xa hết giật (0/3), nâng/hạ vẫn 3/3. Chuỗi điểm lệnh ghi được cho thấy lệnh J2 đổi chiều 3–4 lần trong 0.5 s ở cuối đoạn hạ và đầu đoạn nhấc (−0.3 → +2.5 → −3.6 → +1.2 → −3.6 °/s). Hai nguyên nhân ghi ở trên có thật nhưng **không phải** nguyên nhân của phần này.

**Nguyên nhân:** bộ điều khiển trực tuyến luôn cộng thêm một "mục tiêu phụ" đẩy các khâu sát nhau ra xa. Ở tư thế gắp, ngón kẹp cách đế 27 mm nên nó đẩy J2 tới 4.5 °/s, kéo robot khỏi đường thẳng, rồi tắt đột ngột khi hết đường và robot bật trở lại. Lúc sắp kẹp, đầu công cụ lệch ngang tới 2.5 mm và cao hơn đích 3 mm. Quỹ đạo nạp trước không dùng phần này nên không giật.

| Chạy lại đoạn hạ + nhấc + đi xa với mesh thật | Dữ liệu robot | Sau khi sửa (mô phỏng) |
|---|---|---|
| Gia tốc lệnh lớn nhất J1–J6 | 237 °/s² | 24 °/s² |
| Bước nhảy J7 ở chỗ nối đoạn (gia tốc) | 344 °/s² | 2 °/s² |

| File | Thay đổi |
|---|---|
| `online_cbf.py` | Mục tiêu phụ chỉ bật khi có vật cản động ở gần, bật và tắt dần trong 0.5 s. Ràng buộc CBF chống va chạm vẫn luôn bật |
| `online_cbf.py`, `online_exec.py` | Đoạn sau đi tiếp từ điểm lệnh cuối của đoạn trước, không từ góc đọc về (J7 đọc về nhiễu, từng nhảy 1.9°) |
| `test/test_online.py` | 3 test mới |
| `online_cbf.py`, `online_exec.py` | In phiên bản bộ điều khiển (`CONTROLLER_REV`) lúc khởi động; sau mỗi đoạn in gia tốc lớn nhất của lệnh và nấc nhảy ở chỗ nối, cảnh báo `LỆNH GIẬT` khi vượt mức |

### Bản 24/12-4: giật lúc bắt đầu nhấc vật

Bản 24/12-3 chạy trên robot: đi xa, hạ và rút tay không đã êm; riêng bước nhấc vật còn giật mức 2, nhật ký báo J2 115 °/s².
Đường nhấc được lập trước lúc kẹp, với góc J7 lệch 0.6° so với góc thật. `pick_place` ghép góc thật vào đầu đường, nên robot xoay J7 bù chênh lệch trong 0.4 s rồi bật J2, J6 trong một nhịp 10 ms.
`join_start` nay bỏ điểm ghép và rải độ lệch dọc đường. Mô phỏng: 115 → 17 °/s², đích giữ nguyên. Thêm test với J7 lệch −2.5° đến +1.5°.

### Bản 24/12-5: núm chỉnh để tìm nguyên nhân rung cuối hành trình

Bản 24/12-4 trên robot: đi xa, hạ, nhấc đều 0/3; cuối hành trình 2/3, như nhau ở tốc độ 0.2 và 0.4. Hành vi mặc định không đổi so với 24/12-4.

- `pick_place --online-stop <s>`: thời gian hãm về đích (mặc định 0.8).
- `online_f1_acc_dps2` đọc lại ở mỗi phiên trực tuyến, đổi được bằng `ros2 param set` khi launch đang chạy.
