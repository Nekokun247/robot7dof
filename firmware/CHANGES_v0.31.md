# Firmware v0.31.0: gửi đích trước, chạy êm và bám đường sát hơn

**Mặc định TẮT.** Nạp xong mà không đổi cấu hình thì robot chạy y như v0.30.1. Bật bằng `bridge.yaml` (xem `TEST_v0.31.md`).

## Vì sao robot còn rung (dữ liệu 23/12/2026, v0.30.1)

Bus CAN, UART và nhịp MCU đều sạch: 0 lỗi, 0 nhịp lệch quá 1 ms, trực tuyến không hụt điểm nào giữa đường. Rung đến từ cách driver chạy giữa hai điểm.

1. **Gia tốc F1 × 3.0.** Giữa hai điểm, driver tăng rồi hãm với đúng gia tốc F1. Tốc độ khớp nhấp nhô `a·dt/2`, 50 lần/s (100 lần/s khi trực tuyến). J5, J6 ở × 3.0 là 540 °/s², tức 5.4 °/s ở 20 ms. Đoạn nào khớp chạy chậm hơn mức đó (cuối hành trình) thì motor dừng hẳn rồi chạy lại ở từng điểm.
2. **Điểm gửi xuống làm tròn 0.01°.** Ở chu kỳ 10 ms, 0.01° tương đương 1 °/s, nên khớp đi chậm nhận lệnh lúc nhanh lúc chậm. Trong mô hình bước nâng 80 mm trực tuyến, riêng việc này chiếm khoảng một nửa phần rung tần số thấp ở J1, J2.

Không thể chỉ hạ gia tốc: driver tụt lại sau đường một quãng `v²/2a`, gia tốc càng thấp càng lệch.

## Cách sửa

MCU gửi đích = điểm quỹ đạo + `v²/2a`. Driver giữ được tốc độ mà không phải tụt lại, nên hạ được gia tốc. Vị trí và tốc độ lấy từ 9 điểm quanh điểm đang phát, bỏ được sai số làm tròn.

| Mô phỏng (driver chạy hình thang, đúng luật đã đo trên robot) | Trước | v0.31 |
|---|---|---|
| Lệch đường, 6 khớp cùng đi 15° (nguyên firmware, gia tốc × 1.0) | 0.52° | 0.03° |
| Trễ | 70 ms | 18 ms |
| Nâng 80 mm trực tuyến, rung tần số thấp J1 / J5 (°/s²) | 20 / 37 (× 3.0) | 7 / 6 (120 °/s²) |
| Nâng 80 mm nạp trước, rung tần số thấp J1 / J6 (°/s²) | 28 / 84 (× 3.0) | 9 / 29 (× 1.0); 5 / 14 (× 0.5) |

Đây là số mô phỏng. Độ rơ tay kẹp, độ võng và cộng hưởng của khung **không** có trong mô hình.

## Thay đổi

| File | Thay đổi |
|---|---|
| `firmware/App/Inc/traj_shape.h` (mới) | Làm mượt, quãng gửi trước, chặn đích lùi |
| `firmware/App/Src/traj.c`, `robot.c` | Dùng cho chế độ 3; chốt đúng điểm cuối khi xong; stack task quỹ đạo 512 → 640 từ |
| `firmware/App/Src/pc_link.c` | `TRAJ_BEGIN` nhận thêm 2 byte tuỳ chọn: `u8 smooth`, `u8 lead_pct`. Gói cũ 5 và 8 byte giữ nguyên |
| `robot7dof_bridge/config/bridge.yaml` | `driver_smooth`, `driver_lead_pct`, `driver_acc_min_factor`, `online_f1_acc_dps2` |
| `traj_runner.py`, `robot_bridge.py`, `bridge_node.py`, `pc_tool.py`, `sim_link.py`, `online_check.py` | Truyền tham số. Bật mà firmware cũ hơn v0.31 thì báo rõ, robot không chạy |
| `tests/test_traj_shape.c`, `test_motion_sim.c`, `test/test_shape_params.py` | Test mới |

## Hành vi cần biết

- **STOP** không đổi: dừng ngay, không lệnh chạy nào ra sau đó.
- **Mất liên lạc hoặc bị cắt giữa đường:** robot hãm hết quãng `v²/2a` rồi đứng, không quay đầu. Trước đây nó đang tụt lại nên dừng gần điểm cuối đã gửi; giờ có thể dừng quá điểm đó tối đa `v²/2a` (20 °/s ở 120 °/s²: 1.7°).
- **Né vật cản động (trực tuyến)** hãm tới 4 rad/s² = 229 °/s², cao hơn 120 °/s² của driver: robot dừng xa hơn tính toán một chút. Chưa thử với vật cản động ở v0.31.
- **J7** không đổi trong bản này.
