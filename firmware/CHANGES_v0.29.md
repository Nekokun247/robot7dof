# Firmware v0.29 — robot chỉ chuyển động khi có quyền và khi biết mình đang ở đâu

> Các lệnh chạy từ thư mục gốc của repo (`robot7dof/`). `pc_tool.py` dùng chung cổng serial với bridge: tắt bridge trước khi chạy.

Bản đầu tiên của lộ trình v1.0.0. Chỉ giải quyết một nhóm: **điều phối chuyển động**. Giám sát lỗi khớp (kẹt, bám trễ, quá dòng)
thuộc v0.30 / v0.31.

## 1. Lỗi đã sửa

Cùng một test (`tests/test_motion_sim.c`, chạy nguyên mã firmware với bus CAN và 6 driver mô phỏng) trên v0.28.2 báo 160 lỗi, trên
v0.29 báo 0. Vài lỗi trong số đó chỉ do kiểu trả về đổi; các lỗi thật là những dòng dưới đây.

| Tình huống | v0.28.2 | v0.29 |
|---|---|---|
| MCU khởi động lại khi đang kẹp vật | gripper bị đưa về 1800 µs (rơi vật), J7 về 0 | không gửi lệnh chuyển động nào |
| HOME / START khi quỹ đạo đang chạy | điểm quỹ đạo vẫn được gửi tới driver đang home | huỷ quỹ đạo, dừng mọi motor, rồi mới homing |
| Quỹ đạo khi chưa homing | MCU vẫn nhận; chỉ bridge kiểm | MCU từ chối, kèm lý do |
| Driver mất nguồn rồi có lại | vẫn coi là "đã homing" dù gốc toạ độ đã mất | bỏ trạng thái homing, dừng cả robot, đòi homing lại |
| STOP rơi đúng lúc homing vừa được nhận (vài µs) | có thể bị bỏ qua | luôn huỷ được |
| J7 bị STOP, rồi chớp nguồn / lỏng dây | tự chạy tiếp về lệnh cũ | đứng yên, chờ lệnh mới |

Gripper được giữ nguyên hành vi cũ: chớp nguồn ngắn (≤ 3 s) thì tự kẹp lại, kể cả sau STOP, để không rơi vật.

## 2. Hành vi mới cần biết

- **Sau khi bật nguồn / reset, robot đứng yên.** Servo tự về vị trí khởi động khi được *cấp nguồn*; đó là việc của servo, firmware
  không can thiệp được.
- **Homing bắt đầu bằng J7 về 0°** (≥ 1 s), rồi mới tới các khớp bước. J7 không trả lời thì bỏ qua bước này.
- **Chưa homing:** quỹ đạo bị từ chối; `MOVE_JOINTS` / `MOVE_SYNC` (GUI, homing_tool) vẫn chạy nhưng tối đa 15 % tốc độ và gia
  tốc (`UNHOMED_JOG_PCT`), để đưa tay ra khỏi chỗ vướng. **Giới hạn khớp lúc này không bảo vệ được** vì gốc toạ độ chưa đúng.
- `SET_ZERO`, `HOME` từng driver (0x13) và lệnh thô đổi toạ độ làm khớp đó thành "chưa homing". Dùng `homing_tool` xong phải
  homing lại bằng START hoặc `/robot/home`.
- Quỹ đạo đang chạy thì `SET_ZERO`, lệnh thô làm motor chạy và lệnh riêng cho J7 bị từ chối. Gripper luôn nhận lệnh.
- STOP và các lệnh đọc luôn được nhận.

## 3. Xem robot đang ở trạng thái nào

```
python3 robot7dof_bridge/robot7dof_bridge/pc_tool.py /dev/ttyACM0 motion
```

In trạng thái, khớp đã homing, vì sao quỹ đạo chưa chạy được, lần từ chối và lần firmware tự dừng gần nhất. `pick_place`,
`move_pose` và GUI in cùng lý do đó thay cho `CONTROL_FAILED` trống. Bridge có thêm service `/robot/ready`; `pick_place` hỏi trước
khi bắt đầu.

## 4. Giao thức (chỉ thêm)

| Mục | Nội dung |
|---|---|
| Lệnh `0x2D` MOTION_STATUS | 31 byte, bố cục ở `Motion_BuildStatus` (`App/Src/motion.c`) |
| Telemetry byte 83 (trước là dự phòng, = 0) | 4 bit thấp: trạng thái; 4 bit cao: lý do chưa chạy được quỹ đạo |
| `ERR_NOT_HOMED` | nay cũng trả cho `STREAM_SETUP`, `STREAM_POINT`, `TRAJ_BEGIN` |

PC cũ chạy với firmware mới và ngược lại đều được; chỉ thiếu phần lý do.

## 5. Cách làm

- `App/Inc/motion_gate.h`: một bảng luật cho mọi lệnh gây chuyển động, thuần C. Trước đây mỗi đường lệnh tự kiểm một phần.
- Việc xin quyền và việc thực hiện nằm trong cùng một lần giữ mutex, nên homing và quỹ đạo không xen vào giữa nhau được.
- **Phát hiện driver mất nguồn:** sau homing, MCU đặt cờ Oac_TF trên driver (`50 01`, manual 5.6.3). Cờ nằm trong byte trạng thái vốn
  đã đọc định kỳ (5.5.15) và về 0 khi driver mất nguồn, nên không thêm tải CAN khi chạy. Driver không hỗ trợ cờ: mất liên lạc quá
  1 s thì coi như mất homing.

## 6. Hạn chế đã biết

- **Va chạm CAN lúc mở quỹ đạo.** `STREAM_SETUP` gửi 12 khung `F1` liền nhau; khung ID thấp thắng phân xử nên câu trả lời của J5/J6 có
  thể chờ quá 3–4 ms (`ZDT_REPLY_LOCK_MS`), và MCU phát cùng ID. Mô phỏng: khoảng 1 % số lần mở quỹ đạo. Có từ v0.26, chưa thấy trong
  log robot, CAN tự gửi lại. Dự kiến sửa ở v0.30.
- **Driver mất nguồn khi đang chạy:** chỉ kết luận được sau khi nó trả lời lại. Mô phỏng: mất 60 ms → dừng sau khoảng 0.3 s;
  300 ms → 0.5 s; 1800 ms → 2 s. Dừng ngay khi driver mới im lặng thuộc v0.31.
- `SERVO_RAW`, tắt giữ trục (`ENABLE 0`), nhả lực servo chưa bị chặn khi quỹ đạo đang chạy, như các bản trước.
- **Chưa kiểm trên robot:** driver có nhận lệnh `50` không và cờ có về 0 khi mất nguồn đúng như manual không (bước 3 và 6 dưới đây).

## 7. Kiểm tra trên robot

Tay ở chỗ trống, người đứng ngoài tầm với, sẵn sàng cắt nguồn.

| # | Làm | Đạt khi |
|---|---|---|
| 1 | Nạp firmware, `motion` | `Firmware 0.29.0`, `CHƯA HOMING` |
| 2 | Cho gripper kẹp vật nhẹ, nhấn RESET trên board | gripper, J7 và các khớp không nhúc nhích |
| 3 | START, xong thì `motion` | J7 về 0 trước, rồi J1–J6; `sẵn sàng`; cờ mất nguồn `đã đặt J1..J6` |
| 4 | Reset, chạy `pick_place` khi chưa homing | không chạy, in lý do CHƯA HOMING |
| 5 | Quỹ đạo **chậm**, đang chạy thì bật START. Lặp lại, lần này gửi STOP giữa lúc homing | robot dừng hẳn rồi mới homing; STOP làm homing dừng |
| 6 | Robot **đứng yên** và tay được đỡ: tắt rồi bật nguồn driver, `motion` | đòi homing lại, mục "Tự dừng" ghi driver mất nguồn |
| 7 | Homing, `pick_loop -n 20`, `linkdiag` | 20/20, 0 lỗi CAN mới |

Bước 3 in `driver KHÔNG hỗ trợ` thì vẫn dùng được (cách dự phòng ở mục 5), nhưng cần báo lại vì chớp nguồn dưới 1 s sẽ không bị phát hiện.
**Không rút dây CAN / dây nguồn khi robot đang chạy.**

Quay lại bản cũ: `git switch --detach 9654908`, build và nạp lại (`git switch -` để về nhánh đang dùng).

## 8. Đã kiểm trên máy tính

- `bash tests/run.sh`: 12 chương trình test và `check_config_sync.py` (đối chiếu hằng số firmware ↔ PC) đạt.
- 32 chuỗi lệnh ngẫu nhiên × 150 lệnh: không lần nào quỹ đạo chạy khi chưa homing, không điểm quỹ đạo nào lọt vào lúc homing.
- Bỏ lần lượt 12 luật khỏi mã: test phát hiện cả 12.
- Bridge: 111 test đạt. 7 test không chạy được trên máy kiểm vì thiếu ROS / OMPL / Coal; phần sửa trong `bridge_node`, `move_pose`,
  `pick_place` vì vậy mới chỉ kiểm cú pháp.
