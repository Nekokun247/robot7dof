# Vision v0.4.17 — T24-A/B/C trên ROS 2 Jazzy và WSL2

T24 đo với tải dịch vụ của T23, một hộp lớp `hop` 28 × 28 × 92 mm cố định, Unity kết nối,
TF đủ và Planning Scene hoạt động. Giữ robot khóa chuyển động trong cả ba
lượt. Giữ nguyên camera, nền, hiệu chuẩn, engine FP16 raw-NMS đã xác thực,
XML Cyclone DDS, QoS và giới hạn tuổi dữ liệu. Không bật ghi CSV, không
dùng `--images`, không mở thêm trình xem ảnh trong khi đo.

## 1. Cập nhật và kiểm tra build

Dừng launch camera và endpoint cũ. Mở terminal WSL mới ngoài venv.

~~~bash
cd ~/ros2_ws/src/robot7dof &&
git switch gpt/main &&
git pull --ff-only origin gpt/main &&
git log -1 --oneline &&
cd ~/ros2_ws &&
source /opt/ros/jazzy/setup.bash &&
colcon build --packages-select robot7dof_bridge robot7dof_vision --symlink-install &&
source install/setup.bash &&
ros2 run robot7dof_vision vision_engine --version &&
python3 -c 'from importlib.metadata import version; print(version("robot7dof-vision"))' &&
python3 - <<'PY' &&
from robot7dof_vision import _fit, _projection, _spatial
print(_fit.project_edges, _fit.edge_scores, _projection.project)
print(_spatial.min2, _spatial.temporal, _spatial.fill_candidates)
PY
test -r "$HOME/vision_rx.xml" && echo "XML OK"
~~~

Chỉ đo khi cả CLI và metadata đều là 0.4.17, đủ sáu hàm và đọc được XML của T23.
Nếu thiếu hàm, kiểm tra g++, python3-dev, log build và workspace đã source.
Không cần xuất lại engine. Nếu XML đã kiểm chứng nằm ở chỗ khác, sửa
đường dẫn trong cả bước kiểm tra và lệnh camera bên dưới.

Trong **mỗi terminal** chạy lệnh sau. Giữ cùng ROS_DOMAIN_ID đã dùng ở T23
cho tất cả dịch vụ. Giữ CYCLONEDDS_URI hiện có. Launch chỉ dùng tệp riêng
cho các tiến trình Vision.

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
printf 'ROS_DOMAIN_ID=%s\n' "${ROS_DOMAIN_ID:-0}"
~~~

## 2. Khởi động một endpoint và một camera

**Terminal 1 — Unity**. Với cổng 10000 như log T23, chạy

~~~bash
LOG="$HOME/T24_unity_$(date +%Y%m%d_%H%M%S).log"
ros2 run robot7dof_bridge unity_endpoint --ros-args \
  -p ROS_TCP_PORT:=10000 -p vision_preview_hz:=5.0 -p unity_shared_subscriptions:=true \
  -r /camera/color/image_raw/compressed:=/vision/unity/color/compressed \
  2>&1 | tee "$LOG"
~~~

Nếu endpoint đã được launch tự động, thay đối số của chính tiến trình đó.
Không chạy endpoint thứ hai. Giữ nguyên tên topic bên Unity, địa chỉ kết
nối, chỉ xem YOLO như T23. Chỉ remap tại endpoint.
Nếu thiếu remap, endpoint tiếp tục nhận JPEG gần 30 Hz trước khi bỏ bớt.
Nếu remap nhưng không bật vision_v0410, Unity sẽ thiếu ảnh RAW.

**Terminal 2 — Camera**. Giữ dịch vụ robot, TF và scene như T23.

~~~bash
export YOLO_VENV="$HOME/venvs/yolo"
ros2 launch robot7dof_vision camera.launch.py \
  yolo:=true obstacles:=true enhance:=true yolo_backend:=trt \
  hd_threads:=3 fast_threads:=2 hd_rate:=15 color_rate:=0 \
  dynamic_obstacles:=true vision_v048:=true vision_v049:=true vision_v0410:=true vision_v0411:=true vision_v0412:=true vision_v0413:=true vision_v0414:=true vision_v0415:=true vision_v0416:=true vision_v0417:=true band_schedstat_every:=8 \
  vision_dds_rx:=true vision_dds_rx_xml:="$HOME/vision_rx.xml" \
  align:=sw capture_guard:=true yolo_overlap:=true camera_image_qos:=default
~~~

**Terminal 3 — Xác minh trước khi đo**. Khi Unity đang kết nối, chạy

~~~bash
ros2 topic info -v /vision/unity/color/compressed
ros2 topic info -v /targets/debug/compressed
ros2 param get /yolo_detector pair_grace_s
ros2 param get /UnityEndpoint unity_shared_subscriptions
ros2 param get /obstacle_detector vision_v0417
ros2 param get /depth_pipeline vision_v0417
ros2 param get /depth_pipeline band_schedstat_every
ros2 param get /yolo_detector vision_v0417
ros2 param get /color_enhance vision_v0417
ros2 param get /yolo_detector color_box_mm
ros2 param get /yolo_detector smooth_hold
ros2 param get /yolo_detector confirm_stable
~~~

- Năm tham số boolean phải là True và pair_grace_s bằng 0.08; band_schedstat_every=8.
  Kiểm tra kích thước [28.,28.,92.], smooth_hold=0 và confirm_stable=3.
- Trong log, xác nhận [shared] và ảnh /targets/debug/compressed được
  chuyển đều. T23 khoảng 40 ảnh mỗi 10 giây. Không đăng ký thêm RAW
  trong lúc đo. Giữ remap để khi chuyển về RAW sau thử nghiệm không
  kéo luồng 30 Hz. Nếu có lỗi /get_planning_scene lúc khởi động,
  chờ dịch vụ sẵn sàng, xác nhận đồng bộ scene trước khi bắt đầu.
- Giữ cùng nguồn điện, chế độ hiệu năng laptop, tải WSL, vị trí camera,
  vật gắp và các vật cản như T23. Chỉ di chuyển vật cản ở lượt B và C.

## 3. Nghiệm thu T24-A/B/C

Giữ camera và endpoint chạy liên tục. Trong terminal 3 đặt mã phiên mới.

~~~bash
SESSION="$HOME/vision_bench/T24_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"
echo "$SESSION"
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/A" --label T24_A_v0417 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates
~~~

A giữ toàn bộ cảnh tĩnh. Chờ A kết thúc. B di chuyển một vật cản trong
vùng quan sát, dừng và đổi chiều, giữ vật gắp đứng yên, tránh che vật gắp.
Trong cùng terminal chạy

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/B" --label T24_B_v0417 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates --dynamic-obstacles
~~~

Sau B, chạy đoạn sau trong terminal 3. Hàm kiểm tra tất cả các điều kiện
của benchmark, nhãn, phiên bản, cấu hình thực tế, thời lượng và tuổi đỉnh.
Nếu có lỗi, giữ lại log, dừng ở B và phân tích trước khi đo dài.

~~~bash
kiem_tra_t24() {
python3 - "$SESSION" "$@" <<'PY'
import json, math, sys
from pathlib import Path

nodes = ("/depth_pipeline", "/depth_filter_fast", "/depth_filter",
         "/obstacle_detector", "/color_enhance", "/yolo_detector")
failed = []
for run in sys.argv[2:]:
    d = json.loads((Path(sys.argv[1]) / run / "summary.json").read_text())
    report = d["integration_checks"]
    checks = report["checks"]
    duration = d["duration_s"]
    ok = (d["label"] == f"T24_{run}_v0417" and d["vision_package_version"] == "0.4.17"
          and not d["interrupted"] and not d["active_image_probe"]
          and d["minute_gates"] is True and d["expected_targets"] == 1 and not d["missing_expected"]
          and all(d["node_metadata"][n]["vision_v0417"] is True
                  and d["node_metadata"][n]["vision_v0416"] is True for n in nodes)
          and all(d["node_metadata"][n]["band_schedstat_every"] == 8 for n in nodes[1:3])
          and math.isfinite(duration) and duration >= (900 if run == "C" else 300)
          and report["passed"] is True and checks["exact_target_count_fraction"]["value"] == 1
          and checks["scene_ok_fraction"]["value"] == 1)
    trace = d["obstacle_peak_trace"]
    profile = "stationary_single_target" if run == "A" else "dynamic_obstacles"
    ok = (ok and report["profile"] == profile
          and checks["obstacle_peak_age_ms"]["value"] <= 200
          and trace["intervals_over_200ms"] == 0
          and d["obstacle_peak_episodes"]["complete"] is True
          and d["obstacle_peak_episodes"]["count"] == 0
          and len(d["minute_windows"]) == math.ceil(duration / 60)
          and all(w["intervals_over_200ms"] == w["target_count_errors"] == 0
                  for w in d["minute_windows"]))
    print(run, "PASS" if ok else "FAIL", duration, "s",
          [k for k, v in checks.items() if not v["passed"]])
    if not ok:
        failed.append(run)
if failed:
    sys.exit("Kiểm tra lại " + ", ".join(failed))
PY
}
kiem_tra_t24 A B
~~~

Chỉ chạy C sau khi A và B đạt. Giữ nguyên dịch vụ, di chuyển vật cản
như B từng đợt trong suốt 15 phút. Ghi thời điểm thay đổi cảnh.

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 900 --warmup 10 \
  --out "$SESSION/C" --label T24_C_v0417 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates --dynamic-obstacles
~~~

Sau khi C kết thúc, chạy lại hàm trong cùng terminal. Có thể kéo dài C lên
1800 giây bằng cách đổi --seconds, khi đó tự kiểm tra duration_s ≥1800.

~~~bash
kiem_tra_t24 A B C
~~~
Lưu `summary.json`, `events.jsonl` và `obstacle_peak_episodes.jsonl` của từng lượt A, B, C cùng log endpoint. Ghi lại vị trí chuẩn của vật mẫu trong hệ world,
vị trí đo cùng điểm tham chiếu và mốc che khuất nếu có.

| Chỉ tiêu chính | Yêu cầu |
|---|---|
| Obstacle | ≥25 Hz, tuổi P95 ≤100 ms |
| Số Target | Đúng 1 mục trong từng bản tin, không dùng mục giữ lại |
| Target | ≥12 Hz, tuổi P95 ≤250 ms |
| Mỗi phút đầy đủ (không chỉ trung bình toàn lượt) | Target ≥12 Hz, Obstacle ≥25 Hz |
| CPU trung bình toàn hệ thống | ≤65% |
| Scene OK, robot TF đủ | 100% |
| A, B và C | Tuổi đỉnh Obstacle ≤200 ms, không lỗi timestamp |
| B và C | ≥30 khung thấy chuyển động |
| Sai số vị trí vật mẫu | <5 mm, đo riêng với chuẩn vật lý |

Cả ba `integration_checks.passed` phải đúng. Giữ tất cả kiểm tra còn lại
trong benchmark. Tần số và độ ổn định không chứng minh độ chính xác tuyệt
đối. Kết quả này chưa xác nhận vòng điều khiển STM32 hay vận hành tránh
vật động trên robot thật.


## 4. Đối chiếu với T23 và chẩn đoán T24

Mốc T23-A: 24/27, Target gap 519,55 ms, Obstacle peak 279,30 ms
(6 khoảng vượt 200 ms), phút thấp nhất Target 11,55 Hz.
T23-B: 27/29, Target gap 502,09 ms, Obstacle peak 222,53 ms
(5 khoảng vượt 200 ms). Cả hai vẫn đúng 1 Target, Scene OK và TF đầy đủ.
Không thay đổi giới hạn, không nới ngưỡng để đạt PASS.

- HD: v0.4.17 bỏ pre-register yield và post-register yield khi profile mới
  bật. CaptureRateGate là điểm quyết định duy nhất cho cadence, vẫn giữ
  cap 14/12/8/4 Hz và giới hạn người vận hành. Với nguồn liên tục, capture
  hợp lệ, worker sẵn sàng: có thể tái neo pha khi chờ từ 250 ms (hoặc
  chu kỳ đang yêu cầu nếu dài hơn). Không ép xuất ảnh cũ; stale,
  queue/overwrite, mất nguồn, scheduler stall vẫn có thể làm gap lớn.
  Xem hd_cadence_recovery, rate_skip, hd_admitted_hz, hd_admission_pressure.
  hd_pre_register_yield và hd_yield_fast phải không tăng.
- Fast: xem registration_input_age_ms, registration_output_age_ms,
  filter_start_age_ms, preprocess_ms, queue_ms, band*_work_ms,
  band*_offcpu_ms và band_serial. Fast mặc định song song; đủ ba khung
  liên tiếp có CPU <=12 ms, wall <=22 ms và wall-CPU >=4 ms mới thử
  tuần tự khi pressure>=2 và queue<=10 ms. Nếu CPU >12 hoặc wall>18 ms
  sau lần thử, nghỉ ít nhất 30 khung lọc trước khi thử lại. Mất liên tục,
  lỗi hoặc hết hạn sau lọc hủy trạng thái thử. Fast bỏ trước bàn giao
  nếu không còn reserve lọc 12 ms cũ; timestamp không đổi.
- Obstacle: dựa trên thời gian xử lý đã đo, reserve toàn tuyến cục bộ
  20–60 ms + 10 ms dự phòng truyền; reserve trước tracker 10–35 ms
  + 10 ms. Không biến khung bỏ thành cảnh rỗng hoặc làm mới stamp.
  Giữ cổng output 200 ms hiện có. Xem obstacle_input_budget_skip,
  obstacle_track_budget_skip, stale_output_skip, obstacle_reserve_ms.
  Nếu bỏ nhiều khung, gap/peak có thể tăng: không coi việc giảm số
  bản tin cũ là nghiệm thu. Không đảm bảo deadline trên WSL2.
- Tracker: ở mép ảnh, so sánh thay đổi nửa bề rộng OBB theo hướng
  dịch chuyển đo được, không dùng chênh kích thước đã sắp xếp đơn thuần.
  Nếu thấy một biên đứng yên và biên còn lại đổi, giảm ảnh hưởng vào
  vận tốc; nếu hai lần đo liên tiếp cho chuyển động cùng hướng với
  thay đổi bề rộng nhỏ, cho phép KF phản ứng bình thường. Giữ hiệu chỉnh
  tâm, cập nhật kích thước, Joseph covariance và nguyên tắc giữ/loại
  track khi che khuất. Xem edge_shape_updates, edge_coherent_updates,
  edge_velocity_updates, max_velocity_step_mps. Đo chuyển động có chuẩn
  (dừng, đảo chiều, cạnh ảnh); không kết luận sai số tốc độ từ log không
  có ground truth. Không kiểm thử trên robot chạy thật.
- P2: obstacle_peak_episodes.jsonl được phân tích *sau* khi ghi xong
  benchmark, một dòng cho mỗi interval vượt 200 ms (kể cả cuối lượt).
  previous_capture_ns và next_capture_ns liên kết Fast/Obstacle theo
  capture stamp (dung sai làm tròn 1 us); context gồm frame, decision
  và heartbeat, counter/session/seq, kể cả telemetry đến sau kết quả.
  missing_capture_stages và context_truncated cho biết thiếu chứng cứ;
  không coi timestamp gần đúng là cùng khung, không suy diễn CPU
  scheduler chỉ từ thời điểm nhận telemetry. File rỗng là bình thường
  nếu không có vi phạm. Giữ nguyên kiểm tra minute_gates.
- Đối chứng: dừng camera rồi chạy lại với vision_v0417:=false, giữ
  vision_v0416:=true và mọi tham số khác. Đây là hành vi v0.4.16 với
  benchmark mới. Đổi label/thư mục; không dùng lượt đối chứng để
  nghiệm thu T24. Không thay đổi XML, engine, Unity hoặc firmware.
- Nếu Target mất: giữ hướng dẫn ghi evidence ở TEST_v0.4.16.md, ngoài
  A/B/C. Nếu cần điều tra scheduler, đổi band_schedstat_every riêng
  trong lượt đối chứng; không dùng lượt đó để nghiệm thu profile mặc định.

## 5. Giới hạn

T24 kiểm chứng tích hợp Vision trên laptop cụ thể. Độ chính xác vị trí
<5 mm phải được kiểm bằng chuẩn vật lý; không suy ra từ độ lặp lại.
Đây không phải chứng nhận an toàn, không kiểm chứng CAN/UART hay
độ trễ điều khiển STM32. Giữ robot khóa chuyển động.

## 6. Kiểm chứng phát triển

- Mô phỏng 3.000 khung 30 Hz, cùng chuỗi mức áp lực: v0.4.16 có
  khoảng admission lớn nhất 366,7 ms, v0.4.17 là 266,7 ms.
  Trạng thái ổn định 14/8/4 Hz và trần người vận hành 2 Hz vẫn đúng.
  Đây là bài toán cadence tổng hợp, không phải phát lại pipeline ROS.
- Kiểm thử tập trung cuối cùng: 266 đạt, 2 bỏ qua (thiếu torch/rclpy).
  Bao gồm khởi tạo YOLO giả lập, đường admission HD, quyết định
  Obstacle trước tracker, giữ dấu thời gian, chuyển động/đổi chiều,
  covariance, và trace có telemetry muộn/mất mẫu.
- Lượt kiểm thử rộng: 448 đạt, 5 bỏ qua, 2 không đạt. Ba tệp test
  phụ thuộc rclpy không thể thu thập trong môi trường host. Test
  target_in_world_transform thiếu rclpy; test_fast_filter_matches_speed_budget
  vượt 60 ms trong lượt rộng, tái hiện trên baseline v0.4.16 (~60,09 ms)
  khi chạy riêng, v0.4.17 đạt ở lần chạy lại. Không chứng minh tốc độ
  mục tiêu trên RTX 3050/WSL2. Không sửa/nới ngưỡng test.
- Build sạch và import thành công _spatial, _fit, _projection.
  Đọc lại khoảng đỉnh thực tế T23 A/B (279,30/222,53 ms): sidecar
  nối được cả Fast và Obstacle của capture trước và sau ở cả hai
  khoảng. Không phải replay inference hay kiểm chứng đạt deadline.
- Không đổi SDK, TensorRT, cấu hình CycloneDDS, camera calibration,
  hình học robot, firmware, MoveIt2 hoặc mã Unity. Chưa xác minh
  ROS2 Jazzy thật, camera, GPU, Unity hay vòng điều khiển robot.

## 7. Rà soát độc lập sau bản sửa version CLI

Giữ tên phiên bản 0.4.17; dùng commit Git để phân biệt bản đã rà soát với
commit phát triển đầu tiên và bản sửa CLI. Không cần xuất lại engine.

- P0 — Obstacle: một outlier nâng reserve tới trần có thể làm tất cả
  khung sau bị từ chối, không có mẫu xử lý mới để giảm reserve. Mỗi cổng
  full/tail nay có phục hồi riêng: giảm 15% sau tối thiểu 67 ms có các
  lần từ chối còn khả thi tại reserve sàn. Không giảm dưới sàn cũ,
  không chấp nhận stamp lỗi/hết hạn, không đổi cổng output 200 ms;
  công việc đã xử lý xong tiếp tục cập nhật reserve theo thời gian đo.
  Xem obstacle_full_reserve_recovery và obstacle_tail_reserve_recovery.
  Đây là cơ chế tránh tự khóa, không phải bảo đảm deadline; khi quá tải
  thật có thể tốn thêm một số lần thử xử lý.
- P1 — Tracker: bằng chứng chuyển động liên tiếp ở mép ảnh chỉ tồn tại
  qua các quan sát sạch, liên tục; mất/giữ track, nhiễm mặt nạ và
  reset_free do mất TF không được mang bằng chứng cũ vào lần đo kế.
  Không đổi ngưỡng tốc độ, bộ lọc KF, kích thước hoặc transform.
- P1 — Bảo vệ các flag vision_v* ở Depth Pipeline, Color, Obstacle
  và YOLO, cùng một số tham số khởi tạo liên quan đến lane/guard.
  Muốn đổi profile phải dừng rồi launch lại, không dùng ros2 param
  set để làm đối chứng. Không thay cơ chế cập nhật tham số động
  vốn có của bộ lọc.
- P2 — Benchmark: ghi sidecar khi mất toàn bộ kết quả Obstacle nếu
  --expect-obstacles; đánh dấu coverage không đầy đủ khi stamp
  thiếu/trùng/lùi hoặc tuổi không hợp lệ. Khi mất hết kết quả, khoảng
  silence là thời gian quan sát, không phải tuổi của một capture.
  Tuổi nhận kết quả JSON nay đo lúc vào callback thay vì sau
  parse/ghi log (result_age_clock=callback_entry, received_ns trong
  events.jsonl); không thay ngưỡng nhưng T23 và T24 có khác biệt nhỏ
  về điểm đo này. Các sidecar thiếu telemetry không đủ để kết luận
  nguyên nhân scheduler. Không dùng thay đổi điểm đo để tuyên bố PASS.
- Đóng gói sạch, cài vào thư mục riêng ngoài cây mã nguồn: CLI entry
  point và metadata cùng trả 0.4.17, import đủ ba module native và sáu
  ký hiệu khi dùng gcc/g++. Với môi trường host thiếu clang++,
  lần đóng gói ban đầu vẫn thành công nhưng không có module native
  do các extension là optional. Do đó phải kiểm trực tiếp sáu hàm
  sau build, không chỉ dựa vào mã thoát của colcon. Tài liệu đổi tên
  hàm kiểm tra T24.
- Các kết luận ở mục 6 là lịch sử của lượt phát triển ban đầu.
  Bộ test tập trung sau rà soát: 277 đạt, 2 bỏ qua (thiếu torch/rclpy).
  10 ca hồi quy bổ sung, kiểm tra callback YOLO với các profile cũ/mới.
  Không xác minh ROS2 Jazzy thật, thiết bị/GPU, Unity và chuyển động robot.

- Bộ test host rộng sau rà soát: 459 đạt, 5 bỏ qua, 4 không đạt,
  1 deselect do thiếu rclpy; 3 tệp phụ thuộc ROS không được thu thập.
  Bốn test không đạt đều là ngưỡng thời gian (depth filter 25/60 ms,
  robot mask 5 ms với hình học tổng hợp và STL). Chạy lại riêng cùng
  host trên v0.4.16 và v0.4.17: cả hai đều không đạt cả bốn ngưỡng;
  mã preprocess/robot_mask, extension liên quan và test có blob SHA
  không đổi. Không kết luận tốc độ đạt yêu cầu, không quy bốn lỗi
  này thành hồi quy đã chứng minh, không sửa ngưỡng.
