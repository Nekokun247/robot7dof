# Vision v0.4.16 — T23-A/B/C trên ROS 2 Jazzy và WSL2

T23 đo với tải dịch vụ của T22, một hộp lớp `hop` 28 × 28 × 92 mm cố định, Unity kết nối,
TF đủ và Planning Scene hoạt động. Giữ robot khóa chuyển động trong cả ba
lượt. Giữ nguyên camera, nền, hiệu chuẩn, engine FP16 raw-NMS đã xác thực,
XML Cyclone DDS, QoS và giới hạn tuổi dữ liệu. Không bật ghi CSV, không
dùng `--images`, không mở thêm trình xem ảnh trong khi đo.

## 1. Cập nhật và kiểm tra build

Dừng launch camera và endpoint cũ. Mở terminal WSL mới ngoài venv.

~~~bash
cd ~/ros2_ws/src/robot7dof
git switch gpt/main && git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_bridge robot7dof_vision --symlink-install
source install/setup.bash
ros2 run robot7dof_vision vision_engine --version
python3 - <<'PY'
from robot7dof_vision import _fit, _projection, _spatial
print(_fit.project_edges, _fit.edge_scores, _projection.project)
print(_spatial.min2, _spatial.temporal, _spatial.fill_candidates)
PY
test -r "$HOME/vision_rx.xml" && echo "XML OK"
~~~

Chỉ đo khi phiên bản là 0.4.16, đủ sáu hàm và đọc được XML của T22.
Nếu thiếu hàm, kiểm tra g++, python3-dev, log build và workspace đã source.
Không cần xuất lại engine. Nếu XML đã kiểm chứng nằm ở chỗ khác, sửa
đường dẫn trong cả bước kiểm tra và lệnh camera bên dưới.

Trong **mỗi terminal** chạy lệnh sau. Giữ cùng ROS_DOMAIN_ID đã dùng ở T22
cho tất cả dịch vụ. Giữ CYCLONEDDS_URI hiện có. Launch chỉ dùng tệp riêng
cho các tiến trình Vision.

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
printf 'ROS_DOMAIN_ID=%s\n' "${ROS_DOMAIN_ID:-0}"
~~~

## 2. Khởi động một endpoint và một camera

**Terminal 1 — Unity**. Với cổng 10000 như log T22, chạy

~~~bash
LOG="$HOME/T23_unity_$(date +%Y%m%d_%H%M%S).log"
ros2 run robot7dof_bridge unity_endpoint --ros-args \
  -p ROS_TCP_PORT:=10000 -p vision_preview_hz:=5.0 -p unity_shared_subscriptions:=true \
  -r /camera/color/image_raw/compressed:=/vision/unity/color/compressed \
  2>&1 | tee "$LOG"
~~~

Nếu endpoint đã được launch tự động, thay đối số của chính tiến trình đó.
Không chạy endpoint thứ hai. Giữ nguyên tên topic bên Unity, địa chỉ kết
nối, chỉ xem YOLO như T22. Chỉ remap tại endpoint.
Nếu thiếu remap, endpoint tiếp tục nhận JPEG gần 30 Hz trước khi bỏ bớt.
Nếu remap nhưng không bật vision_v0410, Unity sẽ thiếu ảnh RAW.

**Terminal 2 — Camera**. Giữ dịch vụ robot, TF và scene như T22.

~~~bash
export YOLO_VENV="$HOME/venvs/yolo"
ros2 launch robot7dof_vision camera.launch.py \
  yolo:=true obstacles:=true enhance:=true yolo_backend:=trt \
  hd_threads:=3 fast_threads:=2 hd_rate:=15 color_rate:=0 \
  dynamic_obstacles:=true vision_v048:=true vision_v049:=true vision_v0410:=true vision_v0411:=true vision_v0412:=true vision_v0413:=true vision_v0414:=true vision_v0415:=true vision_v0416:=true band_schedstat_every:=8 \
  vision_dds_rx:=true vision_dds_rx_xml:="$HOME/vision_rx.xml" \
  align:=sw capture_guard:=true yolo_overlap:=true camera_image_qos:=default
~~~

**Terminal 3 — Xác minh trước khi đo**. Khi Unity đang kết nối, chạy

~~~bash
ros2 topic info -v /vision/unity/color/compressed
ros2 topic info -v /targets/debug/compressed
ros2 param get /yolo_detector pair_grace_s
ros2 param get /UnityEndpoint unity_shared_subscriptions
ros2 param get /obstacle_detector vision_v0416
ros2 param get /depth_pipeline vision_v0416
ros2 param get /depth_pipeline band_schedstat_every
ros2 param get /yolo_detector vision_v0416
ros2 param get /color_enhance vision_v0416
ros2 param get /yolo_detector color_box_mm
ros2 param get /yolo_detector smooth_hold
ros2 param get /yolo_detector confirm_stable
~~~

- Năm tham số boolean phải là True và pair_grace_s bằng 0.08; band_schedstat_every=8.
  Kiểm tra kích thước [28.,28.,92.], smooth_hold=0 và confirm_stable=3.
- Trong log, xác nhận [shared] và ảnh /targets/debug/compressed được
  chuyển đều. T22 khoảng 40 ảnh mỗi 10 giây. Không đăng ký thêm RAW
  trong lúc đo. Giữ remap để khi chuyển về RAW sau thử nghiệm không
  kéo luồng 30 Hz. Nếu có lỗi /get_planning_scene lúc khởi động,
  chờ dịch vụ sẵn sàng, xác nhận đồng bộ scene trước khi bắt đầu.
- Giữ cùng nguồn điện, chế độ hiệu năng laptop, tải WSL, vị trí camera,
  vật gắp và các vật cản như T22. Chỉ di chuyển vật cản ở lượt B và C.

## 3. Nghiệm thu T23-A/B/C

Giữ camera và endpoint chạy liên tục. Trong terminal 3 đặt mã phiên mới.

~~~bash
SESSION="$HOME/vision_bench/T23_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"
echo "$SESSION"
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/A" --label T23_A_v0416 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates
~~~

A giữ toàn bộ cảnh tĩnh. Chờ A kết thúc. B di chuyển một vật cản trong
vùng quan sát, dừng và đổi chiều, giữ vật gắp đứng yên, tránh che vật gắp.
Trong cùng terminal chạy

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/B" --label T23_B_v0416 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates --dynamic-obstacles
~~~

Sau B, chạy đoạn sau trong terminal 3. Hàm kiểm tra tất cả các điều kiện
của benchmark, nhãn, phiên bản, cấu hình thực tế, thời lượng và tuổi đỉnh.
Nếu có lỗi, giữ lại log, dừng ở B và phân tích trước khi đo dài.

~~~bash
kiem_tra_t23() {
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
    ok = (d["label"] == f"T23_{run}_v0416" and d["vision_package_version"] == "0.4.16"
          and not d["interrupted"] and not d["active_image_probe"]
          and d["minute_gates"] is True and d["expected_targets"] == 1 and not d["missing_expected"]
          and all(d["node_metadata"][n]["vision_v0416"] is True for n in nodes)
          and all(d["node_metadata"][n]["band_schedstat_every"] == 8 for n in nodes[1:3])
          and math.isfinite(duration) and duration >= (900 if run == "C" else 300)
          and report["passed"] is True and checks["exact_target_count_fraction"]["value"] == 1
          and checks["scene_ok_fraction"]["value"] == 1)
    trace = d["obstacle_peak_trace"]
    profile = "stationary_single_target" if run == "A" else "dynamic_obstacles"
    ok = (ok and report["profile"] == profile
          and checks["obstacle_peak_age_ms"]["value"] <= 200
          and trace["intervals_over_200ms"] == 0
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
kiem_tra_t23 A B
~~~

Chỉ chạy C sau khi A và B đạt. Giữ nguyên dịch vụ, di chuyển vật cản
như B từng đợt trong suốt 15 phút. Ghi thời điểm thay đổi cảnh.

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 900 --warmup 10 \
  --out "$SESSION/C" --label T23_C_v0416 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates --dynamic-obstacles
~~~

Sau khi C kết thúc, chạy lại hàm trong cùng terminal. Có thể kéo dài C lên
1800 giây bằng cách đổi --seconds, khi đó tự kiểm tra duration_s ≥1800.

~~~bash
kiem_tra_t23 A B C
~~~
Lưu `summary.json` và `events.jsonl` của từng lượt A, B, C cùng log endpoint. Ghi lại vị trí chuẩn của vật mẫu trong hệ world,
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

## 4. Chẩn đoán

- Chế độ này chỉ dùng cho lớp `hop`. Đối chiếu depth trước khi fit màu và
  kiểm tra lần nữa sau làm mượt. Tái sử dụng dung sai của nominal_faces
  (±10 mm hai cạnh mặt trên, ±8 mm chiều cao theo tư thế). Đây là tiêu chí
  nhận dạng hình học, không phải sai số tọa độ. Các hộp cùng cỡ có thể cùng
  vượt kiểm tra. Không dùng vị trí world cố định hay chọn top-1 để ép đủ số.
- Kiểm tra exact_target_count_fraction = 1, stable và graspable ≥99%,
  multiple_ready_frames = 0. Ngoài lượt đo, che hộp rồi bỏ che. Xác nhận
  mất quan sát thì danh sách rỗng, khi thấy lại phải đủ ba lần đo liên tiếp
  mới cho phép gắp. Kiểm tra vật bị loại vẫn hiện trong cảnh nếu đủ điều
  kiện phát hiện vật cản. Không ra lệnh chuyển động.
- Muốn điều tra mất Target, chạy lại riêng với đối số camera
  `vision_evidence_dir:="$HOME/vision_evidence/T23"`. Thử đưa vật cản cao
  đi gần rồi che hộp trong khi robot khóa. Lượt này tách khỏi A/B/C.
  Mỗi lần phát hiện số ứng viên khác 1 hoặc loại hết khi kiểm tra thô,
  lưu tối đa 4 khung bất thường trong 0,5 s, cách thời điểm bắt đầu đợt
  trước ≥2 s, tối đa 60 khung mỗi tiến trình. JPEG là ảnh đầu vào YOLO,
  PNG 16 bit là depth đã căn và lọc theo mm nếu có, JSON chứa dấu thời gian,
  đa giác, kích thước và lý do loại. Kiểm tra evidence_saved, evidence_error,
  evidence_busy của /yolo_detector. Không suy ra nguyên nhân che khuất chỉ
  từ kích thước bị loại. Ảnh lưu cục bộ có thể chứa thông tin riêng tư.
- Mốc T22-A đạt 24/24, đỉnh Obstacle 159,36 ms. T22-B đạt
  25/26, trượt đỉnh 307,28 ms (3 khoảng trên 200 ms). Target phút cuối
  B còn 10,73 Hz; A có phút đầu 11,73 Hz. Không nới ngưỡng cũ.
  `--minute-gates` thêm kiểm tra tần số tối thiểu từng phút đầy đủ,
  và `short_windows` ghi chẩn đoán mỗi 10 giây. Khoảng chờ được tính
  vào cửa sổ kết thúc, kể cả im lặng cuối lượt. Đối chiếu
  `obstacle_peak_trace.worst`, `minute_windows`, `short_windows`;
  dùng benchmark_rss_mib để tách RSS benchmark khỏi tổng bộ nhớ.
- Với /depth_filter_fast và /depth_filter, xem band0_ms, band1_ms…,
  thời gian chờ bắt đầu (_dispatch_ms), CPU (_cpu_ms), chờ CPU (_runqueue_ms
  khi kernel hỗ trợ) và thời gian còn lại ngoài CPU (_offcpu_ms). band_join_ms
  đo phần chờ kết quả sau khi luồng chính xử lý xong dải của nó. Không cộng
  các cực đại từ nhiều khung hay các phần chạy song song. Đối chiếu
  admission_pressure, band_serial và bộ đếm hd_serial_probe. Ở mức 3,
  HD thử lại tuần tự, giữ giới hạn 4 Hz và kiểm tra tuổi dữ liệu.
  Ở mức 2, chỉ chạy HD tuần tự nếu CPU lọc gần nhất ≤32 ms; Fast
  tuần tự ở mức 2/3 chỉ khi CPU lọc gần nhất ≤12 ms. Không thay đổi
  đầu ra lọc. Xem hd_pre_register_yield, fast_serial_recovery,
  band_work_cpu_ms, band*_work_ms và band*_probe_ms. Schedstat lấy mẫu
  mỗi 8 khung; không coi trường runqueue vắng mặt là 0. Tín hiệu
  /vision/obstacle_pressure chỉ là gợi ý quá tải ngắn; kiểm tra bộ
  đếm pressure_sent_2/3 và obstacle_pressure_rx_2/3. Đây không phải
  tín hiệu an toàn hay lệnh dừng robot. Kiểm tra đồng thời tần số
  Target và tỷ lệ có depth.
- Tách rồi đưa hai vật lại gần nhau. Kiểm tra ID và kích thước vùng cản
  trên Planning Scene, kể cả lúc khối lớn đang chờ xác nhận. Đưa vật tới
  mép ảnh, đổi hướng rồi dừng. Xem shape_conflicts, edge_velocity_updates, edge_shape_updates và association_repairs
  trong metrics /obstacle_detector cùng vận tốc và vị trí theo ID. Kiểm tra
  độ trễ khi đổi hướng thật, không chỉ mức giảm bước nhảy vận tốc.
- Để đối chứng, khởi động lại với `vision_v0416:=false`, giữ
  `vision_v0415:=true`, tắt ghi ảnh, đổi thư mục đo. Cờ này phục hồi hành vi
  xử lý T22; benchmark 0.4.16 vẫn hỗ trợ --minute-gates. Đối chứng chi phí
  schedstat có thể chạy riêng với band_schedstat_every:=0 hoặc :=1,
  nhưng không dùng các lượt đó để nghiệm thu cấu hình mặc định.
