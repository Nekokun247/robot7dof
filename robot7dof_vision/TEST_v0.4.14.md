# Vision v0.4.14 — T21-A/B/C trên ROS 2 Jazzy và WSL2

T21 đo với tải dịch vụ của T20, một hộp lớp `hop` 28 × 28 × 92 mm cố định, Unity kết nối,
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

Chỉ đo khi phiên bản là 0.4.14, đủ sáu hàm và đọc được XML của T20.
Nếu thiếu hàm, kiểm tra g++, python3-dev, log build và workspace đã source.
Không cần xuất lại engine. Nếu XML đã kiểm chứng nằm ở chỗ khác, sửa
đường dẫn trong cả bước kiểm tra và lệnh camera bên dưới.

Trong **mỗi terminal** chạy lệnh sau. Giữ cùng ROS_DOMAIN_ID đã dùng ở T20
cho tất cả dịch vụ. Giữ CYCLONEDDS_URI hiện có. Launch chỉ dùng tệp riêng
cho các tiến trình Vision.

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
printf 'ROS_DOMAIN_ID=%s\n' "${ROS_DOMAIN_ID:-0}"
~~~

## 2. Khởi động một endpoint và một camera

**Terminal 1 — Unity**. Với cổng 10000 như log T20, chạy

~~~bash
LOG="$HOME/T21_unity_$(date +%Y%m%d_%H%M%S).log"
ros2 run robot7dof_bridge unity_endpoint --ros-args \
  -p ROS_TCP_PORT:=10000 -p vision_preview_hz:=5.0 -p unity_shared_subscriptions:=true \
  -r /camera/color/image_raw/compressed:=/vision/unity/color/compressed \
  2>&1 | tee "$LOG"
~~~

Nếu endpoint đã được launch tự động, thay đối số của chính tiến trình đó.
Không chạy endpoint thứ hai. Giữ nguyên tên topic bên Unity, địa chỉ kết
nối, chỉ xem YOLO như T20. Chỉ remap tại endpoint.
Nếu thiếu remap, endpoint tiếp tục nhận JPEG gần 30 Hz trước khi bỏ bớt.
Nếu remap nhưng không bật vision_v0410, Unity sẽ thiếu ảnh RAW.

**Terminal 2 — Camera**. Giữ dịch vụ robot, TF và scene như T20.

~~~bash
export YOLO_VENV="$HOME/venvs/yolo"
ros2 launch robot7dof_vision camera.launch.py \
  yolo:=true obstacles:=true enhance:=true yolo_backend:=trt \
  hd_threads:=3 fast_threads:=2 hd_rate:=15 color_rate:=0 \
  dynamic_obstacles:=true vision_v048:=true vision_v049:=true vision_v0410:=true vision_v0411:=true vision_v0412:=true vision_v0413:=true vision_v0414:=true \
  vision_dds_rx:=true vision_dds_rx_xml:="$HOME/vision_rx.xml" \
  align:=sw capture_guard:=true yolo_overlap:=true camera_image_qos:=default
~~~

**Terminal 3 — Xác minh trước khi đo**. Khi Unity đang kết nối, chạy

~~~bash
ros2 topic info -v /vision/unity/color/compressed
ros2 topic info -v /targets/debug/compressed
ros2 param get /yolo_detector pair_grace_s
ros2 param get /UnityEndpoint unity_shared_subscriptions
ros2 param get /obstacle_detector vision_v0414
ros2 param get /depth_pipeline vision_v0414
ros2 param get /yolo_detector vision_v0414
ros2 param get /color_enhance vision_v0414
ros2 param get /yolo_detector color_box_mm
ros2 param get /yolo_detector smooth_hold
ros2 param get /yolo_detector confirm_stable
~~~

- Năm tham số boolean phải là True và pair_grace_s bằng 0.08.
  Kiểm tra kích thước [28.,28.,92.], smooth_hold=0 và confirm_stable=3.
- Trong log, xác nhận [shared] và ảnh /targets/debug/compressed được
  chuyển đều. T20 khoảng 40 ảnh mỗi 10 giây. Không đăng ký thêm RAW
  trong lúc đo. Giữ remap để khi chuyển về RAW sau thử nghiệm không
  kéo luồng 30 Hz. Nếu có lỗi /get_planning_scene lúc khởi động,
  chờ dịch vụ sẵn sàng, xác nhận đồng bộ scene trước khi bắt đầu.
- Giữ cùng nguồn điện, chế độ hiệu năng laptop, tải WSL, vị trí camera,
  vật gắp và các vật cản như T20. Chỉ di chuyển vật cản ở lượt B và C.

## 3. Nghiệm thu T21-A/B/C

Giữ camera và endpoint chạy liên tục. Trong terminal 3 đặt mã phiên mới.

~~~bash
SESSION="$HOME/vision_bench/T21_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"
echo "$SESSION"
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/A" --label T21_A_v0414 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1
~~~

A giữ toàn bộ cảnh tĩnh. Chờ A kết thúc. B di chuyển một vật cản trong
vùng quan sát, dừng và đổi chiều, giữ vật gắp đứng yên, tránh che vật gắp.
Trong cùng terminal chạy

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/B" --label T21_B_v0414 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --dynamic-obstacles
~~~

Sau B, chạy đoạn sau trong terminal 3. Hàm kiểm tra tất cả các điều kiện
của benchmark, nhãn, phiên bản, cấu hình thực tế, thời lượng và tuổi đỉnh.
Nếu có lỗi, giữ lại log, dừng ở B và phân tích trước khi đo dài.

~~~bash
kiem_tra_t21() {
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
    ok = (d["label"] == f"T21_{run}_v0414" and d["vision_package_version"] == "0.4.14"
          and not d["interrupted"] and not d["active_image_probe"]
          and d["expected_targets"] == 1 and not d["missing_expected"]
          and all(d["node_metadata"][n]["vision_v0414"] is True for n in nodes)
          and math.isfinite(duration) and duration >= (900 if run == "C" else 300)
          and report["passed"] is True and checks["exact_target_count_fraction"]["value"] == 1
          and checks["scene_ok_fraction"]["value"] == 1)
    if run != "A":
        trace = d["obstacle_peak_trace"]
        ok = (ok and report["profile"] == "dynamic_obstacles"
              and checks["obstacle_peak_age_ms"]["value"] <= 200
              and trace["intervals_over_200ms"] == 0)
    else:
        ok = ok and report["profile"] == "stationary_single_target"
    print(run, "PASS" if ok else "FAIL", duration, "s",
          [k for k, v in checks.items() if not v["passed"]])
    if not ok:
        failed.append(run)
if failed:
    sys.exit("Kiểm tra lại " + ", ".join(failed))
PY
}
kiem_tra_t21 A B
~~~

Chỉ chạy C sau khi A và B đạt. Giữ nguyên dịch vụ, di chuyển vật cản
như B từng đợt trong suốt 15 phút. Ghi thời điểm thay đổi cảnh.

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 900 --warmup 10 \
  --out "$SESSION/C" --label T21_C_v0414 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --dynamic-obstacles
~~~

Sau khi C kết thúc, chạy lại hàm trong cùng terminal. Có thể kéo dài C lên
1800 giây bằng cách đổi --seconds, khi đó tự kiểm tra duration_s ≥1800.

~~~bash
kiem_tra_t21 A B C
~~~
Lưu `summary.json` và `events.jsonl` của từng lượt A, B, C cùng log endpoint. Ghi lại vị trí chuẩn của vật mẫu trong hệ world,
vị trí đo cùng điểm tham chiếu và mốc che khuất nếu có.

| Chỉ tiêu chính | Yêu cầu |
|---|---|
| Obstacle | ≥25 Hz, tuổi P95 ≤100 ms |
| Số Target | Đúng 1 mục trong từng bản tin, không dùng mục giữ lại |
| Target | ≥12 Hz, tuổi P95 ≤250 ms |
| CPU trung bình toàn hệ thống | ≤65% |
| Scene OK, robot TF đủ | 100% |
| B và C | Tuổi đỉnh Obstacle ≤200 ms, ≥30 khung thấy chuyển động |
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
- Nếu cần ảnh, chạy lại B riêng với đối số thêm vào lệnh camera
  `vision_evidence_dir:="$HOME/vision_evidence/T21"`. Đây là ảnh màu đầu
  vào YOLO và JSON đo thô có dấu thời gian, đa giác và lý do loại khi số
  phát hiện khác 1 hoặc phép đo bị loại. Không lưu depth gốc. Mỗi tiến trình
  có thư mục riêng, tối đa 60 lần, cách nhau ít nhất 2 s. Đọc chênh lệch
  counts trong heartbeat của /yolo_detector ở events.jsonl, gồm target_raw_size,
  target_raw_unmeasured, target_output_unmeasured, evidence_saved, evidence_error,
  evidence_busy. Bộ đếm tích lũy từ lúc khởi động, khóa chưa xuất hiện có thể
  bằng 0. Không đánh đồng lần đo bật ghi ảnh với A/B/C.
- Mốc T20-B có một khoảng vượt 200 ms ở giây 241, đỉnh 307,96 ms.
  Kiểm tra `obstacle_peak_trace.worst` và `intervals_over_200ms`. Tuổi đỉnh
  tính cả thời gian chờ bản tin kế tiếp. Trong 500 ms trước đỉnh, xem
  `pressure_level`, thời gian đăng ký ảnh, hàng đợi, lọc, phát hiện và YOLO.
  Các cực đại có thể thuộc các khung khác nhau. Không cộng chúng.
- Đối chiếu chênh lệch bộ đếm `fast_ingress_warning` ở /depth_pipeline,
  `hd_yield_fast` ở /depth_filter và `covered_held_samples` ở /obstacle_detector.
  Khi tuổi đầu vào đạt nửa chu kỳ 30 Hz, hệ thống hạ tải sớm. HD kiểm tra
  lại trước khi lọc, cho phép thử lại sau 180 ms nếu các điều kiện cũ cho phép.
  So sánh cả Hz Target và tỷ lệ có depth để phát hiện giảm tải quá mức.
- Trong events.jsonl, hậu tố `_cpu_ms` đo CPU của riêng luồng gọi.
  `_offcpu_ms` gồm cả thời gian chờ khóa, GPU hoặc luồng xử lý khác.
  `_runqueue_ms` lấy từ schedstat Linux khi đọc được. Thiếu trường hoặc
  số 0 khi kernel tắt thống kê không loại trừ tranh chấp CPU. Không kết luận
  WSL2 là nguyên nhân chỉ từ thời gian chờ.
- T20-B có 102 trường hợp nghi tách cụm, 23 ID tĩnh ngắn và 1.880 mẫu giữ lại.
  Đối chiếu `scene_evidence.possible_split_count`, `tracking.short_static_ids`,
  `held_track_samples` và tổng `association_repairs`, `static_id_restores`
  theo khung. Số mẫu phụ thuộc cảnh. Sau lượt đo, đưa hai vật gần nhau,
  tách rồi dừng và đối chiếu hình hộp 3D với Planning Scene. Mỗi khung phải
  có ID duy nhất và đủ vùng cản. Không đồng nhất hai vật chỉ từ ảnh chiếu.
  Chỉ khôi phục ID tĩnh sau xác nhận lại, ghép duy nhất trong 1 giây,
  không lấy lại pose cũ. Khi gộp mẫu giữ lại, khối mới phải bao trọn cả
  hai khối cùng trạng thái mép ảnh, nới tối đa 15 mm mỗi mặt và tăng thể
  tích tối đa 20%. Giữ nguyên track nội bộ khi gộp hình học đầu ra.
- Đối chiếu CPU, RSS, GPU, tần số và tuổi dữ liệu đầu và cuối lượt C.
  Để chạy đối chứng T20, khởi động lại camera với `vision_v0414:=false`,
  giữ `vision_v0413:=true` và các tham số khác, không bật ghi ảnh. Đặt
  thư mục riêng để không ghi đè kết quả T21.
