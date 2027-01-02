# Vision v0.4.22 — T29-A/B/C trên ROS 2 Jazzy và WSL2

T29 đo với tải dịch vụ của T28, một hộp lớp `hop` 28 × 28 × 92 mm cố định, Unity kết nối,
TF đủ và Planning Scene hoạt động. Giữ robot khóa chuyển động trong cả ba
lượt. Giữ nguyên camera, nền, hiệu chuẩn, engine FP16 raw-NMS đã xác thực,
XML Cyclone DDS, QoS và giới hạn tuổi dữ liệu. Không bật ghi CSV, không
dùng `--images`, không mở thêm trình xem ảnh trong khi đo.

## Đối chứng trên cùng bản build

Giữ mọi cờ đến vision_v0421 bật. Đo A và B với vision_v0422:=false
(nhãn T29_A_control21 và T29_B_control21), sau đó khởi động lại camera
với vision_v0422:=true và dùng đúng nhãn trong mục 3. Giữ SESSION riêng
cho mỗi cấu hình. Chỉ áp dụng hàm nghiệm thu cho cấu hình mới.
Lặp theo thứ tự ngược nếu có thể. Dùng cùng đường đi, số lần dừng,
đổi chiều và tốc độ vật cản. Ghi số khung thấy chuyển động để kiểm tra
hai lượt có tải tương đương hay không.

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

Chỉ đo khi cả CLI và metadata đều là 0.4.22, đủ sáu hàm và đọc được XML của T28.
Nếu thiếu hàm, kiểm tra g++, python3-dev, log build và workspace đã source.
Không cần xuất lại engine. Nếu XML đã kiểm chứng nằm ở chỗ khác, sửa
đường dẫn trong cả bước kiểm tra và lệnh camera bên dưới.

Trong **mỗi terminal** chạy lệnh sau. Giữ cùng ROS_DOMAIN_ID đã dùng ở T28
cho tất cả dịch vụ. Giữ CYCLONEDDS_URI hiện có. Launch chỉ dùng tệp riêng
cho các tiến trình Vision.

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
printf 'ROS_DOMAIN_ID=%s\n' "${ROS_DOMAIN_ID:-0}"
~~~

## 2. Khởi động một endpoint và một camera

Khởi động MoveIt và các dịch vụ robot trước, giữ robot khóa chuyển động.
T29 đặt unity_require_scene:=true. Endpoint chờ phát hiện dịch vụ
/get_planning_scene tối đa 60 giây. Nếu hết hạn, tiến trình thoát và
không mở cổng. Kiểm tra MoveIt, ROS_DOMAIN_ID và remap rồi chạy lại.
Bật Unity sau khi thấy thông báo ready và Starting server.
Chế độ cũ dùng unity_require_scene:=false và unity_scene_wait_s:=15.0.
Việc phát hiện dịch vụ chưa xác nhận nội dung scene hay TF.

**Terminal 1 — Unity**. Với cổng 10000 như log T28, chạy

~~~bash
LOG="$HOME/T29_unity_$(date +%Y%m%d_%H%M%S).log"
ros2 run robot7dof_bridge unity_endpoint --ros-args \
  -p unity_require_scene:=true -p unity_scene_wait_s:=60.0 -p ROS_TCP_PORT:=10000 -p vision_preview_hz:=5.0 -p unity_shared_subscriptions:=true \
  -r /camera/color/image_raw/compressed:=/vision/unity/color/compressed \
  2>&1 | tee "$LOG"
~~~

Nếu endpoint đã được launch tự động, thay đối số của chính tiến trình đó.
Không chạy endpoint thứ hai. Giữ nguyên tên topic bên Unity, địa chỉ kết
nối, chỉ xem YOLO như T28. Chỉ remap tại endpoint.
Nếu thiếu remap, endpoint tiếp tục nhận JPEG gần 30 Hz trước khi bỏ bớt.
Nếu remap nhưng không bật vision_v0410, Unity sẽ thiếu ảnh RAW.

**Terminal 2 — Camera**. Giữ dịch vụ robot, TF và scene như T28.

~~~bash
export YOLO_VENV="$HOME/venvs/yolo"
ros2 launch robot7dof_vision camera.launch.py \
  yolo:=true obstacles:=true enhance:=true yolo_backend:=trt \
  hd_threads:=3 fast_threads:=2 hd_rate:=15 color_rate:=0 \
  dynamic_obstacles:=true vision_v048:=true vision_v049:=true vision_v0410:=true vision_v0411:=true vision_v0412:=true vision_v0413:=true vision_v0414:=true vision_v0415:=true vision_v0416:=true vision_v0417:=true vision_v0418:=true vision_v0419:=true vision_v0420:=true vision_v0421:=true vision_v0422:=true band_schedstat_every:=8 \
  vision_dds_rx:=true vision_dds_rx_xml:="$HOME/vision_rx.xml" \
  align:=sw capture_guard:=true yolo_overlap:=true camera_image_qos:=default
~~~

**Terminal 3 — Xác minh trước khi đo**. Khi Unity đang kết nối, chạy

~~~bash
ros2 topic info -v /vision/unity/color/compressed
ros2 topic info -v /targets/debug/compressed
ros2 param get /yolo_detector pair_grace_s
ros2 param get /UnityEndpoint unity_shared_subscriptions
ros2 param get /UnityEndpoint unity_scene_wait_s
ros2 param get /UnityEndpoint unity_require_scene
ros2 service type /get_planning_scene
ros2 param get /obstacle_detector vision_v0422
ros2 param get /obstacle_detector vision_v0421
ros2 param get /depth_pipeline vision_v0422
ros2 param get /depth_pipeline vision_v0421
ros2 param get /depth_pipeline band_schedstat_every
ros2 param get /yolo_detector vision_v0417
ros2 param get /color_enhance vision_v0417
ros2 param get /yolo_detector color_box_mm
ros2 param get /yolo_detector smooth_hold
ros2 param get /yolo_detector confirm_stable
~~~

- Khi nghiệm thu, tám tham số boolean phải là True, pair_grace_s bằng 0.08 và band_schedstat_every bằng 8.
  Kiểm tra kích thước [28.,28.,92.], smooth_hold=0 và confirm_stable=3.
- Trong log, xác nhận [shared] và ảnh /targets/debug/compressed được
  chuyển đều. Dùng log T28 làm đối chứng. Không đăng ký thêm RAW
  trong lúc đo. Giữ remap để khi chuyển về RAW sau thử nghiệm không
  kéo luồng 30 Hz. Nếu có lỗi /get_planning_scene lúc khởi động,
  chờ dịch vụ sẵn sàng, xác nhận đồng bộ scene trước khi bắt đầu.
- Giữ cùng nguồn điện, chế độ hiệu năng laptop, tải WSL, vị trí camera,
  vật gắp và các vật cản như T28. Chỉ di chuyển vật cản ở lượt B và C.

## 3. Nghiệm thu T29-A/B/C

Giữ camera và endpoint chạy liên tục. Trong terminal 3 đặt mã phiên mới.

~~~bash
SESSION="$HOME/vision_bench/T29_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"
echo "$SESSION"
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/A" --label T29_A_v0422 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates
~~~

A giữ toàn bộ cảnh tĩnh. Chờ A kết thúc. B di chuyển một vật cản trong
vùng quan sát, dừng và đổi chiều, giữ vật gắp đứng yên, tránh che vật gắp.
Trong cùng terminal chạy

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/B" --label T29_B_v0422 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates --dynamic-obstacles
~~~

Sau B, chạy đoạn sau trong terminal 3. Hàm kiểm tra tất cả các điều kiện
của benchmark, nhãn, phiên bản, cấu hình thực tế, thời lượng và tuổi đỉnh.
Nếu có lỗi, giữ lại log, dừng ở B và phân tích trước khi đo dài.

~~~bash
kiem_tra_t29() {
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
    ok = (d["label"] == f"T29_{run}_v0422" and d["vision_package_version"] == "0.4.22"
          and not d["interrupted"] and not d["active_image_probe"]
          and d["minute_gates"] is True and d["expected_targets"] == 1 and not d["missing_expected"]
          and all(d["node_metadata"][n]["vision_v0417"] is True
                  and d["node_metadata"][n]["vision_v0416"] is True for n in nodes)
          and all(d["node_metadata"][n]["vision_v0422"] is True
                  and d["node_metadata"][n]["vision_v0421"] is True
                  and d["node_metadata"][n]["vision_v0420"] is True
                  and d["node_metadata"][n]["vision_v0419"] is True
                  and d["node_metadata"][n]["vision_v0418"] is True for n in nodes[:4])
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
kiem_tra_t29 A B
~~~

Chỉ chạy C sau khi A và B đạt **và** kiểm tra vật ma ở mục 4 đạt. Giữ nguyên dịch vụ, di chuyển vật cản
như B từng đợt trong suốt 15 phút. Ghi thời điểm thay đổi cảnh.

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 900 --warmup 10 \
  --out "$SESSION/C" --label T29_C_v0422 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates --dynamic-obstacles
~~~

Sau khi C kết thúc, chạy lại hàm trong cùng terminal. Có thể kéo dài C lên
1800 giây bằng cách đổi --seconds, khi đó tự kiểm tra duration_s ≥1800.

~~~bash
kiem_tra_t29 A B C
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


## 4. Kiểm tra vật ma bắt buộc, tách khỏi lượt đo tốc độ

Khóa chuyển động robot. Ghi video màn hình có đồng hồ và đánh dấu mốc
đưa vật vào, dừng, rút vật ra. Đo kích thước thật và đánh dấu đường thẳng
trên mặt bàn. Một người quan sát đối chiếu theo hệ world và thời điểm ảnh.
Không dùng riêng màu Unity để suy ra trạng thái tracker.

- Giữ cảnh tĩnh 30 giây. Ghi số vật thật và kiểm tra từng ID trên ROS.
- Di chuyển một hộp dọc đường đã đánh dấu, dừng rồi đảo chiều, rút hẳn
  khỏi vùng nhìn. Giữ cảnh tĩnh thêm 65 giây để phát hiện tái xuất hiện.
  Thực hiện lại ở gần biên với cùng một vật.
- Đặt hai hộp có khe hở nhìn thấy nền. Che một phần rồi mở lại, giữ hộp
  tại chỗ. Sau đó lặp lại nhưng lấy hộp đi và để lộ nền. Phân biệt vùng
  che bởi robot với tay người, vì mặt nạ robot chỉ mô tả robot.
- Không đạt nếu còn track động chạy lặp, xuất hiện vật phụ di chuyển ngang,
  mất vật thật đã xác nhận khi robot che ngắn, hoặc hộp phình không phục hồi
  khi thấy rõ. Ghi thời gian mất track sau khi nền trống, số lần đổi ID,
  biên độ trôi ngang và sai số từng cạnh. Kiểm tra riêng các đoạn vật đứng
  yên. Không lấy số khung động trong benchmark làm bằng chứng đúng đối tượng.

Đây là cổng nghiệm thu độc lập: **không** suy ra PASS từ summary A/B/C.
Thực hiện tối thiểu 5 chu kỳ đưa vào/rút ra ở giữa vùng và 5 chu kỳ gần biên.
Mỗi chu kỳ lưu mốc thời gian rút vật, thời điểm nền quan sát rõ, ID còn lại,
thời điểm hết track, số vật thực và số vật phát bởi ROS. Khi nền đã nhìn rõ
(liên tục có depth hợp lệ, TF đủ), không còn vật ngoài các vật thật sau
1 giây và không tái xuất hiện trong 65 giây của đoạn tĩnh cuối. Đây là
ngưỡng thực nghiệm đề xuất, không phải bảo đảm deadline điều khiển.
Nếu vùng còn che/hole, ghi UNKNOWN; không gán nhầm PASS hay ghost.
Đo thêm độ trễ từ phát hiện raw đầu tiên của vật thật đến published_ids
và đến Planning Scene, riêng các lần xuất hiện xen kẽ depth hole. Cờ mới
yêu cầu xác nhận liên tiếp (vật thật quan sát gián đoạn có thể xác nhận
muộn hơn); không chấp nhận mất vật thật hoặc xuất hiện muộn quá 200 ms từ
phép đo raw đầu tiên khi đã có ít nhất đủ số khung hợp lệ liên tiếp.
Với các trường hợp thiếu khung hợp lệ, báo riêng độ trễ và UNKNOWN,
không xem việc lọc bỏ vật thật là cải thiện.
Đồng thời đối chiếu Unity với /obstacles/json và /get_planning_scene:
nếu ROS đã xóa nhưng Unity/scene còn hộp thì phân loại lỗi consumer riêng.
Lưu bảng tay ghost_check.csv (run,cycle,location,clear_at_s,removed_at_s,
physical_count,published_count,unmatched_id,reappeared,verdict,notes)
và video, không có bằng chứng thì kết luận INCOMPLETE.
Khi FAIL hoặc INCOMPLETE, giữ robot khóa chuyển động và chưa nghiệm thu.

Nếu tái hiện được lỗi, ghi một đoạn ngắn riêng. Kiểm tra dung lượng ổ đĩa
trước khi ghi. Chạy trong terminal đã source ROS, dừng bằng Ctrl+C.

~~~bash
BAG="$HOME/T29_evidence_$(date +%Y%m%d_%H%M%S)"
ros2 bag record -o "$BAG" --topics /camera/depth/image_raw \
  /camera/depth_fast_aligned/image_raw /camera/depth_fast/image_raw /camera/depth_fast/camera_info \
  /obstacles/mask /obstacles/robot_mask /obstacles/evidence /obstacles/json
ros2 bag info "$BAG"
~~~

Kiểm tra từng topic có dữ liệu. So khớp capture_ns với header.stamp
(sec × 10⁹ + nanosec), không ghép theo thời điểm máy nhận. Loại khung thiếu
khỏi đối chiếu và báo tỷ lệ thiếu. RAW chưa căn chỉnh có hệ ảnh khác Fast.
Mặt nạ ứng viên đã trừ robot và mục tiêu. Trong evidence, raw là OBB
trước tracker, tracks gồm cả ID chưa xác nhận và published_ids là tập thực
sự phát. visible_age_s tính từ mốc thấy rõ gần nhất hoặc lúc tạo nếu chưa
xác nhận. source phân biệt phép đo, giữ, dự đoán và đổi dạng.
measurement_streak là số phép đo tương thích liên tiếp, confirmed là latch
công bố; clear_count chỉ tăng khi có bằng chứng nền trống. Theo dõi
tentative_suppressed và clear_expired trong telemetry; không đồng nhất
tentative với vật ma. So sánh published_unique_ids, all_state_pairs,
max_all_state_step_mps, state_transition_pairs và max_transition_step_mps
với moving-to-moving, không dùng các chỉ số này làm chuẩn vật lý. Dữ liệu phụ
chỉ được tạo khi có subscriber và sau khi phát thành công. Không dùng
tốc độ của lượt ghi bag để thay thế T29-A/B/C.

## 5. Kiểm chứng riêng P0–P2

- P0 ghép các sự kiện theo capture_ns. Đối chiếu tuổi đỉnh, thời gian
  vượt 200 ms, Target từng phút, fast_serial_recovery và các lần bỏ khung.
  Đối chiếu hd_fast_stall_skip (nhường trước registration, không đổi
  giới hạn tuổi; cadence bắt đầu lại khi nhận khung tiếp theo).
  Đọc filter_lock_wait_ms, band_join_ms, band_join_offcpu_ms và thời gian
  CPU từng dải. Thời gian chờ join đã nằm trong thời gian worker.
  Chỉ so sánh runqueue khi có mẫu. Không quy mọi khoảng off-CPU cho WSL.
  Cấu hình thử tuần tự giả định hạn vật cản 200 ms, dự trữ 70 ms cho
  detector và DDS, 18 ms cho lọc, 10 ms cho phát Depth.
- P1 kiểm tra interior_velocity_updates, từng ID và vận tốc trong cùng hệ
  tọa độ. Ghi riêng dừng sau hai khung mất, đảo chiều thật, hai hộp sát nhau
  và một hộp bị che một phần. So sánh thời gian bám lại, tách ID và sai số
  kích thước với video đồng bộ. Không dùng số lần hiệu chỉnh làm chuẩn vật lý.
- P2 kiểm tra Unity chỉ mở cổng sau khi phát hiện service. Thử thiếu
  service riêng ngoài benchmark, endpoint ở chế độ bắt buộc phải thoát.
