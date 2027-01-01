# Vision v0.4.19 — T26-A/B/C trên ROS 2 Jazzy và WSL2

T26 đo với tải dịch vụ của T25, một hộp lớp `hop` 28 × 28 × 92 mm cố định, Unity kết nối,
TF đủ và Planning Scene hoạt động. Giữ robot khóa chuyển động trong cả ba
lượt. Giữ nguyên camera, nền, hiệu chuẩn, engine FP16 raw-NMS đã xác thực,
XML Cyclone DDS, QoS và giới hạn tuổi dữ liệu. Không bật ghi CSV, không
dùng `--images`, không mở thêm trình xem ảnh trong khi đo.

Phiên bản gói và cấu hình chạy độc lập. Bật vision_v0419:=true cùng các cờ
cũ như lệnh bên dưới. Để đối chứng, khởi động lại với
vision_v0419:=false. Giữ vision_v0418:=true và đặt unity_scene_wait_s:=0.0 trên endpoint để đối chứng. YOLO và Color vẫn dùng cấu hình
T25. So sánh cùng cách bố trí và trình tự di chuyển, lưu ở thư mục riêng.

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

Chỉ đo khi cả CLI và metadata đều là 0.4.19, đủ sáu hàm và đọc được XML của T25.
Nếu thiếu hàm, kiểm tra g++, python3-dev, log build và workspace đã source.
Không cần xuất lại engine. Nếu XML đã kiểm chứng nằm ở chỗ khác, sửa
đường dẫn trong cả bước kiểm tra và lệnh camera bên dưới.

Trong **mỗi terminal** chạy lệnh sau. Giữ cùng ROS_DOMAIN_ID đã dùng ở T25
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
Bật Unity sau khi endpoint ghi Starting server. Thời gian chờ khám phá
/get_planning_scene tối đa cấu hình là 15 giây. Hết hạn, endpoint vẫn
mở cổng và cảnh báo. Khi đó phải kiểm tra lại scene trước khi đo.
Việc khám phá dịch vụ chưa xác nhận nội dung scene hoặc TF.

**Terminal 1 — Unity**. Với cổng 10000 như log T25, chạy

~~~bash
LOG="$HOME/T26_unity_$(date +%Y%m%d_%H%M%S).log"
ros2 run robot7dof_bridge unity_endpoint --ros-args \
  -p unity_scene_wait_s:=15.0 -p ROS_TCP_PORT:=10000 -p vision_preview_hz:=5.0 -p unity_shared_subscriptions:=true \
  -r /camera/color/image_raw/compressed:=/vision/unity/color/compressed \
  2>&1 | tee "$LOG"
~~~

Nếu endpoint đã được launch tự động, thay đối số của chính tiến trình đó.
Không chạy endpoint thứ hai. Giữ nguyên tên topic bên Unity, địa chỉ kết
nối, chỉ xem YOLO như T25. Chỉ remap tại endpoint.
Nếu thiếu remap, endpoint tiếp tục nhận JPEG gần 30 Hz trước khi bỏ bớt.
Nếu remap nhưng không bật vision_v0410, Unity sẽ thiếu ảnh RAW.

**Terminal 2 — Camera**. Giữ dịch vụ robot, TF và scene như T25.

~~~bash
export YOLO_VENV="$HOME/venvs/yolo"
ros2 launch robot7dof_vision camera.launch.py \
  yolo:=true obstacles:=true enhance:=true yolo_backend:=trt \
  hd_threads:=3 fast_threads:=2 hd_rate:=15 color_rate:=0 \
  dynamic_obstacles:=true vision_v048:=true vision_v049:=true vision_v0410:=true vision_v0411:=true vision_v0412:=true vision_v0413:=true vision_v0414:=true vision_v0415:=true vision_v0416:=true vision_v0417:=true vision_v0418:=true vision_v0419:=true band_schedstat_every:=8 \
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
ros2 service type /get_planning_scene
ros2 param get /obstacle_detector vision_v0419
ros2 param get /depth_pipeline vision_v0419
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
  chuyển đều. Dùng log T25 làm đối chứng. Không đăng ký thêm RAW
  trong lúc đo. Giữ remap để khi chuyển về RAW sau thử nghiệm không
  kéo luồng 30 Hz. Nếu có lỗi /get_planning_scene lúc khởi động,
  chờ dịch vụ sẵn sàng, xác nhận đồng bộ scene trước khi bắt đầu.
- Giữ cùng nguồn điện, chế độ hiệu năng laptop, tải WSL, vị trí camera,
  vật gắp và các vật cản như T25. Chỉ di chuyển vật cản ở lượt B và C.

## 3. Nghiệm thu T26-A/B/C

Giữ camera và endpoint chạy liên tục. Trong terminal 3 đặt mã phiên mới.

~~~bash
SESSION="$HOME/vision_bench/T26_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"
echo "$SESSION"
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/A" --label T26_A_v0419 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates
~~~

A giữ toàn bộ cảnh tĩnh. Chờ A kết thúc. B di chuyển một vật cản trong
vùng quan sát, dừng và đổi chiều, giữ vật gắp đứng yên, tránh che vật gắp.
Trong cùng terminal chạy

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/B" --label T26_B_v0419 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates --dynamic-obstacles
~~~

Sau B, chạy đoạn sau trong terminal 3. Hàm kiểm tra tất cả các điều kiện
của benchmark, nhãn, phiên bản, cấu hình thực tế, thời lượng và tuổi đỉnh.
Nếu có lỗi, giữ lại log, dừng ở B và phân tích trước khi đo dài.

~~~bash
kiem_tra_t26() {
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
    ok = (d["label"] == f"T26_{run}_v0419" and d["vision_package_version"] == "0.4.19"
          and not d["interrupted"] and not d["active_image_probe"]
          and d["minute_gates"] is True and d["expected_targets"] == 1 and not d["missing_expected"]
          and all(d["node_metadata"][n]["vision_v0417"] is True
                  and d["node_metadata"][n]["vision_v0416"] is True for n in nodes)
          and all(d["node_metadata"][n]["vision_v0419"] is True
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
kiem_tra_t26 A B
~~~

Chỉ chạy C sau khi A và B đạt. Giữ nguyên dịch vụ, di chuyển vật cản
như B từng đợt trong suốt 15 phút. Ghi thời điểm thay đổi cảnh.

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 900 --warmup 10 \
  --out "$SESSION/C" --label T26_C_v0419 --gpu --processes \
  --expect-yolo --expect-obstacles --expected-targets 1 --minute-gates --dynamic-obstacles
~~~

Sau khi C kết thúc, chạy lại hàm trong cùng terminal. Có thể kéo dài C lên
1800 giây bằng cách đổi --seconds, khi đó tự kiểm tra duration_s ≥1800.

~~~bash
kiem_tra_t26 A B C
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

Nếu tái hiện được lỗi, ghi một đoạn ngắn riêng. Kiểm tra dung lượng ổ đĩa
trước khi ghi. Chạy trong terminal đã source ROS, dừng bằng Ctrl+C.

~~~bash
BAG="$HOME/T26_evidence_$(date +%Y%m%d_%H%M%S)"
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
xác nhận. source phân biệt phép đo, giữ, dự đoán và đổi dạng. Dữ liệu phụ
chỉ được tạo khi có subscriber và sau khi phát thành công. Không dùng
tốc độ của lượt ghi bag để thay thế T26-A/B/C.

## 5. Đối chiếu T25 với T26

- P0 giữ nguyên cổng tuổi dữ liệu. Khi Fast còn đầu vào trong 45 ms vừa qua
  nhưng chưa phát lại sau 45 ms, tạm dùng mức 3. Không thêm cổng bỏ HD.
  Trong mức 3, Fast được thử lọc tuần tự sau hai khung có CPU không quá
  8 ms và tổng thời gian lọc không quá 16 ms, hàng chờ tối đa 10 ms.
  Nếu thử thất bại, giữ thời gian chờ 30 khung đã xử lý. Bỏ khung trước lọc
  xóa bằng chứng tải nhẹ. Obstacle báo sớm khi phát hiện kéo dài từ 33 ms.
  So sánh số lần fast_serial_recovery, các quyết định bỏ khung, khoảng
  cách giữa lần phát và filter_worker_offcpu_ms ở các đỉnh. Không suy
  ra tốc độ từ log phát lại.
- P1 thử một vật đổi hướng sau khi mất 1–2 khung rồi thử hai vật tương tự.
  Kiểm tra source=reacquired trong dữ liệu bổ sung. Chỉ ghép khi không
  có ứng viên thông thường, tối đa 150 ms, gần tâm đáy đo cuối, hướng
  ngược hoặc dừng, kích thước tương thích và duy nhất hai chiều. Kiểm tra
  vận tốc bằng 0 ở lần ghép lại và xác nhận chuyển động bằng phép đo mới.
  Với hai khung chạm biên, yêu cầu trục và độ rộng chiếu tương thích.
  Khi sai lệch dự đoán vượt 4σ ở biên và chưa xác nhận chuyển động liên tục,
  giới hạn hiệu chỉnh vận tốc theo 2σ nếu có bằng chứng hình học. Nếu hai
  lần dịch tâm liên tiếp gần triệt tiêu, dùng vận tốc trung bình hai khoảng
  để giới hạn hệ số cập nhật. Phép đo vị trí vẫn được cập nhật bình thường.
  Đối chiếu riêng khi vật đổi chiều thật vì bộ lọc có thể phản ứng chậm.
  T25-B ghi 52 ID động, 51 ID từng chạm biên và bước nhảy vận tốc lớn nhất
  1,22 m/s. Số ID phụ thuộc kịch bản, cần đếm ID mới cho cùng vật và lần
  đổi nhầm ID bằng hình ảnh đồng bộ.
- P2 chạy riêng hai tình huống có sẵn dịch vụ và khởi động dịch vụ muộn.
  Xác nhận thông báo sẵn sàng trước khi mở cổng hoặc cảnh báo hết hạn,
  sau đó kiểm tra kết nối và đồng bộ scene. Đặt 0.0 để tắt chờ.

T26-A/B mỗi lượt 300 s. Target ≥12 Hz và Obstacle ≥25 Hz từng phút đủ,
P95 lần lượt ≤250 và ≤100 ms, Peak Age ≤200 ms, không có chuyển động
không hợp lệ ở lượt động, CPU trung bình ≤65%. Phải đạt cả các điều kiện
còn lại trong integration_checks. Chỉ chạy C sau khi A và B đều đạt.
