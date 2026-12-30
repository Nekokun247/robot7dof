# Vision v0.4.11 — T18-A/B trên ROS 2 Jazzy và WSL2

T18 đo với tải dịch vụ của T16-C3R, một vật gắp cố định, Unity kết nối,
TF đủ và Planning Scene hoạt động. Giữ robot khóa chuyển động trong cả hai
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

Chỉ đo khi phiên bản là 0.4.11, đủ sáu hàm và đọc được XML của C3R.
Nếu thiếu hàm, kiểm tra g++, python3-dev, log build và workspace đã source.
Không cần xuất lại engine. Nếu XML đã kiểm chứng nằm ở chỗ khác, sửa
đường dẫn trong cả bước kiểm tra và lệnh camera bên dưới.

Trong **mỗi terminal** chạy lệnh sau. Giữ cùng ROS_DOMAIN_ID đã dùng ở C3R
cho tất cả dịch vụ. Giữ CYCLONEDDS_URI hiện có. Launch chỉ dùng tệp riêng
cho các tiến trình Vision.

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
printf 'ROS_DOMAIN_ID=%s\n' "${ROS_DOMAIN_ID:-0}"
~~~

## 2. Khởi động một endpoint và một camera

**Terminal 1 — Unity**. Với cổng 10000 như log C3R, chạy

~~~bash
LOG="$HOME/T18_unity_$(date +%Y%m%d_%H%M%S).log"
ros2 run robot7dof_bridge unity_endpoint --ros-args \
  -p ROS_TCP_PORT:=10000 -p vision_preview_hz:=5.0 -p unity_shared_subscriptions:=true \
  -r /camera/color/image_raw/compressed:=/vision/unity/color/compressed \
  2>&1 | tee "$LOG"
~~~

Nếu endpoint đã được launch tự động, thay đối số của chính tiến trình đó.
Không chạy endpoint thứ hai. Giữ nguyên tên topic bên Unity, địa chỉ kết
nối, chế độ RAW và trạng thái đăng ký YOLO như C3R. Chỉ remap tại endpoint.
Nếu thiếu remap, endpoint tiếp tục nhận JPEG gần 30 Hz trước khi bỏ bớt.
Nếu remap nhưng không bật vision_v0410, Unity sẽ thiếu ảnh RAW.

**Terminal 2 — Camera**. Giữ dịch vụ robot, TF và scene như C3R.

~~~bash
export YOLO_VENV="$HOME/venvs/yolo"
ros2 launch robot7dof_vision camera.launch.py \
  yolo:=true obstacles:=true enhance:=true yolo_backend:=trt \
  hd_threads:=3 fast_threads:=2 hd_rate:=15 color_rate:=0 \
  dynamic_obstacles:=true vision_v048:=true vision_v049:=true vision_v0410:=true vision_v0411:=true \
  vision_dds_rx:=true vision_dds_rx_xml:="$HOME/vision_rx.xml" \
  align:=sw capture_guard:=true yolo_overlap:=true camera_image_qos:=default
~~~

**Terminal 3 — Xác minh trước khi đo**. Khi Unity đang kết nối, chạy

~~~bash
ros2 topic info -v /vision/unity/color/compressed
ros2 topic info -v /camera/color/image_raw/compressed
ros2 param get /UnityEndpoint unity_shared_subscriptions
ros2 param get /obstacle_detector vision_v0411
ros2 param get /depth_pipeline vision_v0411
ros2 param get /yolo_detector vision_v0411
~~~

- Topic mới có publisher của color_enhance và subscriber của endpoint.
  Subscriber RAW của endpoint phải rời topic cũ. Nếu topic cũ không còn
  được công bố, lệnh thứ hai có thể báo unknown topic.
- Cả bốn tham số phải là True. Kiểm tra RAW vẫn hiện và có thể chuyển
  qua ảnh YOLO khi quy trình Unity hỗ trợ. Trở về chế độ C3R trước khi đo.
- Trong log endpoint, tên RAW phía Unity vẫn là `/camera/color/image_raw/compressed`.
  Cộng hai số [đã chuyển, đã bỏ] trong khoảng ổn định 10 s. Dự kiến khoảng
  40–50 thay vì khoảng 300 như C3R. Có thể thấp hơn do lịch callback và
  giới hạn 5 Hz thứ hai ở endpoint. Nếu vẫn gần 300, kiểm tra remap trước.
- Chờ TF, scene, engine và nhận dạng ổn định. Không hạ ngưỡng để lấy PASS.

## 3. Nghiệm thu T18-A/B

Giữ camera và endpoint chạy liên tục. Trong terminal 3 đặt mã phiên mới.

~~~bash
SESSION="$HOME/vision_bench/T18_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"
echo "$SESSION"
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/A" --label T18_A_v0411 --gpu --processes \
  --expect-yolo --expect-obstacles
~~~

A giữ toàn bộ cảnh tĩnh. Chờ A kết thúc. B di chuyển một vật cản trong
vùng quan sát, dừng và đổi chiều, giữ vật gắp đứng yên, tránh che vật gắp.
Trong cùng terminal chạy

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/B" --label T18_B_v0411 --gpu --processes \
  --expect-yolo --expect-obstacles --dynamic-obstacles
~~~

Lưu `A/summary.json`, `A/events.jsonl`, `B/summary.json`, `B/events.jsonl`
và log endpoint chung. Ghi lại vị trí chuẩn của vật mẫu trong hệ world,
vị trí đo cùng điểm tham chiếu và mốc che khuất nếu có.

| Chỉ tiêu chính | Yêu cầu |
|---|---|
| Obstacle | ≥25 Hz, tuổi P95 ≤100 ms |
| Target | ≥12 Hz, tuổi P95 ≤250 ms |
| CPU trung bình toàn hệ thống | ≤65% |
| Scene OK, robot TF đủ | 100% |
| B | Tuổi đỉnh Obstacle ≤200 ms, ≥30 khung thấy chuyển động |
| Sai số vị trí vật mẫu | <5 mm, đo riêng với chuẩn vật lý |

Cả hai `integration_checks.passed` phải đúng. Giữ tất cả kiểm tra còn lại
trong benchmark. Tần số và độ ổn định không chứng minh độ chính xác tuyệt
đối. Kết quả này chưa xác nhận vòng điều khiển STM32 hay vận hành tránh
vật động trên robot thật.


## 4. Kiểm tra thay đổi so với T17

- P0. Xác nhận log đăng ký có `[shared]`. Trước khi đo, chuyển RAW sang
  YOLO rồi trở lại RAW, thử kết nối lại Unity. Kiểm tra TF, trạng thái
  khớp, HMI, scene và ảnh vẫn cập nhật, không nhân đôi subscriber.
  Nếu lỗi, dừng endpoint và đổi riêng `unity_shared_subscriptions:=false`.
  Chế độ dùng chung tạo subscription trên UnityEndpoint, giữ QoS depth 10
  và nhóm callback riêng cho từng topic. Các node con RosSubscriber sẽ
  không còn hiện trên graph. Không đổi publisher hoặc dịch vụ.
- So sánh CPU endpoint (phần trăm một lõi) riêng với CPU toàn hệ thống.
  Đối chiếu `queue_ms`, `filter_ms`, `slot_overwrite`, `fast_queue_relief`,
  `effective_hd_hz`, tuổi Obstacle và khoảng trống giữa các bản tin.
  HD tối đa 14 Hz. Khi chờ lọc Fast trên 16,67 ms, ghi đè slot lọc hoặc
  báo quá hạn, trần giảm còn tối đa 12 Hz trong 250 ms tính từ lần nhận
  Fast gần nhất. Giữ giới hạn thấp hơn do người dùng hoặc quá tải.
- P1. Đối chiếu `pair_wait_ms`, độ lệch timestamp RGB–Depth,
  `pair_relaxed_skew`, `pair_no_match`, tần số và tuổi Target.
  Lịch suy luận bù tối đa 1/4 chu kỳ sau khi chờ cặp, tương ứng khoảng
  cách tối thiểu 50 ms ở 15 Hz khi giữ nguyên cấu hình. Giữ nguyên
  giới hạn ghép cặp, tuổi ảnh và các điều kiện loại ảnh cũ.
- Đọc `tracking.short_static_ids`, `short_static_samples` và
  `short_static_examples` (tối đa 32 ID). Đếm ID xuất hiện trong tối đa
  15 bản tin, không di chuyển, không bị che, không chạm hai biên cửa sổ.
  Nếu `static_overflow` khác 0, thống kê thiếu dữ liệu. T17-A có 24 ID
  và 241 mẫu, T17-B có 9 ID và 112 mẫu. Đối chiếu vị trí trong events.jsonl.
  `held_track_samples` đếm tổng số lần tracker xuất track có miss > 0,
  không quy riêng cho các ID ngắn hạn. Không suy ra vật cản giả chỉ từ tuổi ID.
- P2. Chỉ dùng thời lượng yêu cầu khi đồng hồ monotonic đã đến hạn.
  Lượt bị ngắt vẫn phải trượt kiểm tra interrupted.
- Đối chứng T17 bằng cách tắt cả `vision_v0411` và `unity_shared_subscriptions`,
  giữ `vision_v0410:=true` và remap. Nếu cần tách ảnh hưởng của endpoint,
  chỉ thay một cờ mỗi lần. Bản sửa thời lượng áp dụng cho mọi cấu hình.
