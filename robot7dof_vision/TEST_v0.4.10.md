# Vision v0.4.10 — T17-A/B trên ROS 2 Jazzy và WSL2

T17 đo với tải dịch vụ của T16-C3R, một vật gắp cố định, Unity kết nối,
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
colcon build --packages-select robot7dof_vision --symlink-install
source install/setup.bash
ros2 run robot7dof_vision vision_engine --version
python3 - <<'PY'
from robot7dof_vision import _fit, _projection, _spatial
print(_fit.project_edges, _fit.edge_scores, _projection.project)
print(_spatial.min2, _spatial.temporal, _spatial.fill_candidates)
PY
test -r "$HOME/vision_rx.xml" && echo "XML OK"
~~~

Chỉ đo khi phiên bản là 0.4.10, đủ sáu hàm và đọc được XML của C3R.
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
LOG="$HOME/T17_unity_$(date +%Y%m%d_%H%M%S).log"
ros2 run robot7dof_bridge unity_endpoint --ros-args \
  -p ROS_TCP_PORT:=10000 -p vision_preview_hz:=5.0 \
  -r /camera/color/image_raw/compressed:=/vision/unity/color/compressed \
  2>&1 | tee "$LOG"
~~~

Nếu endpoint đã được launch tự động, thay đối số của chính tiến trình đó.
Không chạy endpoint thứ hai. Giữ nguyên tên topic bên Unity, địa chỉ kết
nối, chế độ RAW và trạng thái đăng ký YOLO như C3R. Chỉ remap tại endpoint.
Nếu thiếu remap, endpoint tiếp tục nhận JPEG gần 30 Hz trước khi bỏ bớt.
Nếu remap nhưng không bật v0.4.10, Unity sẽ thiếu ảnh RAW.

**Terminal 2 — Camera**. Giữ dịch vụ robot, TF và scene như C3R.

~~~bash
export YOLO_VENV="$HOME/venvs/yolo"
ros2 launch robot7dof_vision camera.launch.py \
  yolo:=true obstacles:=true enhance:=true yolo_backend:=trt \
  hd_threads:=3 fast_threads:=2 hd_rate:=15 color_rate:=0 \
  dynamic_obstacles:=true vision_v048:=true vision_v049:=true vision_v0410:=true \
  vision_dds_rx:=true vision_dds_rx_xml:="$HOME/vision_rx.xml" \
  align:=sw capture_guard:=true yolo_overlap:=true camera_image_qos:=default
~~~

**Terminal 3 — Xác minh trước khi đo**. Khi Unity đang kết nối, chạy

~~~bash
ros2 topic info -v /vision/unity/color/compressed
ros2 topic info -v /camera/color/image_raw/compressed
ros2 param get /depth_pipeline vision_v0410
ros2 param get /yolo_detector vision_v0410
~~~

- Topic mới có publisher của color_enhance và subscriber của endpoint.
  Subscriber RAW của endpoint phải rời topic cũ. Nếu topic cũ không còn
  được công bố, lệnh thứ hai có thể báo unknown topic.
- Cả hai tham số phải là True. Kiểm tra RAW vẫn hiện và có thể chuyển
  qua ảnh YOLO khi quy trình Unity hỗ trợ. Trở về chế độ C3R trước khi đo.
- Trong log endpoint, tên RAW phía Unity vẫn là `/camera/color/image_raw/compressed`.
  Cộng hai số [đã chuyển, đã bỏ] trong khoảng ổn định 10 s. Dự kiến khoảng
  40–50 thay vì khoảng 300 như C3R. Có thể thấp hơn do lịch callback và
  giới hạn 5 Hz thứ hai ở endpoint. Nếu vẫn gần 300, kiểm tra remap trước.
- Chờ TF, scene, engine và nhận dạng ổn định. Không hạ ngưỡng để lấy PASS.

## 3. Nghiệm thu T17-A/B

Giữ camera và endpoint chạy liên tục. Trong terminal 3 đặt mã phiên mới.

~~~bash
SESSION="$HOME/vision_bench/T17_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"
echo "$SESSION"
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/A" --label T17_A_v0410 --gpu --processes \
  --expect-yolo --expect-obstacles
~~~

A giữ toàn bộ cảnh tĩnh. Chờ A kết thúc. B di chuyển một vật cản trong
vùng quan sát, dừng và đổi chiều, giữ vật gắp đứng yên, tránh che vật gắp.
Trong cùng terminal chạy

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --out "$SESSION/B" --label T17_B_v0410 --gpu --processes \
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

## 4. Diễn giải và đối chứng

- **P0**. Theo dõi `preview_published`, `preview_idle`, `preview_stale`,
  `preview_error`, CPU endpoint và color_enhance, UDP drops, `filter_ms`,
  `queue_ms`, `slot_overwrite`, `track_ms` và tuổi tại /obstacles/json.
  Preview lấy ảnh RAW ngay trong callback hiện tại. Chỉ nén khi có người
  xem, giữ một ảnh chờ mới nhất và kiểm tra tuổi trước/sau nén. Bộ lọc ghi
  các dải độc lập, giữ phần lẻ của trạng thái thời gian. Với tối đa bốn
  phát hiện, giãn mặt nạ quanh từng vùng có đủ biên đệm.
- **P1**. So sánh `color_refine_ms`, `effective_hd_hz`, `effective_color_hz`,
  `pair_relaxed_skew`, `pair_no_match`, tỷ lệ có depth và tuổi Target.
  Color giới hạn 16/16/15/8 Hz theo mức áp lực 0–3. HD giữ trần người dùng
  và các mức chịu tải 12/8/4 Hz. Ở mức 1–2 chỉ cho phép 15/14 Hz khi
  Fast ≥25 Hz, ghi đè <10%, trễ <15% và cửa sổ không có đầu vào lỗi.
  C++ tăng tốc phép chiếu và chấm điểm cạnh. Giữ nội suy, tìm kiếm và
  ngưỡng chấp nhận của bộ khớp mặt hộp.
- **P2**. So sánh `postprocess_ms` bên ngoài mô hình và
  `model_postprocess_ms` trong Ultralytics riêng biệt. Giữ nguyên NMS.
  Với Ultralytics 8.4.257, một mặt nạ đặc trong khung hợp lệ 736×1280,
  ảnh gốc 720×1280, chỉ chuyển vùng cần thiết về CPU. Đối chiếu đường
  viền đầu tiên với API gốc. Nếu lệch, tắt tối ưu vùng cắt cho phiên đó.
  Theo dõi `mask_roi`, `mask_full`, `mask_roi_mismatch` trong node_counters.
  Kiểm tra cả sự kiện đầu trong events.jsonl vì lần xác minh có thể diễn ra
  trước cửa sổ đo. Nếu có mismatch, dùng đường gốc để điều tra.
  Với vùng trống lớn và ít lỗ đủ điều kiện, kernel chỉ xét ứng viên sau
  bước đếm láng giềng. P95 cục bộ vẫn dao động ở ảnh có nhiều lỗ rải rác.

Kiểm tra `dds_rx_profile=custom` và `vision_v0410=true` trong node_metadata.
Muốn đối chứng với C3R, dừng cả hai tiến trình, bỏ đối số remap của
endpoint, đặt `vision_v0410:=false` và giữ mọi cấu hình khác. Không đổi
DDS, firmware, topic điều khiển hoặc hiệu chuẩn để làm đối chứng.
