# Vision v0.4.0 — đo hiệu năng trước khi tối ưu

## Phạm vi

Giữ thuật toán đo pose, hiệu chuẩn, YOLO, thông số lọc, CBF-QP và firmware hiện có.
Gói thêm telemetry BEST_EFFORT trên /vision/performance: heartbeat 1 Hz và mẫu mỗi
khung đầu ra khi có subscriber. Không đăng ký thêm ảnh theo mặc định, không thay đổi
điều kiện chạy/dừng robot. Không phải bộ giám sát an toàn.

Mã nguồn lấy từ claude/main c6cfb6ff5569de364b3db0d8e60a58bb8446bc4d ở phần vision;
giữ bản sửa lỗi ảnh màu ngày 28/12. Các package khác giữ nguyên trên gpt/main.

## Build

Trong workspace ROS 2 Jazzy đang dùng (kiểm tra git status trước khi chuyển branch):

```bash
cd ~/ros2_ws/src/robot7dof
git fetch origin gpt/main
git switch gpt/main
git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_vision --symlink-install
source install/setup.bash
```

Khởi động camera và robot bằng quy trình đang hoạt động của bạn. Không đổi thông số
calibration, ngưỡng hoặc model cho bài baseline. Chỉ chạy chuyển động sau khi robot đã
được kiểm tra đúng quy trình thực nghiệm hiện có. Benchmark không phát lệnh chuyển động.

## Bài đo lần đầu

Mỗi lệnh mở trong terminal riêng; để camera ổn định trước, dùng cùng cấu hình HD thực tế.

```bash
ros2 run robot7dof_vision vision_benchmark --seconds 60 --warmup 5 --label T01_static --gpu --expect-yolo --expect-obstacles
```

- T01: 1 vật gắp và 2–3 vật cản đứng yên, robot đứng yên, Unity đóng.
- T02: 3 vật gắp, giữ cùng vật cản, Unity đóng.
- T03: cùng cảnh T02, Unity mở và hiển thị ảnh YOLO.
- T04: gắp/thả theo chu trình đã kiểm chứng, Unity mở. Giữ người ngoài vùng robot.
- T05: chạy bình thường 600 giây, sau khi T01–T04 đạt. Có thể tăng tới 3600 giây.

Thay --label và --seconds tương ứng. Bỏ --gpu nếu không có nvidia-smi hoặc WSL
không hỗ trợ. Không bật --expect-yolo / --expect-obstacles nếu cố ý tắt nhánh đó.
Nếu chỉ cần đo raw RGB/Depth, có thể chạy một lượt riêng với --images; tùy chọn này
tạo subscriber ảnh và có thể làm HD lane thức dậy/có thêm tải DDS, không dùng để
so sánh trực tiếp với baseline mặc định. Node tự kết thúc, Ctrl+C lưu báo cáo
phần đã thu. --out chỉ nhận thư mục mới để không ghi đè.

## Kết quả cần gửi

Mỗi lượt tạo ~/vision_bench/<timestamp>/summary.json và events.jsonl.
Gửi summary.json của T01–T04 trước; events.jsonl hữu ích khi cần truy ngược từng khung.
Những file này có tọa độ vật thể nhưng không chứa ảnh RGB/Depth. Để ghi replay
ảnh độc lập có thể dùng rosbag2, lưu ý ghi ảnh HD làm tăng tải đáng kể; không
ghi bag trong phép đo baseline. Ghi cấu hình thực tế bằng ros2 param dump
cho /depth_filter, /depth_filter_fast, /color_enhance, /yolo_detector và
/obstacle_detector đang chạy; lưu riêng camera_world.yaml và intrinsic đang dùng
nếu cần kiểm chứng sai số. Không thay đổi file hiệu chuẩn.

## Đọc số liệu

- window_hz = đầu ra nhận được / thời gian đo (bao gồm mất luồng); active_hz chỉ
  tính giữa khung đầu và cuối. Các giá trị P50/P95/P99/max/std tính trên mẫu nhận được.
- interval_ms và jitter_from_nominal_ms là chu kỳ nhận tại benchmark, không phải
  jitter MCU. Nominal cố định 30/15 Hz cho cấu hình mặc định; nếu đổi rate thì đọc
  interval_ms trực tiếp.
- receive_age_ms = thời gian ROS tại benchmark trừ timestamp thu ảnh đã được
  driver gán. publish_age_ms = tại lúc phát telemetry sau khi xử lý/cả debug.
  Chỉ có ý nghĩa khi timestamp và đồng hồ ROS cùng miền. Giá trị âm, zero,
  quá 60 giây được đếm là clock/stamp không hợp lệ, không ép về 0.
- preprocess_ms gồm giảm mẫu, registration và theo dõi trôi depth; queue_ms,
  filter_ms và publish_ms tách riêng. YOLO measure_ms bao gồm color_refine_ms,
  không cộng lại hai lần. Obstacle có mask/background/detect/track/publish.
- node_counters theo session: input, output, idle, rate_skip, slot_overwrite,
  error tuỳ node. Delta giữa mẫu đầu/cuối, không phải tổng chính xác cả run;
  telemetry_seq_gap_estimate là mất bản tin thống kê ước lượng, không phải mất
  khung camera. Không suy ra USB drop chỉ từ tỷ lệ input/output.
- world_tf, robot_tf_complete, stable, graspable, depth_only, color_measured
  giúp phát hiện chất lượng suy giảm. color_measured chỉ tính fit RGB mới trước
  smoothing; pose_src color trên output có thể là giá trị giữ lại.
- single_x/y/z và yaw chỉ phân tích khi kịch bản thực sự có một vật cố định;
  std yaw tuyến tính không phù hợp khi qua biên góc đối xứng.
- /vision_scene_sync/status phản ánh trạng thái sync và tuổi nhận bản tin,
  chưa đo thời điểm ApplyPlanningScene hoàn thành. Không gọi đó là latency
  camera tới collision engine hoặc CBF-QP.
- CPU/memory là hệ Linux/WSL; GPU là toàn thiết bị, không riêng node YOLO.
  gpu_sample_failed hoặc thiếu trường GPU nghĩa là không có dữ liệu, không phải 0%.
- Nếu missing_expected không rỗng, clock invalid, có file ghi thiếu hoặc
  benchmark bị ngắt, không kết luận PASS dựa trên số trung bình.

## Tiêu chí mục tiêu (chưa phải nghiệm thu)

Tần số vật cản >=25 Hz, YOLO >=15 Hz (xem thêm giới hạn cấu hình và số khung
thực tế), receive age P95 vật cản <=80 ms, YOLO <=150 ms, RGB-depth P95 <=40 ms,
không crash, không mất luồng ngoài dự kiến, sai số gắp thực tế vẫn dưới 5 mm
(mốc tham chiếu người vận hành báo 2.5 mm). Các ngưỡng độ trễ không phải chứng
nhận an toàn. So sánh cùng cảnh, cấu hình, model, tải Unity.

## Kiểm thử

```bash
cd ~/ros2_ws/src/robot7dof/robot7dof_vision
PYTHONPATH=. python3 -m unittest discover -s test -p 'test_benchmark_v040.py' -v
```

5 test lõi thuần Python và compileall đã chạy ở môi trường phát triển.
Chưa chạy integration ROS 2, camera/GPU/robot thật ở môi trường này.
