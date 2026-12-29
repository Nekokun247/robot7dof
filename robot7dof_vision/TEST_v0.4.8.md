# Vision v0.4.8 — T15 trên ROS 2 Jazzy / WSL2

Giữ nguyên vị trí camera, dây USB, TF, Unity, Bridge và tải dịch vụ như T14.
Khóa chuyển động robot trong mọi bài đo. Giữ một vật gắp cố định.
Không thêm subscriber ảnh, không dùng --images. Giữ nguyên TensorRT engine.

## Build và xác nhận

Trong terminal mới ngoài venv, dừng launch cũ trước khi build.

~~~bash
cd ~/ros2_ws/src/robot7dof
git switch gpt/main && git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_vision --symlink-install
source install/setup.bash
python3 -c 'from robot7dof_vision import _projection, _spatial; print(_projection.__file__, _spatial.__file__)'
ros2 run robot7dof_vision vision_engine --version
~~~

Cần cả hai extension và phiên bản 0.4.8. Nếu thiếu extension, kiểm tra
g++, python3-dev và log build. Không tiếp tục với binary cũ.

## T15-A/B

Terminal 1, khởi động một lần cho cả hai bài.

~~~bash
export YOLO_VENV="$HOME/venvs/yolo"
ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true \
  yolo_backend:=trt hd_threads:=3 fast_threads:=2 dynamic_obstacles:=true \
  vision_v048:=true align:=sw capture_guard:=true yolo_overlap:=true \
  camera_image_qos:=default color_rate:=0
~~~

Terminal 2, chạy A với cảnh tĩnh sau khi các dịch vụ ổn định.

~~~bash
source ~/ros2_ws/install/setup.bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --label T15_A_v048 --gpu --processes --expect-yolo --expect-obstacles
~~~

Đối chiếu với T14-A. Kiểm tra native_spatial, native_projection,
windowed_budget đều true ở hai luồng depth. Kiểm tra depth_rates,
filter_ms, queue_ms, slot_overwrite, mức HD và thời gian phục hồi.
Nếu TF không đủ hoặc cảnh lỗi, xử lý trước khi đo tiếp.

B dùng một vật cản duy nhất di chuyển trong tầm nhìn, dừng và đổi chiều,
tránh che mục tiêu. Ghi thời điểm vật ra khỏi khung hoặc bị che.

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --label T15_B_dynamic_v048 --gpu --processes --expect-yolo --expect-obstacles \
  --dynamic-obstacles
~~~

Giữ nguyên 21/25 tiêu chí T14. Obstacle ≥25 Hz và P95 ≤100 ms, Target
≥12 Hz và P95 ≤250 ms, scene OK 100%, tuổi đỉnh B ≤200 ms. Xem thêm
tracking trong summary. Bước thay đổi vận tốc tính bằng m/s giữa hai
quan sát liền nhau cùng ID trong 200 ms. Số ID là dấu hiệu cần đối chiếu
video hoặc mốc di chuyển, chưa đo được số lần đổi ID thật hay sai số vận tốc.
Lưu summary.json và events.jsonl từng lượt. PASS chưa xác nhận CBF-QP,
độ trễ truyền lệnh, quãng phanh hay khả năng né vật động của robot thật.

## T15-C — khoanh vùng đầu vào khi raw_active_hz dưới 25

Dừng camera sau A/B. Dùng lại lệnh launch ở trên, thêm tham số cuối
camera_timestamp_csv:="$HOME/T15C_depth.csv" với đường dẫn chưa tồn tại.
Giữ nguyên tải A. Ghi CSV có thể làm thay đổi hiệu năng nên đo riêng.

~~~bash
source ~/ros2_ws/install/setup.bash
ros2 run robot7dof_vision vision_benchmark --seconds 60 --warmup 10 \
  --out "$HOME/vision_bench/T15C_v048" --label T15_C_trace --gpu --processes \
  --expect-yolo --expect-obstacles
~~~

Dừng camera để đóng CSV sau khi benchmark kết thúc. Chạy trong terminal 2.

~~~bash
ros2 run robot7dof_vision vision_driver_report "$HOME/T15C_depth.csv" \
  --events "$HOME/vision_bench/T15C_v048/events.jsonl" --out "$HOME/T15C_depth.json"
~~~

T15-C chỉ chẩn đoán, tiêu chí 300 s sẽ trượt. Xem matched_depth_window.
So sánh tốc độ dòng SDK, dòng có thời gian publish và callback trong cùng
khoảng giữa heartbeat đầu và cuối. CSV phải bao phủ lần đo, cùng đồng hồ
hệ thống. Nếu SDK thấp, kiểm tra camera, USB, driver và tải máy. Nếu SDK
gần 30 Hz nhưng callback thấp, kiểm tra lịch publish, DDS và executor.
Thiếu timing không chứng minh mất gói. UDP RcvbufErrors là số toàn hệ thống.
Lặp lại C với Unity tắt, giữ Bridge và dịch vụ khác, đổi tên các tệp
và thư mục đầu ra để đo ảnh hưởng của Unity.

## Đối chứng và giới hạn

Dùng vision_v048:=false với dynamic_obstacles:=true để trở về bộ lọc,
ngân sách và cấu hình màu v0.4.7 trong cùng bản build. Với v0.4.8,
color_enhance dùng một luồng OpenCV. Không đổi ưu tiên Unity hoặc Bridge.
C++ xử lý LUT, điểm bay và lấp lỗ thưa. Giữ OpenCV cho lỗ dày, median và
lọc thời gian. Đối chiếu thêm vị trí vật mẫu, biên, vật nhỏ và sai số <5 mm.

Cửa sổ khoảng 1 s. Hai cửa sổ liên tiếp không có đầu ra, có ≥20% mẫu
Fast trên 75 ms hoặc dưới 25 Hz kèm ≥10% ghi đè sẽ tăng mức giảm tải.
Ba cửa sổ tốt liên tiếp giảm một mức. Vẫn giữ phản ứng nhanh với gián
đoạn hoặc chuỗi quá tải. Mức 3 giới hạn HD 4 Hz, màu 8 Hz nên Target có
thể trượt. Các ngưỡng là cấu hình thử nghiệm, không thay đổi điều kiện đạt.
